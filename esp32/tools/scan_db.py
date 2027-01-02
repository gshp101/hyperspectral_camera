#!/usr/bin/env python3
"""Download scans from the ESP32 scanner into a database on a disk you choose, and turn them
into hyperspectral cubes. The ESP32 counterpart of code/CameraPi/databaseUtilities.py.

    python3 scan_db.py init --disk /Volumes/MyDisk/Scans --scanner 192.168.1.57    # once
    python3 scan_db.py sync                      # download new scans and make their cubes
    python3 scan_db.py import /Volumes/CARD/hsi  # the same from the SD card in a card reader
    python3 scan_db.py list                      # ids, dates, parameters, comments
    python3 scan_db.py show 12                   # everything known about scan 12
    python3 scan_db.py comment 12 "cloudy"       # add to the comment (--replace to replace it)
    python3 scan_db.py convert 12                # make the cube again
    python3 scan_db.py view 12                   # open the cube in hsview
    python3 scan_db.py path 12                   # the cube's file name
    python3 scan_db.py delete 12                 # delete the files, keep the database row
    python3 scan_db.py clean                     # sync, then delete the synced scans from the scanner

On the disk:
    scan_database.db                      SQLite, table "scans" (one row per scan)
    scans/00012_SCAN_00003/               one folder per scan:
        SCAN_00003.hsi                    the file the scanner recorded
        SCAN_00003_ov0.jpg ...            webcam overview pictures
        SCAN_00003_cube.pkl               hypercube, with the RGB picture as its overlay
        SCAN_00003_rgb.png                RGB picture of what was scanned
    backups/                              the last 7 copies of the database

The id is the database's own number: the scanner's numbers start again with a new SD card.
Only clean deletes anything on the scanner, and only scans whose copy on the disk it has checked.
"""
import argparse
import csv
import datetime
import hashlib
import http.client
import io
import json
import os
import re
import shutil
import socket
import sqlite3
import subprocess
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
import zlib

from read_scan import ScanFile

CONFIG = os.environ.get('SCAN_DB_CONFIG', os.path.expanduser('~/.hsi_scan_db.json'))
DB_NAME = 'scan_database.db'
BACKUPS = 7
CHUNK = 256 * 1024

SCHEMA = """
CREATE TABLE IF NOT EXISTS scans (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    camera TEXT NOT NULL,           -- name given to the scanner in init
    name TEXT NOT NULL,             -- file name on the scanner, SCAN_00003.hsi
    scanned_at TEXT NOT NULL,       -- YYYY-MM-DD HH:MM:SS, the scanner's local time
    date_known INTEGER NOT NULL,    -- 0: the scanner's clock was not set; scanned_at is the download time
    downloaded_at TEXT NOT NULL,
    comment TEXT NOT NULL,
    status TEXT NOT NULL,           -- complete, incomplete, cancelled, unreadable
    folder TEXT NOT NULL,           -- below the database's folder
    bytes INTEGER NOT NULL,
    sha256 TEXT NOT NULL,
    remote_time TEXT NOT NULL,      -- time in the card's index.csv; tells apart files with the same name
    sensor TEXT, frames INTEGER, angle_deg REAL, deg_per_step REAL, exposure_us INTEGER, gain REAL,
    window_x0 INTEGER, window_y0 INTEGER, window_x1 INTEGER, window_y1 INTEGER,
    collect_s REAL,
    wavelength_min_nm REAL, wavelength_max_nm REAL,     -- NULL without a wavelength calibration
    registered INTEGER, smile_corrected INTEGER,
    header_json TEXT, footer_json TEXT,                 -- everything the scanner recorded
    cube_file TEXT, cube_rows INTEGER, cube_columns INTEGER, cube_bands INTEGER, cube_made_at TEXT,
    deleted_at TEXT
);
CREATE INDEX IF NOT EXISTS scans_by_date ON scans (scanned_at);
"""


class Error(Exception):
    """A problem to report in one line."""


def now():
    return datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')


# ---- Where scans come from: the scanner's web server, or a folder (SD card) ----

class Scanner:
    def __init__(self, address):
        if '://' not in address:
            address = 'http://' + address
        self.base = address.rstrip('/')
        self.numeric = None     # base with the IP address in place of the name
        # Straight to the scanner, whatever proxy the computer uses for the internet.
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def __str__(self):
        return self.base

    def url(self, path):
        """Looks the name up once: for a .local name a Mac can take 5 s over it, each time."""
        if self.numeric is None:
            self.numeric = self.base
            u = urllib.parse.urlsplit(self.base)
            if u.scheme == 'http' and u.hostname:
                try:
                    ip = socket.getaddrinfo(u.hostname, u.port or 80, socket.AF_INET, socket.SOCK_STREAM)[0][4][0]
                    self.numeric = 'http://%s:%d%s' % (ip, u.port or 80, u.path)
                except OSError:
                    pass        # the request itself says what is wrong
        return self.numeric + path

    def open(self, path, **headers):
        return self.opener.open(urllib.request.Request(self.url(path), headers=headers), timeout=30)

    def get(self, path):
        try:
            with self.open(path) as r:
                return r.read()
        except urllib.error.HTTPError as e:
            if e.code == 404:
                return None
            raise Error('%s%s answered %s' % (self.base, path, e.code))
        except (OSError, http.client.HTTPException) as e:
            raise Error('cannot reach the scanner at %s (%s)' % (self.base, getattr(e, 'reason', e)))

    def check_idle(self):
        state = json.loads(self.get('/api/scan/status') or b'{}').get('state')
        if state in ('preparing', 'running', 'finishing'):
            raise Error('the scanner is busy with a scan (%s); try again when it is done' % state)

    def files(self):
        listing = self.get('/api/files')
        if listing is None:
            raise Error('%s is not the scanner' % self.base)
        # The firmware prints sizes as signed 32-bit numbers; a file can have up to 4 GB.
        return {f['name']: f['bytes'] % (1 << 32) for f in json.loads(listing)}

    def index(self):
        return self.get('/files/index.csv')

    def stream(self, name):
        """The file as it is on the card. New firmware sends scans compressed when asked to."""
        r = self.open('/files/' + urllib.parse.quote(name), **{'Accept-Encoding': 'deflate'})
        return Inflate(r) if r.headers.get('Content-Encoding') == 'deflate' else r

    def timing(self, name):
        """What the scanner spent the download of this file on, or None (older firmware)."""
        try:
            with self.open('/api/download/last') as r:
                t = json.loads(r.read())
            return t if t.get('file') == name and t.get('seconds') else None
        except (OSError, ValueError, http.client.HTTPException):
            return None

    def delete(self, name):
        req = urllib.request.Request(self.url('/files/' + urllib.parse.quote(name)), method='DELETE')
        try:
            self.opener.open(req, timeout=30).close()
        except urllib.error.HTTPError as e:
            if e.code == 405:
                raise Error('the scanner\'s firmware cannot delete files yet: build and flash the new version')
            raise Error('the scanner did not delete %s: %s' % (name, e.read().decode('utf-8', 'replace') or e.code))
        except (OSError, http.client.HTTPException) as e:
            raise Error('no answer about deleting %s (%s); run clean again' % (name, getattr(e, 'reason', e)))


class Inflate:
    """Reads a compressed answer as what it was before."""
    def __init__(self, response):
        self.response, self.z = response, zlib.decompressobj()

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.response.close()

    def read(self, n):
        while not self.z.eof:
            data = self.response.read(n)
            if not data:
                raise zlib.error('the compressed data ends early')
            out = self.z.decompress(data)
            if out:
                return out
        return b''


class Folder:
    def __init__(self, path):
        self.path = path

    def __str__(self):
        return self.path

    def check_idle(self):
        pass

    def files(self):
        return {e.name: e.stat().st_size for e in os.scandir(self.path) if e.is_file()}

    def index(self):
        try:
            with open(os.path.join(self.path, 'index.csv'), 'rb') as f:
                return f.read()
        except FileNotFoundError:
            return None

    def stream(self, name):
        return open(os.path.join(self.path, name), 'rb')

    def timing(self, name):
        return None


def read_index(data):
    """index.csv as {file name: (time, comment)}; the last row of a name counts."""
    rows = csv.DictReader(io.StringIO((data or b'').decode('utf-8', 'replace')))
    return {r['file']: (r['time'] or '', r['comment'] or '') for r in rows if r.get('file')}


def fetch(source, name, size, dest):
    """Copies one file and returns its SHA-256. A copy that breaks off is started again."""
    for attempt in range(3):
        digest, done, start, shown = hashlib.sha256(), 0, time.time(), 0
        try:
            with source.stream(name) as src, open(dest, 'wb') as out:
                while True:
                    block = src.read(CHUNK)
                    if not block:
                        break
                    out.write(block)
                    digest.update(block)
                    done += len(block)
                    if sys.stdout.isatty() and time.time() - shown > 0.5:
                        shown = time.time()
                        print('\r  %s  %3d%%  %.1f MB/s ' % (name, 100 * done / max(size, 1),
                                                           done / 1e6 / max(shown - start, 1e-3)), end='', flush=True)
            if shown:
                print('\r' + ' ' * 70 + '\r', end='')
            if done == size:
                if size > 1e6:
                    seconds = max(time.time() - start, 1e-3)
                    t = source.timing(name)
                    print('  %s: %.0f MB in %.0f s, %.1f MB/s%s' % (name, size / 1e6, seconds, size / 1e6 / seconds, '' if not t else
                          ' (sent as %.0f MB; the scanner spent %.0f s on the card, %.0f s on compression, %.0f s on the network)'
                          % (t['sent'] / 1e6, t['card_s'], t['compress_s'], t['network_s'])))
                return digest.hexdigest()
            problem = 'got %d of %d bytes' % (done, size)
        except (urllib.error.URLError, http.client.HTTPException, ConnectionError, TimeoutError, zlib.error) as e:
            problem = str(e) or type(e).__name__
        print('  %s: %s%s' % (name, problem, ', trying again' if attempt < 2 else ''))
        time.sleep(attempt)
    raise Error('could not copy %s' % name)


def file_sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(CHUNK), b''):
            digest.update(block)
    return digest.hexdigest()


# ---- The database ----

class ScanDB:
    def __init__(self, root, create=False):
        self.root = os.path.abspath(os.path.expanduser(root))
        path = os.path.join(self.root, DB_NAME)
        if create:
            # An unplugged disk must not turn into a folder on the startup disk.
            parts = self.root.split(os.sep)
            if parts[1:2] == ['Volumes'] and len(parts) > 2 and not os.path.ismount(os.sep.join(parts[:3])):
                raise Error('the disk %s is not connected' % os.sep.join(parts[:3]))
            os.makedirs(os.path.join(self.root, 'scans'), exist_ok=True)
        elif not os.path.exists(path):
            raise Error('no scan database in %s: is the disk connected? (set it up with: scan_db.py init)' % self.root)
        self.db = sqlite3.connect(path)
        self.db.row_factory = sqlite3.Row
        self.db.executescript(SCHEMA)

    def close(self):
        self.db.close()

    def row(self, iden):
        r = self.db.execute('SELECT * FROM scans WHERE id = ?', (iden,)).fetchone()
        if r is None:
            raise Error('there is no scan %d' % iden)
        return r

    def folder(self, r):
        return os.path.join(self.root, *r['folder'].split('/'))

    def backup(self):
        d = os.path.join(self.root, 'backups')
        os.makedirs(d, exist_ok=True)
        copy = sqlite3.connect(os.path.join(d, 'scan_database-%s.db' % datetime.datetime.now().strftime('%Y%m%d-%H%M%S')))
        self.db.backup(copy)
        copy.close()
        old = sorted(f for f in os.listdir(d) if re.fullmatch(r'scan_database-\d{8}-\d{6}\.db', f))
        for f in old[:-BACKUPS]:
            os.remove(os.path.join(d, f))

    def known(self, camera, name, size, remote_time):
        return self.db.execute('SELECT id FROM scans WHERE camera = ? AND name = ? AND bytes = ? AND remote_time = ?',
                               (camera, name, size, remote_time)).fetchone()

    def add(self, camera, name, temp_dir, sha256, remote_time, index_comment):
        """Moves a downloaded folder into place and records it. Returns the new id."""
        path = os.path.join(temp_dir, name)
        v = {'camera': camera, 'name': name, 'downloaded_at': now(), 'bytes': os.path.getsize(path),
             'sha256': sha256, 'remote_time': remote_time, 'status': 'unreadable', 'comment': index_comment}
        when = remote_time
        try:
            scan = ScanFile(path)
            h, f = scan.header, scan.footer
            wl = scan.wavelengths()
            v.update(status='complete' if f.get('success') else 'cancelled' if f.get('cancelled') else 'incomplete',
                     comment=h.get('comment') or index_comment, sensor=scan.sensor(), frames=len(scan),
                     angle_deg=h.get('angle'), deg_per_step=h.get('deg_per_step'), exposure_us=h.get('exposure_us'),
                     gain=h.get('analog_gain'), registered=int(h.get('line') == 'registered'),
                     window_x0=h['window']['ul'][0], window_y0=h['window']['ul'][1],
                     window_x1=h['window']['lr'][0], window_y1=h['window']['lr'][1],
                     smile_corrected=int(bool(h.get('smile', {}).get('applied'))),
                     collect_s=f['collect_ms'] / 1000 if 'collect_ms' in f else None,
                     wavelength_min_nm=None if wl is None else float(wl.min()),
                     wavelength_max_nm=None if wl is None else float(wl.max()),
                     header_json=json.dumps(h), footer_json=json.dumps(f))
            when = h.get('time') or remote_time
        except (ValueError, KeyError, TypeError) as e:
            print('  %s cannot be read as a scan (%s); kept as it is' % (name, e))
        # The clock starts at 1970 when the scanner had neither internet nor a browser to set it.
        v['date_known'] = int(bool(re.match(r'20[2-9]\d-', when)))
        v['scanned_at'] = when.replace('T', ' ') if v['date_known'] else v['downloaded_at']

        with self.db:
            cur = self.db.execute("INSERT INTO scans (folder, %s) VALUES ('', %s)" % (
                ', '.join(v), ', '.join('?' * len(v))), list(v.values()))
            iden = cur.lastrowid
            folder = stem = 'scans/%05d_%s' % (iden, os.path.splitext(name)[0])
            n = 1
            while os.path.exists(os.path.join(self.root, folder)):   # left by an interrupted run
                n += 1
                folder = '%s-%d' % (stem, n)
            self.db.execute('UPDATE scans SET folder = ? WHERE id = ?', (folder, iden))
            os.rename(temp_dir, os.path.join(self.root, folder))
        return iden

    def convert(self, iden, flip_rows=None, flip_columns=None, shift_rgb=(0, 0)):
        cfg = load_config()
        flip_rows = cfg.get('flip_rows', False) if flip_rows is None else flip_rows
        flip_columns = cfg.get('flip_columns', False) if flip_columns is None else flip_columns
        r = self.row(iden)
        if r['deleted_at']:
            raise Error('scan %d was deleted' % iden)
        folder = self.folder(r)
        base = os.path.splitext(r['name'])[0]
        cube = base + '_cube.pkl'
        part = os.path.join(folder, cube + '.part')
        try:
            scan = ScanFile(os.path.join(folder, r['name']))
            shape, rgb = scan.write_hypercube(part, flip_rows, flip_columns, shift_rgb)
            os.replace(part, os.path.join(folder, cube))
        except (ValueError, KeyError, OSError) as e:
            raise Error('scan %d could not be converted: %s' % (iden, e))
        finally:
            if os.path.exists(part):
                os.remove(part)
        try:
            from PIL import Image
            Image.fromarray(rgb).save(os.path.join(folder, base + '_rgb.png'))
        except ImportError:
            print('  install Pillow for the RGB picture: python3 -m pip install pillow')
        with self.db:
            self.db.execute('UPDATE scans SET cube_file = ?, cube_rows = ?, cube_columns = ?, cube_bands = ?, '
                            'cube_made_at = ? WHERE id = ?', (cube,) + shape + (now(), iden))
        wl = '' if r['wavelength_min_nm'] is None else ', %.0f to %.0f nm' % (r['wavelength_min_nm'], r['wavelength_max_nm'])
        for text in scan.problems():
            print('  scan %d: NOTE: %s' % (iden, text))
        print('  scan %d: cube with %d rows, %d columns, %d bands%s' % ((iden,) + shape + (wl,)))


def bring_in(db, source, camera, only=None, cubes=True, dry_run=False):
    """Copies the scans the database does not have yet. Returns the number that failed."""
    source.check_idle()
    files, index = source.files(), read_index(source.index())
    names = sorted(n for n in files if (n in only if only is not None else re.fullmatch(r'SCAN_\d+\.hsi', n)))
    for n in sorted(set(only or ()) - set(files)):
        raise Error('%s is not on %s' % (n, source))
    todo = [n for n in names if not db.known(camera, n, files[n], index.get(n, ('', ''))[0])]
    print('%s: %d scan%s, %d new' % (source, len(names), '' if len(names) == 1 else 's', len(todo)))
    if dry_run:
        for n in todo:
            print('  %s  %7.1f MB  %s' % (n, files[n] / 1e6, '  '.join(index.get(n, ()))))
        return 0
    if not todo:
        return 0
    db.backup()
    failed = 0
    incoming = os.path.join(db.root, 'incoming')
    for n in todo:
        shutil.rmtree(incoming, ignore_errors=True)
        os.makedirs(incoming)
        try:
            if shutil.disk_usage(db.root).free < files[n] + (100 << 20):
                raise Error('not enough room on the disk for %s (%.0f MB)' % (n, files[n] / 1e6))
            when, comment = index.get(n, ('', ''))
            sha = fetch(source, n, files[n], os.path.join(incoming, n))
            same = db.db.execute('SELECT id, name FROM scans WHERE sha256 = ?', (sha,)).fetchone()
            if same:
                print('  %s is the same file as scan %d, skipped' % (n, same['id']))
                if same['name'] == n:
                    with db.db:
                        db.db.execute('UPDATE scans SET remote_time = ? WHERE id = ?', (when, same['id']))
                continue
            stem = os.path.splitext(n)[0]
            for ov in sorted(files):
                if re.fullmatch(re.escape(stem) + r'_ov\d+\.jpg', ov):
                    fetch(source, ov, files[ov], os.path.join(incoming, ov))
            iden = db.add(camera, n, incoming, sha, when, comment)
            print('  %s is scan %d (%.1f MB)' % (n, iden, files[n] / 1e6))
            if cubes and db.row(iden)['frames']:
                db.convert(iden)
        except Error as e:
            print('  ' + str(e))
            failed += 1
    shutil.rmtree(incoming, ignore_errors=True)
    return failed


# ---- Commands ----

def load_config():
    try:
        with open(CONFIG) as f:
            return json.load(f)
    except FileNotFoundError:
        return {}


def open_db(args):
    root = args.disk or load_config().get('disk')
    if not root:
        raise Error('say where to keep the scans first: scan_db.py init --disk /Volumes/MyDisk/Scans --scanner ADDRESS')
    args.db = ScanDB(root)      # closed by main
    return args.db


def cmd_init(args):
    cfg = load_config()
    if args.disk:
        cfg['disk'] = os.path.abspath(os.path.expanduser(args.disk))
    if args.scanner:
        cfg['scanner'] = args.scanner
    cfg['camera'] = args.camera or cfg.get('camera', 'esp32')
    for k in ('flip_rows', 'flip_columns'):
        if getattr(args, k) is not None:
            cfg[k] = getattr(args, k)
    if 'disk' not in cfg:
        raise Error('give the folder to keep the scans in with --disk')
    ScanDB(cfg['disk'], create=True).close()
    with open(CONFIG, 'w') as f:
        json.dump(cfg, f, indent=1)
    print('scans go to %s\nscanner: %s\nsettings saved in %s' % (cfg['disk'], cfg.get('scanner', 'not set (--scanner)'), CONFIG))


def cmd_sync(args):
    cfg = load_config()
    address = args.scanner or cfg.get('scanner')
    if not address:
        raise Error('give the scanner\'s address with --scanner, or save it with: scan_db.py init --scanner ADDRESS')
    only = [n if n.endswith('.hsi') else n + '.hsi' for n in args.names] or None
    db = open_db(args)
    return bring_in(db, Scanner(address), args.camera or cfg.get('camera', 'esp32'), only, not args.no_cube, args.dry_run)


def cmd_import(args):
    db, failed = open_db(args), 0
    camera = args.camera or load_config().get('camera', 'esp32')
    for p in args.paths:
        if os.path.isdir(p):
            if os.path.isdir(os.path.join(p, 'hsi')):   # the card itself
                p = os.path.join(p, 'hsi')
            failed += bring_in(db, Folder(p), camera, None, not args.no_cube, args.dry_run)
        elif os.path.isfile(p):
            failed += bring_in(db, Folder(os.path.dirname(p) or '.'), camera, [os.path.basename(p)],
                               not args.no_cube, args.dry_run)
        else:
            raise Error('%s does not exist' % p)
    return failed


def why_keep(db, scanner, row, name, size):
    """None when the scan on the scanner is safely on the disk, else why it must stay."""
    if row is None:
        return 'not in the database'
    if row['deleted_at']:
        return 'scan %d was deleted from the disk; this is the last copy (--deleted-too)' % row['id']
    path = os.path.join(db.folder(row), row['name'])
    if not os.path.isfile(path) or file_sha256(path) != row['sha256']:
        return 'the copy on the disk (scan %d) is missing or damaged' % row['id']
    # Name, size and time could agree by accident (new card, clock not set), so compare the
    # start of the file too: the header and the first frame's pixel noise.
    n = min(size, 64 * 1024)
    try:
        with scanner.stream(name) as r, open(path, 'rb') as f:
            if r.read(n) != f.read(n):
                return 'it is not the same scan as scan %d in the database' % row['id']
    except (OSError, http.client.HTTPException) as e:
        return 'could not be compared with the disk (%s)' % e
    return None


def cmd_clean(args):
    cfg = load_config()
    failed = cmd_sync(args)         # opens args.db
    db, scanner = args.db, Scanner(args.scanner or cfg.get('scanner'))
    camera = args.camera or cfg.get('camera', 'esp32')
    files, index = scanner.files(), read_index(scanner.index())
    doomed, size, count = [], 0, 0
    for n in sorted(files):
        if not re.fullmatch(r'SCAN_\d+\.hsi', n):
            continue
        known = db.known(camera, n, files[n], index.get(n, ('', ''))[0])
        row = db.row(known['id']) if known else None
        reason = None if row and row['deleted_at'] and args.deleted_too else why_keep(db, scanner, row, n, files[n])
        if reason:
            print('  keeping %s: %s' % (n, reason))
            continue
        # The scan last, so that a clean that breaks off is finished by the next one.
        overviews = [o for o in sorted(files) if re.fullmatch(re.escape(n[:-4]) + r'_ov\d+\.jpg', o)]
        doomed += overviews + [n]
        size += sum(files[o] for o in overviews) + files[n]
        count += 1
        print('  %s  %7.1f MB  %s' % (n, files[n] / 1e6, 'deleted from the disk too' if row['deleted_at'] else 'scan %d on the disk' % row['id']))
    if not count:
        print('nothing to delete on the scanner')
        return failed
    what = '%d scan%s (%.0f MB)' % (count, '' if count == 1 else 's', size / 1e6)
    if args.dry_run:
        print('would delete %s from the scanner' % what)
        return failed
    if not args.yes:
        print('Delete %s from the scanner? y/N ' % what, end='', flush=True)
        if sys.stdin.readline().strip().lower() not in ('y', 'yes'):
            print('nothing deleted')
            return failed
    for n in doomed:
        scanner.delete(n)
    print('deleted %s from the scanner' % what)
    return failed


def cmd_list(args):
    where, values = [], []
    if not args.all:
        where.append('deleted_at IS NULL')
    if args.since:
        where.append('scanned_at >= ?')
        values.append(args.since)
    if args.until:
        where.append('substr(scanned_at, 1, ?) <= ?')      # the whole of the last day counts
        values += [len(args.until), args.until]
    if args.search:
        where.append("(instr(lower(comment), lower(?)) OR instr(lower(name), lower(?)))")
        values += [args.search] * 2
    rows = open_db(args).db.execute('SELECT * FROM scans %s ORDER BY scanned_at, id' % (
        'WHERE ' + ' AND '.join(where) if where else ''), values).fetchall()
    fmt = '%4s  %-20s %-15s %6s %6s %8s %5s  %-10s %-4s  %s'
    print(fmt % ('id', 'date', 'file', 'frames', 'angle', 'exp ms', 'gain', 'status', 'cube', 'comment'))
    num = lambda f, v: '-' if v is None else f % v
    for r in rows:
        print(fmt % (r['id'], r['scanned_at'] + ('' if r['date_known'] else '?'), os.path.splitext(r['name'])[0],
                     num('%d', r['frames']), num('%g', r['angle_deg']),
                     num('%.1f', None if r['exposure_us'] is None else r['exposure_us'] / 1000), num('%g', r['gain']),
                     'deleted' if r['deleted_at'] else r['status'], 'yes' if r['cube_file'] else 'no', r['comment']))
    if any(not r['date_known'] for r in rows):
        print("? the scanner's clock was not set; this is when the scan was downloaded")


def cmd_show(args):
    db = open_db(args)
    r = db.row(args.id)
    for k in r.keys():
        if k not in ('header_json', 'footer_json', 'folder') and r[k] is not None:
            print('%-18s %s' % (k, r[k]))
    print('%-18s %s' % ('folder', db.folder(r)))
    raw = os.path.join(db.folder(r), r['name'])
    if r['frames'] and os.path.isfile(raw):
        for text in ScanFile(raw).problems():
            print('%-18s %s' % ('NOTE', text))
    if r['header_json']:
        print('recorded by the scanner:')
        print(json.dumps(json.loads(r['header_json']), indent=1))


def cmd_comment(args):
    db = open_db(args)
    old = db.row(args.id)['comment']
    new = args.text if args.replace or not old else old + '; ' + args.text
    with db.db:
        db.db.execute('UPDATE scans SET comment = ? WHERE id = ?', (new, args.id))
    print('scan %d: %s' % (args.id, new))


def cmd_convert(args):
    db = open_db(args)
    ids = args.ids or [r['id'] for r in db.db.execute(
        'SELECT id FROM scans WHERE cube_file IS NULL AND deleted_at IS NULL AND frames > 0 ORDER BY id')]
    if not ids:
        print('every scan has its cube')
    failed = 0
    for i in ids:
        try:
            db.convert(i, args.flip_rows, args.flip_columns, args.shift_rgb)
        except Error as e:
            print('  ' + str(e))
            failed += 1
    return failed


def scan_path(db, iden, raw=False):
    r = db.row(iden)
    name = r['name'] if raw else r['cube_file']
    if r['deleted_at'] or not name:
        raise Error('scan %d %s' % (iden, 'was deleted' if r['deleted_at'] else 'has no cube yet (scan_db.py convert %d)' % iden))
    return os.path.join(db.folder(r), name)


def cmd_path(args):
    print(scan_path(open_db(args), args.id, args.raw))


def cmd_view(args):
    print('The RGB picture is the "Reference image" in hsview, hidden at first: set it to Show or Overlay.')
    # hsview guesses which axis holds the bands, and guesses wrong for a cube with fewer rows
    # than both columns and bands, so tell it.
    try:
        subprocess.Popen([os.path.expanduser(args.hsview), scan_path(open_db(args), args.id), '--band-axis', '2'])
    except FileNotFoundError:
        raise Error('hsview was not found. Install it (https://github.com/gshp101/hyperspectral-viewer), activate its '
                    'environment, or give its path with --hsview')


def cmd_delete(args):
    db = open_db(args)
    r = db.row(args.id)
    if r['deleted_at']:
        raise Error('scan %d was already deleted' % args.id)
    if not args.yes:
        print('Delete the files of scan %d, %s from %s, "%s"? They cannot be brought back. y/N ' % (
            r['id'], r['name'], r['scanned_at'], r['comment']), end='', flush=True)
        if sys.stdin.readline().strip().lower() not in ('y', 'yes'):
            print('nothing deleted')
            return
    folder = db.folder(r)
    if os.path.isdir(folder):
        shutil.rmtree(folder)
    # The row stays, so that sync does not fetch the scan again.
    with db.db:
        db.db.execute('UPDATE scans SET deleted_at = ?, cube_file = NULL WHERE id = ?', (now(), args.id))
    print('scan %d deleted; its database row stays (list --all)' % args.id)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='command', required=True)

    def command(name, func, text):
        p = sub.add_parser(name, help=text, description=text)
        p.add_argument('--disk', help='folder with the scan database, instead of the one saved by init')
        p.set_defaults(func=func)
        return p

    def flips(p, text):
        p.add_argument('--flip-rows', action=argparse.BooleanOptionalAction, help=text + 'turn the picture upside down')
        p.add_argument('--flip-columns', action=argparse.BooleanOptionalAction, help=text + 'mirror it left to right')

    p = command('init', cmd_init, 'Choose the disk and the scanner, and create the database.')
    p.add_argument('--scanner', help="the scanner's address, such as 192.168.1.57 (192.168.4.1 on its own Wi-Fi)")
    p.add_argument('--camera', help='name to record for this scanner (default: esp32)')
    flips(p, 'every cube from now on: ')
    for name, func, text in (('sync', cmd_sync, 'Download new scans from the scanner over Wi-Fi.'),
                             ('clean', cmd_clean, 'Sync, then delete the scans that are safely on the disk from the scanner.'),
                             ('import', cmd_import, 'Take in new scans from the SD card or from .hsi files.')):
        p = command(name, func, text)
        if name == 'sync':
            p.add_argument('names', nargs='*', help='only these scans, such as SCAN_00003')
        if name == 'clean':
            p.set_defaults(names=[])
            p.add_argument('--yes', action='store_true', help='do not ask')
            p.add_argument('--deleted-too', action='store_true',
                           help='also scans that were deleted from the disk, which loses them for good')
        if name != 'import':
            p.add_argument('--scanner', help='address, instead of the one saved by init')
        else:
            p.add_argument('paths', nargs='+', help="the card, its hsi folder, or .hsi files")
        p.add_argument('--camera', help='scanner name, instead of the one saved by init')
        p.add_argument('--no-cube', action='store_true', help='do not make the hypercubes')
        p.add_argument('--dry-run', action='store_true', help='only say what would be done')
    p = command('list', cmd_list, 'List the scans.')
    p.add_argument('--since', help='from this date on, YYYY-MM-DD')
    p.add_argument('--until', help='up to and including this date, YYYY-MM-DD')
    p.add_argument('--search', help='text in the comment or file name')
    p.add_argument('--all', action='store_true', help='deleted scans too')
    p = command('show', cmd_show, 'Show all parameters of a scan.')
    p.add_argument('id', type=int)
    p = command('comment', cmd_comment, "Add to a scan's comment.")
    p.add_argument('id', type=int)
    p.add_argument('text')
    p.add_argument('--replace', action='store_true', help='replace the comment instead')
    p = command('convert', cmd_convert, 'Make hypercubes (without ids: for every scan that has none).')
    p.add_argument('ids', type=int, nargs='*')
    flips(p, 'instead of what init saved: ')
    p.add_argument('--shift-rgb', type=int, nargs=2, default=(0, 0), metavar=('COLUMNS', 'ROWS'),
                   help='move the RGB picture right and down over the bands (negative: left, up)')
    p = command('view', cmd_view, "Open a scan's hypercube in hsview.")
    p.add_argument('id', type=int)
    p.add_argument('--hsview', default='hsview', help='the viewer\'s command, such as ~/viewer/.venv/bin/hsview')
    p = command('path', cmd_path, "Print the name of a scan's hypercube file.")
    p.add_argument('id', type=int)
    p.add_argument('--raw', action='store_true', help='the .hsi file instead')
    p = command('delete', cmd_delete, "Delete a scan's files from the disk (not from the scanner).")
    p.add_argument('id', type=int)
    p.add_argument('--yes', action='store_true', help='do not ask')

    args = ap.parse_args(argv)
    args.db = None
    try:
        return 1 if args.func(args) else 0
    except Error as e:
        print('scan_db: %s' % e, file=sys.stderr)
        return 1
    finally:
        if args.db:
            args.db.close()


if __name__ == '__main__':
    sys.exit(main())
