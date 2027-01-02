"""Tests tools/scan_db.py against a simulated scanner (its files API) on this computer.

    python3 test_scan_db.py
"""
import contextlib
import http.server
import io
import json
import os
import pickle
import sqlite3
import struct
import sys
import tempfile
import threading
import time
import unittest
import zlib

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tools'))
import scan_db
from read_scan import ScanFile, debayer

H, W, N = 20, 24, 10


def scene():
    """(rows, columns, bands) of what the scanner looks at, the right way up, band 0 = bluest."""
    r, c, b = np.meshgrid(np.arange(H), np.arange(N), np.arange(W), indexing='ij')
    return 100 * r + 10 * c + b


def scan_bytes(time='2026-12-28T10:00:00', comment='bookshelf', footer=True, upside_down=False, red_first=False):
    """A scan file as main/scan.c writes it, of scene()."""
    head = {'hsiscan': 'esp32-2', 'angle': 1.0, 'exposure_us': 66666, 'analog_gain': 2.0, 'sensor': 'ov9281',
            'raw_width': 800, 'raw_height': 1280, 'orientation': 4, 'bayer': 'mono', 'mono': True, 'sensor_bits': 10,
            'black_level': 256, 'window': {'ul': [400, 600], 'lr': [400 + W, 600 + H]}, 'webcam': [640, 480],
            'deg_per_step': 0.1125, 'time': time, 'calibration': '', 'comment': comment, 'line': 'registered',
            'registration': {'first_row': [320, 300 if upside_down else 100], 'last_row': [320, 100 if upside_down else 300]},
            'smile': {'applied': True},
            'wavelength': {'degree': 1, 'xc': 400, 'xs': 1, 'coeffs': [700, -10] if red_first else [400, 10]}}
    j = json.dumps(head).encode()
    out = [b'HSISCAN1', struct.pack('<I', len(j)), j]
    s = scene() + 256
    if upside_down:
        s = s[::-1]
    if red_first:
        s = s[:, :, ::-1]
    for i in range(N):                      # the last frame is the leftmost column
        window = s[:, N - 1 - i].astype('<u2')
        line = np.repeat((window[:, :1] // 100).astype(np.uint8), 3, axis=1)
        out += [struct.pack('<4sIfIIHHHH', b'FRAM', i, 0.5 - i * 0.1125, i * 200, 66666, W, H, H, 0),
                line.tobytes(), window.tobytes()]
    if footer:
        j = json.dumps({'success': True, 'nframes': N, 'collect_ms': 2000, 'overview_frames': 1, 'cancelled': False}).encode()
        out += [b'HSIEND01', struct.pack('<I', len(j)), j]
    return b''.join(out)


class FakeScanner(http.server.BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def log_message(self, *a):
        pass

    def do_DELETE(self):
        s, n = self.server, self.path[7:]
        s.requests.append('DELETE ' + n)
        code = 405 if s.old_firmware else 403 if not n.startswith('SCAN_') else 200 if s.files.pop(n, None) is not None else 404
        self.send_response(code)
        self.send_header('Content-Length', '0')
        self.end_headers()

    def do_GET(self):
        s, encoding = self.server, None
        s.requests.append(self.path)
        if self.path == '/api/scan/status':
            body = json.dumps({'state': s.state}).encode()
        elif self.path == '/api/files':
            body = json.dumps([{'name': n, 'bytes': len(d)} for n, d in s.files.items()]).encode()
        elif self.path == '/api/download/last' and s.compress:
            body = json.dumps(s.last).encode()
        elif self.path.startswith('/files/') and self.path[7:] in s.files:
            body = s.files[self.path[7:]]
            if s.compress and self.path.endswith('.hsi') and 'deflate' in self.headers.get('Accept-Encoding', ''):
                packed = zlib.compress(body)
                s.last = {'file': self.path[7:], 'ok': True, 'bytes': len(body), 'sent': len(packed), 'seconds': 9.0,
                          'card_s': 2.0, 'compress_s': 3.0, 'network_s': 4.0}
                body = packed[:-6] + bytes(6) if s.damage else packed
                s.damage = max(s.damage - 1, 0)
                encoding = 'deflate'
        else:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header('Transfer-Encoding', 'chunked')    # like httpd_resp_send_chunk
        if encoding:
            self.send_header('Content-Encoding', encoding)
        self.end_headers()
        for i in range(0, len(body), 1000):
            if s.break_off and self.path.endswith('.hsi') and i >= 3000:
                s.break_off -= 1
                self.close_connection = True
                return
            part = body[i:i + 1000]
            self.wfile.write(b'%x\r\n' % len(part) + part + b'\r\n')
        self.wfile.write(b'0\r\n\r\n')


def index(*rows):
    return ('number,file,time,comment\n' + ''.join('"%s","%s","%s","%s"\n' % r for r in rows)).encode()


class ScanDbTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = tmp.name
        self.disk = os.path.join(tmp.name, 'disk')
        scan_db.CONFIG = os.path.join(tmp.name, 'config.json')
        self.server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), FakeScanner)
        self.server.old_firmware = False
        self.server.compress, self.server.damage, self.server.last = False, 0, {}
        self.server.state, self.server.break_off, self.server.requests = 'idle', 0, []
        self.server.files = {
            'SCAN_00003.hsi': scan_bytes(), 'SCAN_00003_ov0.jpg': b'jpeg', 'IMG_00001.r10': b'x', 'calibration.json': b'{}',
            'index.csv': index((1, 'IMG_00001.r10', '2026-12-28 09:00:00', ''), (3, 'SCAN_00003.hsi', '2026-12-28 10:01:00', 'bookshelf'))}
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)
        self.assertEqual(self.run_cmd('init', '--disk', self.disk, '--scanner', '127.0.0.1:%d' % self.server.server_port)[0], 0)

    def run_cmd(self, *args):
        out = io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
            code = scan_db.main(list(args))
        return code, out.getvalue()

    def rows(self):
        db = sqlite3.connect(os.path.join(self.disk, scan_db.DB_NAME))
        db.row_factory = sqlite3.Row
        self.addCleanup(db.close)
        return db.execute('SELECT * FROM scans ORDER BY id').fetchall()

    def cube(self, iden):
        with open(self.run_cmd('path', str(iden))[1].strip(), 'rb') as f:
            return pickle.load(f)

    def downloads(self):
        return [r for r in self.server.requests if r.endswith('.hsi')]

    def test_sync_records_and_converts(self):
        code, out = self.run_cmd('sync')
        self.assertEqual(code, 0, out)
        r, = self.rows()
        self.assertEqual((r['name'], r['scanned_at'], r['comment'], r['status'], r['frames'], r['exposure_us'], r['gain'], r['window_y1']),
                         ('SCAN_00003.hsi', '2026-12-28 10:00:00', 'bookshelf', 'complete', N, 66666, 2.0, 620))
        self.assertEqual(sorted(os.listdir(os.path.join(self.disk, r['folder']))),
                         ['SCAN_00003.hsi', 'SCAN_00003_cube.pkl', 'SCAN_00003_ov0.jpg', 'SCAN_00003_rgb.png'])
        c = self.cube(1)
        self.assertEqual(c['ref'].shape, (H, N, W))
        self.assertEqual((c['lbl'].shape, c['lbl'].dtype), ((H, N, 3), np.uint8))
        np.testing.assert_array_equal(c['ref'], scene())
        np.testing.assert_array_equal(c['lbl'][:, :, 0], (scene()[:, :, 0] + 256) // 100)   # pixel for pixel
        self.assertEqual((c['wavelengths'][0], len(c['wavelengths'])), (400, W))
        # What hsview tests for to tell a cube from other pickles.
        self.assertFalse({'frame', 'angle', 'hypercube'} & set(c))
        self.assertIn('bookshelf', self.run_cmd('list')[1])
        self.assertIn('"deg_per_step": 0.1125', self.run_cmd('show', '1')[1])

    def test_turned_camera_gives_the_same_cube(self):
        self.server.files['SCAN_00003.hsi'] = scan_bytes(upside_down=True, red_first=True)
        self.run_cmd('sync')
        c = self.cube(1)
        np.testing.assert_array_equal(c['ref'][:H, :N], scene())
        self.assertTrue((np.diff(c['wavelengths']) > 0).all())
        self.assertLess(c['lbl'][0, 0, 0], c['lbl'][H - 1, 0, 0])
        self.run_cmd('convert', '1', '--flip-rows', '--flip-columns')
        np.testing.assert_array_equal(self.cube(1)['ref'][:H, :N], scene()[::-1, ::-1])
        self.run_cmd('init', '--flip-columns')          # kept for every cube
        self.run_cmd('convert', '1')
        np.testing.assert_array_equal(self.cube(1)['ref'][:H, :N], scene()[:, ::-1])

    def test_compressed_download(self):
        self.server.compress = True
        big = scan_bytes(comment='x' * 1200000)     # over 1 MB: its timing is reported
        self.server.files['SCAN_00003.hsi'] = big
        self.server.damage = 1                      # the first copy arrives damaged
        code, out = self.run_cmd('sync')
        self.assertEqual(code, 0, out)
        self.assertIn('trying again', out)
        self.assertIn('the scanner spent 2 s on the card, 3 s on compression, 4 s on the network', out)
        self.assertEqual(len(self.downloads()), 2)
        with open(os.path.join(self.disk, self.rows()[0]['folder'], 'SCAN_00003.hsi'), 'rb') as f:
            self.assertEqual(f.read(), big)

    def test_compressed_download_cut_off(self):
        self.server.compress, self.server.break_off = True, 2
        self.server.files['SCAN_00003.hsi'] = scan_bytes(comment=os.urandom(4000).hex())
        code, out = self.run_cmd('sync')
        self.assertEqual(code, 0, out)
        self.assertEqual(len(self.downloads()), 3)

    def test_shifted_rgb(self):
        self.run_cmd('sync')
        before = self.cube(1)
        self.assertEqual(self.run_cmd('convert', '1', '--shift-rgb', '2', '-3')[0], 0)
        after = self.cube(1)
        np.testing.assert_array_equal(after['ref'], before['ref'])
        np.testing.assert_array_equal(after['lbl'][:-3, 2:], before['lbl'][3:, :-2])
        self.assertFalse(after['lbl'][-3:].any() or after['lbl'][:, :2].any())
        self.run_cmd('convert', '1')
        np.testing.assert_array_equal(self.cube(1)['lbl'], before['lbl'])

    def test_view_opens_the_cube(self):
        self.run_cmd('sync')
        log = os.path.join(self.tmp, 'opened')
        viewer = os.path.join(self.tmp, 'hsview')
        with open(viewer, 'w') as f:
            f.write('#!/bin/sh\necho "$@" > "%s.part" && mv "%s.part" "%s"\n' % (log, log, log))
        os.chmod(viewer, 0o755)
        self.assertEqual(self.run_cmd('view', '1', '--hsview', viewer)[0], 0)
        for _ in range(100):
            if os.path.exists(log):
                break
            time.sleep(0.05)
        with open(log) as f:
            self.assertEqual(f.read().strip(), self.run_cmd('path', '1')[1].strip() + ' --band-axis 2')
        self.assertIn('was not found', self.run_cmd('view', '1', '--hsview', viewer + '-none')[1])

    def test_only_new_scans_are_downloaded(self):
        self.run_cmd('sync')
        self.run_cmd('comment', '1', "Joe's shelf")
        self.run_cmd('sync')
        self.assertEqual(len(self.downloads()), 1)
        # A new card starts the numbers again: same name and size, another scan.
        self.server.files['SCAN_00003.hsi'] = scan_bytes(time='2026-12-29T10:00:00')
        self.server.files['index.csv'] = index((3, 'SCAN_00003.hsi', '2026-12-29 10:01:00', 'bookshelf'))
        self.run_cmd('sync')
        self.assertEqual([(r['id'], r['comment']) for r in self.rows()], [(1, "bookshelf; Joe's shelf"), (2, 'bookshelf')])
        self.assertNotIn('12-29', self.run_cmd('list', '--until', '2026-12-28')[1])
        self.assertNotIn('12-28', self.run_cmd('list', '--since', '2026-12-29')[1])

    def test_import_from_card_does_not_repeat_a_download(self):
        self.run_cmd('sync')
        card = os.path.join(self.tmp, 'card', 'hsi')
        os.makedirs(card)
        for n, d in self.server.files.items():
            with open(os.path.join(card, n), 'wb') as f:
                f.write(d)
        with open(os.path.join(card, '._SCAN_00003.hsi'), 'wb') as f:   # macOS litter
            f.write(b'?')
        self.assertIn('1 scan, 0 new', self.run_cmd('import', os.path.dirname(card))[1])
        os.remove(os.path.join(card, 'index.csv'))
        self.assertIn('same file as scan 1', self.run_cmd('import', card)[1])
        self.assertEqual(len(self.rows()), 1)

    def test_broken_download_is_repeated(self):
        self.server.break_off = 1
        self.assertEqual(self.run_cmd('sync')[0], 0)
        self.assertEqual(len(self.downloads()), 2)
        self.assertEqual(self.rows()[0]['status'], 'complete')

    def test_download_that_keeps_breaking_leaves_nothing(self):
        self.server.break_off = 3
        self.assertEqual(self.run_cmd('sync')[0], 1)
        self.assertEqual(self.rows(), [])
        self.assertEqual(os.listdir(os.path.join(self.disk, 'scans')), [])
        self.assertEqual(self.run_cmd('sync')[0], 0)
        self.assertEqual(len(self.rows()), 1)

    def test_unfinished_and_unreadable_scans(self):
        cut = scan_bytes(time='1970-01-01T00:00:09', footer=False)[:-7]
        self.server.files = {'SCAN_00004.hsi': cut, 'SCAN_00005.hsi': b'', 'SCAN_00006.hsi': b'HSISCAN1garbage'}
        code, out = self.run_cmd('sync')
        self.assertEqual(code, 0, out)
        a, b, c = self.rows()
        self.assertEqual((a['status'], a['frames'], a['date_known'], a['cube_columns']), ('incomplete', N - 1, 0, N - 1))
        self.assertIn('stopped early (reason not recorded): 9 of 9 frames, only +0.5 to -0.4 of +0.5 to -0.5', out)
        self.assertEqual((b['status'], c['status']), ('unreadable', 'unreadable'))
        self.assertEqual(self.run_cmd('list')[0], 0)

    def test_busy_scanner_and_missing_disk(self):
        self.server.state = 'running'
        self.assertEqual(self.run_cmd('sync')[0], 1)
        self.assertEqual(self.downloads(), [])
        os.rename(self.disk, self.disk + '-unplugged')
        self.server.state = 'idle'
        code, out = self.run_cmd('sync')
        self.assertEqual(code, 1)
        self.assertIn('is the disk connected', out)
        self.assertFalse(os.path.exists(self.disk))

    def test_delete_keeps_the_row(self):
        self.run_cmd('sync')
        folder = os.path.join(self.disk, self.rows()[0]['folder'])
        self.assertEqual(self.run_cmd('delete', '1', '--yes')[0], 0)
        self.assertFalse(os.path.exists(folder))
        self.run_cmd('sync')
        self.assertEqual((len(self.rows()), len(self.downloads())), (1, 1))
        self.assertNotIn('SCAN_00003', self.run_cmd('list')[1])
        self.assertIn('deleted', self.run_cmd('list', '--all')[1])

    def test_clean_deletes_only_scans(self):
        before = dict(self.server.files)
        code, out = self.run_cmd('clean', '--dry-run', '--yes')
        self.assertEqual((code, self.server.files), (0, before), out)
        code, out = self.run_cmd('clean', '--yes')          # syncs first
        self.assertEqual(code, 0, out)
        self.assertEqual(sorted(self.server.files), ['IMG_00001.r10', 'calibration.json', 'index.csv'])
        path = os.path.join(self.disk, self.rows()[0]['folder'], 'SCAN_00003.hsi')
        with open(path, 'rb') as f:
            self.assertEqual(f.read(), before['SCAN_00003.hsi'])
        self.assertIn('nothing to delete', self.run_cmd('clean', '--yes')[1])

    def test_clean_asks(self):
        stdin, sys.stdin = sys.stdin, io.StringIO('\n')
        self.addCleanup(setattr, sys, 'stdin', stdin)
        self.assertIn('nothing deleted', self.run_cmd('clean')[1])
        self.assertIn('SCAN_00003.hsi', self.server.files)

    def test_clean_keeps_what_is_not_safe(self):
        def kept(why, *args):
            out = self.run_cmd('clean', '--yes', *args)[1]
            self.assertIn(why, out)
            self.assertIn('SCAN_00003.hsi', self.server.files)
            self.assertIn('SCAN_00003_ov0.jpg', self.server.files)
        good = self.server.files['SCAN_00003.hsi']
        self.server.break_off = 3                           # sync fails
        kept('not in the database')
        self.run_cmd('sync')
        self.server.files['SCAN_00003.hsi'] = good.replace(b'bookshelf', b'bookstore')  # same name, size and index row
        kept('not the same scan')
        self.server.files['SCAN_00003.hsi'] = good
        path = os.path.join(self.disk, self.rows()[0]['folder'], 'SCAN_00003.hsi')
        with open(path, 'r+b') as f:
            f.seek(-1, 2)
            f.write(b'!')
        kept('missing or damaged')
        self.server.old_firmware = True
        with open(path, 'wb') as f:
            f.write(good)
        kept('firmware cannot delete')
        self.server.old_firmware = False
        self.run_cmd('delete', '1', '--yes')
        kept('last copy')
        self.run_cmd('clean', '--yes', '--deleted-too')
        self.assertNotIn('SCAN_00003.hsi', self.server.files)

    def test_debayer(self):
        flat = np.zeros((6, 8), np.float32)
        flat[::2, ::2], flat[1::2, 1::2] = 30, 10               # R and B of an RGGB sensor
        flat[::2, 1::2] = flat[1::2, ::2] = 20
        np.testing.assert_allclose(debayer(flat, 'RGGB'), np.broadcast_to([30, 20, 10], (6, 8, 3)))


if __name__ == '__main__':
    unittest.main()
