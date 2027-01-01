#!/usr/bin/env python3
"""Read a hyperspectral scan recorded by the ESP32 scanner (SCAN_nnnnn.hsi).

    python3 read_scan.py SCAN_00003.hsi                # summary and RGB preview PNG
    python3 read_scan.py SCAN_00003.hsi --pickle       # also write SCAN_00003.pkl in the Pi format
    python3 read_scan.py SCAN_00003.hsi --cube         # also write the raw window stack as .npy
    python3 read_scan.py SCAN_00003.hsi --hypercube    # also write SCAN_00003_cube.pkl for hsview

scan_db.py downloads scans, keeps them in a database and makes the hypercubes in one go.

The --hypercube output opens in hsview (https://github.com/gshp101/hyperspectral-viewer) and has the
layout of DataLook.asHSI on the Pi: a pickled dict with 'ref' (rows, columns, bands; the picture
the right way up, black level taken off), 'lbl' (RGB, same rows and columns: the webcam pixels
under the slit line at every step, side by side) and 'wavelengths' (nm per band, when calibrated).

The --pickle output has the same layout as the Pi's scan files (info dict, one dict
per frame with 'frameLine', 'picam', 'metadata', 'angle', 'frame', 'time', then the
footer with 'success', 'nframes', 'overviewFrames', 'collectTime'), so
databaseUtilities.DataLook and viewer.py read it unchanged.

As a library:
    from read_scan import ScanFile
    scan = ScanFile('SCAN_00003.hsi')
    for frame in scan:            # dicts like the Pi's per-frame records
        frame['picam']            # uint16 (h, w) raw window, 12-bit values (see below)
        frame['frameLine']        # uint8 (pixels, 3) webcam line, RGB

The webcam line depends on the header's "line": "registered" (scans taken with the
registration calibration) has one pixel per raw window row, the webcam pixel that saw the
same point; "centre_column" (older scans, or no registration) is the webcam's centre column.
When the header's "smile" has "applied": true, the raw windows were already corrected.
When the header has "wavelength" (the fluorescent lamp calibration), scan.wavelengths() gives
the wavelength of each window column, and the --pickle info dict carries it as 'wavelengths'.

Header "sensor" is "imx477" (HQ Camera, Bayer colour) or "ov9281" (monochrome, "mono": true).
Window values are on the 12-bit scale either way, black level 256: the OV9281's 10-bit samples
were shifted up by 2 on the scanner ("sensor_bits": 10). The Pi's viewer de-Bayers the windows;
for an OV9281 scan the --pickle info dict has 'mono': True so the colour planes can be ignored.
"""
import argparse
import glob
import io
import json
import mmap
import os
import pickle
import struct

import numpy as np

FRAME_HEADER = struct.Struct('<4sIfIIHHHH')


def shifted(rgb, columns, rows):
    """The picture moved right by columns and down by rows (negative: left, up), black where nothing is left."""
    out = np.zeros_like(rgb)
    h, w = rgb.shape[:2]
    if abs(rows) < h and abs(columns) < w:
        out[max(rows, 0):h + min(rows, 0), max(columns, 0):w + min(columns, 0)] = \
            rgb[max(-rows, 0):h + min(-rows, 0), max(-columns, 0):w + min(-columns, 0)]
    return out


def debayer(raw, pattern):
    """Bilinear demosaic of a (h, w) float window; pattern like 'RGGB'. Returns (h, w, 3) RGB."""
    def spread(a):
        p = np.pad(a, 1)
        p = p[:-2] + 2 * p[1:-1] + p[2:]
        return p[:, :-2] + 2 * p[:, 1:-1] + p[:, 2:]
    out = np.empty(raw.shape + (3,), np.float32)
    for k, colour in enumerate('RGB'):
        mask = np.zeros(raw.shape, np.float32)
        for i, c in enumerate(pattern.upper()):
            if c == colour:
                mask[i // 2::2, i % 2::2] = 1
        full = spread(raw * mask) / spread(mask)
        out[:, :, k] = np.where(mask > 0, raw, full)
    return out


class ScanFile:
    def __init__(self, path):
        self.path = path
        with open(path, 'rb') as f:   # mapped, not read: a full-frame scan is several GB
            data = mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ)
        if data[:8] != b'HSISCAN1':
            raise ValueError('%s is not an ESP32 scan file' % path)
        (n,) = struct.unpack_from('<I', data, 8)
        self.header = json.loads(data[12:12 + n])
        pos = 12 + n
        self.offsets = []
        while pos + FRAME_HEADER.size <= len(data) and data[pos:pos + 4] == b'FRAM':
            magic, index, angle, t_ms, exp_us, ww, wh, pixels, _ = FRAME_HEADER.unpack_from(data, pos)
            size = FRAME_HEADER.size + pixels * 3 + ww * wh * 2
            if pos + size > len(data):
                break   # truncated last frame (power loss or full card)
            self.offsets.append(pos)
            pos += size
        self.footer = {'success': False, 'nframes': len(self.offsets), 'truncated': True}
        if data[pos:pos + 8] == b'HSIEND01':
            (n,) = struct.unpack_from('<I', data, pos + 8)
            try:
                self.footer = json.loads(data[pos + 12:pos + 12 + n])
            except ValueError:
                pass   # footer cut short; keep the frames

        self._data = data

    def __len__(self):
        return len(self.offsets)

    def __getitem__(self, i):
        pos = self.offsets[i]
        _, index, angle, t_ms, exp_us, ww, wh, pixels, _ = FRAME_HEADER.unpack_from(self._data, pos)
        pos += FRAME_HEADER.size
        line = np.frombuffer(self._data, np.uint8, pixels * 3, pos).reshape(pixels, 3)
        pos += pixels * 3
        window = np.frombuffer(self._data, '<u2', ww * wh, pos).reshape(wh, ww)
        return {
            'frameLine': line,
            'picam': window,
            'metadata': {'windowed': True, 'ExposureTime': exp_us,
                         'AnalogueGain': self.header.get('analog_gain', 1.0)},
            'angle': angle,
            'frame': index,
            'time': t_ms / 1000.0,
        }

    def __iter__(self):
        for i in range(len(self)):
            yield self[i]

    def overview_files(self):
        base = os.path.splitext(self.path)[0]
        return sorted(glob.glob(base + '_ov*.jpg'))

    def rgb_preview(self):
        """Webcam centre columns side by side: the RGB picture of what was scanned."""
        return np.stack([self[i]['frameLine'] for i in range(len(self))], axis=1)

    def wavelengths(self):
        """Wavelength (nm) of each raw window column, or None without a wavelength calibration."""
        wl = self.header.get('wavelength')
        if not wl:
            return None
        x = np.arange(self.header['window']['ul'][0], self.header['window']['lr'][0], dtype=float)
        t = (x - wl['xc']) / wl['xs']
        return sum(c * t ** k for k, c in enumerate(wl['coeffs']))

    def sensor(self):
        return self.header.get('sensor', 'imx477')

    def mono(self):
        return bool(self.header.get('mono', self.sensor() == 'ov9281'))

    def cube(self):
        """All raw windows stacked: (frames, h, w) uint16."""
        return np.stack([self[i]['picam'] for i in range(len(self))])

    def problems(self):
        """What makes this scan less than it could be, one line each."""
        out, h, n = [], self.header, len(self)
        if not self.footer.get('success'):
            total = self.footer.get('frames_expected') or (
                int(h['angle'] / h['deg_per_step']) + 1 if h.get('deg_per_step') else 0)
            why = 'cancelled' if self.footer.get('cancelled') else self.footer.get('error') or 'reason not recorded'
            text = 'the scan stopped early (%s): %d of %d frames' % (why, n, total)
            if n:
                text += ', only %+.1f to %+.1f of %+.1f to %+.1f degrees' % (
                    self[0]['angle'], self[n - 1]['angle'], h['angle'] / 2, -h['angle'] / 2)
            out.append(text)
        if not h.get('wavelength'):
            out.append('no wavelengths: the scanner had no lamp calibration for its present set-up when this was scanned')
        if h.get('line') != 'registered':
            out.append("the RGB picture does not line up with the cube: it is the webcam's whole centre column, "
                       'stretched, because the scan was taken without the registration calibration')
        return out

    def rows_upside_down(self):
        """True when window row 0 is the bottom of the scene. The registration tells; without one
        the HQ camera is taken to be mounted as on the Pi (upside down behind the telescope)."""
        reg = self.header.get('registration')
        if reg and 'first_row' in reg:
            return reg['first_row'][1] > reg['last_row'][1]
        return self.sensor() == 'imx477'

    def hypercube(self, flip_rows=False, flip_columns=False):
        """(cube, rgb, wavelengths): cube float32 (rows, columns, bands), rgb uint8 (rows, columns, 3),
        wavelengths in nm (ascending) or None. As on the Pi, the last frame is the leftmost column.
        flip_rows and flip_columns turn the picture over from what was worked out here."""
        n = len(self)
        if n == 0:
            raise ValueError('the scan has no frames')
        wl = self.wavelengths()
        rows = slice(None, None, -1 if self.rows_upside_down() != bool(flip_rows) else 1)
        bands = slice(None, None, -1 if wl is not None and wl[0] > wl[-1] else 1)
        black = self.header.get('black_level', 256)
        registered = self.header.get('line') == 'registered'
        h, w = self[0]['picam'].shape
        cube = np.empty((h, n, w), np.float32)
        lines = np.empty((len(self[0]['frameLine']), n, 3), np.uint8)
        for i, d in enumerate(self):
            img = d['picam'].astype(np.float32) - black
            if not self.mono():
                img = debayer(img, self.header.get('bayer', 'RGGB')) @ np.array([0.2989, 0.5870, 0.1140], np.float32)
            col = i if flip_columns else n - 1 - i
            cube[:, col, :] = img[rows, bands]
            # A registered line follows the window rows; the centre column is always top to bottom.
            lines[:, col] = d['frameLine'][rows if registered else slice(None)]
        if len(lines) != h:
            lines = lines[np.linspace(0, len(lines) - 1, h).round().astype(int)]
        return cube, lines, None if wl is None else wl[bands].copy()

    def write_hypercube(self, out_path, flip_rows=False, flip_columns=False, shift_rgb=(0, 0)):
        """Writes the hypercube pickle and returns (cube shape, rgb). 'lbl' always has the rows and
        columns of 'ref', so that hsview takes it as the cube's reference image. shift_rgb (columns,
        rows) moves it over the bands, for a scan whose slit line was in the wrong place."""
        cube, rgb, wl = self.hypercube(flip_rows, flip_columns)
        rgb = shifted(rgb, *shift_rgb)
        out = {'ref': cube, 'lbl': rgb, 'scan_info': {'header': self.header, 'footer': self.footer}}
        if wl is not None:
            out['wavelengths'] = wl
        with open(out_path, 'wb') as f:
            pickle.dump(out, f, pickle.HIGHEST_PROTOCOL)
        return cube.shape, rgb

    def write_pi_pickle(self, out_path):
        overview = []
        try:
            from PIL import Image
            for jpg in self.overview_files():
                overview.append(np.array(Image.open(jpg).convert('RGB')))
        except ImportError:
            print('install Pillow to include overview frames')
        with open(out_path, 'wb') as f:
            info = {'angle': self.header['angle'], 'hsiscan': self.header.get('hsiscan', 'esp32-1'),
                    'exposure': self.header['exposure_us'], 'esp32': self.header,
                    'sensor': self.sensor(), 'mono': self.mono()}
            wl = self.wavelengths()
            if wl is not None:
                info['wavelengths'] = wl
            pickle.dump(info, f, pickle.HIGHEST_PROTOCOL)
            for d in self:
                d = dict(d, picam=np.array(d['picam']), frameLine=np.array(d['frameLine']))
                pickle.dump(d, f, pickle.HIGHEST_PROTOCOL)
            pickle.dump({'success': self.footer.get('success', False), 'nframes': len(self),
                         'overviewFrames': overview,
                         'collectTime': self.footer.get('collect_ms', 0) / 1000.0}, f, pickle.HIGHEST_PROTOCOL)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('scan')
    ap.add_argument('--pickle', action='store_true', help='write a Pi-format .pkl next to the scan')
    ap.add_argument('--cube', action='store_true', help='write the raw window stack as .npy')
    ap.add_argument('--hypercube', action='store_true', help='write a hypercube .pkl for hsview')
    args = ap.parse_args()

    scan = ScanFile(args.scan)
    base = os.path.splitext(args.scan)[0]
    h = scan.header
    print('%s: %s (%s), %d frames, sweep %s deg, exposure %s us, window %s-%s, %s' % (
        os.path.basename(args.scan), scan.sensor(), 'mono' if scan.mono() else 'colour', len(scan),
        h['angle'], h['exposure_us'],
        h['window']['ul'], h['window']['lr'], 'complete' if scan.footer.get('success') else 'INCOMPLETE'))
    line = h.get('line', 'centre_column')
    print('webcam line: %s; smile correction: %s' % (
        'registered to the window rows' if line == 'registered' else 'centre column',
        'applied' if h.get('smile', {}).get('applied') else 'not applied'))
    o = h.get('optics')
    if o:
        est = [k for k in ('registration', 'smile', 'wavelength') if h.get(k, {}).get('adjusted')]
        print('optics: objective %g mm, collimator %g mm, camera %g mm, grating %g lines/mm at %g deg, arm %g deg%s' % (
            o['objective_mm'], o['collimator_mm'], o['camera_mm'], o['grating_lines_per_mm'], o['grating_tilt_deg'],
            o['arm_angle_deg'],
            '; estimated from a calibration with other optics: ' + ', '.join(est) if est else ''))
    for text in scan.problems():
        print('NOTE: ' + text)
    wl = scan.wavelengths()
    if wl is not None:
        print('wavelength: %.1f to %.1f nm across the window (%s)%s' % (
            wl[0], wl[-1], h['wavelength'].get('time', ''),
            '' if h['wavelength'].get('rows_match', True) else
            '; WARNING: smile setting differs from the wavelength scan, so rows away from the centre are off'))
    if len(scan):
        print('angles %.3f to %.3f deg, %.1f s' % (scan[0]['angle'], scan[len(scan) - 1]['angle'],
                                                  scan[len(scan) - 1]['time']))
        try:
            from PIL import Image
            Image.fromarray(scan.rgb_preview()).save(base + '_rgb.png')
            print('wrote', base + '_rgb.png')
        except ImportError:
            print('install Pillow for the RGB preview')
    if args.cube:
        np.save(base + '_cube.npy', scan.cube())
        print('wrote', base + '_cube.npy')
    if args.hypercube:
        shape, _ = scan.write_hypercube(base + '_cube.pkl')
        print('wrote %s_cube.pkl: %d rows, %d columns, %d bands' % ((base,) + shape))
    if args.pickle:
        scan.write_pi_pickle(base + '.pkl')
        print('wrote', base + '.pkl')


if __name__ == '__main__':
    main()
