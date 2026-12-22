#!/usr/bin/env python3
"""Check the registration and smile calibration on a computer.

Copy hsi/calibration.json, CAL_REG.r12 (CAL_REG.r10 with the OV9281), CAL_REG.json and
CAL_REG.jpg off the SD card, then:

    python3 check_calibration.py calibration.json --reg CAL_REG.json --jpg CAL_REG.jpg
    python3 check_calibration.py calibration.json --smile          # the measured smile and its fit
    python3 check_calibration.py calibration.json --wavelength CAL_WL.csv   # the lamp lines and fit

--reg writes CAL_REG_check.png: the webcam snapshot with the hyperspectral camera snapshot laid over it
as a checkerboard through the registration map. Edges should run straight across the
squares. The slit line is drawn in green.
--smile prints the measured shift of each block of rows against the fitted curve, and writes
calibration_smile.png if matplotlib is installed.
--wavelength prints the lamp lines that were matched, with their residuals, and plots the lamp
spectrum (CAL_WL.csv) against wavelength with the known lines marked (calibration_wavelength.png).
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from read_raw import load  # noqa: E402


def basis(xn, yn, degree):
    cols = [np.ones_like(xn), xn, yn]
    if degree >= 2:
        cols += [xn * xn, xn * yn, yn * yn]
    return np.stack(cols, axis=-1)


def warp(reg, x, y):
    """Picam raw (x, y) -> webcam (col, row), as on the scanner."""
    xn = (np.asarray(x, float) - reg['cx']) / reg['norm']
    yn = (np.asarray(y, float) - reg['cy']) / reg['norm']
    phi = basis(xn, yn, reg['degree'])
    return phi @ np.array(reg['col']), phi @ np.array(reg['row'])


def slit_x(cal, y):
    # Without a slit shot the slit is the frame centre (2028x1080 HQ camera, 1280x800 OV9281).
    w, h = cal.get('registration', {}).get('picam_size', [2028, 1080])
    s = cal.get('slit', {'x': w / 2.0, 'cy': h / 2.0, 'dxdy': 0.0})
    return s['x'] + s.get('dxdy', 0.0) * (np.asarray(y, float) - s['cy'])


def print_orientation(cal):
    o = cal.get('orientation')
    if o:
        print('camera orientation %s: picture turned %d deg clockwise%s, tilt left %.2f deg' % (
            o.get('time', ''), o['turned_deg'], ' after mirroring' if o.get('mirrored') else '', o.get('tilt_deg', 0)))


def check_registration(cal, reg_json, jpg, out_png):
    from PIL import Image, ImageDraw
    print_orientation(cal)
    reg = cal['registration']
    raw, meta = load(reg_json)
    luma = raw[0::2, 0::2].astype(float) + raw[0::2, 1::2] + raw[1::2, 0::2] + raw[1::2, 1::2]
    web = np.array(Image.open(jpg).convert('RGB'))
    h, w = web.shape[:2]
    # Fit the inverse map (webcam -> picam binned pixel) from a grid of forward samples.
    gy, gx = np.mgrid[0:luma.shape[0]:8, 0:luma.shape[1]:8]
    rx, ry = 2 * gx + 0.5, 2 * gy + 0.5
    c, r = warp(reg, rx.ravel(), ry.ravel())
    keep = (c > -50) & (c < w + 50) & (r > -50) & (r < h + 50)
    cn, rn = (c[keep] - w / 2) / w, (r[keep] - h / 2) / w
    A = np.stack([np.ones_like(cn), cn, rn, cn * cn, cn * rn, rn * rn, cn ** 3, cn * cn * rn, cn * rn * rn, rn ** 3], 1)
    kx, *_ = np.linalg.lstsq(A, gx.ravel()[keep], rcond=None)
    ky, *_ = np.linalg.lstsq(A, gy.ravel()[keep], rcond=None)
    wy, wx = np.mgrid[0:h, 0:w]
    cn, rn = (wx - w / 2) / w, (wy - h / 2) / w
    A = np.stack([np.ones_like(cn), cn, rn, cn * cn, cn * rn, rn * rn, cn ** 3, cn * cn * rn, cn * rn * rn, rn ** 3], -1)
    px, py = A @ kx, A @ ky
    inside = (px >= 0) & (py >= 0) & (px <= luma.shape[1] - 1) & (py <= luma.shape[0] - 1)
    pv = luma[np.clip(np.round(py).astype(int), 0, luma.shape[0] - 1), np.clip(np.round(px).astype(int), 0, luma.shape[1] - 1)]
    lo, hi = np.percentile(pv[inside], [1, 99])
    pv = np.clip((pv - lo) / max(hi - lo, 1) * 255, 0, 255)
    checker = ((wx // 40 + wy // 40) % 2 == 0) & inside
    out = web.copy()
    out[checker] = np.stack([pv[checker]] * 3, -1).astype(np.uint8)
    img = Image.fromarray(out)
    d = ImageDraw.Draw(img)
    win = cal.get('window', {'ul': [466, 198], 'lr': [738, 786]})
    ys = np.linspace(win['ul'][1], win['lr'][1] - 1, 20)
    arm = reg.get('arm')
    if arm:
        c, r = (arm[k][0] + arm[k][1] * (ys - arm['cy']) for k in ('col', 'row'))
    else:
        c, r = warp(reg, slit_x(cal, ys), ys)
    d.line(list(zip(c, r)), fill=(0, 255, 0), width=2)
    img.save(out_png)
    print('registration %s: match %.3f, %.4f webcam px per raw px, rotated %.2f deg%s' % (
        reg.get('time', ''), reg.get('ncc', 0), reg.get('scale', 0), reg.get('rotation_deg', 0),
        ', mirrored' if reg.get('mirrored') else ''))
    print('slit from webcam (%.1f, %.1f) to (%.1f, %.1f)' % (c[0], r[0], c[-1], r[-1]))
    print('wrote', out_png)


def smile_shift(sm, y):
    t = (np.asarray(y, float) - sm['yc']) / sm['ys']
    return sum(c * t ** k for k, c in enumerate(sm['coeffs']))


def check_smile(cal, out_png):
    sm = cal['smile']
    blocks = np.array(sm.get('blocks', []), float).reshape(-1, 3)
    print('smile %s: rows %s, up to %.3f px, fit rms %.3f px, reference row %.1f' % (
        sm.get('time', ''), sm.get('rows'), sm.get('max_abs_px', 0), sm.get('rms_px', 0), sm['y_ref']))
    used = blocks[:, 2] > 0
    # The fit is pinned to 0 at the reference rows; the measured points are not.
    offset = np.median(blocks[used, 1] - smile_shift(sm, blocks[used, 0])) if used.any() else 0
    print('  row     measured   fit     weight')
    for y, d, wgt in blocks:
        print('  %6.1f  %7.3f  %7.3f  %5.2f%s' % (y, d - offset, smile_shift(sm, y), wgt, '' if wgt > 0 else '  rejected'))
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('install matplotlib for the plot')
        return
    ys = np.linspace(sm['rows'][0], sm['rows'][1], 200)
    plt.figure(figsize=(6, 4))
    plt.plot(blocks[used, 0], blocks[used, 1] - offset, '.', label='measured')
    plt.plot(blocks[~used, 0], blocks[~used, 1] - offset, 'x', label='rejected')
    plt.plot(ys, smile_shift(sm, ys), label='fit')
    plt.xlabel('raw row')
    plt.ylabel('spectrum shift (px)')
    plt.legend()
    plt.tight_layout()
    plt.savefig(out_png)
    print('wrote', out_png)


def wl_nm(wl, x):
    t = (np.asarray(x, float) - wl['xc']) / wl['xs']
    return sum(c * t ** k for k, c in enumerate(wl['coeffs']))


# The lines the scanner looks for (main/calib_math.c WL_REF), for the plot.
LAMP_LINES = [(404.656, 'Hg'), (435.833, 'Hg'), (487.7, 'Tb'), (542.4, 'Tb'), (546.074, 'Hg'),
              (576.960, 'Hg'), (579.066, 'Hg'), (611.6, 'Eu')]


def check_wavelength(cal, csv_path, out_png):
    wl = cal['wavelength']
    print('wavelength %s: degree %d, %.3f nm rms, %.4f nm per column, resolution %.2f nm, smile %s' % (
        wl.get('time', ''), wl['degree'], wl.get('rms_nm', 0), wl.get('nm_per_px', 0), wl.get('fwhm_nm', 0),
        'taken out first' if wl.get('smile_applied') else 'NOT taken out'))
    if 'window_nm' in wl:
        print('  scan window: %.2f to %.2f nm' % tuple(wl['window_nm']))
    print('  line                    column     nm      residual  weight')
    for x, nm, res, w, name in wl.get('lines', []):
        print('  %-22s %8.2f  %7.2f  %+7.3f  %6.1f%s' % (name, x, nm, res, w, '' if w > 0 else '  rejected'))
    unmatched = [p for p in wl.get('peaks', []) if p[3] < 0]
    if unmatched:
        print('  other peaks (not used): ' + ', '.join('%.1f nm' % wl_nm(wl, p[0]) for p in unmatched))
    if not csv_path:
        return
    data = np.genfromtxt(csv_path, delimiter=',', names=True)
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('install matplotlib for the plot')
        return
    nm = wl_nm(wl, data['column'])
    plt.figure(figsize=(9, 4))
    plt.plot(nm, data['counts'], lw=0.8)
    for line, kind in LAMP_LINES:
        plt.axvline(line, color={'Hg': 'tab:blue', 'Tb': 'tab:green', 'Eu': 'tab:red'}[kind], lw=0.5, ls='--')
    if 'window_nm' in wl:
        plt.axvspan(*wl['window_nm'], color='0.9', zorder=-1)
    plt.xlabel('wavelength (nm); dashed: Hg blue, Tb green, Eu red; grey: scan window')
    plt.ylabel('counts per 10 ms (Bayer columns alternate colour)')
    plt.tight_layout()
    plt.savefig(out_png)
    print('wrote', out_png)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('calibration')
    ap.add_argument('--reg', help='CAL_REG.json (with CAL_REG.r12 or .r10 beside it)')
    ap.add_argument('--jpg', help='CAL_REG.jpg')
    ap.add_argument('--smile', action='store_true')
    ap.add_argument('--wavelength', nargs='?', const='', metavar='CAL_WL.csv',
                    help='the wavelength fit; with CAL_WL.csv also plot the lamp spectrum')
    args = ap.parse_args()
    with open(args.calibration) as f:
        cal = json.load(f)
    base = os.path.splitext(args.calibration)[0]
    if args.reg:
        if 'registration' not in cal:
            raise SystemExit('no registration in %s' % args.calibration)
        jpg = args.jpg or os.path.join(os.path.dirname(args.reg), 'CAL_REG.jpg')
        check_registration(cal, args.reg, jpg, os.path.splitext(args.reg)[0] + '_check.png')
    if args.smile:
        if 'smile' not in cal:
            raise SystemExit('no smile in %s' % args.calibration)
        check_smile(cal, base + '_smile.png')
    if args.wavelength is not None:
        if 'wavelength' not in cal:
            raise SystemExit('no wavelength in %s' % args.calibration)
        check_wavelength(cal, args.wavelength, base + '_wavelength.png')
    if not args.reg and not args.smile and args.wavelength is None:
        ap.print_help()


if __name__ == '__main__':
    main()
