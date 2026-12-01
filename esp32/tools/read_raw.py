#!/usr/bin/env python3
"""Read a raw frame captured by the ESP32 scanner (IMG_nnnnn.r12 or .r10, + IMG_nnnnn.json).

The raw file holds the frame exactly as the camera sent it over MIPI CSI-2:
  .r12  HQ Camera (IMX477), colour: RAW12 packed, 2 pixels in 3 bytes
        (P0[11:4], P1[11:4], P1[3:0]<<4 | P0[3:0])
  .r10  OV9281, monochrome: RAW10 packed, 4 pixels in 5 bytes
        (P0[9:2], P1[9:2], P2[9:2], P3[9:2], then P3[1:0]<<6 | P2[1:0]<<4 | P1[1:0]<<2 | P0[1:0])
The .json beside it says which ("format", "bits", "sensor").

    python3 read_raw.py IMG_00001.json                 # print stats, write IMG_00001.png preview
    python3 read_raw.py IMG_00001.json --npy           # also save the unpacked uint16 array
    python3 read_raw.py IMG_00001.json --window 466 198 738 786   # crop like the Pi scanner

As a library:
    from read_raw import load
    img, meta = load('IMG_00001.json')   # img: uint16 array (height, width), values 0..4095

Values are on the 12-bit scale for both sensors, as in the scan files: OV9281 10-bit samples
are shifted up by 2 (black 64 -> 256). load(..., native=True) keeps them at 0..1023.
For the HQ camera the unpacked array matches what the Pi code builds with convertRawTo12Bits().
"""
import argparse
import json
import os

import numpy as np


def unpack_raw12(data, width, height, swap_words=False):
    """Unpack CSI-2 RAW12 bytes into a (height, width) uint16 array."""
    raw = np.frombuffer(data, dtype=np.uint8)
    if swap_words:
        # Try this if the colour-bar test pattern looks scrambled: undo a 32-bit byte swap.
        raw = raw[: len(raw) // 4 * 4].reshape(-1, 4)[:, ::-1].reshape(-1)
    need = width * height * 3 // 2
    if raw.size < need:
        raise ValueError('file has %d bytes, expected %d' % (raw.size, need))
    b = raw[:need].reshape(-1, 3).astype(np.uint16)
    p0 = (b[:, 0] << 4) | (b[:, 2] & 0x0F)
    p1 = (b[:, 1] << 4) | (b[:, 2] >> 4)
    out = np.empty(b.shape[0] * 2, dtype=np.uint16)
    out[0::2] = p0
    out[1::2] = p1
    return out.reshape(height, width)


def unpack_raw10(data, width, height, swap_words=False):
    """Unpack CSI-2 RAW10 bytes into a (height, width) uint16 array of 10-bit values."""
    raw = np.frombuffer(data, dtype=np.uint8)
    if swap_words:
        raw = raw[: len(raw) // 4 * 4].reshape(-1, 4)[:, ::-1].reshape(-1)
    need = width * height * 5 // 4
    if raw.size < need:
        raise ValueError('file has %d bytes, expected %d' % (raw.size, need))
    b = raw[:need].reshape(-1, 5).astype(np.uint16)
    out = np.empty((b.shape[0], 4), dtype=np.uint16)
    for k in range(4):
        out[:, k] = (b[:, k] << 2) | ((b[:, 4] >> (2 * k)) & 3)
    return out.reshape(height, width)


def frame_bits(meta):
    """Packing of a frame: 10 for the OV9281's RAW10, 12 for the HQ camera's RAW12."""
    if 'bits' in meta:
        return int(meta['bits'])
    return 10 if 'raw10' in meta.get('format', '') or meta['file'].endswith('.r10') else 12


def is_mono(meta):
    return meta.get('bayer', '').lower() == 'mono' or meta.get('sensor') == 'ov9281'


def load(json_path, swap_words=False, native=False):
    """Returns (img, meta). img is on the 12-bit scale unless native=True."""
    with open(json_path) as f:
        meta = json.load(f)
    raw_path = os.path.join(os.path.dirname(json_path), meta['file'])
    with open(raw_path, 'rb') as f:
        data = f.read()
    if frame_bits(meta) == 10:
        img = unpack_raw10(data, meta['width'], meta['height'], swap_words)
        return (img if native else img << 2), meta
    return unpack_raw12(data, meta['width'], meta['height'], swap_words), meta


def preview_grey(img):
    """Full-resolution grey preview of a monochrome frame, gamma 2.2, 8 bit."""
    g = np.clip((img.astype(np.float32) - 256) / (4092 - 256), 0, 1)   # 12-bit scale, black 256
    return (g ** (1 / 2.2) * 255).astype(np.uint8)


def preview_rgb(img, bayer):
    """Half-resolution RGB preview: one RGB pixel per 2x2 Bayer cell, gamma 2.2, 8 bit."""
    cells = {(0, 0): bayer[0], (0, 1): bayer[1], (1, 0): bayer[2], (1, 1): bayer[3]}
    planes = {'R': [], 'G': [], 'B': []}
    for (r, c), colour in cells.items():
        planes[colour].append(img[r::2, c::2].astype(np.float32))
    rgb = np.stack([np.mean(planes[k], axis=0) for k in 'RGB'], axis=-1)
    rgb = np.clip((rgb - 256) / (4095 - 256), 0, 1)   # IMX477 black level is about 256
    return (rgb ** (1 / 2.2) * 255).astype(np.uint8)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('json')
    ap.add_argument('--npy', action='store_true', help='save the unpacked frame as .npy')
    ap.add_argument('--native', action='store_true', help='keep OV9281 values at 10 bits (0..1023)')
    ap.add_argument('--swap-words', action='store_true', help='undo a 32-bit byte swap')
    ap.add_argument('--window', nargs=4, type=int, metavar=('X0', 'Y0', 'X1', 'Y1'),
                    help='crop to this window (Pi calibration hsiInfo ul/lr, padded by 2)')
    args = ap.parse_args()

    img, meta = load(args.json, args.swap_words, args.native)
    if args.window:
        x0, y0, x1, y1 = args.window
        img = img[y0:y1, x0:x1]
    base = os.path.splitext(args.json)[0]
    mono = is_mono(meta)
    print('%s: %s %dx%d, %s, exposure %s us, gain %s' % (
        meta['file'], meta.get('sensor', 'imx477'), img.shape[1], img.shape[0],
        'monochrome' if mono else 'bayer ' + meta['bayer'], meta['exposure_us'], meta['analog_gain']))
    top = 1023 if args.native and frame_bits(meta) == 10 else 4095
    print('min %d  max %d  mean %.1f  (%d-bit values; >%d would mean a wrong unpack)' % (
        img.min(), img.max(), img.mean(), 10 if top == 1023 else 12, top))
    if args.npy:
        np.save(base + '.npy', img)
        print('wrote', base + '.npy')
    try:
        from PIL import Image
        shown = img << 2 if top == 1023 else img
        Image.fromarray(preview_grey(shown) if mono else preview_rgb(shown, meta['bayer'])).save(base + '.png')
        print('wrote', base + '.png')
    except ImportError:
        print('install Pillow for a PNG preview')


if __name__ == '__main__':
    main()
