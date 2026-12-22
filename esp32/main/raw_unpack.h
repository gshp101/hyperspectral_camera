// Packed CSI-2 raw frames, as the camera sends them and as they are saved on the card:
//   RAW12 (IMX477): 2 pixels in 3 bytes: P0[11:4], P1[11:4], P1[3:0]<<4 | P0[3:0]
//   RAW10 (OV9281): 4 pixels in 5 bytes: P0[9:2], P1[9:2], P2[9:2], P3[9:2], then the four
//                   2-bit remainders, P0 in bits 1:0 up to P3 in bits 7:6
// Everything after the camera (scan files, calibration maths) works on 12-bit values, so
// 10-bit samples are shifted up by 2 when unpacked: black 64 -> 256, full scale 1023 -> 4092.
#pragma once

#include <stddef.h>
#include <stdint.h>

// Bytes in one packed row.
static inline size_t raw_row_bytes(uint16_t frame_w, uint8_t bits)
{
    return (size_t)frame_w * bits / 8;
}

static inline uint16_t raw10_px(const uint8_t *row, int x)
{
    const uint8_t *p = row + (size_t)(x >> 2) * 5;
    int k = x & 3;
    return (uint16_t)((p[k] << 4) | (((p[4] >> (2 * k)) & 3) << 2));
}

static inline uint16_t raw12_px(const uint8_t *row, int x)
{
    const uint8_t *p = row + (size_t)(x >> 1) * 3;
    return (x & 1) ? (uint16_t)((p[1] << 4) | (p[2] >> 4)) : (uint16_t)((p[0] << 4) | (p[2] & 0x0f));
}

// Unpacks n pixels of row y starting at column x0 into 12-bit values (any x0 and n).
// bits: 12 or 10 (the frame's packing).
static inline void raw_unpack_row(const uint8_t *packed, uint16_t frame_w, uint8_t bits, int y, int x0, int n,
                                  uint16_t *out)
{
    const uint8_t *row = packed + (size_t)y * raw_row_bytes(frame_w, bits);
    int i = 0, x = x0;
    if (bits == 10) {
        for (; i < n && (x & 3); i++, x++) {
            out[i] = raw10_px(row, x);
        }
        for (const uint8_t *p = row + (size_t)(x >> 2) * 5; i + 4 <= n; i += 4, x += 4, p += 5) {
            uint8_t lo = p[4];
            out[i] = (uint16_t)((p[0] << 4) | ((lo & 3) << 2));
            out[i + 1] = (uint16_t)((p[1] << 4) | (((lo >> 2) & 3) << 2));
            out[i + 2] = (uint16_t)((p[2] << 4) | (((lo >> 4) & 3) << 2));
            out[i + 3] = (uint16_t)((p[3] << 4) | (((lo >> 6) & 3) << 2));
        }
        for (; i < n; i++, x++) {
            out[i] = raw10_px(row, x);
        }
    } else {
        for (; i < n && (x & 1); i++, x++) {
            out[i] = raw12_px(row, x);
        }
        for (const uint8_t *p = row + (size_t)(x >> 1) * 3; i + 2 <= n; i += 2, x += 2, p += 3) {
            out[i] = (uint16_t)((p[0] << 4) | (p[2] & 0x0f));
            out[i + 1] = (uint16_t)((p[1] << 4) | (p[2] >> 4));
        }
        for (; i < n; i++, x++) {
            out[i] = raw12_px(row, x);
        }
    }
}

// Swaps rows and columns of a packed frame: pixel (x, y) of src, w x h, goes to (y, x) of dst,
// h x w. The packing stays the same. w and h must be multiples of 4 (bits 10) or 2 (bits 12).
// Works in tiles so that PSRAM behind a cache is read and written in short runs.
static inline void raw_transpose(const uint8_t *src, int w, int h, uint8_t bits, uint8_t *dst)
{
    const size_t ss = raw_row_bytes((uint16_t)w, bits), ds = raw_row_bytes((uint16_t)h, bits);
    const int tile = 64, g = bits == 10 ? 4 : 2, gb = bits == 10 ? 5 : 3;   // pixels and bytes per group
    for (int ty = 0; ty < h; ty += tile) {
        for (int tx = 0; tx < w; tx += tile) {
            for (int y = ty; y < h && y < ty + tile; y += g) {
                for (int x = tx; x < w && x < tx + tile; x += g) {
                    const uint8_t *s = src + (size_t)y * ss + x / g * gb;
                    uint8_t *d = dst + (size_t)x * ds + y / g * gb;
                    if (bits == 10) {
                        const uint8_t *s1 = s + ss, *s2 = s1 + ss, *s3 = s2 + ss;
                        for (int k = 0; k < 4; k++, d += ds) {
                            d[0] = s[k];
                            d[1] = s1[k];
                            d[2] = s2[k];
                            d[3] = s3[k];
                            d[4] = (uint8_t)(((s[4] >> (2 * k)) & 3) | ((s1[4] >> (2 * k)) & 3) << 2 |
                                             ((s2[4] >> (2 * k)) & 3) << 4 | ((s3[4] >> (2 * k)) & 3) << 6);
                        }
                    } else {
                        const uint8_t *s1 = s + ss;
                        d[0] = s[0];
                        d[1] = s1[0];
                        d[2] = (uint8_t)((s[2] & 0x0f) | (s1[2] & 0x0f) << 4);
                        d[ds] = s[1];
                        d[ds + 1] = s1[1];
                        d[ds + 2] = (uint8_t)((s[2] >> 4) | (s1[2] & 0xf0));
                    }
                }
            }
        }
    }
}
