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
