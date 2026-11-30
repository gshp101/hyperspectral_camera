// Packed CSI-2 RAW12 (2 pixels in 3 bytes) helpers.
#pragma once

#include <stddef.h>
#include <stdint.h>

// Unpacks n pixels of row y starting at column x0 (x0 and n even) into 12-bit values.
static inline void raw12_unpack_row(const uint8_t *packed, uint16_t frame_w, int y, int x0, int n, uint16_t *out)
{
    const uint8_t *p = packed + (size_t)y * frame_w * 3 / 2 + (size_t)x0 * 3 / 2;
    for (int x = 0; x < n; x += 2, p += 3) {
        out[x] = (uint16_t)(p[0] << 4) | (p[2] & 0x0f);
        out[x + 1] = (uint16_t)(p[1] << 4) | (p[2] >> 4);
    }
}
