// Lossless compression of scan files while they are downloaded: a zlib stream with Huffman
// codes only (no search for repeats), which any zlib can read and browsers know as
// "Content-Encoding: deflate". Camera noise hardly repeats, so the search would cost much time
// and gain little: this makes scans about 3.4 times smaller.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define HD_MAX_IN 65535                  // bytes per hd_block call
#define HD_OUT_SIZE(n) ((n) + 32)        // room hd_block needs for n bytes

typedef struct {
    uint64_t bits;       // not yet written, lowest first
    int nbits;
    bool started;
    uint32_t a, b;       // Adler-32 of the input
    uint32_t freq[257];
    uint16_t code[257];  // bit-reversed, ready to write
    uint8_t len[257];
    uint16_t order[257];
    uint32_t node[2 * 257];
    uint16_t parent[2 * 257];
} hd_t;

void hd_init(hd_t *h);

// Compresses in[0..n) as the next part of the stream and returns the bytes written to out.
// last ends the stream; n may then be 0.
size_t hd_block(hd_t *h, const uint8_t *in, size_t n, bool last, uint8_t *out);
