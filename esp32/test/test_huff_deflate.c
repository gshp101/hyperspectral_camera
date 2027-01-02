// Compresses with main/huff_deflate.c and reads it back with zlib.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <zlib.h>
#include "huff_deflate.h"

static uint32_t s_seed = 1;
static uint32_t rnd(void) { return (s_seed = s_seed * 1664525 + 1013904223) >> 8; }

static int check(const char *name, const uint8_t *in, size_t n, size_t block, double at_least)
{
    hd_t *h = malloc(sizeof(*h));
    uint8_t *out = malloc(n + (n / block + 2) * HD_OUT_SIZE(0)), *back = malloc(n + 1);
    size_t len = 0;
    int bad = 0;
    hd_init(h);
    for (size_t i = 0; i < n; i += block) {
        const size_t k = n - i < block ? n - i : block;
        const size_t w = hd_block(h, in + i, k, false, out + len);
        bad |= w > HD_OUT_SIZE(k);
        len += w;
    }
    len += hd_block(h, in, 0, true, out + len);
    z_stream z = {.next_in = out, .avail_in = len, .next_out = back, .avail_out = n + 1};
    inflateInit(&z);
    const int rc = inflate(&z, Z_FINISH);   // checks the Adler-32 too
    bad |= rc != Z_STREAM_END || z.total_out != n || z.avail_in || memcmp(in, back, n);
    bad |= n && (double)n / len < at_least;
    inflateEnd(&z);
    printf("%-28s %8zu bytes in blocks of %5zu: x%.2f %s\n", name, n, block, len ? (double)n / len : 0, bad ? "FAILED" : "ok");
    free(h);
    free(out);
    free(back);
    return bad;
}

int main(void)
{
    enum { N = 1 << 20 };
    uint8_t *d = calloc(1, N);
    int bad = 0;
    bad |= check("empty", d, 0, 100, 0);
    memset(d, 7, N);
    bad |= check("one value", d, N, 32768, 7.5);
    bad |= check("one byte", d, 1, 32768, 0);
    for (int i = 0; i < N; i++) d[i] = rnd();
    bad |= check("random", d, N, 32768, 0.998);
    bad |= check("random, largest block", d, N, HD_MAX_IN, 0.998);
    bad |= check("random, odd blocks", d, 100000, 333, 0);
    bad |= check("random, tiny blocks", d, 1000, 1, 0);
    // Frequencies like Fibonacci numbers make the deepest Huffman tree: the 15 and 7 bit limits.
    size_t k = 0;
    for (uint32_t s = 0, f0 = 1, f1 = 1; s < 22; s++) {
        for (uint32_t i = 0; i < f0 && k < N; i++) d[k++] = s * 11;
        const uint32_t t = f0 + f1;
        f0 = f1;
        f1 = t;
    }
    bad |= check("deep tree", d, k, HD_MAX_IN, 2);
    // Dark camera pixels: 10 bits with the two lowest zero... and a few bright ones.
    for (int i = 0; i + 1 < N; i += 2) {
        const int v = rnd() % 500 == 0 ? (int)(rnd() % 4096) : 256 + 4 * (int)((rnd() % 3 + rnd() % 3) / 2);
        d[i] = v;
        d[i + 1] = v >> 8;
    }
    bad |= check("dark pixels", d, N, 32768, 3);
    bad |= check("dark pixels, odd blocks", d, N, 32767, 3);
    for (int r = 0; r < 300 && !bad; r++) {   // all sorts of mixtures
        const size_t n = rnd() % 5000;
        const int span = 1 + rnd() % 256, skew = 1 + rnd() % 6;
        for (size_t i = 0; i < n; i++) {
            d[i] = rnd() % span;
            for (int s = 1; s < skew; s++) d[i] = d[i] * (rnd() % 256) >> 8;
        }
        hd_t h;
        uint8_t out[HD_OUT_SIZE(5000)], back[5001];
        hd_init(&h);
        const size_t len = hd_block(&h, d, n, true, out);
        uLongf got = sizeof(back);
        if (uncompress(back, &got, out, len) != Z_OK || got != n || memcmp(back, d, n)) {
            printf("mixture %d (%zu bytes) FAILED\n", r, n);
            bad = 1;
        }
    }
    printf(bad ? "FAILED\n" : "all ok\n");
    free(d);
    return bad;
}
