#include "huff_deflate.h"
#include <stdlib.h>
#include <string.h>

void hd_init(hd_t *h)
{
    memset(h, 0, sizeof(*h));
    h->a = 1;
}

static inline uint8_t *put(hd_t *h, uint8_t *o, uint32_t v, int n)
{
    h->bits |= (uint64_t)v << h->nbits;
    h->nbits += n;
    while (h->nbits >= 8) {
        *o++ = (uint8_t)h->bits;
        h->bits >>= 8;
        h->nbits -= 8;
    }
    return o;
}

static uint8_t *align(hd_t *h, uint8_t *o)
{
    return h->nbits ? put(h, o, 0, 8 - h->nbits) : o;
}

// Huffman code lengths of at most max bits for freq[0..n), and their codes.
static void make_codes(hd_t *h, const uint32_t *freq, int n, int max, uint8_t *len, uint16_t *code)
{
    uint16_t *ord = h->order;
    int m = 0;
    memset(len, 0, n);
    for (int i = 0; i < n; i++) {
        if (freq[i]) {
            // Insertion sort, rarest first. Quick enough for the few hundred symbols of a block.
            int j = m++;
            for (; j > 0 && freq[ord[j - 1]] > freq[i]; j--) {
                ord[j] = ord[j - 1];
            }
            ord[j] = i;
        }
    }
    int count[33] = {0};
    if (m == 1) {
        count[1] = 1;
    } else if (m > 1) {
        // Nodes 0..m-1 are the symbols, the joined ones follow in rising order of weight.
        uint32_t *w = h->node;
        uint16_t *up = h->parent;
        for (int i = 0; i < m; i++) {
            w[i] = freq[ord[i]];
        }
        int leaf = 0, join = m;
        for (int k = m; k < 2 * m - 1; k++) {
            uint32_t sum = 0;
            for (int t = 0; t < 2; t++) {
                const int pick = leaf < m && (join >= k || w[leaf] <= w[join]) ? leaf++ : join++;
                sum += w[pick];
                up[pick] = k;
            }
            w[k] = sum;
        }
        w[2 * m - 2] = 0;   // from here on: depth
        for (int k = 2 * m - 3; k >= 0; k--) {
            w[k] = w[up[k]] + 1;
            if (k < m) {
                count[w[k] < 32 ? w[k] : 32]++;
            }
        }
        // Shorten what is too long, then lengthen others until the code is possible again.
        for (int i = max + 1; i <= 32; i++) {
            count[max] += count[i];
            count[i] = 0;
        }
        uint32_t total = 0;
        for (int i = 1; i <= max; i++) {
            total += (uint32_t)count[i] << (max - i);
        }
        while (total > 1u << max) {
            count[max]--;
            for (int i = max - 1; i > 0; i--) {
                if (count[i]) {
                    count[i]--;
                    count[i + 1] += 2;
                    break;
                }
            }
            total--;
        }
    }
    for (int l = 1, j = m; l <= max; l++) {
        for (int c = count[l]; c > 0; c--) {
            len[ord[--j]] = l;
        }
    }
    uint32_t next[17] = {0};
    for (int l = 1, c = 0; l <= max; l++) {
        c = (c + count[l - 1]) << 1;
        next[l] = c;
    }
    for (int i = 0; i < n; i++) {
        uint32_t c = len[i] ? next[len[i]]++ : 0, r = 0;
        for (int b = 0; b < len[i]; b++, c >>= 1) {
            r = r << 1 | (c & 1);
        }
        code[i] = r;
    }
}

size_t hd_block(hd_t *h, const uint8_t *in, size_t n, bool last, uint8_t *out)
{
    uint8_t *o = out;
    if (!h->started) {
        h->started = true;
        *o++ = 0x78;
        *o++ = 0x01;
    }
    memset(h->freq, 0, sizeof(h->freq));
    uint32_t a = h->a, b = h->b;
    for (size_t i = 0; i < n;) {
        const size_t end = n - i > 5552 ? i + 5552 : n;   // as far as the sums fit in 32 bits
        for (; i < end; i++) {
            h->freq[in[i]]++;
            a += in[i];
            b += a;
        }
        a %= 65521;
        b %= 65521;
    }
    h->a = a;
    h->b = b;
    h->freq[256] = 1;   // end of block
    make_codes(h, h->freq, 257, 15, h->len, h->code);

    // The code lengths, themselves coded: 257 literals, 1 unused distance. Runs of zeros are shortened.
    uint8_t sym[258], extra[258];
    uint32_t cfreq[19] = {0};
    int ns = 0;
    for (int i = 0; i < 258;) {
        const int l = i < 257 ? h->len[i] : 1;
        int run = 1;
        while (l == 0 && run < 138 && i + run < 257 && h->len[i + run] == 0) {
            run++;
        }
        if (run >= 11) {
            sym[ns] = 18;
            extra[ns] = run - 11;
        } else if (run >= 3) {
            sym[ns] = 17;
            extra[ns] = run - 3;
        } else {
            sym[ns] = l;
            run = 1;
        }
        cfreq[sym[ns++]]++;
        i += run;
    }
    uint8_t clen[19];
    uint16_t ccode[19];
    make_codes(h, cfreq, 19, 7, clen, ccode);
    size_t bits = 3 + 14 + 19 * 3;
    for (int i = 0; i < ns; i++) {
        bits += clen[sym[i]] + (sym[i] == 18 ? 7 : sym[i] == 17 ? 3 : 0);
    }
    for (int i = 0; i < 257; i++) {
        bits += (size_t)h->freq[i] * h->len[i];
    }

    if (bits / 8 >= n + 4) {
        // It would not get smaller: store it as it is.
        o = put(h, o, last, 3);
        o = align(h, o);
        *o++ = (uint8_t)n;
        *o++ = (uint8_t)(n >> 8);
        *o++ = (uint8_t)~n;
        *o++ = (uint8_t)(~n >> 8);
        memcpy(o, in, n);
        o += n;
    } else {
        static const uint8_t corder[19] = {16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15};
        o = put(h, o, last | 2 << 1, 3);
        o = put(h, o, 0 | 0 << 5 | 15 << 10, 14);
        for (int i = 0; i < 19; i++) {
            o = put(h, o, clen[corder[i]], 3);
        }
        for (int i = 0; i < ns; i++) {
            o = put(h, o, ccode[sym[i]], clen[sym[i]]);
            if (sym[i] >= 17) {
                o = put(h, o, extra[i], sym[i] == 18 ? 7 : 3);
            }
        }
        uint64_t acc = h->bits;
        int nb = h->nbits;
        const uint16_t *code = h->code;
        const uint8_t *len = h->len;
        size_t i = 0;
        for (; i + 2 <= n; i += 2) {   // up to 30 bits at a time, with fewer than 32 waiting
            const uint32_t l0 = len[in[i]];
            const uint32_t two = code[in[i]] | (uint32_t)code[in[i + 1]] << l0;
            acc |= (uint64_t)two << nb;
            nb += l0 + len[in[i + 1]];
            if (nb >= 32) {
                const uint32_t w = (uint32_t)acc;   // both the P4 and the test computer are little-endian
                memcpy(o, &w, 4);
                o += 4;
                acc >>= 32;
                nb -= 32;
            }
        }
        h->bits = acc;
        h->nbits = nb;
        o = put(h, o, 0, 0);
        if (i < n) {
            o = put(h, o, code[in[i]], len[in[i]]);
        }
        o = put(h, o, code[256], len[256]);
    }
    if (last) {
        o = align(h, o);
        *o++ = (uint8_t)(b >> 8);
        *o++ = (uint8_t)b;
        *o++ = (uint8_t)(a >> 8);
        *o++ = (uint8_t)a;
    }
    return o - out;
}
