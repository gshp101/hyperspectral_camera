// Host test for the camera orientation found by the registration shot:  make -C esp32/test
//
// A camera with the OV9281's 1280x800 frame looks at a random scene, mounted in each of the 8
// ways (quarter turns, plain and mirrored) plus a small tilt. The frame goes through the same
// steps as on the scanner: sensor flips, RAW10 packing, raw_transpose, unpacking, 2x2 sums,
// cm_register, cm_orient_correct. After the correction the frame must be upright on the webcam
// image, and the map carried over with cm_warp_reorient must refine to the right one.
// It runs at two sizes: the hyperspectral camera seeing much of the webcam's view (the HQ
// camera on the Pi), and a small patch of it (a 16 mm lens behind a telescope).
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "calib_math.h"
#include "raw_unpack.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define NW 1280
#define NH 800
#define WW 640
#define WH 480

static unsigned s_seed = 777;
static double urand(void)
{
    s_seed = s_seed * 1103515245u + 12345u;
    return ((s_seed >> 8) & 0xffffff) / (double)0x1000000;
}

static float s_scene[WH * 2][WW * 2];   // webcam plane at 2x

static void make_scene(void)
{
    for (int b = 0; b < 1200; b++) {
        double cx = urand() * WW * 2, cy = urand() * WH * 2, sg = 2 + urand() * 14, a = urand() * 2 - 1;
        int r = (int)(3 * sg);
        for (int y = (int)cy - r; y <= (int)cy + r; y++) {
            for (int x = (int)cx - r; x <= (int)cx + r; x++) {
                if (x >= 0 && y >= 0 && x < WW * 2 && y < WH * 2) {
                    s_scene[y][x] += (float)(a * exp(-((x - cx) * (x - cx) + (y - cy) * (y - cy)) / (2 * sg * sg)));
                }
            }
        }
    }
}

static float scene(double c, double r)
{
    double x = c * 2, y = r * 2;
    if (!(x >= 0 && y >= 0 && x < WW * 2 - 1 && y < WH * 2 - 1)) {
        return 0;
    }
    int i = (int)x, j = (int)y;
    double fx = x - i, fy = y - j;
    return (float)((1 - fy) * ((1 - fx) * s_scene[j][i] + fx * s_scene[j][i + 1]) +
                   fy * ((1 - fx) * s_scene[j + 1][i] + fx * s_scene[j + 1][i + 1]));
}

typedef struct {
    double scale, rot_deg, tx, ty;
    int mirror;
} mount_t;

// What the sensor reads out with no flips set, as 10-bit values.
static void native_frame(const mount_t *m, uint16_t *px)
{
    double a = m->rot_deg * M_PI / 180, c = m->scale * cos(a), s = m->scale * sin(a);
    for (int y = 0; y < NH; y++) {
        for (int x = 0; x < NW; x++) {
            double dx = x - (NW - 1) / 2.0, dy = y - (NH - 1) / 2.0;
            dx = m->mirror ? -dx : dx;
            double v = 300 + 60 * scene(m->tx + c * dx - s * dy, m->ty + s * dx + c * dy) + 6 * (urand() - 0.5);
            px[y * NW + x] = (uint16_t)(v < 0 ? 0 : v > 1023 ? 1023 : v);
        }
    }
}

// The frame as hsi_camera_capture hands it over, turned into the 2x2 sums the registration uses.
static void oriented_luma(const uint16_t *px, cm_orient_t o, cm_img_t *P, int *w, int *h)
{
    uint8_t *a = calloc(NW * NH * 5 / 4, 1), *b = calloc(NW * NH * 5 / 4, 1);
    for (int y = 0; y < NH; y++) {
        for (int x = 0; x < NW; x++) {
            uint16_t v = px[(o.vflip ? NH - 1 - y : y) * NW + (o.hflip ? NW - 1 - x : x)];
            uint8_t *g = a + (size_t)y * (NW * 5 / 4) + x / 4 * 5;
            g[x & 3] = v >> 2;
            g[4] |= (v & 3) << (2 * (x & 3));
        }
    }
    *w = NW;
    *h = NH;
    if (o.transpose) {
        raw_transpose(a, NW, NH, 10, b);
        *w = NH;
        *h = NW;
    } else {
        memcpy(b, a, NW * NH * 5 / 4);
    }
    cm_img_alloc(P, *w / 2, *h / 2, 2, 0.5);
    uint16_t *r = malloc(*w * 2 * sizeof(uint16_t));
    for (int j = 0; j < P->h; j++) {
        raw_unpack_row(b, *w, 10, 2 * j, 0, *w, r);
        raw_unpack_row(b, *w, 10, 2 * j + 1, 0, *w, r + *w);
        for (int i = 0; i < P->w; i++) {
            P->px[(size_t)j * P->w + i] = (float)(r[2 * i] + r[2 * i + 1] + r[*w + 2 * i] + r[*w + 2 * i + 1]);
        }
    }
    free(r);
    free(a);
    free(b);
}

static int test_mount(const mount_t *m, double tilt, const cm_img_t *W, uint16_t *px)
{
    const cm_orient_t boot = cm_orient_from_code(3);   // the 180 degree default
    cm_img_t P;
    int w, h;
    native_frame(m, px);
    oriented_luma(px, boot, &P, &w, &h);
    cm_reg_result_t *a = calloc(1, sizeof(*a)), *b = calloc(1, sizeof(*b));
    int rc = cm_register(&P, W, w, h, a);
    cm_img_free(&P);
    double left = 99, err = 99;
    cm_orient_t o = boot;
    int ok = 0;
    if (rc == 0) {
        o = cm_orient_correct(boot, a->rotation_deg, a->mirrored, &left);
        cm_warp_t start;
        cm_warp_reorient(&a->warp, w, h, boot, o, &start);
        oriented_luma(px, o, &P, &w, &h);
        rc = cm_register_from(&P, W, &start, b);
        cm_img_free(&P);
        // Upright: +x to the right and +y down on the webcam, up to the tilt; the centre in place.
        double c, r;
        cm_warp_apply(&b->warp, (w - 1) / 2.0, (h - 1) / 2.0, &c, &r);
        err = hypot(c - m->tx, r - m->ty);
        ok = rc == 0 && !b->mirrored && fabs(b->rotation_deg - left) < 0.3 && fabs(fabs(left) - fabs(tilt)) < 0.3 &&
             err < 0.3 && cm_orient_code(cm_orient_correct(o, b->rotation_deg, b->mirrored, &left)) == cm_orient_code(o);
    }
    int turns;
    bool mir;
    cm_orient_turns(o, &turns, &mir);
    // Uprighting undoes the mount: the same mirror, turned by the mount's quarter turns.
    int want = ((int)lround((m->rot_deg - tilt) / 90)) & 3;
    ok = ok && turns == want && mir == !!m->mirror;
    printf("mount %3.0f%+.0f deg%-9s scale %.3f  %s  code %d (%dx%d), left %.2f deg, match %.3f, centre error %.3f px %s\n",
           m->rot_deg - tilt, tilt, m->mirror ? " mirrored" : "", m->scale, ok ? "PASS" : "FAIL", cm_orient_code(o), w, h,
           b->rotation_deg, b->ncc, err, a->error);
    free(a);
    free(b);
    return ok;
}

static int test_transpose(int bits)
{
    enum { TW = 136, TH = 72 };
    static uint8_t a[TW * TH * 3 / 2], b[TW * TH * 3 / 2], c[TW * TH * 3 / 2];
    size_t len = (size_t)TW * TH * bits / 8;
    for (size_t i = 0; i < len; i++) {
        a[i] = (uint8_t)(urand() * 256);
    }
    raw_transpose(a, TW, TH, bits, b);
    raw_transpose(b, TH, TW, bits, c);
    int bad = memcmp(a, c, len) != 0;
    uint16_t row[TW], col[TH];
    for (int y = 0; y < TH; y++) {
        raw_unpack_row(a, TW, bits, y, 0, TW, row);
        for (int x = 0; x < TW; x++) {
            raw_unpack_row(b, TH, bits, x, y, 1, col);
            bad += col[0] != row[x];
        }
    }
    printf("transpose RAW%d  %s\n", bits, bad ? "FAIL" : "PASS");
    return !bad;
}

int main(void)
{
    int ok = test_transpose(10) & test_transpose(12);
    make_scene();
    cm_img_t W;
    cm_img_alloc(&W, WW, WH, 1, 0);
    for (int j = 0; j < WH; j++) {
        for (int i = 0; i < WW; i++) {
            W.px[j * WW + i] = (float)(110 + 25 * scene(i, j) + 4 * (urand() - 0.5));
        }
    }
    uint16_t *px = malloc(NW * NH * sizeof(uint16_t));
    for (int big = 0; big < 2; big++) {
        for (int k = 0; k < 8; k++) {
            double tilt = k & 1 ? 2 : -3;
            mount_t m = {big ? 0.40 : 0.13, 90 * (k & 3) + tilt, big ? 330 : 420, big ? 235 : 200, k >> 2};
            ok &= test_mount(&m, tilt, &W, px);
        }
    }
    free(px);
    cm_img_free(&W);
    printf(ok ? "all passed\n" : "SOME FAILED\n");
    return ok ? 0 : 1;
}
