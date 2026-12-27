// Host test for the camera orientation found by the registration shot:  make -C esp32/test
//
// A camera with the OV9281's 1280x800 frame looks at a random scene, mounted in each of the 8
// ways (quarter turns, plain and mirrored) plus a small tilt. The frame goes through the same
// steps as on the scanner: sensor flips, RAW10 packing, raw_transpose, unpacking, 2x2 sums,
// cm_register, cm_orient_correct. After the correction the frame must be upright on the webcam
// image, and the map carried over with cm_warp_reorient must refine to the right one.
// The angled telescope arm: the same camera looking 9.8 degrees past the telescope, as with the
// printed parts when the grating is out. The slit line worked out by cm_arm_line must fall where
// the telescope points on the webcam image.
// The mounts run at two sizes: the hyperspectral camera seeing much of the webcam's view (the HQ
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

static double book(int i, int j, int what)
{
    double v = sin(i * 127.1 + j * 311.7 + what * 74.7) * 43758.5453;
    return v - floor(v);
}

// Bookcases 90 pixels wide with pale walls between, shelves 40 apart, books of random height and
// shade, a bright ceiling. seen: 0 by the webcam, 1 by the other camera, whose shades differ.
static double shelf(double c, double r, int seen)
{
    if (r < 60 + 0.02 * c) {
        return 190;
    }
    const int bay = (int)floor(c / 115);
    const double x = c - 115.0 * bay;
    if (x > 90) {
        return seen ? 170 : 150;   // wall
    }
    const int row = (int)floor((r - 60) / 40);
    const double y = r - 60 - 40.0 * row;
    if (x < 5 || x > 85 || y > 35) {
        return seen ? 95 : 60;     // wood
    }
    const int b = bay * 20 + (int)floor((x - 5) / 6);
    if (y < 8 + 10 * book(b, row, 0)) {
        return 25;                 // dark above the books
    }
    return 35 + 90 * (seen ? 0.7 * book(b, row, 1) + 0.3 * book(b, row, 2) : book(b, row, 1));
}

// The printed spectrograph with the grating out: the camera, its own lens in front, looks arm
// degrees past the telescope, whose middle is at webcam (tx, 235). barrel: webcam distortion.
// zoom: webcam pixels per raw pixel. shelves: the scene is bookcases, the same shelves over and over,
// seen in other colours by each camera and with noise. lit: slope from the telescope's axis where its picture ends, with a soft edge. dark: the lower
// left of the scene is nearly black.
static int test_arm(double arm, int side, int turned, double tilt, double tx, double barrel, double lit, bool dark,
                    double zoom, bool shelves, const char *name)
{
    const double lens = 16.0 / 0.003, k = zoom * lens;   // webcam pixels per unit of slope at the telescope
    const double a = side * arm * M_PI / 180, t = tilt * M_PI / 180;
    const int w = turned ? NH : NW, h = turned ? NW : NH;
    cm_img_t P, W;
    cm_img_alloc(&P, w / 2, h / 2, 2, 0.5);
    cm_img_alloc(&W, WW, WH, 1, 0);
    for (int j = 0; j < P.h; j++) {
        for (int i = 0; i < P.w; i++) {
            double x = (2 * i + 0.5 - (w - 1) / 2.0) / lens, y = (2 * j + 0.5 - (h - 1) / 2.0) / lens;
            double u = cos(t) * x - sin(t) * y, v = sin(t) * x + cos(t) * y, z = cos(a) + u * sin(a);
            double su = (u * cos(a) - sin(a)) / z, sv = v / z, c = tx + k * su, r = 235 + k * sv;
            double fall = (lit - hypot(su, sv)) / 0.02 + 0.5;
            fall = fall < 0 ? 0 : fall > 1 ? 1 : fall;
            fall *= dark && c < tx + side * k * tan(a * side) && r > 235 ? 0.08 : 1;
            P.px[(size_t)j * P.w + i] = (float)(fall * (shelves ? 9 * shelf(c, r, 1) : 800 + 200 * scene(c, r)) + (shelves ? 80 : 16) * (urand() - 0.5));
        }
    }
    for (int j = 0; j < WH; j++) {
        for (int i = 0; i < WW; i++) {
            double c = i - WW / 2.0, r = j - WH / 2.0, m = 1 + barrel * (c * c + r * r) / (WW * WW / 4.0);
            double v = shelves ? shelf(WW / 2.0 + c * m, WH / 2.0 + r * m, 0) : 110 + 25 * scene(WW / 2.0 + c * m, WH / 2.0 + r * m);
            v *= dark && i < tx + side * k * tan(a * side) && j > 235 ? 0.08 : 1;
            W.px[j * WW + i] = (float)(v + 4 * (urand() - 0.5));
        }
    }
    cm_reg_result_t *res = calloc(1, sizeof(*res));
    cm_arm_line_t line = {0};
    int rc = cm_register(&P, &W, w, h, res);
    double err = 99;
    if (rc == 0 && cm_arm_line(res, w, h, WW, WH, 9.8, lens, &line) == 0) {
        err = 0;
        for (int d = -300; d <= 300; d += 100) {
            double c, r;
            if (line.side) {
                c = line.col[0] + line.col[1] * d;
                r = line.row[0] + line.row[1] * d;
            } else {
                cm_warp_apply(&res->warp, (w - 1) / 2.0, (h - 1) / 2.0 + d, &c, &r);
                c += d * zoom * sin(t);   // that path keeps the raw column, not the slit's tilt
            }
            err = fmax(err, hypot(c - tx, r - (235 + zoom * d / cos(t))));
        }
    }
    // The outline of the camera's frame on the webcam, drawn on the viewfinder.
    double field_err = 0, pts[4 * 8][2];
    const double matched[4] = {res->x0, res->y0, res->x1, res->y1};
    cm_warp_outline(&res->warp, w, h, matched, 8, pts);
    for (int e = 0; e < 4; e++) {
        for (int i = 0; i < 8; i++) {
            const double f = i / 8.0;
            const double fx = e == 0 ? f : e == 1 ? 1 : e == 2 ? 1 - f : 0, fy = e == 0 ? 0 : e == 1 ? f : e == 2 ? 1 : 1 - f;
            const double x = (fx - 0.5) * (w - 1) / lens, y = (fy - 0.5) * (h - 1) / lens;
            const double u = cos(t) * x - sin(t) * y, v = sin(t) * x + cos(t) * y, z = cos(a) + u * sin(a);
            const double c = tx + k * (u * cos(a) - sin(a)) / z, r = 235 + k * v / z;
            field_err = fmax(field_err, hypot(pts[8 * e + i][0] - c, pts[8 * e + i][1] - r));
        }
    }
    if (lit < 0.1) {   // hardly anything lit: must be refused
        int ok = rc != 0;
        printf("arm %-28s %s  %s\n", name, ok ? "PASS" : "FAIL", res->error);
        free(res);
        cm_img_free(&P);
        cm_img_free(&W);
        return ok;
    }
    // With an undistorted webcam it must be right to 2 pixels; distortion is not modelled.
    int ok = rc == 0 && line.side == (arm > 0 ? side : 0) && err < (barrel > 0 ? 8 : shelves ? 6 : 2) &&
             (barrel > 0 || field_err < (shelves ? 20 : lit < 1 ? 12 : 3));
    printf("arm %-28s %s  side %d, match %.3f, slit line error %.2f px, field %.2f px %s\n", name, ok ? "PASS" : "FAIL", line.side,
           res->ncc, err, field_err, res->error);
    free(res);
    cm_img_free(&P);
    cm_img_free(&W);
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
    ok &= test_arm(9.8, 1, 0, 0, 320, 0, 9, false, 0.18, false, "right, 1280x800");
    ok &= test_arm(9.8, -1, 0, 1.5, 325, 0, 9, false, 0.18, false, "left, 1280x800, tilted");
    ok &= test_arm(9.8, 1, 1, 0, 310, 0, 9, false, 0.18, false, "right, 800x1280");
    ok &= test_arm(9.8, -1, 1, -2, 330, 0, 9, false, 0.18, false, "left, 800x1280, tilted");
    ok &= test_arm(9.8, -1, 1, 0, 360, 0, 9, false, 0.18, false, "left, webcam 40 px off");
    ok &= test_arm(9.8, 1, 1, 0, 320, 0.03, 9, false, 0.18, false, "right, webcam distortion");
    ok &= test_arm(0, 1, 1, 0, 340, 0, 9, false, 0.18, false, "straight, nothing to correct");
    ok &= test_arm(9.8, 1, 1, 0, 320, 0, 0.18, false, 0.18, false, "right, partly lit");
    ok &= test_arm(9.8, -1, 1, 1.5, 325, 0, 0.18, false, 0.18, false, "left, partly lit, tilted");
    ok &= test_arm(9.8, 1, 0, 0, 325, 0, 0.18, false, 0.18, false, "right, 1280x800, partly lit");
    ok &= test_arm(9.8, 1, 1, 0, 320, 0, 9, true, 0.18, false, "right, scene partly black");
    ok &= test_arm(9.8, 1, 1, 0, 320, 0, 0.09, false, 0.18, false, "right, dark frame refused");
    ok &= test_arm(9.8, 1, 1, 0, 340, 0, 0.18, false, 0.37, true, "bookshelves, right");
    ok &= test_arm(9.8, -1, 1, 1.5, 300, 0, 0.18, false, 0.37, true, "bookshelves, left, tilted");
    ok &= test_arm(9.8, 1, 1, 0, 330, 0, 0.18, false, 0.25, true, "bookshelves, wider webcam");
    printf(ok ? "all passed\n" : "SOME FAILED\n");
    return ok ? 0 : 1;
}
