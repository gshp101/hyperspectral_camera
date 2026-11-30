// Host test for main/calib_math.c on synthetic images:  make -C esp32/test
//
// Registration: a random scene is drawn on the webcam image plane. The picam image is the
// same scene seen through a known map (scale, rotation, optional mirror, a little lens
// distortion), with a different gain, gamma and noise. The test checks that the recovered
// map puts the slit line on the right webcam pixels.
// Smile: a spectrum with absorption lines, shifted per row along a parabola, through a
// Bayer filter with noise. The test checks the recovered shift of every row.
// Slit: a bright slanted line on a dark image.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "calib_math.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static unsigned s_seed = 12345;
static double urand(void)
{
    s_seed = s_seed * 1103515245u + 12345u;
    return ((s_seed >> 8) & 0xffffff) / (double)0x1000000;
}
static double nrand(void)
{
    double u = urand() + 1e-12, v = urand();
    return sqrt(-2 * log(u)) * cos(2 * M_PI * v);
}

// Scene raster over the webcam plane at 2x resolution, with margin.
#define SW 1600
#define SH 1200
#define SMARGIN 160.0
static float *s_scene;

static void make_scene(void)
{
    s_scene = calloc((size_t)SW * SH, sizeof(float));
    for (int b = 0; b < 900; b++) {
        double cx = urand() * SW, cy = urand() * SH, sg = 2 + urand() * 18, a = nrand();
        int r = (int)(3 * sg);
        for (int y = (int)cy - r; y <= (int)cy + r; y++) {
            for (int x = (int)cx - r; x <= (int)cx + r; x++) {
                if (x < 0 || y < 0 || x >= SW || y >= SH) {
                    continue;
                }
                double d2 = (x - cx) * (x - cx) + (y - cy) * (y - cy);
                s_scene[(size_t)y * SW + x] += (float)(a * exp(-d2 / (2 * sg * sg)));
            }
        }
    }
}

// Scene value at webcam pixel (c, r).
static float scene(double c, double r)
{
    double x = (c + SMARGIN) * 2, y = (r + SMARGIN) * 2;
    if (x < 0 || y < 0 || x >= SW - 1 || y >= SH - 1) {
        return 0;
    }
    int x0 = (int)x, y0 = (int)y;
    double fx = x - x0, fy = y - y0;
    const float *p = s_scene + (size_t)y0 * SW + x0;
    return (float)((1 - fy) * ((1 - fx) * p[0] + fx * p[1]) + fy * ((1 - fx) * p[SW] + fx * p[SW + 1]));
}

typedef struct {
    double scale, rot_deg;
    int mirror;
    double k2;          // quadratic distortion strength (webcam pixels at the frame corner)
    double tx, ty;      // webcam position of the picam frame centre
} truth_t;

static void truth_map(const truth_t *t, double x, double y, double *c, double *r)
{
    double dx = x - 1014, dy = y - 540;
    if (t->mirror) {
        dx = -dx;
    }
    double a = t->rot_deg * M_PI / 180;
    double u = t->scale * (cos(a) * dx - sin(a) * dy), v = t->scale * (sin(a) * dx + cos(a) * dy);
    double rn = (dx * dx + dy * dy) / (1014.0 * 1014.0);
    *c = t->tx + u * (1 + t->k2 * rn * 0.01);
    *r = t->ty + v * (1 + t->k2 * rn * 0.01);
}

static int test_registration(const truth_t *t, const char *name)
{
    cm_img_t P, W;
    cm_img_alloc(&P, 1014, 540, 2, 0.5);
    cm_img_alloc(&W, 640, 480, 1, 0);
    for (int j = 0; j < P.h; j++) {
        for (int i = 0; i < P.w; i++) {
            double c, r;
            truth_map(t, 2 * i + 0.5, 2 * j + 0.5, &c, &r);
            P.px[(size_t)j * P.w + i] = (float)(800 + 300 * scene(c, r) + 8 * nrand());
        }
    }
    for (int j = 0; j < W.h; j++) {
        for (int i = 0; i < W.w; i++) {
            double v = 0.5 + 0.18 * scene(i, j);
            v = v < 0 ? 0 : v > 1 ? 1 : v;
            W.px[(size_t)j * W.w + i] = (float)(255 * pow(v, 0.8) + 3 * nrand());
        }
    }
    cm_reg_result_t res;
    int rc = cm_register(&P, &W, 2028, 1080, &res);
    double maxerr = 0;
    if (rc == 0) {
        for (double y = 198; y <= 786; y += 4) {
            double c, r, ec, er;
            truth_map(t, 1014, y, &c, &r);
            cm_warp_apply(&res.warp, 1014, y, &ec, &er);
            if (c < 0 || r < 0 || c > 639 || r > 479) {
                continue;
            }
            maxerr = fmax(maxerr, hypot(c - ec, r - er));
        }
    }
    int ok = rc == 0 && maxerr < 0.5;
    printf("%-34s %s  ncc %.3f overlap %.2f scale %.4f rot %.2f mirror %d  slit error max %.3f px %s\n", name,
           ok ? "PASS" : "FAIL", res.ncc, res.overlap, res.scale, res.rotation_deg, res.mirrored, maxerr,
           rc ? res.error : "");
    cm_img_free(&P);
    cm_img_free(&W);
    return ok;
}

// A blank wall must be refused rather than give a made-up map.
static int test_blank(void)
{
    cm_img_t P, W;
    cm_img_alloc(&P, 1014, 540, 2, 0.5);
    cm_img_alloc(&W, 640, 480, 1, 0);
    for (int i = 0; i < P.w * P.h; i++) {
        P.px[i] = (float)(800 + 8 * nrand());
    }
    for (int i = 0; i < W.w * W.h; i++) {
        W.px[i] = (float)(128 + 3 * nrand());
    }
    cm_reg_result_t res;
    int rc = cm_register(&P, &W, 2028, 1080, &res);
    printf("%-34s %s  %s\n", "registration, blank scene refused", rc ? "PASS" : "FAIL", res.error);
    cm_img_free(&P);
    cm_img_free(&W);
    return rc != 0;
}

static double smile_truth(double y)
{
    return 4.0e-5 * (y - 470) * (y - 470) - 2.0;
}

static int test_smile(int lines, const char *name)
{
    const int x_first = 434, y_first = 198, ncols = 336, nrows = 588;
    uint16_t *raw = malloc((size_t)ncols * nrows * 2);
    double dip_x[24], dip_w[24], dip_d[24];
    for (int i = 0; i < 24; i++) {
        dip_x[i] = x_first + 20 + urand() * (ncols - 40);
        dip_w[i] = 0.8 + urand() * 2.5;
        dip_d[i] = lines ? 0.2 + 0.6 * urand() : 0;
    }
    for (int r = 0; r < nrows; r++) {
        double y = y_first + r, d = smile_truth(y);
        for (int c = 0; c < ncols; c++) {
            double x = x_first + c - d;   // spectrum moved right by d
            double s = exp(-pow((x - 600) / 120, 2)) * (1 / (1 + exp(-(x - 470) / 3))) * (1 / (1 + exp((x - 740) / 3)));
            for (int i = 0; i < 24; i++) {
                s *= 1 - dip_d[i] * exp(-pow((x - dip_x[i]) / dip_w[i], 2));
            }
            int p = r & 1, q = c & 1;
            double resp = p == 0 && q == 0 ? exp(-pow((x - 520) / 90, 2))
                        : p == 1 && q == 1 ? exp(-pow((x - 690) / 90, 2))
                                           : exp(-pow((x - 600) / 80, 2));
            double v = 256 + 3200 * s * resp + 6 * nrand();
            raw[(size_t)r * ncols + c] = (uint16_t)(v < 0 ? 0 : v > 4095 ? 4095 : v);
        }
    }
    cm_smile_t sm;
    int rc = cm_smile_measure(raw, ncols, ncols, nrows, x_first, y_first, 8, 24, 2, &sm);
    double maxerr = 0;
    if (rc == 0) {
        for (int r = 0; r < nrows; r++) {
            double y = y_first + r;
            double want = smile_truth(y) - smile_truth(sm.y_ref);
            maxerr = fmax(maxerr, fabs(cm_smile_shift(&sm, y) - want));
        }
    }
    int ok = rc == 0 && maxerr < (lines ? 0.1 : 0.4);
    printf("%-34s %s  blocks %d/%d rms %.3f max shift %.2f px  error max %.3f px %s\n", name, ok ? "PASS" : "FAIL",
           sm.nused, sm.nblocks, sm.rms_px, sm.max_abs_px, maxerr, rc ? sm.error : "");
    free(raw);
    return ok;
}

static int test_slit(void)
{
    cm_img_t P;
    cm_img_alloc(&P, 1014, 540, 2, 0.5);
    for (int j = 0; j < P.h; j++) {
        double y = 2 * j + 0.5, xs = 1100 + 0.02 * (y - 540);
        for (int i = 0; i < P.w; i++) {
            double x = 2 * i + 0.5;
            P.px[(size_t)j * P.w + i] = (float)(300 + 2500 * exp(-pow((x - xs) / 4, 2)) + 10 * nrand());
        }
    }
    double x, s, c;
    char err[80] = "";
    int rc = cm_find_slit(&P, 540, &x, &s, &c, err, sizeof(err));
    int ok = rc == 0 && fabs(x - 1100) < 0.5 && fabs(s - 0.02) < 0.002;
    printf("%-34s %s  x %.2f slope %.4f contrast %.1f %s\n", "slit line", ok ? "PASS" : "FAIL", x, s, c, err);
    cm_img_free(&P);
    return ok;
}

int main(void)
{
    make_scene();
    int ok = 1;
    truth_t t1 = {0.366, 181.5, 0, 1.0, 325, 238};
    ok &= test_registration(&t1, "registration, rotated 181.5 deg");
    truth_t t2 = {0.366, -3.0, 1, 0.5, 300, 250};
    ok &= test_registration(&t2, "registration, mirrored");
    truth_t t3 = {0.30, 92.0, 0, 0.0, 330, 230};
    ok &= test_registration(&t3, "registration, rotated 92 deg");
    truth_t t4 = {0.45, 0.0, 0, 1.5, 345, 225};
    ok &= test_registration(&t4, "registration, larger scale");
    ok &= test_blank();
    ok &= test_smile(1, "smile, spectrum with lines");
    ok &= test_smile(0, "smile, smooth spectrum");
    ok &= test_slit();
    printf(ok ? "all passed\n" : "SOME FAILED\n");
    return ok ? 0 : 1;
}
