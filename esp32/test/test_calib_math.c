// Host test for main/calib_math.c on synthetic images:  make -C esp32/test
//
// Registration: a random scene is drawn on the webcam image plane. The picam image is the
// same scene seen through a known map (scale, rotation, optional mirror, a little lens
// distortion), with a different gain, gamma and noise. The test checks that the recovered
// map puts the slit line on the right webcam pixels.
// Smile: a spectrum with absorption lines, shifted per row along a parabola, through a
// Bayer filter with noise. The test checks the recovered shift of every row.
// Slit: a bright slanted line on a dark image.
// Wavelength: a calibration scan of synthetic frames, mostly a daylight-like scene, with a
// fluorescent lamp (mercury and phosphor lines) in a few frames and rows, through the smile
// and a Bayer filter. The test checks the fitted wavelength of every window column.
// Smile and wavelength run a second time as a monochrome sensor (OV9281).
// Unpack: RAW12 and RAW10 rows unpacked from every start column (main/raw_unpack.h).
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "calib_math.h"
#include "raw_unpack.h"
#include "lamp_ov9281.h"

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

static int test_smile(int lines, int mono, const char *name)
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
            double resp = mono                ? 0.3 + 0.7 * exp(-pow((x - 600) / 200, 2))
                        : p == 0 && q == 0 ? exp(-pow((x - 520) / 90, 2))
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

// ---- Wavelength ----

static double wl_truth(double x)
{
    return 400.0 + 1.10 * (x - 468) + 1.5e-4 * (x - 600) * (x - 600);
}

static const double LAMP[][2] = {
    {404.656, 0.35}, {407.783, 0.04}, {435.833, 1.0}, {487.7, 0.45}, {491.0, 0.12}, {542.4, 0.6},
    {546.074, 1.0},  {576.960, 0.2},  {579.066, 0.25}, {587.5, 0.15}, {611.6, 1.0},  {631.0, 0.15},
    {650.0, 0.08},
};

// Lamp radiance at wavelength l, lines of width sl nm. Tri-phosphor: the lines above plus the
// blue phosphor band. Mercury only (an old halophosphate tube): the mercury lines on a broad band.
static double lamp(double l, double sl, bool hg_only)
{
    double v = hg_only ? 0.25 * exp(-pow((l - 580) / 70, 2)) : 0.06 * exp(-pow((l - 450) / 22, 2));
    for (size_t i = 0; i < sizeof(LAMP) / sizeof(LAMP[0]); i++) {
        double nm = LAMP[i][0];
        bool hg = fabs(nm - 404.656) < 0.01 || fabs(nm - 407.783) < 0.01 || fabs(nm - 435.833) < 0.01 ||
                  fabs(nm - 546.074) < 0.01 || fabs(nm - 576.960) < 0.01 || fabs(nm - 579.066) < 0.01;
        if (hg || !hg_only) {
            v += LAMP[i][1] * exp(-0.5 * pow((l - nm) / sl, 2));
        }
    }
    return v;
}

static double daylight(double l)
{
    double v = exp(-pow((l - 560) / 160, 2));
    v *= 1 - 0.3 * exp(-pow((l - 486.1) / 0.8, 2)) - 0.25 * exp(-pow((l - 589.3) / 0.8, 2)) -
         0.3 * exp(-pow((l - 656.3) / 0.8, 2)) - 0.2 * exp(-pow((l - 527.0) / 1.0, 2));
    return v;
}

// Monochrome sensor (OV9281): one broad response for every pixel.
static int s_mono;

static double bayer_resp(int p, int q, double l)
{
    if (s_mono) {
        return 0.35 + 0.65 * exp(-pow((l - 600) / 180, 2));
    }
    if (p == 0 && q == 0) {
        return exp(-pow((l - 600) / 50, 2)) + 0.05;
    }
    if (p == 1 && q == 1) {
        return exp(-pow((l - 460) / 35, 2)) + 0.03;
    }
    return exp(-pow((l - 530) / 45, 2)) + 0.04;
}

// sigma_px: line width in pixels. with_lamp: 0 none, 1 tri-phosphor, 2 mercury lines only. prior_off_nm / prior_scale: how wrong the starting guess is.
static int test_wavelength(double sigma_px, double prior_off_nm, double prior_scale, int with_lamp, int mono,
                           const char *name)
{
    s_mono = mono;
    const int x_first = 418, y_first = 198, ncols = 368, nrows = 588, nframes = 40;
    cm_smile_t sm = {.degree = 2, .yc = 470, .ys = 100, .c = {0, 0, 0.4}, .y_ref = 470};
    uint16_t *raw = malloc((size_t)ncols * nrows * 2);
    float *specs = calloc((size_t)nframes * ncols, sizeof(float)), *scores = calloc(nframes, sizeof(float));
    float *work = malloc((size_t)nrows / 2 * ncols * sizeof(float)), *spec = malloc(ncols * sizeof(float));
    int sat_pairs = 0;
    for (int f = 0; f < nframes; f++) {
        // Lamp in frames 18..23, rows 350..470, brightest in frame 20 (some rows saturate there).
        double lamp_amp = with_lamp && f >= 18 && f <= 23 ? (f == 20 ? 9000.0 : 2600.0 - 250.0 * abs(f - 20)) : 0;
        for (int r = 0; r < nrows; r++) {
            double y = y_first + r, d = cm_smile_shift(&sm, y);
            double in_lamp = lamp_amp > 0 ? 1 / (1 + exp(-(y - 350) / 3)) * 1 / (1 + exp((y - 470) / 3)) : 0;
            for (int c = 0; c < ncols; c++) {
                double l = wl_truth(x_first + c - d), disp = 1.10 + 3e-4 * (x_first + c - d - 600);
                double sig = 900 * daylight(l) + lamp_amp * in_lamp * lamp(l, sigma_px * disp, with_lamp == 2);
                double v = 256 + sig * bayer_resp(r & 1, c & 1, l);
                v += sqrt(fmax(v - 256, 0) * 0.5 + 9) * nrand();
                raw[(size_t)r * ncols + c] = (uint16_t)(v < 0 ? 0 : v > 4095 ? 4095 : v);
            }
        }
        int satd = 0;
        cm_wl_frame_spectrum(raw, ncols, ncols, nrows, x_first, y_first, &sm, mono ? 1 : 2, 256, 4000, work,
                             specs + (size_t)f * ncols, &scores[f], &satd);
        sat_pairs += satd;
    }
    int used = cm_wl_combine(specs, scores, nframes, ncols, spec);
    // The Pi's wavelength list, made wrong on purpose.
    double prior_x = 468, prior_nm = 401.08 + prior_off_nm, prior_d = 1.1135 * prior_scale;
    cm_wl_t wl;
    int rc = cm_wl_fit(spec, ncols, x_first, prior_nm, prior_x, prior_d, 2, &wl);
    // Within the lines (404-612 nm, columns 470-660) the fit is interpolated; past them, out to the
    // window's red edge, it is extrapolated.
    double maxerr = 0, maxerr_all = 0;
    if (rc == 0) {
        for (int x = 466; x < 738; x++) {
            double e = fabs(cm_wl_nm(&wl, x) - wl_truth(x));
            maxerr_all = fmax(maxerr_all, e);
            if (x >= 470 && x <= 660) {
                maxerr = fmax(maxerr, e);
            }
        }
        if (getenv("WL_VERBOSE")) {
            for (int x = 466; x < 738; x += 16) {
                printf("    x %d err %+.3f\n", x, cm_wl_nm(&wl, x) - wl_truth(x));
            }
        }
    }
    int ok = with_lamp ? rc == 0 && maxerr < 0.4 && maxerr_all < 0.6 && used >= 3 && used <= 6 && sat_pairs > 0
                       : rc != 0;
    printf("%-34s %s  frames %d lines %d (Hg %d) rms %.3f nm, %.4f nm/px, fwhm %.2f nm, error max %.3f nm "
           "(%.3f with the red end) %s\n",
           name, ok ? "PASS" : "FAIL", used, wl.nlines, wl.hg_lines, wl.rms_nm, wl.nm_per_px, wl.fwhm_nm, maxerr,
           maxerr_all, rc ? wl.error : "");
    if (!ok || getenv("WL_VERBOSE")) {
        for (int i = 0; i < wl.npeaks; i++) {
            printf("    peak x %7.2f (%.2f nm) height %8.0f fwhm %.2f px snr %.0f line %d\n", wl.peaks[i].x,
                   rc == 0 ? cm_wl_nm(&wl, wl.peaks[i].x) : 0, wl.peaks[i].height, wl.peaks[i].fwhm_px,
                   wl.peaks[i].snr, wl.peaks[i].line);
        }
        for (int i = 0; i < wl.nlines; i++) {
            printf("    %-20s x %7.2f  %7.2f nm  resid %+.3f  w %.1f\n", wl.lines[i].name, wl.lines[i].x,
                   wl.lines[i].nm, wl.lines[i].resid_nm, wl.lines[i].weight);
        }
    }
    free(raw);
    free(specs);
    free(scores);
    free(work);
    free(spec);
    s_mono = 0;
    return ok;
}

// The printed spectrograph's whole frame (OV9281 on its side, 0.6 nm per column) with a tri-phosphor
// lamp as the scanner saw it: lines out to the grating's second order, off_nm away from where the
// optics put them. fwhm: resolution in nm. At off_nm 95 (a slit 0.35 mm to one side) the search
// used to settle on a wrong match.
static int test_whole_frame(double off_nm, double fwhm, const char *name)
{
    // Line, height, own width (nm).
    static const double L[][3] = {
        {404.656, 0.14, 0}, {435.833, 0.9, 0},  {450, 0.03, 40},    {487.7, 0.33, 5},   {491, 0.1, 6},
        {542.4, 2.5, 3},    {546.074, 4, 0},    {549, 0.8, 6},      {576.96, 0.45, 0},  {579.066, 0.5, 0},
        {587, 1.2, 5},      {593, 1.1, 4},      {599, 0.7, 4},      {611.6, 6, 3},      {617, 0.8, 6},
        {631, 1.3, 6},      {650, 0.5, 5},      {662, 0.2, 6},      {687, 0.2, 7},      {695, 0.15, 5},
        {709, 1.0, 5},      {763.511, 0.02, 0}, {811.531, 0.025, 0}, {842.3, 0.03, 0},  {871.666, 0.15, 0},
    };
    enum { N = 800 };
    float spec[N];
    double truth[N], err = 0;
    for (int x = 0; x < N; x++) {
        const double d = x - 400, l = truth[x] = 550 + off_nm - 0.604 * d - 2.3e-5 * d * d;
        double v = 0;
        for (size_t i = 0; i < sizeof(L) / sizeof(L[0]); i++) {
            const double w = sqrt(fwhm * fwhm + L[i][2] * L[i][2]);
            v += L[i][1] * fwhm / w * exp(-0.5 * pow((l - L[i][0]) / (w / 2.3548), 2));
        }
        spec[x] = (float)(20000 * v + 400 * exp(-pow((l - 560) / 120, 2)) + 60 * nrand());
    }
    cm_wl_t wl;
    const int rc = cm_wl_fit(spec, N, 0, 550, 400, -0.588, 2, &wl);
    for (int x = 0; x < N && rc == 0; x++) {
        if (truth[x] > 405 && truth[x] < 800) {
            err = fmax(err, fabs(cm_wl_nm(&wl, x) - truth[x]));
        }
    }
    const int ok = rc == 0 && err < (fwhm > 6 ? 2.5 : 1.0);
    printf("%-34s %s  lines %d (Hg %d) rms %.3f nm, error max %.3f nm (405-800 nm) %s\n", name, ok ? "PASS" : "FAIL",
           wl.nlines, wl.hg_lines, wl.rms_nm, err, wl.error);
    return ok;
}

// The real thing: no 404.7 nm (out of the frame), a merged 546 and 577 nm. The two scans are mixed, moved
// sideways and made noisier, since the next scan will be a little different again. mix: share of the
// first; -1: anything. The lines looked at are Hg 435.8, Eu 611.6 and Hg 435.8 in second order.
static int test_real_lamp(double mix, int shift, double noise, double off_nm, const char *name)
{
    enum { TRIES = 25 };
    int good = 0;
    double worst = 0;
    char err[96] = "";
    const int tries = mix < 0 || noise > 0 ? TRIES : 1;
    for (int t = 0; t < tries; t++) {
        const double m = mix < 0 ? (t + 0.5) / TRIES : mix;
        float s[800];
        for (int c = 0; c < 800; c++) {
            const int i = c - shift < 0 ? 0 : c - shift > 799 ? 799 : c - shift;
            s[c] = (float)(m * LAMP_OV9281[0][i] + (1 - m) * LAMP_OV9281[1][i] + noise * nrand());
        }
        cm_wl_t wl;
        if (cm_wl_fit(s, 800, 0, 550 + off_nm, 400, -0.588, 2, &wl) != 0) {
            snprintf(err, sizeof(err), "%s", wl.error);
            continue;
        }
        const double drift = 0.65 * (1 - m);   // columns between the scans
        double e = fabs(cm_wl_nm(&wl, 472.7 - drift + shift) - 611.7);
        if (760.8 + shift < 790) {   // else out of the frame
            e = fmax(e, fabs(cm_wl_nm(&wl, 760.8 - drift + shift) - 435.83));
        }
        e = fmax(e, fabs(cm_wl_nm(&wl, 38.7 - drift + shift) - 871.67));
        worst = fmax(worst, e);
        good += e < 1.0;
    }
    const int ok = good == tries;
    printf("%-34s %s  %d of %d right, off by up to %.2f nm %s\n", name, ok ? "PASS" : "FAIL", good, tries, worst, err);
    return ok;
}

// ---- Raw unpacking (raw_unpack.h) ----

// Packs 12-bit or 10-bit values the way the sensors send them, unpacks them back at every
// start column and length, and checks the 12-bit scale (10-bit values come back shifted by 2).
// A sweep past a lamp whose picture is far wider and flat on the webcam (saturated), with a window, a
// second lamp at another height and noise. The slit is at webcam cell column 100.3 of 160.
static int test_sweep(int kind, const char *name)
{
    enum { GW = 160, GH = 60, NF = 270 };
    uint8_t *web = malloc(GW * GH * NF);
    float sig[NF];
    const double slit = 100.3, step = 0.45;   // cells per frame
    for (int i = 0; i < NF; i++) {
        // Things move across the webcam as the scanner turns; the lamp reaches the slit at frame 150.
        const double lamp = slit + (i - (kind == 1 ? 262 : 150)) * step, lamp2 = lamp + (kind == 3 ? -25 : -45), window = lamp - 70;
        for (int y = 0; y < GH; y++) {
            for (int x = 0; x < GW; x++) {
                double v = 40 + 25 * sin(0.9 * (x - lamp)) * sin(0.7 * y) + 10 * (urand() - 0.5);
                v += 600 * exp(-(pow(x - lamp, 2) + pow(y - 27, 2)) / 40);
                v += 500 * exp(-(pow(x - lamp2, 2) + pow(y - (kind == 3 ? 30 : 50), 2)) / 20);
                v += fabs(x - window) < 6 && y < 35 ? 90 : 0;
                web[(i * GH + y) * GW + x] = (uint8_t)fmin(v, 255);
            }
        }
        sig[i] = (float)((kind == 2 ? 2 : 100) * exp(-pow(lamp - slit, 2) / 5) + 2 * nrand());
        sig[i] += (float)(kind == 2 ? 0 : 6 * exp(-pow(window - slit, 2) / 18));
    }
    double col = -1, match = 0;
    char err[96] = "";
    const int rc = cm_slit_from_sweep(web, GW, GH, NF, sig, 15, 40, 45, 126, &col, &match, err, sizeof(err));
    const int ok = kind ? rc != 0 : rc == 0 && fabs(col - slit) < 0.75;
    printf("%-34s %s  column %.2f (true %.2f, cells of 4 px), match %.2f %s\n", name, ok ? "PASS" : "FAIL", col, slit, match, err);
    free(web);
    return ok;
}

static int test_unpack(int bits)
{
    const int w = 40, h = 3;
    uint16_t v[3][40];
    uint8_t packed[3 * 40 * 12 / 8];
    const int stride = w * bits / 8;
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            v[y][x] = (uint16_t)((y * 977 + x * 131 + 7) % (1 << bits));
        }
        uint8_t *row = packed + y * stride;
        if (bits == 12) {
            for (int x = 0; x < w; x += 2) {
                uint8_t *p = row + x / 2 * 3;
                p[0] = v[y][x] >> 4;
                p[1] = v[y][x + 1] >> 4;
                p[2] = (v[y][x] & 15) | (v[y][x + 1] & 15) << 4;
            }
        } else {
            for (int x = 0; x < w; x += 4) {
                uint8_t *p = row + x / 4 * 5;
                p[4] = 0;
                for (int k = 0; k < 4; k++) {
                    p[k] = v[y][x + k] >> 2;
                    p[4] |= (v[y][x + k] & 3) << (2 * k);
                }
            }
        }
    }
    int bad = 0;
    uint16_t out[40];
    for (int y = 0; y < h; y++) {
        for (int x0 = 0; x0 < w; x0++) {
            for (int n = 0; x0 + n <= w; n++) {
                raw_unpack_row(packed, w, bits, y, x0, n, out);
                for (int i = 0; i < n; i++) {
                    bad += out[i] != (uint16_t)(v[y][x0 + i] << (12 - bits));
                }
            }
        }
    }
    printf("%-34s %s  %d mismatches\n", bits == 12 ? "unpack RAW12" : "unpack RAW10 (to 12-bit scale)",
           bad ? "FAIL" : "PASS", bad);
    return bad == 0;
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
    ok &= test_smile(1, 0, "smile, spectrum with lines");
    ok &= test_smile(0, 0, "smile, smooth spectrum");
    ok &= test_slit();
    ok &= test_wavelength(1.6, 0, 1.0, 1, 0, "wavelength, fluorescent scan");
    ok &= test_wavelength(0.8, 0, 1.0, 1, 0, "wavelength, sharp lines");
    ok &= test_wavelength(1.6, 35, 0.85, 1, 0, "wavelength, prior far off");
    ok &= test_wavelength(1.6, 0, 1.0, 2, 0, "wavelength, mercury lines only");
    ok &= test_wavelength(1.6, 0, 1.0, 0, 0, "wavelength, no lamp refused");
    // Mono runs last so the tests above see the same random numbers as before.
    ok &= test_smile(1, 1, "smile, mono sensor");
    ok &= test_wavelength(1.6, 0, 1.0, 1, 1, "wavelength, mono sensor");
    ok &= test_wavelength(0.8, 0, 1.0, 1, 1, "wavelength, mono sensor, sharp lines");
    ok &= test_real_lamp(1, 0, 0, 0, "wavelength, real lamp, scan 1");
    ok &= test_real_lamp(0, 0, 0, 0, "wavelength, real lamp, scan 2");
    ok &= test_real_lamp(-1, 0, 0, 0, "wavelength, real lamp, mixed");
    ok &= test_real_lamp(-1, 60, 0, 0, "wavelength, real lamp, moved right");
    ok &= test_real_lamp(-1, -20, 0, 60, "wavelength, real lamp, moved left");
    ok &= test_real_lamp(-1, 0, 200, -60, "wavelength, real lamp, noisy");
    ok &= test_whole_frame(95, 5, "wavelength, slit 0.35 mm off");
    ok &= test_whole_frame(95, 8, "wavelength, slit off, coarse");
    ok &= test_whole_frame(-95, 5, "wavelength, slit off the other way");
    ok &= test_whole_frame(0, 5, "wavelength, whole frame, slit central");
    ok &= test_whole_frame(170, 5, "wavelength, blue lines out of frame");
    ok &= test_sweep(0, "slit from a lamp sweep");
    ok &= test_sweep(1, "sweep ends on the lamp, refused");
    ok &= test_sweep(3, "two lamps in view, refused");
    ok &= test_sweep(2, "lamp too faint, refused");
    ok &= test_unpack(12);
    ok &= test_unpack(10);
    printf(ok ? "all passed\n" : "SOME FAILED\n");
    return ok ? 0 : 1;
}
