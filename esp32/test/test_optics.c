// Host test of the optics conversions: calibrations of an ideal spectrograph with one set of lenses
// and grating, converted to another, against the same spectrograph built with those.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "calib_math.h"

#define RW 800          // the OV9281 on its side
#define RH 1280
#define PIX 0.003
#define WW 640
#define WH 480
#define RAD (M_PI / 180)
#define MID(n) (((n) - 1) / 2.0)

static const cm_optics_t JOE = {6, 12, 16, 300, 10, 9.8}, PLAN = {12, 25, 16, 300, 10, 9.8},
                         COLL25 = {6, 25, 16, 300, 10, 9.8}, CAM12 = {6, 12, 12, 300, 10, 9.8},
                         FINE = {6, 12, 16, 600, 10, 20.4}, ALL = {12, 25, 12, 600, 10, 20.4};
static const double WEB_F = 600;   // webcam focal length in its pixels

static int check(const char *name, double err, double limit)
{
    int ok = err <= limit;   // false for NaN
    printf("%-52s %s  %.4f (limit %g)\n", name, ok ? "PASS" : "FAIL", err, limit);
    return ok;
}

// Webcam pixel that raw (x, y) sees with the grating out, camera tilted by t.
static void truth(const cm_optics_t *l, int side, double t, double x, double y, double *c, double *r)
{
    const double dx = (x - MID(RW)) * PIX / l->camera, dy = (y - MID(RH)) * PIX / l->camera;
    const double a = side * l->arm_deg * RAD, u = cos(t) * dx - sin(t) * dy, v = sin(t) * dx + cos(t) * dy;
    const double z = cos(a) + u * sin(a), k = l->collimator / l->objective * WEB_F;
    *c = 350 + k * (u * cos(a) - sin(a)) / z;
    *r = 235 + k * v / z;
}

// The quadratic map a registration would give over the part m of the frame: through the truth at six
// points.
static cm_warp_t measured_warp(const cm_optics_t *l, int side, double t, const double m[4])
{
    cm_warp_t w = {.degree = 2, .cx = (m[0] + m[2]) / 2, .cy = (m[1] + m[3]) / 2, .norm = 100};
    const double h = 150, s = h / w.norm;
    static const int d[6][2] = {{0, 0}, {1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}};
    double p[6][2];
    for (int i = 0; i < 6; i++) {
        truth(l, side, t, w.cx + h * d[i][0], w.cy + h * d[i][1], &p[i][0], &p[i][1]);
    }
    for (int k = 0; k < 2; k++) {
        double *q = k ? w.row : w.col;
        q[0] = p[0][k];
        q[1] = (p[1][k] - p[2][k]) / 2 / s;
        q[2] = (p[3][k] - p[4][k]) / 2 / s;
        q[3] = ((p[1][k] + p[2][k]) / 2 - p[0][k]) / s / s;
        q[5] = ((p[3][k] + p[4][k]) / 2 - p[0][k]) / s / s;
        q[4] = (p[5][k] - p[0][k]) / s / s - q[1] / s - q[2] / s - q[3] - q[5];
    }
    return w;
}

static int test_registration(const char *name, int side, double tilt, const cm_optics_t *from, const cm_optics_t *to)
{
    // Lit towards the slit's side, as on the scanner.
    double m[4] = {side < 0 ? 0 : 300, 250, side < 0 ? 500 : RW, 1030};
    const double t = tilt * RAD;
    cm_reg_result_t res = {.warp = measured_warp(from, side, t, m), .x0 = m[0], .y0 = m[1], .x1 = m[2], .y1 = m[3]};
    cm_arm_line_t arm;
    if (cm_arm_line(&res, RW, RH, WW, WH, side ? from->arm_deg : 0, from->camera / PIX, &arm) != 0 || arm.side != side) {
        printf("%-52s FAIL  side %d\n", name, arm.side);
        return 0;
    }
    double scale = 1;
    if (cm_registration_relens(&res.warp, m, &arm, &scale, RW, RH, WW, WH, PIX, from, to) != 0) {
        printf("%-52s FAIL  refused\n", name);
        return 0;
    }
    const double k = to->collimator / to->objective * WEB_F * PIX / to->camera / cos(t);
    double err = 0, line = 0;
    for (int j = 0; j <= 8; j++) {
        for (int i = 0; i <= 8; i++) {
            double c, r, c1, r1, x = i / 8.0 * (RW - 1), y = j / 8.0 * (RH - 1);
            truth(to, side, t, x, y, &c, &r);
            cm_warp_apply(&res.warp, x, y, &c1, &r1);
            err = fmax(err, hypot(c - c1, r - r1));
        }
        // The slit: upright through (350, 235), seen at slope (y - cy) * PIX / camera / cos(tilt).
        const double d = (j / 8.0 - 0.5) * (RH - 1);
        if (side) {
            line = fmax(line, hypot(arm.col[0] + arm.col[1] * d - 350, arm.row[0] + arm.row[1] * d - (235 + k * d)));
        }
    }
    const double want = to->collimator / to->objective / to->camera / (from->collimator / from->objective / from->camera);
    printf("%s\n", name);
    return check("  field (webcam px)", err, 3) & check("  slit line (webcam px)", line, 1) &
           check("  scale", fabs(scale - want), 1e-9);
}

// Wavelength at slope x, y (tangents) after the grating, from the grating equation in 3D: the part
// of the light's direction along the slit goes through unchanged.
static double nm3d(const cm_optics_t *o, double x, double y)
{
    const double b = (o->tilt_deg + o->arm_deg) * RAD, n = sqrt(1 + x * x + y * y), g = y / n;
    const double sb = (sin(b) + x * cos(b)) / n;
    return 1e6 / o->lines_per_mm * (sb - sin(o->tilt_deg * RAD) * sqrt(1 - g * g));
}

// Pixels the middle wavelength is shifted on raw row y.
static double true_smile(const cm_optics_t *o, double y)
{
    const double want = nm3d(o, 0, 0), sy = (y - MID(RH)) * PIX / o->camera;
    double lo = -0.05, hi = 0.05;
    for (int i = 0; i < 60; i++) {
        const double mid = (lo + hi) / 2;
        *(nm3d(o, mid, sy) < want ? &lo : &hi) = mid;
    }
    return lo * o->camera / PIX;
}

static int test_smile(const char *name, const cm_optics_t *from, const cm_optics_t *to)
{
    // A parabola about row 600, as cm_smile_measure writes it.
    const double yc = 600, ys = 500, y0 = true_smile(from, yc), up = true_smile(from, yc + ys) - y0,
                 dn = true_smile(from, yc - ys) - y0;
    cm_smile_t s = {.degree = 2, .yc = yc, .ys = ys, .y_ref = yc, .c = {0, (up - dn) / 2, (up + dn) / 2}};
    cm_smile_relens(&s, RH, from, to);
    double err = 0, most = 0;
    for (int y = 0; y < RH; y += 50) {
        const double want = true_smile(to, y) - true_smile(to, s.y_ref);
        err = fmax(err, fabs(cm_smile_shift(&s, y) - want));
        most = fmax(most, fabs(want));
    }
    return check(name, err / most, 0.05);   // share of the largest shift
}

static int test_wavelength(const char *name, const cm_optics_t *from, const cm_optics_t *to)
{
    // A quadratic through the spectrum, red to the left, as with the slit on the right.
    cm_wl_t w = {.degree = 2, .xc = 380, .xs = 300, .fwhm_nm = 6};
    double v[3];
    for (int i = -1; i <= 1; i++) {
        v[i + 1] = cm_grating_nm(from, -(w.xc + i * w.xs - MID(RW)) * PIX);
    }
    w.c[0] = v[1];
    w.c[1] = (v[2] - v[0]) / 2;
    w.c[2] = (v[2] + v[0]) / 2 - v[1];
    w.nm_per_px = w.c[1] / w.xs;
    if (cm_wl_relens(&w, RW, from, to) != 0) {
        printf("%-52s FAIL  refused\n", name);
        return 0;
    }
    double err = 0;
    for (double x = w.xc - w.xs; x <= w.xc + w.xs; x += 20) {
        err = fmax(err, fabs(cm_wl_nm(&w, x) - cm_grating_nm(to, -(x - MID(RW)) * PIX)));
    }
    const double fwhm = 6 * from->collimator / to->collimator * from->lines_per_mm / to->lines_per_mm;
    return check(name, err, 0.15) & check("  nm per column", fabs(w.nm_per_px - w.c[1] / w.xs), 1e-9) &
           check("  resolution (nm)", fabs(w.fwhm_nm - fwhm), 1e-9);
}

int main(void)
{
    int ok = 1;
    ok &= test_registration("registration, same optics", -1, 0, &JOE, &JOE);
    ok &= test_registration("registration, collimator 12 -> 25 mm", -1, 1.5, &JOE, &COLL25);
    ok &= test_registration("registration, camera 16 -> 12 mm, other side", 1, -2, &JOE, &CAM12);
    ok &= test_registration("registration, 6/12/16 -> 12/25/16 mm", -1, 0, &JOE, &PLAN);
    ok &= test_registration("registration, arm 9.8 -> 20.4 deg", 1, 0, &JOE, &FINE);
    ok &= test_registration("registration, straight arm", 0, 1, &JOE, &COLL25);
    ok &= check("grating, middle of the frame (nm from 550)", fabs(cm_grating_nm(&JOE, 0) - 550), 1);
    ok &= check("grating, against the 3D equation (nm)", fabs(cm_grating_nm(&JOE, 1) - nm3d(&JOE, 1 / JOE.camera, 0)), 1e-6);
    ok &= test_smile("smile, camera 16 -> 12 mm (share)", &JOE, &CAM12);
    ok &= test_smile("smile, 300 -> 600 lines/mm (share)", &JOE, &FINE);
    ok &= test_smile("smile, everything changed (share)", &JOE, &ALL);
    ok &= test_wavelength("wavelength, collimator 12 -> 25 mm (nm)", &JOE, &COLL25);
    ok &= test_wavelength("wavelength, camera 16 -> 12 mm (nm)", &JOE, &CAM12);
    ok &= test_wavelength("wavelength, 300 -> 600 lines/mm (nm)", &JOE, &FINE);
    ok &= test_wavelength("wavelength, everything changed (nm)", &JOE, &ALL);
    printf(ok ? "all passed\n" : "SOME FAILED\n");
    return ok ? 0 : 1;
}
