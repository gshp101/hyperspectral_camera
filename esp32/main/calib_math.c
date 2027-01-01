#include "calib_math.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#define CM_ALLOC(n) heap_caps_malloc((n), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
#define CM_YIELD() vTaskDelay(1)   // long searches: let the web server and the idle task run
#else
#define CM_ALLOC(n) malloc(n)
#define CM_YIELD() ((void)0)
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define FM_N 256            // FFT size for the Fourier-Mellin search
#define FM_SURE_NCC 0.95     // a match this good, over this share of the webcam image, needs no second look
#define FM_SURE_AREA 0.1
#define FM_PEAKS 3          // rotation/scale peaks tried per mirror setting

static void set_err(char *dst, int len, const char *msg)
{
    snprintf(dst, len, "%s", msg);
}

static int cmp_float(const void *a, const void *b)
{
    float x = *(const float *)a, y = *(const float *)b;
    return x < y ? -1 : x > y;
}

// ---- Images ----

bool cm_img_alloc(cm_img_t *img, int w, int h, double scale, double offset)
{
    img->px = CM_ALLOC((size_t)w * h * sizeof(float));
    img->w = w;
    img->h = h;
    img->scale = scale;
    img->offset = offset;
    return img->px != NULL;
}

void cm_img_free(cm_img_t *img)
{
    free(img->px);
    img->px = NULL;
}

static bool img_copy(const cm_img_t *src, cm_img_t *dst)
{
    if (!cm_img_alloc(dst, src->w, src->h, src->scale, src->offset)) {
        return false;
    }
    memcpy(dst->px, src->px, (size_t)src->w * src->h * sizeof(float));
    return true;
}

// Mean of each k x k block. The new pixel centre is the centre of its block.
static bool box_down(const cm_img_t *src, int k, cm_img_t *dst)
{
    if (k <= 1) {
        return img_copy(src, dst);
    }
    int w = src->w / k, h = src->h / k;
    if (!cm_img_alloc(dst, w, h, src->scale * k, src->offset + src->scale * (k - 1) / 2.0)) {
        return false;
    }
    float inv = 1.0f / (k * k);
    for (int j = 0; j < h; j++) {
        for (int i = 0; i < w; i++) {
            float s = 0;
            for (int y = 0; y < k; y++) {
                const float *p = src->px + (size_t)(j * k + y) * src->w + i * k;
                for (int x = 0; x < k; x++) {
                    s += p[x];
                }
            }
            dst->px[(size_t)j * w + i] = s * inv;
        }
    }
    return true;
}

// [1 2 1]/4 in both directions, edges clamped.
static bool blur121(cm_img_t *img)
{
    int w = img->w, h = img->h;
    float *tmp = CM_ALLOC((size_t)(w > h ? w : h) * sizeof(float));
    if (!tmp) {
        return false;
    }
    for (int j = 0; j < h; j++) {
        float *r = img->px + (size_t)j * w;
        for (int i = 0; i < w; i++) {
            float l = r[i > 0 ? i - 1 : 0], c = r[i], rr = r[i < w - 1 ? i + 1 : w - 1];
            tmp[i] = 0.25f * (l + 2 * c + rr);
        }
        memcpy(r, tmp, w * sizeof(float));
    }
    for (int i = 0; i < w; i++) {
        for (int j = 0; j < h; j++) {
            float u = img->px[(size_t)(j > 0 ? j - 1 : 0) * w + i], c = img->px[(size_t)j * w + i],
                  d = img->px[(size_t)(j < h - 1 ? j + 1 : h - 1) * w + i];
            tmp[j] = 0.25f * (u + 2 * c + d);
        }
        for (int j = 0; j < h; j++) {
            img->px[(size_t)j * w + i] = tmp[j];
        }
    }
    free(tmp);
    return true;
}

// Leaves only the detail of the picture: each pixel's difference from the mean of its surroundings
// (r pixels each way), over their spread. The two cameras see different colours and the lenses
// darken towards the edge, so bright and dark areas can agree by chance where the detail does not.
static bool local_norm(cm_img_t *img, int r)
{
    const int w = img->w, h = img->h, sw = w + 1;
    double *s1 = CM_ALLOC((size_t)sw * (h + 1) * sizeof(double)), *s2 = CM_ALLOC((size_t)sw * (h + 1) * sizeof(double));
    if (!s1 || !s2) {
        free(s1);
        free(s2);
        return false;
    }
    double mean = 0;
    for (size_t i = 0; i < (size_t)w * h; i++) {
        mean += img->px[i];
    }
    mean /= (double)w * h;
    memset(s1, 0, sw * sizeof(double));
    memset(s2, 0, sw * sizeof(double));
    for (int j = 0; j < h; j++) {
        double a = 0, b = 0;
        double *o1 = s1 + (size_t)(j + 1) * sw, *o2 = s2 + (size_t)(j + 1) * sw;
        o1[0] = o2[0] = 0;
        for (int i = 0; i < w; i++) {
            const double v = img->px[(size_t)j * w + i] - mean;
            a += v;
            b += v * v;
            o1[i + 1] = o1[i + 1 - sw] + a;
            o2[i + 1] = o2[i + 1 - sw] + b;
        }
    }
    // Keeps noise on blank areas from being blown up to full size.
    const double floor_sd = 0.1 * sqrt(s2[(size_t)sw * (h + 1) - 1] / ((double)w * h)) + 1e-9;
    for (int j = 0; j < h; j++) {
        const int y0 = j > r ? j - r : 0, y1 = j + r + 1 < h ? j + r + 1 : h;
        const double *u1 = s1 + (size_t)y0 * sw, *d1 = s1 + (size_t)y1 * sw;
        const double *u2 = s2 + (size_t)y0 * sw, *d2 = s2 + (size_t)y1 * sw;
        for (int i = 0; i < w; i++) {
            const int x0 = i > r ? i - r : 0, x1 = i + r + 1 < w ? i + r + 1 : w;
            const double n = (double)(x1 - x0) * (y1 - y0), m = (d1[x1] - d1[x0] - u1[x1] + u1[x0]) / n;
            const double v = (d2[x1] - d2[x0] - u2[x1] + u2[x0]) / n - m * m;
            float *p = &img->px[(size_t)j * w + i];
            *p = (float)((*p - mean - m) / (sqrt(v > 0 ? v : 0) + floor_sd));
        }
    }
    free(s1);
    free(s2);
    return true;
}

// Bilinear sample at (x, y) in pixel units. Returns false outside [0, w-1] x [0, h-1].
static inline bool bilinear(const float *px, int w, int h, float x, float y, float *out)
{
    if (!(x >= 0 && y >= 0 && x <= w - 1 && y <= h - 1)) {
        return false;
    }
    int x0 = (int)x, y0 = (int)y;
    if (x0 >= w - 1) {
        x0 = w - 2;
    }
    if (y0 >= h - 1) {
        y0 = h - 2;
    }
    float fx = x - x0, fy = y - y0;
    const float *p = px + (size_t)y0 * w + x0;
    float a = p[0] + fx * (p[1] - p[0]);
    float b = p[w] + fx * (p[w + 1] - p[w]);
    *out = a + fy * (b - a);
    return true;
}

// ---- Warp ----

static inline void basis(double xn, double yn, double *phi)
{
    phi[0] = 1;
    phi[1] = xn;
    phi[2] = yn;
    phi[3] = xn * xn;
    phi[4] = xn * yn;
    phi[5] = yn * yn;
}

void cm_warp_apply(const cm_warp_t *w, double x, double y, double *col, double *row)
{
    double phi[CM_BASIS];
    basis((x - w->cx) / w->norm, (y - w->cy) / w->norm, phi);
    int nb = w->degree >= 2 ? 6 : 3;
    double c = 0, r = 0;
    for (int k = 0; k < nb; k++) {
        c += w->col[k] * phi[k];
        r += w->row[k] * phi[k];
    }
    *col = c;
    *row = r;
}

static double clampd(double v, double lo, double hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

void cm_warp_outline(const cm_warp_t *w, double raw_w, double raw_h, const double matched[4], int per_edge,
                     double (*pts)[2])
{
    const double cx[4] = {0, raw_w - 1, raw_w - 1, 0}, cy[4] = {0, 0, raw_h - 1, raw_h - 1};
    for (int e = 0; e < 4; e++) {
        for (int i = 0; i < per_edge; i++) {
            const double f = (double)i / per_edge;
            const double x = cx[e] + f * (cx[(e + 1) % 4] - cx[e]), y = cy[e] + f * (cy[(e + 1) % 4] - cy[e]);
            // The map at the nearest matched point, plus its slope there times the rest of the way.
            // Central differences of a quadratic are exact.
            const double x0 = clampd(x, matched[0], matched[2] - 1), y0 = clampd(y, matched[1], matched[3] - 1);
            double c, r, c1, r1, c2, r2;
            cm_warp_apply(w, x0, y0, &c, &r);
            cm_warp_apply(w, x0 + (x - x0), y0 + (y - y0), &c1, &r1);
            cm_warp_apply(w, x0 - (x - x0), y0 - (y - y0), &c2, &r2);
            double *p = pts[e * per_edge + i];
            p[0] = c + (c1 - c2) / 2;
            p[1] = r + (r1 - r2) / 2;
        }
    }
}

// ---- FFT (radix 2, in place) ----

static float s_tw_re[FM_N / 2], s_tw_im[FM_N / 2];
static bool s_tw_ready;

static void fft_init(void)
{
    if (s_tw_ready) {
        return;
    }
    for (int k = 0; k < FM_N / 2; k++) {
        s_tw_re[k] = (float)cos(-2 * M_PI * k / FM_N);
        s_tw_im[k] = (float)sin(-2 * M_PI * k / FM_N);
    }
    s_tw_ready = true;
}

static void fft1(float *re, float *im, int stride, bool inverse)
{
    const int n = FM_N;
    for (int i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) {
            j ^= bit;
        }
        j ^= bit;
        if (i < j) {
            float t = re[i * stride];
            re[i * stride] = re[j * stride];
            re[j * stride] = t;
            t = im[i * stride];
            im[i * stride] = im[j * stride];
            im[j * stride] = t;
        }
    }
    for (int len = 2; len <= n; len <<= 1) {
        int half = len / 2, step = n / len;
        for (int i = 0; i < n; i += len) {
            for (int j = 0; j < half; j++) {
                float wr = s_tw_re[j * step], wi = inverse ? -s_tw_im[j * step] : s_tw_im[j * step];
                int a = (i + j) * stride, b = (i + j + half) * stride;
                float vr = re[b] * wr - im[b] * wi;
                float vi = re[b] * wi + im[b] * wr;
                re[b] = re[a] - vr;
                im[b] = im[a] - vi;
                re[a] += vr;
                im[a] += vi;
            }
        }
    }
}

static void fft2(float *re, float *im, bool inverse)
{
    for (int r = 0; r < FM_N; r++) {
        fft1(re + r * FM_N, im + r * FM_N, 1, inverse);
    }
    for (int c = 0; c < FM_N; c++) {
        fft1(re + c, im + c, FM_N, inverse);
    }
    if (inverse) {
        float k = 1.0f / ((float)FM_N * FM_N);
        for (int i = 0; i < FM_N * FM_N; i++) {
            re[i] *= k;
            im[i] *= k;
        }
    }
}

typedef struct {
    float *ar, *ai, *br, *bi;   // FM_N x FM_N work buffers
} fm_work_t;

// Phase correlation. out peaks at d where a(x) ~ b(x - d) (circularly).
static void phase_corr(fm_work_t *wk, const float *a, const float *b, float *out)
{
    const size_t n2 = (size_t)FM_N * FM_N;
    memcpy(wk->ar, a, n2 * sizeof(float));
    memset(wk->ai, 0, n2 * sizeof(float));
    memcpy(wk->br, b, n2 * sizeof(float));
    memset(wk->bi, 0, n2 * sizeof(float));
    fft2(wk->ar, wk->ai, false);
    fft2(wk->br, wk->bi, false);
    for (size_t i = 0; i < n2; i++) {
        float cr = wk->ar[i] * wk->br[i] + wk->ai[i] * wk->bi[i];
        float ci = wk->ai[i] * wk->br[i] - wk->ar[i] * wk->bi[i];
        float m = sqrtf(cr * cr + ci * ci) + 1e-20f;
        wk->ar[i] = cr / m;
        wk->ai[i] = ci / m;
    }
    fft2(wk->ar, wk->ai, true);
    memcpy(out, wk->ar, n2 * sizeof(float));
}

typedef struct {
    double x, y;     // sub-pixel position, wrapped to [-N/2, N/2)
    float value;
} peak_t;

static double parabola(float l, float c, float r)
{
    float d = l - 2 * c + r;
    if (d >= 0) {
        return 0;
    }
    double o = 0.5 * (l - r) / d;
    return o > 0.5 ? 0.5 : o < -0.5 ? -0.5 : o;
}

// The k highest peaks, at least 5 pixels apart (circular distance).
static int find_peaks(const float *c, int k, peak_t *peaks)
{
    const int n = FM_N;
    int found = 0, px[FM_PEAKS], py[FM_PEAKS];
    for (; found < k; found++) {
        float best = -FLT_MAX;
        int bx = -1, by = -1;
        for (int y = 0; y < n; y++) {
            for (int x = 0; x < n; x++) {
                float v = c[y * n + x];
                if (v <= best) {
                    continue;
                }
                bool near = false;
                for (int f = 0; f < found && !near; f++) {
                    int dx = abs(x - px[f]), dy = abs(y - py[f]);
                    dx = dx > n / 2 ? n - dx : dx;
                    dy = dy > n / 2 ? n - dy : dy;
                    near = dx <= 5 && dy <= 5;
                }
                if (!near) {
                    best = v;
                    bx = x;
                    by = y;
                }
            }
        }
        if (bx < 0) {
            break;
        }
        px[found] = bx;
        py[found] = by;
        double sx = parabola(c[by * n + (bx + n - 1) % n], best, c[by * n + (bx + 1) % n]);
        double sy = parabola(c[((by + n - 1) % n) * n + bx], best, c[((by + 1) % n) * n + bx]);
        double x = bx + sx, y = by + sy;
        peaks[found].x = x >= n / 2 ? x - n : x;
        peaks[found].y = y >= n / 2 ? y - n : y;
        peaks[found].value = best;
    }
    return found;
}

// Mean-subtracted image times a Hann window, optionally mirrored left-right, written into
// out (w x h). Used both for the canvases and for warping.
static void windowed(const cm_img_t *img, bool mirror, float *out)
{
    double mean = 0;
    size_t n = (size_t)img->w * img->h;
    for (size_t i = 0; i < n; i++) {
        mean += img->px[i];
    }
    mean /= n;
    for (int j = 0; j < img->h; j++) {
        float wy = 0.5f - 0.5f * cosf(2 * (float)M_PI * (j + 0.5f) / img->h);
        for (int i = 0; i < img->w; i++) {
            float wx = 0.5f - 0.5f * cosf(2 * (float)M_PI * (i + 0.5f) / img->w);
            int si = mirror ? img->w - 1 - i : i;
            out[(size_t)j * img->w + i] = (float)(img->px[(size_t)j * img->w + si] - mean) * wx * wy;
        }
    }
}

static void to_canvas(const float *src, int w, int h, float *canvas, int *offx, int *offy)
{
    memset(canvas, 0, (size_t)FM_N * FM_N * sizeof(float));
    *offx = (FM_N - w) / 2;
    *offy = (FM_N - h) / 2;
    for (int j = 0; j < h; j++) {
        memcpy(canvas + (size_t)(j + *offy) * FM_N + *offx, src + (size_t)j * w, w * sizeof(float));
    }
}

#define LP_RMIN 1.5
#define LP_RMAX (FM_N / 2 - 2.0)

// Log-polar image of the high-passed log magnitude spectrum: row = log radius, column = angle (0..pi).
static void log_polar_spectrum(fm_work_t *wk, const float *canvas, float *lp)
{
    const int n = FM_N;
    const size_t n2 = (size_t)n * n;
    memcpy(wk->ar, canvas, n2 * sizeof(float));
    memset(wk->ai, 0, n2 * sizeof(float));
    fft2(wk->ar, wk->ai, false);
    float *ms = wk->br;   // shifted magnitude
    for (int y = 0; y < n; y++) {
        float fy = (float)(y - n / 2) / n;
        for (int x = 0; x < n; x++) {
            float fx = (float)(x - n / 2) / n;
            size_t s = (size_t)((y + n / 2) % n) * n + (x + n / 2) % n;
            float m = logf(1.0f + sqrtf(wk->ar[s] * wk->ar[s] + wk->ai[s] * wk->ai[s]));
            float X = cosf((float)M_PI * fx) * cosf((float)M_PI * fy);
            ms[(size_t)y * n + x] = m * (1 - X) * (2 - X);
        }
    }
    const double L = log(LP_RMAX / LP_RMIN);
    for (int m = 0; m < n; m++) {
        double r = LP_RMIN * exp(m * L / n);
        for (int a = 0; a < n; a++) {
            double th = M_PI * a / n;
            float v = 0;
            bilinear(ms, n, n, (float)(n / 2 + r * cos(th)), (float)(n / 2 + r * sin(th)), &v);
            lp[(size_t)m * n + a] = v;
        }
    }
}

// 2x3 affine from small picam pixels to small webcam pixels.
typedef struct {
    double m[2][3];
} affine_t;

// NCC between the picam image and the webcam image sampled through the affine map.
static double affine_ncc(const cm_img_t *P, const cm_img_t *W, const affine_t *A, double *overlap)
{
    double st = 0, si = 0, stt = 0, sii = 0, sti = 0;
    long n = 0;
    for (int j = 0; j < P->h; j++) {
        for (int i = 0; i < P->w; i++) {
            float x = (float)(A->m[0][0] * i + A->m[0][1] * j + A->m[0][2]);
            float y = (float)(A->m[1][0] * i + A->m[1][1] * j + A->m[1][2]);
            float v;
            if (!bilinear(W->px, W->w, W->h, x, y, &v)) {
                continue;
            }
            float t = P->px[(size_t)j * P->w + i];
            st += t;
            si += v;
            stt += (double)t * t;
            sii += (double)v * v;
            sti += (double)t * v;
            n++;
        }
    }
    *overlap = (double)n / ((double)P->w * P->h);
    if (n < 100) {
        return -1;
    }
    double vt = stt - st * st / n, vi = sii - si * si / n;
    if (vt <= 0 || vi <= 0) {
        return -1;
    }
    return (sti - st * si / n) / sqrt(vt * vi);
}

// Fourier-Mellin search over mirror, rotation, scale and shift. P and W must fit in FM_N.
static int fm_search(const cm_img_t *P, const cm_img_t *W, affine_t *best_out, double *best_ncc, bool *mirrored,
                     char *err, int errlen)
{
    const size_t n2 = (size_t)FM_N * FM_N;
    fm_work_t wk = {CM_ALLOC(n2 * 4), CM_ALLOC(n2 * 4), CM_ALLOC(n2 * 4), CM_ALLOC(n2 * 4)};
    float *wcan = CM_ALLOC(n2 * 4), *lpw = CM_ALLOC(n2 * 4), *lpp = CM_ALLOC(n2 * 4), *corr = CM_ALLOC(n2 * 4);
    float *pwin = CM_ALLOC((size_t)P->w * P->h * 4), *wwin = CM_ALLOC((size_t)W->w * W->h * 4);
    int rc = -1;
    if (!wk.ar || !wk.ai || !wk.br || !wk.bi || !wcan || !lpw || !lpp || !corr || !pwin || !wwin) {
        set_err(err, errlen, "out of memory");
        goto done;
    }
    fft_init();
    int woffx, woffy, poffx, poffy;
    windowed(W, false, wwin);
    to_canvas(wwin, W->w, W->h, wcan, &woffx, &woffy);
    log_polar_spectrum(&wk, wcan, lpw);
    const double L = log(LP_RMAX / LP_RMIN);
    const double cpx = (P->w - 1) / 2.0, cpy = (P->h - 1) / 2.0, cn = FM_N / 2.0;
    *best_ncc = -2;
    for (int mirror = 0; mirror < 2; mirror++) {
        windowed(P, mirror, pwin);
        to_canvas(pwin, P->w, P->h, corr, &poffx, &poffy);
        log_polar_spectrum(&wk, corr, lpp);
        phase_corr(&wk, lpw, lpp, corr);
        peak_t peaks[FM_PEAKS];
        int np = find_peaks(corr, FM_PEAKS, peaks);
        for (int k = 0; k < np; k++) {
            double s = exp(-peaks[k].y * L / FM_N);
            if (s < 0.05 || s > 20) {
                continue;
            }
            for (int flip = 0; flip < 2; flip++) {
                double phi = peaks[k].x * M_PI / FM_N + (flip ? M_PI : 0);
                double c = cos(phi), sn = sin(phi);
                // Picam canvas rotated and scaled about its centre: P'(x) = Pwin(cp + R^-1 (x - cn) / s).
                for (int y = 0; y < FM_N; y++) {
                    for (int x = 0; x < FM_N; x++) {
                        double dx = (x - cn) / s, dy = (y - cn) / s;
                        float v = 0;
                        bilinear(pwin, P->w, P->h, (float)(cpx + c * dx + sn * dy), (float)(cpy - sn * dx + c * dy), &v);
                        lpp[(size_t)y * FM_N + x] = v;
                    }
                }
                phase_corr(&wk, wcan, lpp, corr);
                peak_t t;
                if (find_peaks(corr, 1, &t) != 1) {
                    continue;
                }
                // Webcam canvas x = cn + t + sR (pm - cp), pm = mirrored small picam coordinates.
                double f = mirror ? -1 : 1, f0 = mirror ? P->w - 1 : 0;
                affine_t A;
                double r00 = s * c, r01 = -s * sn, r10 = s * sn, r11 = s * c;
                double ex = f0 - cpx, ey = -cpy;
                A.m[0][0] = r00 * f;
                A.m[0][1] = r01;
                A.m[0][2] = r00 * ex + r01 * ey + cn + t.x - woffx;
                A.m[1][0] = r10 * f;
                A.m[1][1] = r11;
                A.m[1][2] = r10 * ex + r11 * ey + cn + t.y - woffy;
                double ov, ncc = affine_ncc(P, W, &A, &ov);
                if (ov < 0.15) {
                    ncc = -1;
                }
                if (ncc > *best_ncc) {
                    *best_ncc = ncc;
                    *best_out = A;
                    *mirrored = mirror;
                }
            }
        }
    }
    rc = 0;
done:
    free(wk.ar);
    free(wk.ai);
    free(wk.br);
    free(wk.bi);
    free(wcan);
    free(lpw);
    free(lpp);
    free(corr);
    free(pwin);
    free(wwin);
    return rc;
}

// ---- Gauss-Newton refinement ----

static bool solve(double *A, double *b, int n)
{
    for (int c = 0; c < n; c++) {
        int p = c;
        for (int r = c + 1; r < n; r++) {
            if (fabs(A[r * n + c]) > fabs(A[p * n + c])) {
                p = r;
            }
        }
        if (fabs(A[p * n + c]) < 1e-12) {
            return false;
        }
        if (p != c) {
            for (int k = 0; k < n; k++) {
                double t = A[c * n + k];
                A[c * n + k] = A[p * n + k];
                A[p * n + k] = t;
            }
            double t = b[c];
            b[c] = b[p];
            b[p] = t;
        }
        for (int r = c + 1; r < n; r++) {
            double f = A[r * n + c] / A[c * n + c];
            for (int k = c; k < n; k++) {
                A[r * n + k] -= f * A[c * n + k];
            }
            b[r] -= f * b[c];
        }
    }
    for (int c = n - 1; c >= 0; c--) {
        double s = b[c];
        for (int k = c + 1; k < n; k++) {
            s -= A[c * n + k] * b[k];
        }
        b[c] = s / A[c * n + c];
    }
    return true;
}

#define NP_MAX (2 * CM_BASIS + 2)

// Minimises sum (I(W(x)) - a T(x) - b)^2 over the warp coefficients, a and b.
// T is the picam image (source coords = raw), I the webcam image (source coords = full webcam).
static double gn_refine(cm_warp_t *w, const cm_img_t *T, const cm_img_t *I, int degree, int iters, int step,
                        double *overlap)
{
    const int nb = degree >= 2 ? 6 : 3, np = 2 * nb + 2;
    w->degree = degree;
    if (degree < 2) {
        for (int k = 3; k < CM_BASIS; k++) {
            w->col[k] = w->row[k] = 0;
        }
    }
    float *gx = CM_ALLOC((size_t)I->w * I->h * 4), *gy = CM_ALLOC((size_t)I->w * I->h * 4);
    if (!gx || !gy) {
        free(gx);
        free(gy);
        return -1;
    }
    for (int j = 0; j < I->h; j++) {
        for (int i = 0; i < I->w; i++) {
            size_t o = (size_t)j * I->w + i;
            int il = i > 0 ? i - 1 : i, ir = i < I->w - 1 ? i + 1 : i;
            int ju = j > 0 ? j - 1 : j, jd = j < I->h - 1 ? j + 1 : j;
            gx[o] = (I->px[(size_t)j * I->w + ir] - I->px[(size_t)j * I->w + il]) / (ir - il);
            gy[o] = (I->px[(size_t)jd * I->w + i] - I->px[(size_t)ju * I->w + i]) / (jd - ju);
        }
    }
    double a = 1, b = 0, best_ncc = -2, best_ov = 0;
    cm_warp_t best = *w;
    const float inv_is = (float)(1.0 / I->scale);
    for (int it = 0; it <= iters; it++) {
        double H[NP_MAX * NP_MAX] = {0}, g[NP_MAX] = {0};
        double st = 0, si = 0, stt = 0, sii = 0, sti = 0;
        long n = 0;
        for (int j = 0; j < T->h; j += step) {
            float Hr[NP_MAX * NP_MAX] = {0}, gr[NP_MAX] = {0};
            double y = T->scale * j + T->offset, yn = (y - w->cy) / w->norm;
            for (int i = 0; i < T->w; i += step) {
                double x = T->scale * i + T->offset, xn = (x - w->cx) / w->norm;
                double phi[CM_BASIS];
                basis(xn, yn, phi);
                double c = 0, r = 0;
                for (int k = 0; k < nb; k++) {
                    c += w->col[k] * phi[k];
                    r += w->row[k] * phi[k];
                }
                float jx = (float)((c - I->offset) / I->scale), jy = (float)((r - I->offset) / I->scale);
                if (jx < 1 || jy < 1 || jx > I->w - 2 || jy > I->h - 2) {
                    continue;
                }
                float iv = 0, ix = 0, iy = 0;
                bilinear(I->px, I->w, I->h, jx, jy, &iv);
                bilinear(gx, I->w, I->h, jx, jy, &ix);
                bilinear(gy, I->w, I->h, jx, jy, &iy);
                float t = T->px[(size_t)j * T->w + i];
                st += t;
                si += iv;
                stt += (double)t * t;
                sii += (double)iv * iv;
                sti += (double)t * iv;
                n++;
                if (it == 0) {
                    continue;   // first pass only sets a and b
                }
                float J[NP_MAX];
                for (int k = 0; k < nb; k++) {
                    J[k] = ix * (float)phi[k] * inv_is;
                    J[nb + k] = iy * (float)phi[k] * inv_is;
                }
                J[2 * nb] = -t;
                J[2 * nb + 1] = -1;
                float res = iv - (float)(a * t + b);
                for (int p = 0; p < np; p++) {
                    gr[p] += J[p] * res;
                    for (int q = p; q < np; q++) {
                        Hr[p * np + q] += J[p] * J[q];
                    }
                }
            }
            for (int p = 0; p < np; p++) {
                g[p] += gr[p];
                for (int q = p; q < np; q++) {
                    H[p * np + q] += Hr[p * np + q];
                }
            }
        }
        if (n < 200) {
            break;
        }
        double vt = stt - st * st / n, vi = sii - si * si / n;
        double ncc = (vt > 0 && vi > 0) ? (sti - st * si / n) / sqrt(vt * vi) : -1;
        if (ncc > best_ncc) {
            best_ncc = ncc;
            best = *w;
            best_ov = (double)n * step * step / ((double)T->w * T->h);
        }
        if (it == 0) {
            a = vt > 0 ? (sti - st * si / n) / vt : 1;
            b = (si - a * st) / n;
            continue;
        }
        for (int p = 0; p < np; p++) {
            for (int q = 0; q < p; q++) {
                H[p * np + q] = H[q * np + p];
            }
            H[p * np + p] *= 1.0001;
            g[p] = -g[p];
        }
        if (!solve(H, g, np)) {
            break;
        }
        double maxd = 0;
        for (int k = 0; k < nb; k++) {
            w->col[k] += g[k];
            w->row[k] += g[nb + k];
            maxd = fmax(maxd, fmax(fabs(g[k]), fabs(g[nb + k])));
        }
        a += g[2 * nb];
        b += g[2 * nb + 1];
        if (maxd < 0.002) {
            break;
        }
    }
    free(gx);
    free(gy);
    *w = best;
    *overlap = best_ov;
    return best_ncc;
}

// ---- Patch search ----
// For a hyperspectral camera that sees only a small part of the webcam's view, where the
// Fourier-Mellin search has too little in common to go on. The picam image is shrunk and turned
// to each candidate size and orientation, and matched everywhere on the webcam image by
// normalised cross-correlation.

#define PS_SCALE_MIN 0.05     // webcam pixels per raw pixel
#define PS_SCALE_MAX 0.64
#define PS_SCALE_STEP 1.12
#define PS_TILT_DEG 6.0       // also tried this far either side of square
#define PS_MIN_SIDE 9         // smallest patch side, pixels of the shrunk webcam image
#define PS_CANDS 8            // best matches refined
#define DETAIL_PX 15          // surroundings that detail is measured against, webcam pixels each way
#define DETAIL_MIN 0.4        // least match of the detail for a map to be believed,
#define WEIGHT_MIN 60         // and least match_weight of it: chance matches on real shelves reached 45
#define DETAIL_GOOD 0.6       // with this over FM_SURE_AREA of the webcam image, stop looking

// How much a match says. A handful of pixels matches something somewhere by chance, and repeating
// things like bookshelves make that easy, so a match over a larger area counts for more. Neighbouring
// pixels are alike, hence the side of the area and not its pixel count.
static double match_weight(double ncc, double area)
{
    if (ncc <= 0 || area <= 0) {
        return 0;
    }
    ncc = ncc > 0.999 ? 0.999 : ncc;
    return -log(1 - ncc * ncc) * sqrt(area);
}

typedef struct {
    double ncc, weight;       // weight: match_weight, what candidates are ranked by
    double rot, scale;        // radians; shrunk webcam pixels per raw pixel
    double x, y;              // patch centre on the shrunk webcam image
    int mirror;
} ps_cand_t;

static void ps_keep(ps_cand_t *best, const ps_cand_t *c)
{
    int slot = -1;
    for (int i = 0; i < PS_CANDS && slot < 0; i++) {
        // The same match at a neighbouring size or tilt: keep the better.
        if (best[i].ncc > -1 && best[i].mirror == c->mirror && cos(best[i].rot - c->rot) > 0.9 &&
            hypot(best[i].x - c->x, best[i].y - c->y) < 6) {
            slot = i;
        }
    }
    if (slot < 0) {
        slot = 0;
        for (int i = 1; i < PS_CANDS; i++) {
            slot = best[i].weight < best[slot].weight ? i : slot;
        }
    }
    if (c->weight > best[slot].weight) {
        best[slot] = *c;
    }
}

// Draws the picam image at the given size and orientation as a tw x th patch (its middle, so
// that a tilted patch is still a full rectangle), zero mean, unit energy.
static bool ps_draw(const cm_img_t *P, double raw_cx, double raw_cy, double rot, double scale, int mirror, int tw, int th,
                    int detail_r, cm_img_t *t)
{
    t->w = tw;
    t->h = th;
    const double c = cos(rot) / scale, sn = sin(rot) / scale;
    double sum = 0;
    for (int j = 0; j < th; j++) {
        for (int i = 0; i < tw; i++) {
            double u = i - (tw - 1) / 2.0, v = j - (th - 1) / 2.0;
            double dx = c * u + sn * v, dy = -sn * u + c * v;
            float x = (float)((raw_cx + (mirror ? -dx : dx) - P->offset) / P->scale);
            float y = (float)((raw_cy + dy - P->offset) / P->scale);
            x = x < 0 ? 0 : x > P->w - 1 ? P->w - 1 : x;
            y = y < 0 ? 0 : y > P->h - 1 ? P->h - 1 : y;
            bilinear(P->px, P->w, P->h, x, y, &t->px[(size_t)j * tw + i]);
        }
    }
    if (!blur121(t) || !local_norm(t, detail_r)) {
        return false;
    }
    const size_t n = (size_t)tw * th;
    for (size_t i = 0; i < n; i++) {
        sum += t->px[i];
    }
    double mean = sum / n, e = 0;
    for (size_t i = 0; i < n; i++) {
        t->px[i] -= (float)mean;
        e += (double)t->px[i] * t->px[i];
    }
    if (e <= 1e-9 * (mean * mean * n + 1)) {
        return false;
    }
    float k = (float)(1 / sqrt(e));
    for (size_t i = 0; i < n; i++) {
        t->px[i] *= k;
    }
    return true;
}

// W: the detail (local_norm) of the shrunk webcam image; it must fit in FM_N. best[PS_CANDS] must start with ncc = -1. Returns -1 when out of memory.
static int patch_search(const cm_img_t *picam, const cm_img_t *W, double raw_w, double raw_h, const double *tilts,
                        int ntilts, ps_cand_t *best)
{
    const size_t n2 = (size_t)FM_N * FM_N;
    const int sw = W->w + 1;
    float *wr = CM_ALLOC(n2 * 4), *wi = CM_ALLOC(n2 * 4), *tr = CM_ALLOC(n2 * 4), *ti = CM_ALLOC(n2 * 4);
    double *s1 = CM_ALLOC((size_t)sw * (W->h + 1) * sizeof(double)), *s2 = CM_ALLOC((size_t)sw * (W->h + 1) * sizeof(double));
    cm_img_t t = {0}, ps = {0};
    int rc = -1, ps_k = 0;
    if (!wr || !wi || !tr || !ti || !s1 || !s2 || !cm_img_alloc(&t, FM_N, FM_N, 1, 0)) {
        goto done;
    }
    fft_init();
    double mean = 0, var = 0;
    for (int i = 0; i < W->w * W->h; i++) {
        mean += W->px[i];
    }
    mean /= (double)W->w * W->h;
    memset(wr, 0, n2 * 4);
    memset(wi, 0, n2 * 4);
    for (int i = 0; i < sw; i++) {
        s1[i] = s2[i] = 0;
    }
    for (int j = 0; j < W->h; j++) {   // running sums, for the brightness and contrast under the patch
        double a = 0, b = 0;
        s1[(size_t)(j + 1) * sw] = s2[(size_t)(j + 1) * sw] = 0;
        for (int i = 0; i < W->w; i++) {
            double v = W->px[(size_t)j * W->w + i] - mean;
            wr[(size_t)j * FM_N + i] = (float)v;
            a += v;
            b += v * v;
            s1[(size_t)(j + 1) * sw + i + 1] = s1[(size_t)j * sw + i + 1] + a;
            s2[(size_t)(j + 1) * sw + i + 1] = s2[(size_t)j * sw + i + 1] + b;
        }
        var += b;
    }
    var /= (double)W->w * W->h;
    fft2(wr, wi, false);
    for (double full = PS_SCALE_MAX; full >= PS_SCALE_MIN; full /= PS_SCALE_STEP) {
        const double scale = full / W->scale;
        int k = (int)(1 / (scale * picam->scale) + 0.3);   // picam pixels per patch pixel
        k = k < 1 ? 1 : k;
        if (k != ps_k) {
            cm_img_free(&ps);
            if (!box_down(picam, k, &ps)) {
                goto done;
            }
            ps_k = k;
        }
        for (int a = 0; a < ntilts; a++) {
            const double tilt = tilts[a] * M_PI / 180, ct = cos(tilt), st = fabs(sin(tilt));
            for (int q = 0; q < 4; q++) {
                // Largest upright rectangle inside the tilted picam frame.
                double hw = scale * (q & 1 ? raw_h : raw_w) / 2, hh = scale * (q & 1 ? raw_w : raw_h) / 2;
                int tw = (int)(2 * (hw * ct - hh * st) / (ct * ct - st * st)) - 1;
                int th = (int)(2 * (hh * ct - hw * st) / (ct * ct - st * st)) - 1;
                if (tw < PS_MIN_SIDE || th < PS_MIN_SIDE || tw > W->w || th > W->h) {
                    continue;
                }
                const double rot = q * M_PI / 2 + tilt;
                memset(tr, 0, n2 * 4);
                memset(ti, 0, n2 * 4);
                bool ok[2];
                for (int m = 0; m < 2; m++) {   // plain and mirrored share one complex transform
                    ok[m] = ps_draw(&ps, (raw_w - 1) / 2, (raw_h - 1) / 2, rot, scale, m, tw, th,
                                    (int)lround(DETAIL_PX / W->scale), &t);
                    for (int j = 0; j < th && ok[m]; j++) {
                        memcpy((m ? ti : tr) + (size_t)j * FM_N, t.px + (size_t)j * tw, tw * 4);
                    }
                }
                if (!ok[0] && !ok[1]) {
                    continue;
                }
                fft2(tr, ti, false);
                for (size_t i = 0; i < n2; i++) {
                    float re = wr[i] * tr[i] + wi[i] * ti[i], im = wi[i] * tr[i] - wr[i] * ti[i];
                    tr[i] = re;
                    ti[i] = im;
                }
                fft2(tr, ti, true);
                const double np = (double)tw * th;
                ps_cand_t c[2] = {{.ncc = -1}, {.ncc = -1, .mirror = 1}};
                for (int y = 0; y + th <= W->h; y++) {
                    const double *u1 = s1 + (size_t)y * sw, *d1 = s1 + (size_t)(y + th) * sw;
                    const double *u2 = s2 + (size_t)y * sw, *d2 = s2 + (size_t)(y + th) * sw;
                    for (int x = 0; x + tw <= W->w; x++) {
                        double m1 = d1[x + tw] - d1[x] - u1[x + tw] + u1[x];
                        double v = d2[x + tw] - d2[x] - u2[x + tw] + u2[x] - m1 * m1 / np;
                        if (v < 0.02 * var * np) {
                            continue;   // blank here
                        }
                        double is = 1 / sqrt(v);
                        for (int m = 0; m < 2; m++) {
                            const size_t o = (size_t)y * FM_N + x;
                            double n = (m ? -ti[o] : tr[o]) * is;
                            if (ok[m] && n > c[m].ncc) {
                                c[m].ncc = n;
                                c[m].x = x + (tw - 1) / 2.0;
                                c[m].y = y + (th - 1) / 2.0;
                            }
                        }
                    }
                }
                for (int m = 0; m < 2; m++) {
                    c[m].rot = rot;
                    c[m].scale = scale;
                    c[m].weight = match_weight(c[m].ncc, np);
                    if (c[m].ncc > 0) {
                        ps_keep(best, &c[m]);
                    }
                }
                CM_YIELD();
            }
        }
    }
    rc = 0;
done:
    free(wr);
    free(wi);
    free(tr);
    free(ti);
    free(s1);
    free(s2);
    cm_img_free(&t);
    cm_img_free(&ps);
    return rc;
}

static double warp_scale(const cm_warp_t *w)
{
    return sqrt(fabs(w->col[1] * w->row[2] - w->col[2] * w->row[1])) / w->norm;
}

#define WARP_MAX_STRETCH 1.35   // one direction against the other, anywhere on the picture
#define WARP_MAX_ZOOM 1.6       // largest against smallest scale on the picture

// Two cameras next to each other see the same scene in nearly the same shape. A map that squashes,
// folds or fans out the picture fits something else.
static bool warp_plausible(const cm_warp_t *w, double raw_w, double raw_h)
{
    const int nb = w->degree >= 2 ? 6 : 3;
    double smin = 1e30, smax = 0, sign = 0;
    for (int k = 0; k < 9; k++) {
        const double x = (k % 3) * raw_w / 2, y = (k / 3) * raw_h / 2;
        const double xn = (x - w->cx) / w->norm, yn = (y - w->cy) / w->norm;
        const double dx[CM_BASIS] = {0, 1, 0, 2 * xn, yn, 0}, dy[CM_BASIS] = {0, 0, 1, 0, xn, 2 * yn};
        double a = 0, b = 0, c = 0, d = 0;
        for (int i = 0; i < nb; i++) {
            a += w->col[i] * dx[i];
            b += w->col[i] * dy[i];
            c += w->row[i] * dx[i];
            d += w->row[i] * dy[i];
        }
        // Singular values p + q and |p - q| of the slopes [a b; c d].
        const double p = hypot(a + d, c - b) / 2, q = hypot(a - d, c + b) / 2, det = a * d - b * c;
        const double lo = fabs(p - q), hi = p + q;
        if (lo <= 0 || hi > WARP_MAX_STRETCH * lo || det * sign < 0) {
            return false;
        }
        sign = det;
        smin = fmin(smin, sqrt(lo * hi));
        smax = fmax(smax, sqrt(lo * hi));
    }
    return smax < WARP_MAX_ZOOM * smin;
}

// Webcam pixels the matched part of the picture covers.
static double matched_area(const cm_warp_t *w, double raw_w, double raw_h, double overlap)
{
    const double s = warp_scale(w);
    return overlap * raw_w * raw_h * s * s;
}

// Picam pixels to average so that one is about as big as a webcam image pixel under the map;
// at least kmin.
static int match_down(const cm_img_t *picam, const cm_warp_t *w, double webcam_px, int kmin)
{
    int k = (int)(webcam_px / (warp_scale(w) * picam->scale) + 0.3);
    int kmax = (picam->w < picam->h ? picam->w : picam->h) / 16;
    k = k > kmax ? kmax : k;
    return k < kmin ? kmin : k;
}

// Refines an affine map (degree 1), or a quadratic one from there, on the detail of the two images.
// T, I: the images; Td, Id: their detail. Brightness reaches further than detail when the start is
// rough but can lead astray, so an affine map is tried with and without it first. Returns the match
// of the detail.
static double refine_detail(cm_warp_t *w, const cm_img_t *T, const cm_img_t *I, const cm_img_t *Td, const cm_img_t *Id,
                            int degree, int step, double *overlap)
{
    if (degree >= 2) {
        return gn_refine(w, Td, Id, 2, 20, step, overlap);
    }
    cm_warp_t b = *w;
    double ov;
    gn_refine(&b, T, I, 1, 25, step, &ov);
    const double nb = gn_refine(&b, Td, Id, 1, 25, step, &ov), na = gn_refine(w, Td, Id, 1, 25, step, overlap);
    if (nb > na) {
        *w = b;
        *overlap = ov;
        return nb;
    }
    return na;
}

// The picam image at about the webcam image's resolution under the map, and its detail.
static bool matched_images(const cm_img_t *picam, const cm_warp_t *w, double webcam_px, int kmin, cm_img_t *p, cm_img_t *pd)
{
    if (!box_down(picam, match_down(picam, w, webcam_px, kmin), p) || !blur121(p) || !img_copy(p, pd)) {
        return false;
    }
    int r = (int)lround(DETAIL_PX / (warp_scale(w) * p->scale));
    return local_norm(pd, r < 2 ? 2 : r);
}

// Finds *w with the patch search. ws: the shrunk webcam image, wd: its detail. Returns the match of
// the detail, -1 if none.
static double patch_start(const cm_img_t *picam, const cm_img_t *ws, const cm_img_t *wd, double raw_w, double raw_h, cm_warp_t *w)
{
    static const double square[] = {0}, tilted[] = {-PS_TILT_DEG, PS_TILT_DEG};
    ps_cand_t cand[PS_CANDS];
    for (int i = 0; i < PS_CANDS; i++) {
        cand[i] = (ps_cand_t){.ncc = -1};
    }
    double best = -1, best_weight = 0, best_area = 0;
    for (int pass = 0; pass < 2 && (best < DETAIL_GOOD || best_area < FM_SURE_AREA * ws->w * ws->h * ws->scale * ws->scale); pass++) {
        if (patch_search(picam, wd, raw_w, raw_h, pass ? tilted : square, pass ? 2 : 1, cand) != 0) {
            return -1;
        }
        for (int i = 0; i < PS_CANDS; i++) {
            if (cand[i].ncc <= 0) {
                continue;
            }
            cm_warp_t t = {.degree = 1, .cx = raw_w / 2, .cy = raw_h / 2, .norm = raw_w / 2};
            double k = cand[i].scale * ws->scale * t.norm, c = k * cos(cand[i].rot), s = k * sin(cand[i].rot);
            t.col[0] = ws->scale * cand[i].x + ws->offset;
            t.row[0] = ws->scale * cand[i].y + ws->offset;
            t.col[1] = cand[i].mirror ? -c : c;
            t.row[1] = cand[i].mirror ? -s : s;
            t.col[2] = -s;
            t.row[2] = c;
            cm_img_t p = {0}, pd = {0};
            double ov = 0, ncc = -2;
            if (matched_images(picam, &t, ws->scale, 1, &p, &pd)) {
                ncc = refine_detail(&t, &p, ws, &pd, wd, 1, 1, &ov);
            }
            cm_img_free(&p);
            cm_img_free(&pd);
            if (ncc < -1) {
                return -1;
            }
            const double area = matched_area(&t, raw_w, raw_h, ov), weight = match_weight(ncc, area);
            if (weight > best_weight && ov > 0.5 && warp_plausible(&t, raw_w, raw_h)) {
                best_weight = weight;
                best_area = area;
                best = ncc;
                *w = t;
            }
            CM_YIELD();
        }
    }
    return best;
}

// Last stage of a registration: affine, then quadratic, on finer images. ws, wd: the shrunk webcam
// image and its detail. Fills in out; detail is 0 if the map cannot be one between two cameras.
static bool refine_fine(const cm_img_t *picam, const cm_img_t *webcam, const cm_img_t *ws, const cm_img_t *wd,
                        double raw_w, double raw_h, int kp, int kw, cm_reg_result_t *out)
{
    cm_warp_t *w = &out->warp;
    cm_img_t pm = {0}, pd = {0}, wm = {0}, wmd = {0}, qs = {0}, qd = {0};
    kw = kw / 2 > 0 ? kw / 2 : 1;
    bool ok = box_down(webcam, kw, &wm) && blur121(&wm) && img_copy(&wm, &wmd) &&
              local_norm(&wmd, (int)lround(DETAIL_PX / wm.scale)) &&
              matched_images(picam, w, webcam->scale * kw, kp / 2 > 0 ? kp / 2 : 1, &pm, &pd);
    if (ok) {
        int step = (pm.w * pm.h > 60000) ? 2 : 1;
        double ov = 0;
        const double d1 = refine_detail(w, &pm, &wm, &pd, &wmd, 1, step, &ov);
        bool plausible = warp_plausible(w, raw_w, raw_h);
        cm_warp_t kept = *w;
        // A quadratic always fits a little better, by bending to things at other distances, and then
        // goes astray outside the matched part. So it has to explain half of what was left over.
        const double d2 = refine_detail(w, &pm, &wm, &pd, &wmd, 2, step, &ov);
        if (warp_plausible(w, raw_w, raw_h) && (!plausible || 1 - d2 * d2 < 0.5 * (1 - d1 * d1))) {
            plausible = true;
            kept = *w;
        }
        *w = kept;
        // Where the plain pictures agree this closely, they place the map more exactly than the detail.
        if (gn_refine(w, &pm, &wm, w->degree, 0, step, &ov) >= FM_SURE_NCC) {
            gn_refine(w, &pm, &wm, 2, 20, step, &ov);
            if (warp_plausible(w, raw_w, raw_h)) {
                plausible = true;
            } else {
                *w = kept;
            }
        }
        // How well it matches: the plain pictures, and the detail at the coarser size of the search.
        out->ncc = gn_refine(w, &pm, &wm, w->degree, 0, step, &ov);
        out->overlap = ov;
        ok = matched_images(picam, w, ws->scale, 1, &qs, &qd);
        out->detail = ok && plausible ? gn_refine(w, &qd, wd, w->degree, 0, 1, &ov) : 0;
        double j00 = w->col[1] / w->norm, j01 = w->col[2] / w->norm, j10 = w->row[1] / w->norm, j11 = w->row[2] / w->norm;
        out->mirrored = j00 * j11 - j01 * j10 < 0;
        out->scale = warp_scale(w);
        out->rotation_deg = (out->mirrored ? atan2(-j10, -j00) : atan2(j10, j00)) * 180 / M_PI;
    }
    if (!ok) {
        set_err(out->error, sizeof(out->error), "out of memory");
    }
    cm_img_free(&pm);
    cm_img_free(&pd);
    cm_img_free(&wm);
    cm_img_free(&wmd);
    cm_img_free(&qs);
    cm_img_free(&qd);
    return ok;
}

// False, with the reason in out->error, if the match could be chance.
static bool believable(cm_reg_result_t *out, double raw_w, double raw_h)
{
    if (out->ncc >= 0.3 && out->detail >= DETAIL_MIN &&
        match_weight(out->detail, matched_area(&out->warp, raw_w, raw_h, out->overlap)) >= WEIGHT_MIN) {
        return true;
    }
    snprintf(out->error, sizeof(out->error), "no sure match of the two snapshots (%.2f, detail %.2f); use a well lit, detailed scene",
             out->ncc, out->detail);
    return false;
}

static int register_search(const cm_img_t *picam, const cm_img_t *webcam, double raw_w, double raw_h, cm_reg_result_t *out)
{
    cm_img_t ps = {0}, ws = {0}, wd = {0};
    int rc = -1;
    int kp = (int)ceil(fmax(picam->w, picam->h) / (double)FM_N);
    int kw = (int)ceil(fmax(webcam->w, webcam->h) / (double)FM_N);
    if (!box_down(picam, kp, &ps) || !box_down(webcam, kw, &ws) || !blur121(&ps) || !blur121(&ws) ||
        !img_copy(&ws, &wd) || !local_norm(&wd, (int)lround(DETAIL_PX / ws.scale))) {
        set_err(out->error, sizeof(out->error), "out of memory");
        goto done;
    }
    affine_t A;
    double ncc0 = -2, ov = 0;
    bool mirrored = false;
    if (fm_search(&ps, &ws, &A, &ncc0, &mirrored, out->error, sizeof(out->error)) != 0) {
        goto done;
    }
    cm_warp_t *w = &out->warp;
    if (ncc0 >= 0.15) {
        // Small-image affine -> raw picam to full webcam, in normalised coordinates.
        w->degree = 1;
        w->cx = raw_w / 2;
        w->cy = raw_h / 2;
        w->norm = raw_w / 2;
        for (int r = 0; r < 2; r++) {
            double *dst = r ? w->row : w->col;
            double k = ws.scale / ps.scale;
            dst[0] = k * (A.m[r][0] * (w->cx - ps.offset) + A.m[r][1] * (w->cy - ps.offset)) + ws.scale * A.m[r][2] + ws.offset;
            dst[1] = k * A.m[r][0] * w->norm;
            dst[2] = k * A.m[r][1] * w->norm;
        }
        gn_refine(w, &ps, &ws, 1, 30, 1, &ov);
        if (!refine_fine(picam, webcam, &ws, &wd, raw_w, raw_h, kp, kw, out)) {
            goto done;
        }
    }
    // Unless that match is beyond doubt, look for a better one: a small false match can come close
    // to the score of the right one.
    const double area = matched_area(&out->warp, raw_w, raw_h, out->overlap);
    if (out->ncc < FM_SURE_NCC || out->detail < DETAIL_MIN || area < FM_SURE_AREA * webcam->w * webcam->h) {
        cm_reg_result_t *alt = calloc(1, sizeof(*alt));
        if (alt && patch_start(picam, &ws, &wd, raw_w, raw_h, &alt->warp) > 0 &&
            refine_fine(picam, webcam, &ws, &wd, raw_w, raw_h, kp, kw, alt) &&
            match_weight(alt->detail, matched_area(&alt->warp, raw_w, raw_h, alt->overlap)) > match_weight(out->detail, area)) {
            out->warp = alt->warp;
            out->ncc = alt->ncc;
            out->detail = alt->detail;
            out->overlap = alt->overlap;
            out->scale = alt->scale;
            out->rotation_deg = alt->rotation_deg;
            out->mirrored = alt->mirrored;
        }
        free(alt);
    }
    if (!believable(out, raw_w, raw_h)) {
        goto done;
    }
    rc = 0;
done:
    cm_img_free(&ps);
    cm_img_free(&ws);
    cm_img_free(&wd);
    return rc;
}

static int register_near(const cm_img_t *picam, const cm_img_t *webcam, double raw_w, double raw_h, cm_reg_result_t *out)
{
    int kp = (int)ceil(fmax(picam->w, picam->h) / (double)FM_N);
    int kw = (int)ceil(fmax(webcam->w, webcam->h) / (double)FM_N);
    cm_img_t ws = {0}, wd = {0};
    bool ok = box_down(webcam, kw, &ws) && blur121(&ws) && img_copy(&ws, &wd) &&
              local_norm(&wd, (int)lround(DETAIL_PX / ws.scale));
    if (!ok) {
        set_err(out->error, sizeof(out->error), "out of memory");
    }
    ok = ok && refine_fine(picam, webcam, &ws, &wd, raw_w, raw_h, kp, kw, out);
    cm_img_free(&ws);
    cm_img_free(&wd);
    if (!ok) {
        return -1;
    }
    return believable(out, raw_w, raw_h) ? 0 : -1;
}

// ---- Lit part of the frame ----

#define LIT_BLOCK 10          // picam image pixels per block side
#define LIT_MIN 0.04          // smallest usable share of the frame
#define LIT_SMALL 0.15        // below this share, chance matches are likelier: ask for a better one
#define LIT_SMALL_NCC 0.8
#define LIT_GOOD_NCC 0.8      // good enough not to try again with more of the picture

// Cuts out the largest rectangle of the picam image that is lit. Dark blocks count as unlit only
// when they reach the edge of the frame through other dark blocks, so dark things in the middle
// of the scene stay in. level: what counts as dark, relative to the bright parts. *x0, *y0: its corner in image pixels.
static bool lit_part(const cm_img_t *P, float level, cm_img_t *cut, int *x0, int *y0)
{
    const int w = P->w / LIT_BLOCK, h = P->h / LIT_BLOCK;
    float *m = CM_ALLOC((size_t)w * h * 4), *sorted = CM_ALLOC((size_t)w * h * 4);
    int *stack = CM_ALLOC((size_t)w * h * sizeof(int)), *run = calloc(w ? w : 1, sizeof(int));
    bool *dark = calloc((size_t)w * h + 1, 1);
    bool ok = false;
    *x0 = *y0 = 0;
    if (!m || !sorted || !stack || !run || !dark) {
        goto done;
    }
    for (int j = 0; j < h; j++) {
        for (int i = 0; i < w; i++) {
            float s = 0;
            for (int y = 0; y < LIT_BLOCK; y++) {
                const float *p = P->px + (size_t)(j * LIT_BLOCK + y) * P->w + i * LIT_BLOCK;
                for (int x = 0; x < LIT_BLOCK; x++) {
                    s += p[x];
                }
            }
            m[j * w + i] = sorted[j * w + i] = s;
        }
    }
    qsort(sorted, (size_t)w * h, sizeof(float), cmp_float);
    level *= sorted[(size_t)w * h * 95 / 100];
    int n = 0;
    for (int j = 0; j < h; j++) {
        for (int i = 0; i < w; i++) {
            if ((i == 0 || j == 0 || i == w - 1 || j == h - 1) && m[j * w + i] < level) {
                dark[j * w + i] = true;
                stack[n++] = j * w + i;
            }
        }
    }
    while (n) {
        int o = stack[--n], i = o % w, j = o / w;
        const int nb[4] = {i > 0 ? o - 1 : -1, i < w - 1 ? o + 1 : -1, j > 0 ? o - w : -1, j < h - 1 ? o + w : -1};
        for (int k = 0; k < 4; k++) {
            if (nb[k] >= 0 && !dark[nb[k]] && m[nb[k]] < level) {
                dark[nb[k]] = true;
                stack[n++] = nb[k];
            }
        }
    }
    // Largest rectangle without a dark block: for each bottom row, widen from every column.
    int best = 0, bx = 0, by = 0, bw = 0, bh = 0;
    for (int j = 0; j < h; j++) {
        for (int i = 0; i < w; i++) {
            run[i] = dark[j * w + i] ? 0 : run[i] + 1;
        }
        for (int i = 0; i < w; i++) {
            int top = run[i];
            for (int e = i; e < w && top > 0; e++) {
                top = run[e] < top ? run[e] : top;
                if (top * (e - i + 1) > best) {
                    best = top * (e - i + 1);
                    bx = i;
                    by = j - top + 1;
                    bw = e - i + 1;
                    bh = top;
                }
            }
        }
    }
    if (best > 0.97 * w * h) {   // all of it, down to the last pixel
        ok = img_copy(P, cut);
        goto done;
    }
    // The blocks along the edge may be half lit: leave one out on each side that is not the frame's.
    int l = bx > 0, r = bx + bw < w, t = by > 0, b = by + bh < h;
    bx += l;
    by += t;
    bw -= l + r;
    bh -= t + b;
    if (bw < 4 || bh < 4) {
        bw = bh = 0;
    }
    *x0 = bx * LIT_BLOCK;
    *y0 = by * LIT_BLOCK;
    ok = cm_img_alloc(cut, bw * LIT_BLOCK, bh * LIT_BLOCK, P->scale, P->offset) || bw == 0;
    for (int j = 0; j < cut->h && ok; j++) {
        memcpy(cut->px + (size_t)j * cut->w, P->px + (size_t)(j + *y0) * P->w + *x0, cut->w * sizeof(float));
    }
done:
    free(m);
    free(sorted);
    free(stack);
    free(run);
    free(dark);
    return ok;
}

// Registers the lit part of the picam image and moves the map to whole-frame coordinates.
static int register_part(const cm_img_t *picam, const cm_img_t *webcam, const cm_warp_t *start, float level,
                         cm_reg_result_t *out)
{
    memset(out, 0, sizeof(*out));
    cm_img_t cut = {0};
    int x0, y0, rc = -1;
    if (!lit_part(picam, level, &cut, &x0, &y0)) {
        set_err(out->error, sizeof(out->error), "out of memory");
        cm_img_free(&cut);
        return -1;
    }
    out->lit = (double)cut.w * cut.h / ((double)picam->w * picam->h);
    out->x0 = x0 * picam->scale;
    out->y0 = y0 * picam->scale;
    out->x1 = out->x0 + cut.w * picam->scale;
    out->y1 = out->y0 + cut.h * picam->scale;
    if (out->lit < LIT_MIN) {
        snprintf(out->error, sizeof(out->error), "only %.0f%% of the camera picture is lit; add light and check the lenses",
                 out->lit * 100);
    } else if (start) {
        out->warp = *start;
        out->warp.cx -= out->x0;
        out->warp.cy -= out->y0;
        rc = register_near(&cut, webcam, cut.w * picam->scale, cut.h * picam->scale, out);
    } else {
        rc = register_search(&cut, webcam, cut.w * picam->scale, cut.h * picam->scale, out);
    }
    if (rc == 0 && out->lit < LIT_SMALL && out->ncc < LIT_SMALL_NCC) {
        snprintf(out->error, sizeof(out->error), "only %.0f%% of the camera picture is lit, too little to trust the match (%.2f)",
                 out->lit * 100, out->ncc);
        rc = -1;
    }
    out->warp.cx += out->x0;
    out->warp.cy += out->y0;
    cm_img_free(&cut);
    return rc;
}

static int register_lit(const cm_img_t *picam, const cm_img_t *webcam, const cm_warp_t *start, cm_reg_result_t *out)
{
    // Half as bright leaves out the soft edge of the lenses' picture, whose falling light spoils the
    // match. Should that not match well, the dark part may have been the scene: keep more of it.
    int rc = register_part(picam, webcam, start, 0.5f, out);
    if (rc == 0 && out->ncc >= LIT_GOOD_NCC) {
        return 0;
    }
    cm_reg_result_t *more = calloc(1, sizeof(*more));
    if (more) {
        const int rc2 = register_part(picam, webcam, start, 0.1f, more);
        // Should both fail, report on the one that had more to go on.
        if (rc2 == 0 ? rc != 0 || more->detail > out->detail : rc != 0 && more->lit > out->lit) {
            *out = *more;
            rc = rc2;
        }
    }
    free(more);
    return rc;
}

int cm_register(const cm_img_t *picam, const cm_img_t *webcam, double raw_w, double raw_h, cm_reg_result_t *out)
{
    return register_lit(picam, webcam, NULL, out);
}

int cm_register_from(const cm_img_t *picam, const cm_img_t *webcam, const cm_warp_t *start, cm_reg_result_t *out)
{
    return register_lit(picam, webcam, start, out);
}

// ---- Camera orientation ----

// An orientation as a matrix on pixel positions measured from the frame centre: M = T F, where F
// flips and T swaps x and y.
static void orient_matrix(cm_orient_t o, int m[2][2])
{
    int fx = o.hflip ? -1 : 1, fy = o.vflip ? -1 : 1;
    m[0][0] = o.transpose ? 0 : fx;
    m[0][1] = o.transpose ? fy : 0;
    m[1][0] = o.transpose ? fx : 0;
    m[1][1] = o.transpose ? 0 : fy;
}

int cm_orient_code(cm_orient_t o)
{
    return (o.hflip ? 1 : 0) | (o.vflip ? 2 : 0) | (o.transpose ? 4 : 0);
}

cm_orient_t cm_orient_from_code(int code)
{
    return (cm_orient_t){.hflip = code & 1, .vflip = code & 2, .transpose = code & 4};
}

void cm_orient_turns(cm_orient_t o, int *quarter_turns, bool *mirrored)
{
    int m[2][2];
    orient_matrix(o, m);
    *mirrored = m[0][0] * m[1][1] - m[0][1] * m[1][0] < 0;
    int c = *mirrored ? -m[0][0] : m[0][0], s = *mirrored ? -m[1][0] : m[1][0];
    *quarter_turns = c == 1 ? 0 : s == 1 ? 1 : c == -1 ? 2 : 3;
}

cm_orient_t cm_orient_correct(cm_orient_t now, double rotation_deg, bool mirrored, double *residual_deg)
{
    int q = (int)lround(rotation_deg / 90);
    *residual_deg = rotation_deg - 90 * q;
    q &= 3;
    int c = q == 0 ? 1 : q == 2 ? -1 : 0, s = q == 1 ? 1 : q == 3 ? -1 : 0, f = mirrored ? -1 : 1;
    const int turn[2][2] = {{c * f, -s}, {s * f, c}};   // mirror, then turn clockwise (y runs down)
    int m[2][2], n[2][2];
    orient_matrix(now, m);
    for (int i = 0; i < 2; i++) {
        for (int j = 0; j < 2; j++) {
            n[i][j] = turn[i][0] * m[0][j] + turn[i][1] * m[1][j];
        }
    }
    cm_orient_t o = {.transpose = n[0][0] == 0};
    o.hflip = (o.transpose ? n[1][0] : n[0][0]) < 0;
    o.vflip = (o.transpose ? n[0][1] : n[1][1]) < 0;
    return o;
}

void cm_warp_reorient(const cm_warp_t *w, double raw_w, double raw_h, cm_orient_t from, cm_orient_t to, cm_warp_t *out)
{
    int a[2][2], b[2][2];
    orient_matrix(from, a);
    orient_matrix(to, b);
    bool swap = from.transpose != to.transpose;
    double nw = swap ? raw_h : raw_w, nh = swap ? raw_w : raw_h;
    // Old position = old centre + a b^-1 (new position - new centre); b^-1 is its transpose.
    double back[2][2];
    for (int i = 0; i < 2; i++) {
        for (int j = 0; j < 2; j++) {
            back[i][j] = a[i][0] * b[j][0] + a[i][1] * b[j][1];
        }
    }
    *out = (cm_warp_t){.degree = 1, .cx = nw / 2, .cy = nh / 2, .norm = nw / 2};
    double v[3][2];   // the map at the new cx,cy and a little to the right of and below it
    const double h = 8;
    for (int k = 0; k < 3; k++) {
        double dx = out->cx + (k == 1 ? h : 0) - (nw - 1) / 2, dy = out->cy + (k == 2 ? h : 0) - (nh - 1) / 2;
        cm_warp_apply(w, (raw_w - 1) / 2 + back[0][0] * dx + back[0][1] * dy,
                      (raw_h - 1) / 2 + back[1][0] * dx + back[1][1] * dy, &v[k][0], &v[k][1]);
    }
    out->col[0] = v[0][0];
    out->row[0] = v[0][1];
    for (int k = 1; k < 3; k++) {
        out->col[k] = (v[k][0] - v[0][0]) / h * out->norm;
        out->row[k] = (v[k][1] - v[0][1]) / h * out->norm;
    }
}

// ---- Angled telescope arm ----

// The camera's tilt on the webcam image, from where the map sends an upright line in the matched part
// (x0,y0,x1,y1). Not from a level one: seen from the side, those lean by themselves, while upright
// ones stay upright.
static double warp_tilt(const cm_warp_t *w, const double m[4])
{
    const double mx = (m[0] + m[2]) / 2, my = (m[1] + m[3]) / 2;
    double col, row, col2, row2;
    cm_warp_apply(w, mx, my - 50, &col, &row);
    cm_warp_apply(w, mx, my + 50, &col2, &row2);
    return atan2(col - col2, row2 - row);
}

// Where the camera looks through raw pixel offset (dx, dy) from its middle, as slopes from the
// telescope's axis: small tilt taken out, then turned by the arm angle (ca, sa: its cosine and
// sine, signed by side). False if that is too far to the side.
static bool arm_slope(double dx, double dy, double ct, double st, double ca, double sa, double lens_px, double *p, double *q)
{
    const double u = (ct * dx - st * dy) / lens_px, v = (st * dx + ct * dy) / lens_px, z = ca + u * sa;
    if (z < 0.2) {
        return false;
    }
    *p = (u * ca - sa) / z;
    *q = v / z;
    return true;
}

// The camera's picture, seen from along the telescope, is an affine copy of the webcam's (both look
// the same way). Fits that over the matched part: webcam col = bc[0] + bc[1] p + bc[2] q for slopes
// p, q, and row likewise with br. The slit is at p = 0.
static bool arm_affine(const cm_warp_t *w, const double m[4], double raw_w, double raw_h, double webcam_w, double webcam_h,
                       double ct, double st, double ca, double sa, double lens_px, double bc[3], double br[3])
{
    const double cx = (raw_w - 1) / 2, cy = (raw_h - 1) / 2;
    double H[9] = {0}, H2[9];
    int n = 0;
    memset(bc, 0, 3 * sizeof(double));
    memset(br, 0, 3 * sizeof(double));
    for (int j = 0; j <= 16; j++) {
        for (int i = 0; i <= 16; i++) {
            double x = m[0] + i / 16.0 * (m[2] - 1 - m[0]), y = m[1] + j / 16.0 * (m[3] - 1 - m[1]);
            double col, row, p[3] = {1};
            cm_warp_apply(w, x, y, &col, &row);
            if (col < 0 || row < 0 || col > webcam_w - 1 || row > webcam_h - 1 ||
                !arm_slope(x - cx, y - cy, ct, st, ca, sa, lens_px, &p[1], &p[2])) {
                continue;
            }
            for (int k = 0; k < 3; k++) {
                for (int l = 0; l < 3; l++) {
                    H[3 * k + l] += p[k] * p[l];
                }
                bc[k] += p[k] * col;
                br[k] += p[k] * row;
            }
            n++;
        }
    }
    memcpy(H2, H, sizeof(H));
    return n >= 30 && solve(H, bc, 3) && solve(H2, br, 3);
}

// Grating in: the slit's centre wavelength is on the camera axis, and raw row y sees the slit at
// height (y - cy) / cos(tilt).
static void arm_line_from_affine(const double bc[3], const double br[3], double ct, double lens_px, cm_arm_line_t *out)
{
    out->col[0] = bc[0];
    out->row[0] = br[0];
    out->col[1] = bc[2] / (ct * lens_px);
    out->row[1] = br[2] / (ct * lens_px);
}

int cm_arm_line(const cm_reg_result_t *reg, double raw_w, double raw_h, double webcam_w, double webcam_h, double arm_deg,
                double lens_px, cm_arm_line_t *out)
{
    memset(out, 0, sizeof(*out));
    const double cx = (raw_w - 1) / 2, cy = (raw_h - 1) / 2, m[4] = {reg->x0, reg->y0, reg->x1, reg->y1};
    const double t = warp_tilt(&reg->warp, m), ct = cos(t), st = sin(t);
    double col, row;
    cm_warp_apply(&reg->warp, cx, cy, &col, &row);
    double best = fabs(col - webcam_w / 2);   // no arm angle: the slit is at the frame centre
    out->cy = cy;
    for (int side = -1; side <= 1 && arm_deg > 0; side += 2) {
        const double a = arm_deg * M_PI / 180;
        double bc[3], br[3];
        if (!arm_affine(&reg->warp, m, raw_w, raw_h, webcam_w, webcam_h, ct, st, cos(a), side * sin(a), lens_px, bc, br)) {
            return -1;
        }
        if (fabs(bc[0] - webcam_w / 2) < best) {
            best = fabs(bc[0] - webcam_w / 2);
            out->side = side;
            arm_line_from_affine(bc, br, ct, lens_px, out);
        }
    }
    return 0;
}

// ---- Lenses and grating ----

int cm_registration_relens(cm_warp_t *warp, double matched[4], cm_arm_line_t *arm, double *scale, double raw_w,
                           double raw_h, double webcam_w, double webcam_h, double pixel_mm, const cm_optics_t *from,
                           const cm_optics_t *to)
{
    const double a0 = arm->side ? from->arm_deg * M_PI / 180 : 0, a = arm->side ? to->arm_deg * M_PI / 180 : 0;
    const double ca = cos(a), sa = arm->side * sin(a);
    const double t = warp_tilt(warp, matched), ct = cos(t), st = sin(t);
    const double lens_px = to->camera / pixel_mm;
    double bc[3], br[3];
    if (!arm_affine(warp, matched, raw_w, raw_h, webcam_w, webcam_h, ct, st, cos(a0), arm->side * sin(a0),
                    from->camera / pixel_mm, bc, br)) {
        return -1;
    }
    // A slope after the collimator is a point on the slit's plane (times the collimator's focal
    // length), and that a slope in the scene (over the objective's).
    const double k = (to->collimator / to->objective) / (from->collimator / from->objective);
    for (int i = 1; i < 3; i++) {
        bc[i] *= k;
        br[i] *= k;
    }
    // Back to a quadratic map, over the whole frame.
    cm_warp_t w = {.degree = 2, .cx = (raw_w - 1) / 2, .cy = (raw_h - 1) / 2, .norm = raw_w / 2};
    double H[36] = {0}, H2[36];
    for (int j = 0; j <= 16; j++) {
        for (int i = 0; i <= 16; i++) {
            const double dx = (i / 16.0 - 0.5) * (raw_w - 1), dy = (j / 16.0 - 0.5) * (raw_h - 1);
            const double x = dx / w.norm, y = dy / w.norm, phi[6] = {1, x, y, x * x, x * y, y * y};
            double p, q;
            if (!arm_slope(dx, dy, ct, st, ca, sa, lens_px, &p, &q)) {
                return -1;
            }
            for (int r = 0; r < 6; r++) {
                for (int c = 0; c < 6; c++) {
                    H[6 * r + c] += phi[r] * phi[c];
                }
                w.col[r] += phi[r] * (bc[0] + bc[1] * p + bc[2] * q);
                w.row[r] += phi[r] * (br[0] + br[1] * p + br[2] * q);
            }
        }
    }
    memcpy(H2, H, sizeof(H));
    if (!solve(H, w.col, 6) || !solve(H2, w.row, 6)) {
        return -1;
    }
    *warp = w;
    matched[0] = matched[1] = 0;
    matched[2] = raw_w;
    matched[3] = raw_h;
    *scale *= k * from->camera / to->camera;
    if (arm->side) {
        arm->cy = w.cy;
        arm_line_from_affine(bc, br, ct, lens_px, arm);
    }
    return 0;
}

static double sind(double deg)
{
    return sin(deg * M_PI / 180);
}

double cm_grating_nm(const cm_optics_t *o, double dx_mm)
{
    const double out = (o->tilt_deg + o->arm_deg) * M_PI / 180 + atan(dx_mm / o->camera);
    return 1e6 / o->lines_per_mm * (sin(out) - sind(o->tilt_deg));
}

static bool same_grating(const cm_optics_t *a, const cm_optics_t *b)
{
    return a->lines_per_mm == b->lines_per_mm && a->tilt_deg == b->tilt_deg && a->arm_deg == b->arm_deg;
}

// ---- Slit ----

static float median(float *v, int n)
{
    qsort(v, n, sizeof(float), cmp_float);
    return n ? v[n / 2] : 0;
}

// Weighted line fit x = a + b * (y - cy), dropping outliers. Returns points kept.
static int fit_line(const double *ys, const double *xs, int n, double cy, double tol, double *a, double *b)
{
    bool *use = calloc(n, sizeof(bool));
    if (!use) {
        return 0;
    }
    for (int i = 0; i < n; i++) {
        use[i] = true;
    }
    int kept = n;
    for (int pass = 0; pass < 3; pass++) {
        double s = 0, sy = 0, sx = 0, syy = 0, sxy = 0;
        for (int i = 0; i < n; i++) {
            if (use[i]) {
                double y = ys[i] - cy;
                s++;
                sy += y;
                sx += xs[i];
                syy += y * y;
                sxy += y * xs[i];
            }
        }
        double d = s * syy - sy * sy;
        *b = fabs(d) > 1e-9 ? (s * sxy - sy * sx) / d : 0;
        *a = s > 0 ? (sx - *b * sy) / s : 0;
        kept = 0;
        for (int i = 0; i < n; i++) {
            use[i] = fabs(xs[i] - (*a + *b * (ys[i] - cy))) <= tol;
            kept += use[i];
        }
        if (kept < 3) {
            break;
        }
    }
    free(use);
    return kept;
}

int cm_find_slit(const cm_img_t *P, double cy, double *x_at_cy, double *dxdy, double *contrast, char *error,
                 int error_len)
{
    const int block = 16;
    int nblk = P->h / block;
    float *prof = malloc(P->w * sizeof(float)), *tmp = malloc(P->w * sizeof(float));
    double *ys = malloc(nblk * sizeof(double)), *xs = malloc(nblk * sizeof(double));
    int rc = -1, n = 0;
    double csum = 0;
    if (!prof || !tmp || !ys || !xs || nblk < 4) {
        set_err(error, error_len, nblk < 4 ? "image too small" : "out of memory");
        goto done;
    }
    for (int b = 0; b < nblk; b++) {
        for (int i = 0; i < P->w; i++) {
            float s = 0;
            for (int j = b * block; j < (b + 1) * block; j++) {
                s += P->px[(size_t)j * P->w + i];
            }
            prof[i] = s / block;
        }
        for (int pass = 0; pass < 2; pass++) {
            for (int i = 0; i < P->w; i++) {
                tmp[i] = 0.25f * (prof[i > 0 ? i - 1 : 0] + 2 * prof[i] + prof[i < P->w - 1 ? i + 1 : P->w - 1]);
            }
            memcpy(prof, tmp, P->w * sizeof(float));
        }
        int bi = 0;
        for (int i = 1; i < P->w; i++) {
            if (prof[i] > prof[bi]) {
                bi = i;
            }
        }
        float peak = prof[bi];
        float med = median(tmp, P->w);   // tmp holds a copy of prof
        float c = (peak - med) / (fabsf(med) + 1e-3f);
        if (peak - med <= 0 || c < 0.3f) {
            continue;
        }
        double sw = 0, sx = 0;
        for (int i = bi - 4; i <= bi + 4; i++) {
            if (i >= 0 && i < P->w && prof[i] > med) {
                double wgt = prof[i] - med;
                sw += wgt;
                sx += wgt * i;
            }
        }
        ys[n] = P->scale * (b * block + (block - 1) / 2.0) + P->offset;
        xs[n] = P->scale * (sx / sw) + P->offset;
        csum += c;
        n++;
    }
    if (n < 4) {
        set_err(error, error_len, "no slit line found; put the slit in, take the grating out, light it evenly");
        goto done;
    }
    double a, b;
    if (fit_line(ys, xs, n, cy, 3.0 * P->scale, &a, &b) < 4) {
        set_err(error, error_len, "slit line is not straight; check the image");
        goto done;
    }
    *x_at_cy = a;
    *dxdy = b;
    *contrast = csum / n;
    rc = 0;
done:
    free(prof);
    free(tmp);
    free(ys);
    free(xs);
    return rc;
}

#define SWEEP_MIN_SNR 8        // peak of the light through the slit over its noise
#define SWEEP_MIN_MATCH 0.4    // a lamp that saturates the webcam looks wider there, which lowers it
#define SWEEP_RIVAL 0.8        // another place this close to the best: no telling which

int cm_slit_from_sweep(const uint8_t *web, int gw, int gh, int nf, const float *sig, int row_lo, int row_hi, int col_lo,
                       int col_hi, double *col, double *match, char *error, int errlen)
{
    int rc = -1;
    float *t = CM_ALLOC((size_t)(nf > 0 ? nf : 1) * sizeof(float)), *best = calloc(gw, sizeof(float));
    float *best_r = calloc(gw, sizeof(float));
    float light[256];
    row_lo = row_lo < 0 ? 0 : row_lo;
    row_hi = row_hi > gh ? gh : row_hi;
    col_lo = col_lo < 0 ? 0 : col_lo;
    col_hi = col_hi > gw ? gw : col_hi;
    *match = 0;
    if (!t || !best || !best_r) {
        set_err(error, errlen, "out of memory");
        goto done;
    }
    if (nf < 20) {
        set_err(error, errlen, "the sweep is too short");
        goto done;
    }
    if (row_lo >= row_hi || col_lo >= col_hi) {
        set_err(error, errlen, "the slit line is outside the webcam picture");
        goto done;
    }
    memcpy(t, sig, nf * sizeof(float));
    const float base = median(t, nf);
    float top = -FLT_MAX;
    for (int i = 0; i < nf; i++) {
        t[i] = i ? fabsf(sig[i] - sig[i - 1]) : 0;
        top = sig[i] > top ? sig[i] : top;
    }
    top -= base;
    if (top <= 0 || top < SWEEP_MIN_SNR * median(t, nf)) {
        set_err(error, errlen, "too little of the lamp's light came through the slit");
        goto done;
    }
    // The square root brings the lamp's soft edges closer to how the webcam shows them.
    double mt = 0, vt = 0;
    for (int i = 0; i < nf; i++) {
        t[i] = sqrtf(sig[i] > base ? (sig[i] - base) / top : 0);
        mt += t[i];
    }
    mt /= nf;
    for (int i = 0; i < nf; i++) {
        t[i] -= (float)mt;
        vt += (double)t[i] * t[i];
    }
    // While the lamp is on the slit, everything else in view is at some place too, and that place also
    // brightens in step. The lamp is told apart by being the brightest: the fourth power sets what
    // saturates the webcam well above a white wall.
    for (int i = 0; i < 256; i++) {
        light[i] = powf(i / 255.0f, 4);
    }
    int bx = col_lo, by = row_lo;
    for (int x = col_lo; x < col_hi; x++) {
        for (int y = row_lo; y < row_hi; y++) {
            const uint8_t *p = web + (size_t)y * gw + x;
            float s = 0, ss = 0, st = 0;
            for (int i = 0; i < nf; i++, p += (size_t)gw * gh) {
                const float v = light[*p];
                s += v;
                ss += v * v;
                st += t[i] * v;
            }
            const float rise = st / (float)vt;   // how much it brightens with the light through the slit
            if (rise > best[x]) {
                const float v = ss - s * s / nf;
                best[x] = rise;
                best_r[x] = v > 1e-6f ? st / sqrtf(v * (float)vt) : 0;
                if (rise > best[bx]) {
                    bx = x;
                    by = y;
                }
            }
        }
    }
    *match = best_r[bx];
    if (best[bx] <= 0 || best_r[bx] < SWEEP_MIN_MATCH) {
        set_err(error, errlen, "nothing in the webcam picture brightened in step with the light through the slit");
        goto done;
    }
    // The lamp covers the slit's place for a while, so the match has a flat top: take its middle.
    const float edge = 0.9f * best[bx];
    int x0 = bx, x1 = bx;
    while (x0 > col_lo && best[x0 - 1] >= edge) {
        x0--;
    }
    while (x1 < col_hi - 1 && best[x1 + 1] >= edge) {
        x1++;
    }
    if (x0 == col_lo || x1 == col_hi - 1) {
        set_err(error, errlen, "the best place is at the edge of where the slit can be");
        goto done;
    }
    // Only if the lamp went right across that place is its middle the middle.
    const uint8_t *p = web + (size_t)by * gw + bx;
    float hi = 0;
    for (int i = 0; i < nf; i++) {
        hi = fmaxf(hi, light[p[(size_t)i * gw * gh]]);
    }
    if (light[p[0]] > 0.5f * hi || light[p[(size_t)(nf - 1) * gw * gh]] > 0.5f * hi || sig[0] - base > 0.5f * top ||
        sig[nf - 1] - base > 0.5f * top) {
        set_err(error, errlen, "the sweep did not go right past the lamp");
        goto done;
    }
    if (x1 - x0 > gw / 5) {
        set_err(error, errlen, "the lamp looks too wide on the webcam");
        goto done;
    }
    const int away = gw / 16;
    for (int x = col_lo; x < col_hi; x++) {
        if ((x < x0 - away || x > x1 + away) && best[x] > SWEEP_RIVAL * best[bx]) {
            set_err(error, errlen, "something else as bright as the lamp is in view");
            goto done;
        }
    }
    double sw = 0, sx = 0;
    for (int x = x0; x <= x1; x++) {
        const double w = best[x] - edge + 0.01 * best[bx];
        sw += w;
        sx += w * x;
    }
    *col = sx / sw;
    rc = 0;
done:
    free(t);
    free(best);
    free(best_r);
    return rc;
}

// ---- Smile ----

// Smoothed central difference, zero mean: emphasises absorption lines and edges.
static void prep_spectrum(const float *s, int n, float *out)
{
    float mean = 0;
    for (int k = 0; k < n; k++) {
        float l2 = s[k >= 2 ? k - 2 : 0], l1 = s[k >= 1 ? k - 1 : 0];
        float r1 = s[k + 1 < n ? k + 1 : n - 1], r2 = s[k + 2 < n ? k + 2 : n - 1];
        // derivative of [1 2 1] smoothing: (r2 + 2 r1 - 2 l1 - l2) / 8
        out[k] = (r2 + 2 * r1 - 2 * l1 - l2) * 0.125f;
        mean += out[k];
    }
    mean /= n;
    for (int k = 0; k < n; k++) {
        out[k] -= mean;
    }
}

// Shift tau (sub-samples) maximising sum a[k + tau] r[k]. Returns the peak NCC, or -1.
static float match_shift(const float *a, const float *r, int n, int maxs, double *tau)
{
    int lo = maxs + 2, hi = n - maxs - 2;
    if (hi - lo < 16) {
        return -1;
    }
    double rr = 0;
    for (int k = lo; k < hi; k++) {
        rr += (double)r[k] * r[k];
    }
    float best = -2;
    int bt = 0;
    float ncc[2 * 64 + 1];
    for (int t = -maxs; t <= maxs; t++) {
        double ar = 0, aa = 0;
        for (int k = lo; k < hi; k++) {
            ar += (double)a[k + t] * r[k];
            aa += (double)a[k + t] * a[k + t];
        }
        float v = (aa > 0 && rr > 0) ? (float)(ar / sqrt(aa * rr)) : -1;
        ncc[t + maxs] = v;
        if (v > best) {
            best = v;
            bt = t;
        }
    }
    if (bt == -maxs || bt == maxs) {
        return -1;   // peak at the edge of the search: shift larger than allowed
    }
    *tau = bt + parabola(ncc[bt + maxs - 1], ncc[bt + maxs], ncc[bt + maxs + 1]);
    return best;
}

double cm_smile_shift(const cm_smile_t *s, double y)
{
    double t = (y - s->yc) / s->ys, v = 0;
    for (int k = s->degree; k >= 0; k--) {
        v = v * t + s->c[k];
    }
    return v;
}

// Weighted polynomial fit of v against t; robust to outliers through out->block_weight.
static bool poly_fit(const double *t, const double *v, const double *wt, int n, int deg, double *c)
{
    double A[(CM_SMILE_MAX_DEGREE + 1) * (CM_SMILE_MAX_DEGREE + 1)] = {0}, b[CM_SMILE_MAX_DEGREE + 1] = {0};
    int m = deg + 1;
    for (int i = 0; i < n; i++) {
        if (wt[i] <= 0) {
            continue;
        }
        double p[CM_SMILE_MAX_DEGREE + 1];
        p[0] = 1;
        for (int k = 1; k < m; k++) {
            p[k] = p[k - 1] * t[i];
        }
        for (int r = 0; r < m; r++) {
            b[r] += wt[i] * p[r] * v[i];
            for (int q = 0; q < m; q++) {
                A[r * m + q] += wt[i] * p[r] * p[q];
            }
        }
    }
    if (!solve(A, b, m)) {
        return false;
    }
    memcpy(c, b, m * sizeof(double));
    return true;
}

int cm_smile_measure(const uint16_t *raw, int stride, int ncols, int nrows, int x_first, int y_first, int block_rows,
                     int max_shift_px, int degree, cm_smile_t *out)
{
    memset(out, 0, sizeof(*out));
    if ((x_first | y_first) & 1 || degree < 0 || degree > CM_SMILE_MAX_DEGREE || ncols < 64) {
        set_err(out->error, sizeof(out->error), "bad smile arguments");
        return -1;
    }
    if (block_rows < 2) {
        block_rows = 2;
    }
    block_rows = (block_rows + 1) & ~1;
    while (nrows / block_rows > CM_SMILE_MAX_BLOCKS) {
        block_rows += 2;
    }
    int nb = nrows / block_rows;
    if (nb < degree + 4) {
        set_err(out->error, sizeof(out->error), "window has too few rows");
        return -1;
    }
    int K = ncols / 2, maxs = (max_shift_px + 1) / 2;
    if (maxs > 64) {
        maxs = 64;
    }
    if (maxs < 2) {
        maxs = 2;
    }
    float *ref = calloc(4 * K, sizeof(float)), *blk = calloc(4 * K, sizeof(float));
    float *pa = malloc(K * sizeof(float)), *pr = malloc(4 * K * sizeof(float));
    double *t = malloc(nb * sizeof(double)), *v = malloc(nb * sizeof(double)), *wt = malloc(nb * sizeof(double));
    float *res = malloc(nb * sizeof(float));
    int rc = -1;
    if (!ref || !blk || !pa || !pr || !t || !v || !wt || !res) {
        set_err(out->error, sizeof(out->error), "out of memory");
        goto done;
    }
    // Reference: the three blocks around the centre. ref[(p*2+q)*K + k] = row parity p, column parity q.
    int rb0 = nb / 2 - 1 < 0 ? 0 : nb / 2 - 1, rb1 = nb / 2 + 2 > nb ? nb : nb / 2 + 2;
    int r0 = rb0 * block_rows, r1 = rb1 * block_rows;
    for (int r = r0; r < r1; r++) {
        int p = r & 1;
        const uint16_t *row = raw + (size_t)r * stride;
        for (int k = 0; k < K; k++) {
            ref[(p * 2 + 0) * K + k] += row[2 * k];
            ref[(p * 2 + 1) * K + k] += row[2 * k + 1];
        }
    }
    for (int i = 0; i < 4; i++) {
        prep_spectrum(ref + i * K, K, pr + i * K);
    }
    out->y_ref = y_first + (r0 + r1 - 1) / 2.0;
    out->yc = y_first + (nrows - 1) / 2.0;
    out->ys = nrows / 2.0;
    out->nblocks = nb;
    for (int b = 0; b < nb; b++) {
        memset(blk, 0, 4 * K * sizeof(float));
        for (int r = b * block_rows; r < (b + 1) * block_rows; r++) {
            int p = r & 1;
            const uint16_t *row = raw + (size_t)r * stride;
            for (int k = 0; k < K; k++) {
                blk[(p * 2 + 0) * K + k] += row[2 * k];
                blk[(p * 2 + 1) * K + k] += row[2 * k + 1];
            }
        }
        double sw = 0, st = 0;
        for (int i = 0; i < 4; i++) {
            prep_spectrum(blk + i * K, K, pa);
            double tau;
            float c = match_shift(pa, pr + i * K, K, maxs, &tau);
            if (c > 0.3f) {
                sw += c;
                st += c * tau;
            }
        }
        out->block_y[b] = (float)(y_first + b * block_rows + (block_rows - 1) / 2.0);
        out->block_shift[b] = sw > 0 ? (float)(2 * st / sw) : 0;
        out->block_weight[b] = (float)(sw / 4);
        t[b] = (out->block_y[b] - out->yc) / out->ys;
        v[b] = out->block_shift[b];
        wt[b] = sw > 0 ? sw / 4 : 0;
    }
    out->degree = degree;
    int used = 0;
    for (int pass = 0; pass < 4; pass++) {
        if (!poly_fit(t, v, wt, nb, degree, out->c)) {
            set_err(out->error, sizeof(out->error), "no spectral features to match; use a brighter broadband source");
            goto done;
        }
        // Drop points far from the fit (median absolute deviation).
        int m = 0;
        for (int b = 0; b < nb; b++) {
            if (wt[b] > 0) {
                res[m++] = (float)fabs(v[b] - cm_smile_shift(out, out->block_y[b]));
            }
        }
        if (m < degree + 3) {
            break;
        }
        float tol = fmaxf(4 * 1.4826f * median(res, m), 0.15f);
        used = 0;
        for (int b = 0; b < nb; b++) {
            if (out->block_weight[b] > 0 && fabs(v[b] - cm_smile_shift(out, out->block_y[b])) <= tol) {
                wt[b] = out->block_weight[b];
                used++;
            } else {
                wt[b] = 0;
            }
        }
    }
    if (used < degree + 3) {
        set_err(out->error, sizeof(out->error), "too few rows matched; use a brighter broadband source (daylight is best)");
        goto done;
    }
    poly_fit(t, v, wt, nb, degree, out->c);
    out->c[0] -= cm_smile_shift(out, out->y_ref);   // the reference rows keep their wavelengths
    // The rms is against the fit before the reference offset was taken out.
    out->nused = used;
    double off = 0, ss = 0;
    for (int b = 0; b < nb; b++) {
        if (wt[b] > 0) {
            off += v[b] - cm_smile_shift(out, out->block_y[b]);
        } else {
            out->block_weight[b] = 0;
        }
    }
    off /= used;
    for (int b = 0; b < nb; b++) {
        if (wt[b] > 0) {
            double r = v[b] - cm_smile_shift(out, out->block_y[b]) - off;
            ss += r * r;
        }
    }
    out->rms_px = sqrt(ss / used);
    for (int r = 0; r < nrows; r += 2) {
        out->max_abs_px = fmax(out->max_abs_px, fabs(cm_smile_shift(out, y_first + r)));
    }
    rc = 0;
done:
    free(ref);
    free(blk);
    free(pa);
    free(pr);
    free(t);
    free(v);
    free(wt);
    free(res);
    return rc;
}

// How strongly the grating curves the slit's image: light at a small angle g out of its plane is bent
// by g^2 / 2 times this more (grating equation, middle of the frame).
static double smile_strength(const cm_optics_t *o)
{
    return (sind(o->tilt_deg + o->arm_deg) - sind(o->tilt_deg)) / cos((o->tilt_deg + o->arm_deg) * M_PI / 180);
}

void cm_smile_relens(cm_smile_t *s, double raw_h, const cm_optics_t *from, const cm_optics_t *to)
{
    // Same shift in angle at the same angle: the whole curve is scaled about the middle row.
    const double k = to->camera / from->camera, cy = (raw_h - 1) / 2;
    double kc = k;
    if (!same_grating(from, to) && from->arm_deg > 0 && to->arm_deg > 0) {
        kc *= smile_strength(to) / smile_strength(from);
    }
    s->yc = cy + (s->yc - cy) * k;
    s->y_ref = cy + (s->y_ref - cy) * k;
    s->ys *= k;
    for (int i = 0; i <= s->degree; i++) {
        s->c[i] *= kc;
    }
    s->rms_px *= kc;
    s->max_abs_px *= kc;
}

// ---- Wavelength (fluorescent lamp) ----

// Lines of a fluorescent lamp in the 400-700 nm range (air wavelengths, nm). The mercury lines
// are exact. The rare-earth phosphor lines (Tb3+ green, Eu3+ red in Y2O3:Eu) are narrow groups
// whose peak is known to a few tenths of a nm. Lines with the same group number are close enough
// to blend into one peak when the spectral resolution is coarse.
typedef struct {
    double nm, sigma;         // wavelength and its uncertainty
    float strength;           // rough relative height in a tri-phosphor lamp (blend weights)
    int group;
    bool hg;
    bool anchor;              // strong enough in every lamp to start the match from
    const char *name;
} wl_ref_t;

static const wl_ref_t WL_REF[] = {
    {404.656, 0.05, 0.5f, 0, true, true, "Hg 404.7"},
    {435.833, 0.05, 1.0f, 0, true, true, "Hg 435.8"},
    {487.7, 0.4, 0.5f, 0, false, true, "Tb 487.7"},
    {542.4, 0.4, 0.7f, 1, false, true, "Tb 542.4"},
    {546.074, 0.05, 1.0f, 1, true, true, "Hg 546.1"},
    {576.960, 0.05, 0.4f, 2, true, true, "Hg 577.0"},
    {579.066, 0.05, 0.45f, 2, true, true, "Hg 579.1"},
    {611.6, 0.4, 1.0f, 0, false, true, "Eu 611.6"},
    // Past the visible lines, where the camera sees that far: they hold the red end of the fit.
    // Used only once the lines above have been matched. Argon is the lamp's filling; the last one
    // is the 435.833 nm line again, in the grating's second order.
    {709.0, 1.0, 0.3f, 0, false, false, "Eu 709"},
    {763.511, 0.2, 0.1f, 0, false, false, "Ar 763.5"},
    {811.531, 0.4, 0.1f, 0, false, false, "Ar 811.5"},
    {842.3, 0.5, 0.1f, 0, false, false, "Ar 842.5"},
    {871.666, 0.1, 0.1f, 0, false, false, "Hg 435.8 (2nd order)"},
};
// Weaker features a lamp also shows (nm). Not used in the fit, only to tell that a peak belongs there.
static const float WL_ALSO[] = {407.8f, 450.f, 491.f, 587.f, 593.f, 599.f, 631.f, 650.f, 662.f, 687.f, 695.f,
                                750.4f, 772.4f, 794.8f, 801.5f, 826.5f, 852.1f, 866.8f, 912.3f};
#define WL_NREF ((int)(sizeof(WL_REF) / sizeof(WL_REF[0])))
#define WL_MIN_SCORE 10.0f      // row pair score that means emission lines
#define WL_HYP_PEAKS 12         // strongest peaks tried as anchors
#define WL_MEAS_NM 0.15         // assumed error of a measured line centre
#define WL_MAX_OFF_NM 200       // how far off the starting guess may be, mid strip
#define WL_MIN_SCORE_FIT 0.8   // rough match, to be worth trying in full
#define WL_MAX_STRAY 0.2       // share of the peaks (by root height) a finished fit may leave unexplained
#define WL_MIN_LEAD 0.5         // lead of the best finished fit over any other that puts the lines elsewhere
#ifndef WL_MIN_FIT_SCORE
#define WL_MIN_FIT_SCORE 2.3    // a finished fit: see wl_refine
#endif
#ifndef WL_DISP_COST
#define WL_DISP_COST 9          // off a finished fit's score for a dispersion the optics do not give: 0.9 for 10%
#endif
#define WL_CANDS 6              // places tried in full
#define WL_CAND_RANGE 1.2       // and how far their rough score may be behind the best

// A reference line as used in a fit: one line, or a blended pair.
typedef struct {
    double nm, sigma;
    bool hg;                  // exact enough to count as a mercury line
    bool hg_blend;            // a mercury line that could not be split from its neighbour
    char name[24];
} wl_line_t;

int cm_wl_relens(cm_wl_t *w, double raw_w, const cm_optics_t *from, const cm_optics_t *to)
{
    const double k = to->camera / from->camera, cx = (raw_w - 1) / 2;
    if (!same_grating(from, to) && from->arm_deg > 0 && to->arm_deg > 0) {
        // Each column's angle after the old grating, from its wavelength; what the new one sends there.
        const double turn = (to->tilt_deg + to->arm_deg - from->tilt_deg - from->arm_deg) * M_PI / 180;
        const int nb = (w->degree > 2 ? w->degree : 2) + 1;
        double H[(CM_WL_MAX_DEGREE + 1) * (CM_WL_MAX_DEGREE + 1)] = {0}, b[CM_WL_MAX_DEGREE + 1] = {0};
        for (int i = -8; i <= 8; i++) {
            const double x = i / 8.0;
            const double s = cm_wl_nm(w, w->xc + x * w->xs) * 1e-6 * from->lines_per_mm + sind(from->tilt_deg);
            if (!(fabs(s) < 1)) {
                return -1;
            }
            const double nm = 1e6 / to->lines_per_mm * (sin(asin(s) + turn) - sind(to->tilt_deg));
            double phi[CM_WL_MAX_DEGREE + 1] = {1};
            for (int r = 1; r < nb; r++) {
                phi[r] = phi[r - 1] * x;
            }
            for (int r = 0; r < nb; r++) {
                for (int c = 0; c < nb; c++) {
                    H[nb * r + c] += phi[r] * phi[c];
                }
                b[r] += phi[r] * nm;
            }
        }
        if (!solve(H, b, nb)) {
            return -1;
        }
        w->degree = nb - 1;
        memcpy(w->c, b, sizeof(b));
        w->nm_per_px = w->c[1] / w->xs;
        w->fwhm_nm *= from->lines_per_mm / to->lines_per_mm;
    }
    w->xc = cx + (w->xc - cx) * k;
    w->xs *= k;
    w->nm_per_px /= k;
    w->fwhm_nm *= from->collimator / to->collimator;   // the slit's width as an angle
    return 0;
}

static void wl_single(int i, wl_line_t *l)
{
    l->nm = WL_REF[i].nm;
    l->sigma = WL_REF[i].sigma;
    l->hg = WL_REF[i].hg;
    l->hg_blend = false;
    snprintf(l->name, sizeof(l->name), "%s", WL_REF[i].name);
}

// The members of a group blended into one line at their strength-weighted mean.
static void wl_blend(int group, wl_line_t *l)
{
    double sw = 0, snm = 0, lo = 1e9, hi = 0, sig = 0;
    int first = -1, last = -1;
    for (int i = 0; i < WL_NREF; i++) {
        if (WL_REF[i].group != group) {
            continue;
        }
        sw += WL_REF[i].strength;
        snm += WL_REF[i].strength * WL_REF[i].nm;
        lo = fmin(lo, WL_REF[i].nm);
        hi = fmax(hi, WL_REF[i].nm);
        sig = fmax(sig, WL_REF[i].sigma);
        first = first < 0 ? i : first;
        last = i;
    }
    l->nm = snm / sw;
    // The blend's peak depends on the lamp's line ratio and on the colour response.
    l->sigma = sig + (hi - lo) / 4;
    l->hg = false;   // not exact, even for two mercury lines
    l->hg_blend = true;   // both groups have one
    snprintf(l->name, sizeof(l->name), "%s + %s", WL_REF[first].name, WL_REF[last].name);
}

double cm_wl_nm(const cm_wl_t *w, double x)
{
    double t = (x - w->xc) / w->xs, v = 0;
    for (int k = w->degree; k >= 0; k--) {
        v = v * t + w->c[k];
    }
    return v;
}

// Off the strip: the nearest pixel of the same colour (cfa 2) or the nearest pixel (cfa 1).
static inline int same_colour_clamp(int i, int n, int cfa)
{
    if (cfa == 1) {
        return i < 0 ? 0 : i >= n ? n - 1 : i;
    }
    return i < 0 ? (i & 1) : i >= n ? n - 2 + (i & 1) : i;
}

int cm_wl_frame_spectrum(const uint16_t *raw, int stride, int ncols, int nrows, int x_first, int y_first,
                         const cm_smile_t *smile, int cfa, int black, int sat, float *work, float *spec, float *score,
                         int *saturated)
{
    cfa = cfa == 1 ? 1 : 2;
    *score = 0;
    *saturated = 0;
    if (ncols > 0) {
        memset(spec, 0, ncols * sizeof(float));
    }
    int np = nrows / 2;
    if ((x_first | y_first | ncols) & 1 || ncols < 32 || np < 1) {
        return 0;
    }
    float *w = work ? work : CM_ALLOC((size_t)np * ncols * sizeof(float));
    float *ps = malloc(np * sizeof(float));
    if (!w || !ps) {
        if (!work) {
            free(w);
        }
        free(ps);
        return 0;
    }
    for (int p = 0; p < np; p++) {
        float *o = w + (size_t)p * ncols;
        bool satd = false;
        for (int rr = 0; rr < 2 && !satd; rr++) {
            int r = 2 * p + rr;
            const uint16_t *row = raw + (size_t)r * stride;
            for (int c = 0; c < ncols; c++) {
                if (row[c] >= sat) {
                    satd = true;
                    break;
                }
            }
            if (satd) {
                break;
            }
            // Same resampling as the scan: out[c] = (1 - f) raw[c + p*n] + f raw[c + p*n + p], with
            // p the colour filter period (whole Bayer cells keep each pixel on its own colour).
            int n = 0;
            float f = 0;
            if (smile) {
                double steps = cm_smile_shift(smile, y_first + r) / cfa;
                n = (int)floor(steps);
                f = (float)(steps - n);
            }
            for (int c = 0; c < ncols; c++) {
                int i = same_colour_clamp(c + cfa * n, ncols, cfa), j = same_colour_clamp(c + cfa * n + cfa, ncols, cfa);
                float v = (1.0f - f) * row[i] + f * row[j] - black;
                o[c] = rr ? o[c] + v : v;
            }
        }
        if (satd) {
            ps[p] = -1;
            (*saturated)++;
            continue;
        }
        // Peak score: height above the same-colour pixels 6 columns either side, in units of
        // the rough shot noise. Absorption lines and smooth spectra score low.
        float best = 0;
        for (int c = 8; c < ncols - 8; c++) {
            float h = o[c] - 0.5f * (o[c - 6] + o[c + 6]);
            if (h > 0) {
                float z = h / sqrtf(fmaxf(o[c], 0) + 64.0f);
                best = z > best ? z : best;
            }
        }
        ps[p] = best;
        *score = best > *score ? best : *score;
    }
    int used = 0;
    if (*score >= WL_MIN_SCORE) {
        float thr = 0.5f * *score;
        for (int p = 0; p < np; p++) {
            if (ps[p] >= thr) {
                const float *o = w + (size_t)p * ncols;
                for (int c = 0; c < ncols; c++) {
                    spec[c] += o[c];
                }
                used++;
            }
        }
    }
    if (!work) {
        free(w);
    }
    free(ps);
    return used;
}

int cm_wl_combine(const float *specs, const float *scores, int nframes, int ncols, float *out)
{
    memset(out, 0, ncols * sizeof(float));
    float best = 0;
    for (int f = 0; f < nframes; f++) {
        best = scores[f] > best ? scores[f] : best;
    }
    if (best < WL_MIN_SCORE) {
        return 0;
    }
    int used = 0;
    for (int f = 0; f < nframes; f++) {
        if (scores[f] >= 0.5f * best) {
            const float *s = specs + (size_t)f * ncols;
            for (int c = 0; c < ncols; c++) {
                out[c] += s[c];
            }
            used++;
        }
    }
    return used;
}

// Background under the lines: SNIP clipping, run on each colour (column parity) on its own.
static void wl_background(const float *in, int n, float *out, float *tmp)
{
    const int half = n / 2, iters = 10;   // up to 20 columns either side
    for (int q = 0; q < 2; q++) {
        for (int k = 0; k < half; k++) {
            out[2 * k + q] = in[2 * k + q];
        }
        for (int p = 1; p <= iters; p++) {
            for (int k = 0; k < half; k++) {
                float v = out[2 * k + q];
                if (k - p >= 0 && k + p < half) {
                    float a = 0.5f * (out[2 * (k - p) + q] + out[2 * (k + p) + q]);
                    v = a < v ? a : v;
                }
                tmp[k] = v;
            }
            for (int k = 0; k < half; k++) {
                out[2 * k + q] = tmp[k];
            }
        }
    }
}

// A Gaussian line with its own height on even and odd columns (the two Bayer colours of a row).
// b: the local background left under it on each colour (used only while fitting).
typedef struct {
    double mu, sig, a[2], b[2];
    bool ok;
} wl_gauss_t;

static void wl_gauss_add(const wl_gauss_t *g, int n, float *m, float sign)
{
    if (!g->ok) {
        return;
    }
    int lo = (int)floor(g->mu - 6 * g->sig), hi = (int)ceil(g->mu + 6 * g->sig);
    lo = lo < 0 ? 0 : lo;
    hi = hi > n - 1 ? n - 1 : hi;
    for (int c = lo; c <= hi; c++) {
        double d = (c - g->mu) / g->sig;
        m[c] += sign * (float)(g->a[c & 1] * exp(-0.5 * d * d));
    }
}

static double wl_gauss_sse(const float *y, int lo, int hi, const wl_gauss_t *g)
{
    double s = 0;
    for (int c = lo; c <= hi; c++) {
        double d = (c - g->mu) / g->sig, e = y[c] - g->a[c & 1] * exp(-0.5 * d * d) - g->b[c & 1];
        s += e * e;
    }
    return s;
}

// Levenberg-Marquardt fit of one line plus a flat background on each colour to y (the spectrum
// with the other lines taken out).
static void wl_gauss_fit(const float *y, int n, wl_gauss_t *g, double mu0)
{
    enum { NP = 6 };   // a0 a1 b0 b1 mu sig
    g->b[0] = g->b[1] = 0;
    for (int round = 0; round < 2; round++) {
        double hw = fmax(6.0, 3.5 * g->sig);
        int lo = (int)floor(g->mu - hw), hi = (int)ceil(g->mu + hw);
        lo = lo < 0 ? 0 : lo;
        hi = hi > n - 1 ? n - 1 : hi;
        if (hi - lo < 8) {
            g->ok = false;
            return;
        }
        double lambda = 1e-3, sse = wl_gauss_sse(y, lo, hi, g);
        for (int it = 0; it < 40; it++) {
            double A[NP * NP] = {0}, b[NP] = {0};
            for (int c = lo; c <= hi; c++) {
                int q = c & 1;
                double d = (c - g->mu) / g->sig, e = exp(-0.5 * d * d), amp = g->a[q];
                double J[NP] = {q ? 0 : e, q ? e : 0, q ? 0 : 1, q ? 1 : 0, amp * e * d / g->sig,
                                amp * e * d * d / g->sig};
                double r = y[c] - amp * e - g->b[q];
                for (int i = 0; i < NP; i++) {
                    b[i] += J[i] * r;
                    for (int k = 0; k < NP; k++) {
                        A[i * NP + k] += J[i] * J[k];
                    }
                }
            }
            bool improved = false, converged = false;
            for (int tries = 0; tries < 8 && !improved; tries++) {
                double M[NP * NP], s[NP];
                memcpy(M, A, sizeof(M));
                memcpy(s, b, sizeof(s));
                for (int i = 0; i < NP; i++) {
                    M[i * NP + i] = A[i * NP + i] * (1 + lambda) + 1e-9;
                }
                if (!solve(M, s, NP)) {
                    lambda *= 10;
                    continue;
                }
                wl_gauss_t t = *g;
                t.a[0] += s[0];
                t.a[1] += s[1];
                t.b[0] += s[2];
                t.b[1] += s[3];
                t.mu += fmax(-1.0, fmin(1.0, s[4]));
                t.sig = fmax(0.35, fmin(15.0, t.sig + fmax(-0.5 * t.sig, fmin(t.sig, s[5]))));
                double e2 = wl_gauss_sse(y, lo, hi, &t);
                if (e2 <= sse) {
                    converged = sse - e2 <= 1e-8 * sse;
                    *g = t;
                    sse = e2;
                    lambda = fmax(lambda / 3, 1e-6);
                    improved = true;
                } else {
                    lambda *= 4;
                }
            }
            if (!improved || converged) {
                break;
            }
        }
    }
    g->ok = g->a[0] + g->a[1] > 0 && fabs(g->mu - mu0) <= 4 && g->sig > 0.4 && g->sig < 12 && g->mu > 2 &&
            g->mu < n - 3;
}

// A detected line: what the caller sees, and the fitted model kept for taking it out.
typedef struct {
    cm_wl_peak_t p;
    wl_gauss_t g;
} wl_found_t;

static int cmp_found_desc(const void *a, const void *b)
{
    float x = ((const wl_found_t *)a)->p.height, y = ((const wl_found_t *)b)->p.height;
    return x > y ? -1 : x < y;
}

// Emission lines in spec. The background is removed colour by colour (r gets the result);
// candidates are the maxima of the two-colour sum, each then fitted with the others taken out.
// Peaks come back strongest first, x in strip columns. *noise: noise of a two-column sum.
static int wl_find_peaks(const float *spec, int n, wl_found_t *fd, int maxpk, float *r, float *noise)
{
    float *bg = malloc(n * sizeof(float)), *tmp = malloc(n * sizeof(float));
    float *t = malloc(n * sizeof(float)), *m = malloc(n * sizeof(float)), *d = malloc(n * sizeof(float));
    double *mu0 = calloc(maxpk, sizeof(double));
    int nc = 0, np = 0;
    *noise = 1;
    if (!bg || !tmp || !t || !m || !d || !mu0) {
        goto done;
    }
    wl_background(spec, n, bg, tmp);
    for (int c = 0; c < n; c++) {
        r[c] = spec[c] - bg[c];
    }
    for (int c = 0; c < n - 1; c++) {
        t[c] = r[c] + r[c + 1];
    }
    t[n - 1] = t[n - 2];
    int nd = 0;
    for (int c = 0; c + 2 < n - 1; c++) {
        d[nd++] = fabsf(t[c] - t[c + 2]);
    }
    float sigma = fmaxf(1.4826f * median(d, nd) / sqrtf(2.0f), 1e-3f);
    *noise = sigma;
    // Candidates: local maxima of t well above the noise (2 columns either side, so lines
    // 3 columns apart still come out as two).
    for (int c = 4; c < n - 6; c++) {
        bool top = t[c] > 6 * sigma;
        for (int k = 1; k <= 2 && top; k++) {
            top = t[c] > t[c - k] && t[c] >= t[c + k];
        }
        if (!top) {
            continue;
        }
        wl_found_t f = {.p = {.x = c + 0.5f + (float)parabola(t[c - 1], t[c], t[c + 1]), .height = t[c]}};
        if (nc < maxpk) {
            fd[nc++] = f;
        } else if (f.p.height > fd[maxpk - 1].p.height) {
            fd[maxpk - 1] = f;
        } else {
            continue;
        }
        qsort(fd, nc, sizeof(*fd), cmp_found_desc);
    }
    for (int k = 0; k < nc; k++) {
        double a = fd[k].p.height / 2;
        fd[k].g = (wl_gauss_t){.mu = fd[k].p.x, .sig = 1.5, .a = {a, a}, .ok = false};
        mu0[k] = fd[k].p.x;
    }
    // Strongest first, each with the lines fitted so far taken out; then twice more with all others out.
    for (int pass = 0; pass < 3; pass++) {
        for (int k = 0; k < nc; k++) {
            if (pass > 0 && !fd[k].g.ok) {
                continue;
            }
            memcpy(m, r, n * sizeof(float));
            for (int j = 0; j < nc; j++) {
                if (j != k && (pass > 0 || j < k)) {
                    wl_gauss_add(&fd[j].g, n, m, -1);
                }
            }
            fd[k].g.ok = true;
            wl_gauss_fit(m, n, &fd[k].g, mu0[k]);
        }
    }
    for (int k = 0; k < nc; k++) {
        const wl_gauss_t *g = &fd[k].g;
        if (!g->ok) {
            continue;
        }
        double h = g->a[0] + g->a[1];
        wl_found_t f = {.p = {.x = (float)g->mu, .height = (float)h, .fwhm_px = (float)(2.3548 * g->sig),
                              .snr = (float)(h / sigma), .line = -1},
                        .g = *g};
        if (f.p.snr < 6) {
            continue;
        }
        // Two candidates that settled on the same line: keep the stronger.
        bool dup = false;
        for (int j = 0; j < np; j++) {
            if (fabsf(fd[j].p.x - f.p.x) < 1.0f) {
                dup = true;
                if (f.p.height > fd[j].p.height) {
                    fd[j] = f;
                }
            }
        }
        if (!dup) {
            fd[np++] = f;   // np <= k: only entries already read are overwritten
        }
    }
    qsort(fd, np, sizeof(*fd), cmp_found_desc);
done:
    free(bg);
    free(tmp);
    free(t);
    free(m);
    free(d);
    free(mu0);
    return np;
}

// Least-squares heights of two lines (centres mu and mu + sep, common width sig) and a flat
// background, on each colour. Returns the residual; amp[member * 2 + parity].
static double wl_pair_ls(const float *y, int lo, int hi, double mu, double sep, double sig, double amp[4])
{
    // expf: this runs many thousand times, and the chip does only single precision in hardware.
    double A[2][9] = {{0}}, b[2][3] = {{0}};   // per parity: normal equations over (g0, g1, 1)
    for (int c = lo; c <= hi; c++) {
        double d0 = (c - mu) / sig, d1 = (c - mu - sep) / sig;
        double v[3] = {expf((float)(-0.5 * d0 * d0)), expf((float)(-0.5 * d1 * d1)), 1};
        int q = c & 1;
        for (int i = 0; i < 3; i++) {
            b[q][i] += v[i] * y[c];
            for (int k = 0; k < 3; k++) {
                A[q][i * 3 + k] += v[i] * v[k];
            }
        }
    }
    // Heights may not go negative (that would let the pair slide): if the full solve gives a
    // negative one, the better of the two single-line fits is used.
    double off[2];
    for (int q = 0; q < 2; q++) {
        double M[9], s[3];
        memcpy(M, A[q], sizeof(M));
        memcpy(s, b[q], sizeof(s));
        M[0] += 1e-9;
        M[4] += 1e-9;
        if (!solve(M, s, 3)) {
            s[0] = s[1] = s[2] = 0;
        }
        if (s[0] < 0 || s[1] < 0) {
            // y'y is the same for both, so compare the explained sum of squares s'b.
            double best = -DBL_MAX;
            for (int m = 0; m < 2; m++) {
                double N[4] = {A[q][m * 4] + 1e-9, A[q][m * 3 + 2], A[q][m * 3 + 2], A[q][8]};
                double t[2] = {b[q][m], b[q][2]};
                if (!solve(N, t, 2) || t[0] < 0) {
                    continue;
                }
                double expl = t[0] * b[q][m] + t[1] * b[q][2];
                if (expl > best) {
                    best = expl;
                    s[m] = t[0];
                    s[1 - m] = 0;
                    s[2] = t[1];
                }
            }
            if (best == -DBL_MAX) {
                s[0] = s[1] = 0;
                s[2] = A[q][8] > 0 ? b[q][2] / A[q][8] : 0;
            }
        }
        amp[0 * 2 + q] = s[0];
        amp[1 * 2 + q] = s[1];
        off[q] = s[2];
    }
    double sse = 0;
    for (int c = lo; c <= hi; c++) {
        double d0 = (c - mu) / sig, d1 = (c - mu - sep) / sig;
        int q = c & 1;
        double e = y[c] - amp[q] * expf((float)(-0.5 * d0 * d0)) - amp[2 + q] * expf((float)(-0.5 * d1 * d1)) - off[q];
        sse += e * e;
    }
    return sse;
}

// Fits a close pair of lines as one model: the first at mu, the second sep columns from it,
// with a common width near sig (from the single lines; focus varies it a little).
// Searches mu within +-3 columns of mu_guess.
static bool wl_pair_fit(const float *y, int n, double mu_guess, double sep, double sig, double *mu, double amp[4])
{
    double a = fmin(0, sep), b = fmax(0, sep);
    int lo = (int)floor(mu_guess + a - 3 - 4 * sig), hi = (int)ceil(mu_guess + b + 3 + 4 * sig);
    if (lo < 0 || hi > n - 1) {
        return false;
    }
    enum { STEPS = 60, WIDTHS = 7 };
    double sse[2 * STEPS + 1], best = DBL_MAX, bsig = sig;
    int bk = 0;
    for (int w = 0; w < WIDTHS; w++) {
        double sg = sig * (0.85 + 0.05 * w);   // 0.85 .. 1.15 times
        for (int k = -STEPS; k <= STEPS; k++) {
            double e = wl_pair_ls(y, lo, hi, mu_guess + 0.05 * k, sep, sg, amp);
            if (e < best) {
                best = e;
                bk = k;
                bsig = sg;
            }
        }
    }
    if (bk == -STEPS || bk == STEPS) {
        return false;
    }
    for (int k = bk - 1; k <= bk + 1; k++) {
        sse[k + STEPS] = wl_pair_ls(y, lo, hi, mu_guess + 0.05 * k, sep, bsig, amp);
    }
    double l = sse[bk + STEPS - 1], c = sse[bk + STEPS], r = sse[bk + STEPS + 1], den = l - 2 * c + r;
    double off = den > 0 ? 0.5 * (l - r) / den : 0;
    *mu = mu_guess + 0.05 * (bk + fmax(-0.5, fmin(0.5, off)));
    wl_pair_ls(y, lo, hi, *mu, sep, bsig, amp);
    return true;
}

typedef struct {
    double x;                 // measured raw column
    int peak;                 // detected peak it came from, -1 = none
    wl_line_t line;
    double w;
    bool used;
} wl_match_t;

static int wl_fit_poly(cm_wl_t *out, const wl_match_t *mt, int nm, int degree)
{
    double t[CM_WL_MAX_LINES], v[CM_WL_MAX_LINES], wt[CM_WL_MAX_LINES];
    int used = 0;
    for (int i = 0; i < nm; i++) {
        t[i] = (mt[i].x - out->xc) / out->xs;
        v[i] = mt[i].line.nm;
        wt[i] = mt[i].used ? mt[i].w : 0;
        used += mt[i].used;
    }
    out->degree = degree;
    memset(out->c, 0, sizeof(out->c));
    if (used < degree + 1 || !poly_fit(t, v, wt, nm, degree, out->c)) {
        return -1;
    }
    return used;
}

// Whether a lamp can have a line or a band within tol of nm.
static bool wl_known(double nm, double tol)
{
    for (int i = 0; i < WL_NREF; i++) {
        if (fabs(nm - WL_REF[i].nm) < tol) {
            return true;
        }
    }
    for (size_t i = 0; i < sizeof(WL_ALSO) / sizeof(WL_ALSO[0]); i++) {
        if (fabs(nm - WL_ALSO[i]) < tol) {
            return true;
        }
    }
    return false;
}

// Raw column where the map gives nm (Newton from the linear part).
static double wl_inverse(const cm_wl_t *w, double nm)
{
    double x = w->xc + (nm - w->c[0]) * w->xs / w->c[1];
    for (int i = 0; i < 4; i++) {
        double d = (cm_wl_nm(w, x + 0.5) - cm_wl_nm(w, x - 0.5));
        if (d == 0) {
            break;
        }
        x -= (cm_wl_nm(w, x) - nm) / d;
    }
    return x;
}

// A rough place for the lamp's lines: a straight map, nm at the middle of the strip.
typedef struct {
    double nm, disp, score;
} wl_cand_t;

// Whether two maps put the lines in the same place.
static bool wl_same_place(const wl_cand_t *a, const wl_cand_t *b)
{
    return a->disp * b->disp > 0 && fabs(a->nm - b->nm) < 15;
}

// Fine match from the rough one in out->c. r: the spectrum without its background, y: scratch of the same
// size, fd: the peaks. Fills in out and its score. Returns 0, or -1 with out->error.
static int wl_refine(const float *r, float *y, int ncols, int x_first, double prior_nm_per_px, const wl_found_t *fd, int np,
                     float noise, int degree, cm_wl_t *out)
{
    cm_wl_peak_t *pk = out->peaks;
    // Repeated until the matches settle: each single line to its nearest peak;
    //    each close pair fitted as two lines a known distance apart (so a mercury line keeps its
    //    exact wavelength even when it blends with a phosphor line); weighted polynomial fit;
    //    outliers out.
    float fw[CM_WL_MAX_PEAKS];
    for (int i = 0; i < np; i++) {
        fw[i] = pk[i].fwhm_px;
    }
    double line_sig = median(fw, np) / 2.3548;   // instrument line width (refined below)
    // The width of the narrow peaks: the median of the narrower half.
    int nh = 0;
    for (int i = 0; i < np; i++) {
        if (pk[i].fwhm_px <= 2.3548 * line_sig + 1e-3) {
            fw[nh++] = pk[i].fwhm_px;
        }
    }
    const double narrow = nh ? median(fw, nh) : 2.3548 * line_sig;
    wl_match_t mt[CM_WL_MAX_LINES];
    int nm = 0, used = 0;
    double rms = 0;
    // The lines past the visible ones join one per round, nearest first: until then the fit has to
    // reach that far on its own and misses them by a few nm. (Their neighbours are further off.)
    int reach = 0, nred = 0;
    for (int i = 0; i < WL_NREF; i++) {
        nred += !WL_REF[i].anchor;
    }
    for (int it = 0; it < 8 + nred; it++, reach += it > 1) {
        double disp = fabs(out->c[1] / out->xs);
        double tol = it == 0 ? fmax(1.5, 1.5 * disp) : fmax(fmax(1.0, 1.2 * disp), 4 * rms);
        wl_match_t nmt[CM_WL_MAX_LINES];
        int nn = 0, red = 0;
        for (int i = 0; i < WL_NREF && nn < CM_WL_MAX_LINES; i++) {
            int gidx = WL_REF[i].group;
            if (!WL_REF[i].anchor && red++ >= reach) {
                break;   // listed last
            }
            if (gidx == 0) {
                int p = -1;
                double dmin = WL_REF[i].anchor ? tol : red == 1 ? 6 : 2.4;
                for (int q = 0; q < np; q++) {
                    double dd = fabs(cm_wl_nm(out, pk[q].x) - WL_REF[i].nm);
                    if (dd < dmin) {
                        dmin = dd;
                        p = q;
                    }
                }
                if (p >= 0) {
                    nmt[nn] = (wl_match_t){.x = pk[p].x, .peak = p, .used = true};
                    wl_single(i, &nmt[nn].line);
                    // Much wider than the others, it is several lines run together, and its middle is not
                    // the line's (Tb 487.7 nm with its neighbours up to 493 nm).
                    const double wide = (pk[p].fwhm_px - 1.6 * narrow) * disp;
                    nmt[nn++].line.sigma += 0.4 * fmax(0, wide);
                }
                continue;
            }
            if (i > 0 && WL_REF[i - 1].group == gidx) {
                continue;   // handled with the first member
            }
            const int m0 = i, m1 = i + 1;   // groups are pairs, listed together
            double x0 = wl_inverse(out, WL_REF[m0].nm), x1 = wl_inverse(out, WL_REF[m1].nm);
            double sep = x1 - x0, lo = fmin(x0, x1), hi = fmax(x0, x1);
            // The spectrum with every other line taken out.
            memcpy(y, r, ncols * sizeof(float));
            for (int q = 0; q < np; q++) {
                double gx = fd[q].g.mu + x_first;
                if (gx < lo - 2.5 * line_sig - 2 || gx > hi + 2.5 * line_sig + 2) {
                    wl_gauss_add(&fd[q].g, ncols, y, -1);
                }
            }
            double mu, amp[4];
            if (fabs(sep) < 1.5 * line_sig || !wl_pair_fit(y, ncols, x0 - x_first, sep, line_sig, &mu, amp) ||
                fabs(mu + x_first - x0) * disp > tol) {
                // Too close to split, or not a clean pair: the peak is matched to the pair's weighted mean.
                wl_line_t bl;
                wl_blend(gidx, &bl);
                int p = -1;
                double dmin = tol + bl.sigma;
                for (int q = 0; q < np; q++) {
                    double dd = fabs(cm_wl_nm(out, pk[q].x) - bl.nm);
                    if (dd < dmin) {
                        dmin = dd;
                        p = q;
                    }
                }
                if (p >= 0) {
                    nmt[nn++] = (wl_match_t){.x = pk[p].x, .peak = p, .line = bl, .used = true};
                }
                continue;
            }
            mu += x_first;
            double h0 = amp[0] + amp[1], h1 = amp[2] + amp[3];
            bool s0 = h0 > 6 * noise, s1 = h1 > 6 * noise;
            // One entry per pair (the two positions come from one fit): the mercury member if it is
            // there, otherwise the stronger.
            int m = -1;
            if (s0 && s1) {
                m = WL_REF[m0].hg != WL_REF[m1].hg ? (WL_REF[m0].hg ? m0 : m1) : (h0 >= h1 ? m0 : m1);
            } else if (s0 || s1) {
                m = s0 ? m0 : m1;
            }
            if (m < 0) {
                continue;
            }
            double xm = m == m0 ? mu : mu + sep;
            int p = -1;
            for (int q = 0; q < np; q++) {
                if (fabs(pk[q].x - xm) < 2.0 && (p < 0 || fabs(pk[q].x - xm) < fabs(pk[p].x - xm))) {
                    p = q;
                }
            }
            nmt[nn] = (wl_match_t){.x = xm, .peak = p, .used = true};
            wl_single(m, &nmt[nn].line);
            // A phosphor line's position error carries over to the mercury line through the
            // pair fit when both are strong.
            if (s0 && s1) {
                nmt[nn].line.sigma = fmax(nmt[nn].line.sigma, 0.1);
            }
            nn++;
        }
        // A peak may serve only one line: keep the closer match.
        for (int a = 0; a < nn; a++) {
            for (int b = a + 1; b < nn; b++) {
                if (nmt[a].used && nmt[b].used && nmt[a].peak >= 0 && nmt[a].peak == nmt[b].peak) {
                    double da = fabs(cm_wl_nm(out, nmt[a].x) - nmt[a].line.nm);
                    double db = fabs(cm_wl_nm(out, nmt[b].x) - nmt[b].line.nm);
                    (da <= db ? &nmt[b] : &nmt[a])->used = false;
                }
            }
        }
        int k = 0;
        for (int a = 0; a < nn; a++) {
            if (nmt[a].used) {
                nmt[k] = nmt[a];
                // Cut off by the edge of the strip, a line comes out up to a couple of columns wrong.
                const double edge = fmin(nmt[k].x - x_first, x_first + ncols - 1 - nmt[k].x);
                const double cut = edge < 5 * line_sig ? 1.5 * disp : 0;
                nmt[k].w = 1.0 / (nmt[k].line.sigma * nmt[k].line.sigma + WL_MEAS_NM * WL_MEAS_NM + cut * cut);
                k++;
            }
        }
        nn = k;
        bool same = nn == nm;
        for (int a = 0; a < nn && same; a++) {
            same = fabs(nmt[a].x - mt[a].x) < 0.01 && nmt[a].line.nm == mt[a].line.nm;
        }
        if (it > 0 && same && reach >= nred) {
            break;
        }
        memcpy(mt, nmt, sizeof(wl_match_t) * nn);
        nm = nn;
        if (nm < 3) {
            if (reach < nred) {
                used = nm;
                continue;   // on the map so far, with a line past the visible ones more
            }
            break;
        }
        // Line width from the single lines that matched.
        int nf = 0;
        for (int a = 0; a < nm; a++) {
            if (mt[a].peak >= 0 && WL_REF[0].group == 0) {
                bool single = true;
                for (int q = 0; q < WL_NREF; q++) {
                    if (WL_REF[q].group && fabs(WL_REF[q].nm - mt[a].line.nm) < 0.01) {
                        single = false;
                    }
                }
                if (single) {
                    fw[nf++] = pk[mt[a].peak].fwhm_px;
                }
            }
        }
        if (nf >= 2) {
            line_sig = median(fw, nf) / 2.3548;
        }
        // Straight until the first line past the visible ones has had its chance: a bend from the visible
        // ones alone can miss it.
        int deg = it > 1 && nm >= 4 && degree >= 2 ? (degree < nm - 2 ? degree : nm - 2) : 1;
        // Outliers: drop the worst line while it is far off its expected error.
        for (;;) {
            used = wl_fit_poly(out, mt, nm, deg);
            if (used < 0) {
                break;
            }
            int worst = -1;
            double wz = 0;
            for (int a = 0; a < nm; a++) {
                if (!mt[a].used) {
                    continue;
                }
                double res = cm_wl_nm(out, mt[a].x) - mt[a].line.nm;
                double z = fabs(res) / sqrt(mt[a].line.sigma * mt[a].line.sigma + 0.25);
                if (z > wz && fabs(res) > 0.6) {
                    wz = z;
                    worst = a;
                }
            }
            if (worst < 0 || wz < 3 || used <= deg + 2) {
                break;
            }
            mt[worst].used = false;
            if (deg > 1 && used - 1 < deg + 2) {
                deg = 1;
            }
        }
        if (used < 0) {
            break;
        }
        // Lines whose own place is only roughly known say little about the fit.
        double ss = 0;
        int firm = 0;
        for (int a = 0; a < nm; a++) {
            if (mt[a].used && mt[a].line.sigma < 1.5) {
                double res = cm_wl_nm(out, mt[a].x) - mt[a].line.nm;
                ss += res * res;
                firm++;
            }
        }
        rms = firm ? sqrt(ss / firm) : 9;
    }
    if (nm < 3 || used < 3) {
        snprintf(out->error, sizeof(out->error), "only %d lamp lines matched; need 3 (mercury 436 and 546 nm at least)",
                 used < 0 || used > nm ? nm : used);
        return -1;
    }

    // Results.
    out->rms_nm = rms;
    out->nm_per_px = out->c[1] / out->xs;
    out->nlines = nm;
    out->hg_lines = 0;
    int nfw = 0, blends = 0;
    for (int a = 0; a < nm; a++) {
        cm_wl_line_t *l = &out->lines[a];
        l->nm = (float)mt[a].line.nm;
        l->x = (float)mt[a].x;
        l->resid_nm = (float)(cm_wl_nm(out, mt[a].x) - mt[a].line.nm);
        l->weight = mt[a].used ? (float)mt[a].w : 0;
        snprintf(l->name, sizeof(l->name), "%s", mt[a].line.name);
        if (mt[a].used) {
            out->hg_lines += mt[a].line.hg;
            blends += mt[a].line.hg_blend;
            if (mt[a].peak >= 0) {
                pk[mt[a].peak].line = a;
            }
        }
    }
    for (int a = 0; a < nm; a++) {
        if (mt[a].used && mt[a].peak >= 0) {
            fw[nfw++] = pk[mt[a].peak].fwhm_px;
        }
    }
    out->fwhm_nm = (nfw ? median(fw, nfw) : 2.3548 * line_sig) * fabs(out->nm_per_px);
    // The map must not fold back over the strip.
    double d0 = cm_wl_nm(out, x_first + 1) - cm_wl_nm(out, x_first);
    double d1 = cm_wl_nm(out, x_first + ncols - 1) - cm_wl_nm(out, x_first + ncols - 2);
    if (d0 * d1 <= 0 || fabs(d0) > 1.4 * fabs(d1) || fabs(d1) > 1.4 * fabs(d0)) {   // a grating's is nearly straight
        set_err(out->error, sizeof(out->error), "the wavelength fit bends too much; matched lines are wrong");
        return -1;
    }
    // With a coarse resolution 546 and 577 nm each merge with a neighbour, which leaves 436 nm (and
    // 405 nm, if the glass lets it through) as the only exact one: the merged ones then count too,
    // given enough lines to check them against. Five lines in their places do without.
    const int hg_seen = out->hg_lines + (used >= 4 ? blends : 0);
    if (used < 5 && (out->hg_lines < 1 || hg_seen < 2)) {
        snprintf(out->error, sizeof(out->error), "only %d of the mercury lines matched (436, 546, 577 nm); the fit needs two",
                 out->hg_lines + blends);
        return -1;
    }
    // By the finished fit the peaks between the outermost matched lines have to be a lamp's.
    double lo_nm = 1e9, hi_nm = 0, all = 0, left = 0, every = 0, stray = 0;
    bool green = false;   // 546 nm, alone or merged: strong in every lamp
    for (int a = 0; a < nm; a++) {
        if (mt[a].used) {
            lo_nm = fmin(lo_nm, mt[a].line.nm);
            hi_nm = fmax(hi_nm, mt[a].line.nm);
            green |= mt[a].line.nm > 540 && mt[a].line.nm < 550;
        }
    }
    for (int p = 0; p < np; p++) {
        const double l = cm_wl_nm(out, pk[p].x), h = sqrt(fmax(pk[p].height, 0));
        if (l > lo_nm - 5 && l < hi_nm + 5) {
            all += h;
            left += wl_known(l, 3.5) ? 0 : h;
        }
        every += h;
        stray += wl_known(l, 3.5) ? 0 : h;
    }
    if (!green || left > WL_MAX_STRAY * all) {
        snprintf(out->error, sizeof(out->error), "%d peaks found, but %s", np,
                 green ? "too many are not a fluorescent lamp's" : "none fits the lamp's green line (546 nm)");
        return -1;
    }
    if (rms > 1.0) {
        snprintf(out->error, sizeof(out->error), "lines fit poorly (%.2f nm rms); check the lamp and the smile", rms);
        return -1;
    }
    // How good a match this is, against ones that put the lines elsewhere: a point for each line, less if it
    // is a loose one, down for peaks a lamp does not have and for a dispersion the optics do not give.
    double q = 0;
    for (int a = 0; a < nm; a++) {
        if (mt[a].used) {
            const double res = fabs(cm_wl_nm(out, mt[a].x) - mt[a].line.nm);
            q += (mt[a].line.sigma < 0.3 ? 1.0 : 0.7) * (1 - 0.5 * fmin(1, res / 1.5));
        }
    }
    out->score = q - 4 * stray / every - WL_DISP_COST * fabs(fabs(out->nm_per_px) / fabs(prior_nm_per_px) - 1);
    return 0;
}

// Adds a candidate to the list (best first, one per place).
static void wl_add_cand(wl_cand_t *cand, int *n, wl_cand_t c)
{
    for (int i = 0; i < *n; i++) {
        if (wl_same_place(&cand[i], &c)) {
            if (c.score <= cand[i].score) {
                return;
            }
            memmove(&cand[i], &cand[i + 1], (--*n - i) * sizeof(*cand));
            break;
        }
    }
    int k = *n;
    while (k > 0 && cand[k - 1].score < c.score) {
        k--;
    }
    if (k >= WL_CANDS) {
        return;
    }
    const int keep = *n < WL_CANDS ? *n : WL_CANDS - 1;
    memmove(&cand[k + 1], &cand[k], (keep - k) * sizeof(*cand));
    cand[k] = c;
    *n = keep + 1;
}

static void wl_start(cm_wl_t *out, const wl_cand_t *c)
{
    out->degree = 1;
    memset(out->c, 0, sizeof(out->c));
    out->c[0] = c->nm;
    out->c[1] = c->disp * out->xs;
    out->nm_per_px = c->disp;
    out->score = c->score;
}

int cm_wl_fit(const float *spec, int ncols, int x_first, double prior_nm, double prior_x, double prior_nm_per_px,
              int degree, cm_wl_t *out)
{
    memset(out, 0, sizeof(*out));
    if (ncols < 64 || prior_nm_per_px == 0 || degree < 1 || degree > CM_WL_MAX_DEGREE) {
        set_err(out->error, sizeof(out->error), "bad wavelength arguments");
        return -1;
    }
    out->xc = x_first + ncols / 2.0;
    out->xs = ncols / 2.0;
    float *r = malloc(ncols * sizeof(float)), *y = malloc(ncols * sizeof(float));
    wl_found_t *fd = malloc(CM_WL_MAX_PEAKS * sizeof(wl_found_t));
    if (!r || !y || !fd) {
        free(r);
        free(y);
        free(fd);
        set_err(out->error, sizeof(out->error), "out of memory");
        return -1;
    }
    float noise = 1;
    int np = wl_find_peaks(spec, ncols, fd, CM_WL_MAX_PEAKS, r, &noise);
    cm_wl_peak_t *pk = out->peaks;
    for (int i = 0; i < np; i++) {
        pk[i] = fd[i].p;
        pk[i].x += x_first;
    }
    out->npeaks = np;
    int rc = -1;
    if (np < 3) {
        snprintf(out->error, sizeof(out->error),
                 "found %d emission line%s; is a fluorescent lamp in view and bright enough?", np, np == 1 ? "" : "s");
        goto done;
    }

    // 1. Coarse match: two peaks on two anchor lines (close pairs merged) give a linear map;
    //    keep the one that puts the most anchors on peaks.
    wl_line_t anchor[WL_NREF];
    int na = 0;
    for (int i = 0; i < WL_NREF; i++) {
        if (!WL_REF[i].anchor) {
            continue;
        }
        if (WL_REF[i].group == 0) {
            wl_single(i, &anchor[na++]);
        } else if (i == 0 || WL_REF[i - 1].group != WL_REF[i].group) {
            wl_blend(WL_REF[i].group, &anchor[na++]);
        }
    }
    const double pd = fabs(prior_nm_per_px), xmid = out->xc;
    const double prior_mid = prior_nm + prior_nm_per_px * (xmid - prior_x);
    int top = np < WL_HYP_PEAKS ? np : WL_HYP_PEAKS;
    wl_cand_t cand[WL_CANDS];
    int nc = 0;
    // A shifted match can put as many lines on peaks as the right one, but then strong peaks are left
    // where a lamp has none. Heights count by their square root: the sensor's response is not known.
    double hsum = 0;
    for (int p = 0; p < np; p++) {
        hsum += sqrt(fmax(pk[p].height, 0));
    }
    for (int i = 0; i < top; i++) {
        for (int j = 0; j < top; j++) {
            if (i == j || fabsf(pk[i].x - pk[j].x) < 4) {
                continue;
            }
            for (int a = 0; a < na; a++) {
                for (int b = a + 1; b < na; b++) {
                    double disp = (anchor[b].nm - anchor[a].nm) / (pk[j].x - pk[i].x);
                    if (fabs(disp) < 0.7 * pd || fabs(disp) > 1.3 * pd) {
                        continue;
                    }
                    double off = anchor[a].nm + disp * (xmid - pk[i].x) - prior_mid;
                    if (fabs(off) > WL_MAX_OFF_NM) {
                        continue;
                    }
                    double tol = fmax(1.5, 1.5 * fabs(disp)), score = 0;
                    for (int k = 0; k < na; k++) {
                        double dmin = tol;
                        for (int p = 0; p < np; p++) {
                            double dd = fabs(anchor[k].nm - (anchor[a].nm + disp * (pk[p].x - pk[i].x)));
                            dmin = dd < dmin ? dd : dmin;
                        }
                        if (dmin < tol) {
                            score += (anchor[k].sigma < 0.3 ? 1.0 : 0.7) * (1 - 0.5 * dmin / tol);
                        }
                    }
                    // The lines past the visible ones, less surely: the map bends a little, so far out this
                    // straight one is some nm off.
                    for (int k = 0; k < WL_NREF; k++) {
                        const double far = tol + 0.03 * fmax(0, WL_REF[k].nm - 620);
                        for (int p = 0; p < np && !WL_REF[k].anchor; p++) {
                            if (fabs(WL_REF[k].nm - (anchor[a].nm + disp * (pk[p].x - pk[i].x))) < far) {
                                score += 0.4;
                                break;
                            }
                        }
                    }
                    double stray = 0;
                    for (int p = 0; p < np; p++) {
                        const double nm = anchor[a].nm + disp * (pk[p].x - pk[i].x);
                        if (!wl_known(nm, tol + 1.5 + 0.03 * fmax(0, nm - 620))) {
                            stray += sqrt(fmax(pk[p].height, 0));
                        }
                    }
                    score -= 4 * stray / hsum + 0.3 * fabs(off) / WL_MAX_OFF_NM + 0.3 * fabs(fabs(disp) / pd - 1);
                    const double mid = anchor[a].nm + disp * (xmid - pk[i].x);
                    wl_add_cand(cand, &nc, (wl_cand_t){mid, disp, score});
                }
            }
        }
    }
    if (nc > 0) {   // kept when refused too, as the best guess
        wl_start(out, &cand[0]);
        out->lead = nc > 1 ? cand[0].score - cand[1].score : cand[0].score;
    }
    if (nc == 0 || cand[0].score < WL_MIN_SCORE_FIT) {
        snprintf(out->error, sizeof(out->error), "%d peaks found, but not a fluorescent lamp's lines (mercury 436, 546 nm)",
                 np);
        goto done;
    }

    // 2. Fine match from each of the likely places. The rough scores can come out close, but in the right place
    //    more lines join in, out to the red end, and the others mostly fall through.
    cm_wl_t *t = malloc(2 * sizeof(cm_wl_t));
    if (!t) {
        set_err(out->error, sizeof(out->error), "out of memory");
        goto done;
    }
    cm_wl_t *top_fit = &t[1];
    double second = -100;
    for (int i = 0; i < nc && cand[i].score > cand[0].score - WL_CAND_RANGE; i++) {
        t[0] = *out;   // the peaks
        t[0].error[0] = 0;
        wl_start(&t[0], &cand[i]);
        const int e = wl_refine(r, y, ncols, x_first, prior_nm_per_px, fd, np, noise, degree, &t[0]);
        if (e != 0) {
            if (i == 0) {
                *top_fit = t[0];   // what to report if none works
            }
            continue;
        }
        if (rc != 0) {
            *top_fit = t[0];
            rc = 0;
            continue;
        }
        // Two starts can end in the same place.
        const wl_cand_t a = {top_fit->c[0], top_fit->nm_per_px, 0}, b = {t[0].c[0], t[0].nm_per_px, 0};
        const bool same = wl_same_place(&a, &b);
        if (t[0].score > top_fit->score) {
            second = same ? second : top_fit->score;
            *top_fit = t[0];
        } else if (!same) {
            second = fmax(second, t[0].score);
        }
    }
    *out = *top_fit;
    if (rc == 0 && out->score < WL_MIN_FIT_SCORE) {
        snprintf(out->error, sizeof(out->error), "%d peaks found, but too few fit a fluorescent lamp's lines (score %.1f of %.1f)",
                 np, out->score, WL_MIN_FIT_SCORE);
        rc = -1;
    } else if (rc == 0) {
        out->lead = second > -100 ? out->score - second : out->score;
        if (out->lead < WL_MIN_LEAD) {
            snprintf(out->error, sizeof(out->error), "%d peaks found, but they fit the lamp's lines in more than one place", np);
            rc = -1;
        }
    }
    free(t);
done:
    free(r);
    free(y);
    free(fd);
    return rc;
}
