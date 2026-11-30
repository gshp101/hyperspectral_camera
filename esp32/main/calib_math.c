#include "calib_math.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#define CM_ALLOC(n) heap_caps_malloc((n), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
#else
#define CM_ALLOC(n) malloc(n)
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define FM_N 256            // FFT size for the Fourier-Mellin search
#define FM_PEAKS 3          // rotation/scale peaks tried per mirror setting

static void set_err(char *dst, int len, const char *msg)
{
    snprintf(dst, len, "%s", msg);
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

int cm_register(const cm_img_t *picam, const cm_img_t *webcam, double raw_w, double raw_h, cm_reg_result_t *out)
{
    memset(out, 0, sizeof(*out));
    cm_img_t ps = {0}, ws = {0}, pm = {0}, wm = {0};
    int rc = -1;
    int kp = (int)ceil(fmax(picam->w, picam->h) / (double)FM_N);
    int kw = (int)ceil(fmax(webcam->w, webcam->h) / (double)FM_N);
    if (!box_down(picam, kp, &ps) || !box_down(webcam, kw, &ws) || !blur121(&ps) || !blur121(&ws)) {
        set_err(out->error, sizeof(out->error), "out of memory");
        goto done;
    }
    affine_t A;
    double ncc0 = -2;
    bool mirrored = false;
    if (fm_search(&ps, &ws, &A, &ncc0, &mirrored, out->error, sizeof(out->error)) != 0) {
        goto done;
    }
    if (ncc0 < 0.15) {
        snprintf(out->error, sizeof(out->error),
                 "the two snapshots do not match (best %.2f); use a well lit, detailed scene", ncc0);
        goto done;
    }
    // Small-image affine -> raw picam to full webcam, in normalised coordinates.
    cm_warp_t *w = &out->warp;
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
    double ov = 0;
    gn_refine(w, &ps, &ws, 1, 30, 1, &ov);
    int kp2 = kp / 2 > 0 ? kp / 2 : 1, kw2 = kw / 2 > 0 ? kw / 2 : 1;
    if (!box_down(picam, kp2, &pm) || !box_down(webcam, kw2, &wm) || !blur121(&pm) || !blur121(&wm)) {
        set_err(out->error, sizeof(out->error), "out of memory");
        goto done;
    }
    int step = (pm.w * pm.h > 60000) ? 2 : 1;
    gn_refine(w, &pm, &wm, 1, 20, step, &ov);
    out->ncc = gn_refine(w, &pm, &wm, 2, 20, step, &ov);
    out->overlap = ov;
    out->mirrored = mirrored;
    double j00 = w->col[1] / w->norm, j01 = w->col[2] / w->norm, j10 = w->row[1] / w->norm, j11 = w->row[2] / w->norm;
    double det = j00 * j11 - j01 * j10;
    out->scale = sqrt(fabs(det));
    if (det < 0) {
        j00 = -j00;
        j10 = -j10;
    }
    out->rotation_deg = atan2(j10, j00) * 180 / M_PI;
    if (out->ncc < 0.3) {
        snprintf(out->error, sizeof(out->error), "registration is poor (match %.2f); use a well lit, detailed scene",
                 out->ncc);
        goto done;
    }
    rc = 0;
done:
    cm_img_free(&ps);
    cm_img_free(&ws);
    cm_img_free(&pm);
    cm_img_free(&wm);
    return rc;
}

// ---- Slit ----

static int cmp_float(const void *a, const void *b)
{
    float x = *(const float *)a, y = *(const float *)b;
    return x < y ? -1 : x > y;
}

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
