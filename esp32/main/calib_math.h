// Image maths for the two calibration shots. Plain C with no ESP-IDF calls, so the
// host test in esp32/test/ runs it on a computer.
//
// Registration: maps HQ camera (picam) raw pixel coordinates to webcam pixel coordinates,
// from one snapshot taken by each camera with the slit and grating removed.
// Smile: the sideways shift of the spectrum on each raw row, from one frame of a
// broadband source taken through the slit and grating.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ---- Images ----

// A float image. Pixel (i, j) is at source coordinate (scale * i + offset, scale * j + offset):
// picam raw pixels for HQ camera images, full-size webcam pixels for webcam images.
typedef struct {
    float *px;
    int w, h;
    double scale, offset;
} cm_img_t;

bool cm_img_alloc(cm_img_t *img, int w, int h, double scale, double offset);
void cm_img_free(cm_img_t *img);

// ---- Registration ----

#define CM_BASIS 6   // 1, x, y, x*x, x*y, y*y

// Picam raw (x, y) -> webcam (col, row). Raw coordinates are normalised first:
// xn = (x - cx) / norm, yn = (y - cy) / norm.
typedef struct {
    int degree;               // 1 = affine, 2 = quadratic
    double cx, cy, norm;
    double col[CM_BASIS];
    double row[CM_BASIS];
} cm_warp_t;

void cm_warp_apply(const cm_warp_t *w, double x, double y, double *col, double *row);

typedef struct {
    cm_warp_t warp;
    double ncc;               // normalised cross-correlation of the two images after registration
    double overlap;           // fraction of the picam image that lands on the webcam image
    double scale;             // webcam pixels per picam raw pixel
    double rotation_deg;      // rotation of the picam image on the webcam image
    bool mirrored;
    char error[80];
} cm_reg_result_t;

// picam: HQ camera luminance (for example the 2x2 Bayer sums: scale 2, offset 0.5).
// webcam: webcam luminance at full size (scale 1, offset 0).
// Finds rotation, scale, mirror and shift with a Fourier-Mellin search, then refines an
// affine and then a quadratic map by Gauss-Newton on the image intensities.
// Returns 0 on success; on failure out->error says why.
int cm_register(const cm_img_t *picam, const cm_img_t *webcam, double raw_w, double raw_h, cm_reg_result_t *out);

// ---- Slit position (optional shot: slit in, grating out) ----

// Finds the bright vertical slit line on a picam luminance image. Writes the raw column of
// the slit at raw row cy and its slope (raw columns per raw row). Returns 0 on success.
int cm_find_slit(const cm_img_t *picam, double cy, double *x_at_cy, double *dxdy, double *contrast, char *error,
                 int error_len);

// ---- Smile ----

#define CM_SMILE_MAX_DEGREE 4
#define CM_SMILE_MAX_BLOCKS 256

typedef struct {
    int degree;
    double yc, ys;            // shift(y) = sum c[k] * ((y - yc) / ys)^k, y in raw rows
    double c[CM_SMILE_MAX_DEGREE + 1];
    double y_ref;             // reference rows' centre: shift(y_ref) = 0
    double rms_px;            // fit residual
    double max_abs_px;        // largest |shift| over the measured rows
    int nblocks, nused;
    float block_y[CM_SMILE_MAX_BLOCKS];
    float block_shift[CM_SMILE_MAX_BLOCKS];
    float block_weight[CM_SMILE_MAX_BLOCKS];   // 0 = rejected
    char error[80];
} cm_smile_t;

// raw: 12-bit values of a strip of the frame, rows y_first.. and columns x_first.. (x_first and
// y_first even so the Bayer phase is known). The spectrum runs along the rows.
// Rows are grouped into blocks of block_rows; each block's spectrum is matched against the
// centre rows, colour by colour, and a polynomial of the given degree is fitted to the shifts.
// A row's spectrum sits shift(y) pixels to the right of the reference rows' spectrum.
int cm_smile_measure(const uint16_t *raw, int stride, int ncols, int nrows, int x_first, int y_first, int block_rows,
                     int max_shift_px, int degree, cm_smile_t *out);
double cm_smile_shift(const cm_smile_t *s, double y);

#ifdef __cplusplus
}
#endif
