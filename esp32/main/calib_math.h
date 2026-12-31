// Image maths for the two calibration shots. Plain C with no ESP-IDF calls, so the
// host test in esp32/test/ runs it on a computer.
//
// Registration: maps HQ camera (picam) raw pixel coordinates to webcam pixel coordinates,
// from one snapshot taken by each camera with the slit and grating removed.
// Smile: the sideways shift of the spectrum on each raw row, from one frame of a
// broadband source taken through the slit and grating.
// Wavelength: raw column -> wavelength, from a scan with a fluorescent lamp in the scene. The
// lamp's mercury and rare-earth phosphor lines are found in the smile-corrected spectra and
// matched to their known wavelengths.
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

// Outline of the whole raw frame on the webcam image: each edge as per_edge points, clockwise from
// the frame's top left corner, so 4 * per_edge points. matched = x0,y0,x1,y1 of the part of the
// frame the map was fitted on; beyond it the map is carried on in a straight line, because a
// quadratic bends away where nothing holds it.
void cm_warp_outline(const cm_warp_t *w, double raw_w, double raw_h, const double matched[4], int per_edge,
                     double (*pts)[2]);

typedef struct {
    cm_warp_t warp;
    double ncc;               // normalised cross-correlation of the two images after registration
    double detail;            // the same of the fine detail alone (edges, not bright and dark areas)
    double overlap;           // fraction of the picam image that lands on the webcam image
    double scale;             // webcam pixels per picam raw pixel
    double rotation_deg;      // rotation of the picam image on the webcam image
    bool mirrored;
    double x0, y0, x1, y1;    // part of the frame that was lit and matched, in raw pixels
    double lit;               // its share of the frame
    char error[96];
} cm_reg_result_t;

// picam: hyperspectral camera luminance (for example the 2x2 sums: scale 2, offset 0.5).
// Black level taken out, so that unlit parts of the frame are near 0: only the largest rectangle
// the lenses light is matched (its edge would otherwise pass for part of the scene).
// webcam: webcam luminance at full size (scale 1, offset 0).
// Finds rotation, scale, mirror and shift with a Fourier-Mellin search, then refines an
// affine and then a quadratic map by Gauss-Newton on the image intensities.
// Returns 0 on success; on failure out->error says why.
// When that search fails (it needs the hyperspectral camera to see a good part of the webcam's
// view), the picam image is tried as a small patch: every quarter turn, mirrored or not, over
// a range of sizes and small tilts, everywhere on the webcam image.
int cm_register(const cm_img_t *picam, const cm_img_t *webcam, double raw_w, double raw_h, cm_reg_result_t *out);
// The same without the search: refines from a map that is already close. Fails if the images do
// not match there.
int cm_register_from(const cm_img_t *picam, const cm_img_t *webcam, const cm_warp_t *start, cm_reg_result_t *out);

// ---- Camera orientation ----

// How the frame is turned after the sensor's own readout: flips first (done by the sensor), then
// rows and columns swapped (done in software). Covers every quarter turn, mirrored or not.
typedef struct {
    bool transpose, hflip, vflip;
} cm_orient_t;

int cm_orient_code(cm_orient_t o);            // 0..7: hflip 1, vflip 2, transpose 4
cm_orient_t cm_orient_from_code(int code);
// In words of the picture: turned quarter_turns * 90 degrees clockwise, after a left-right
// mirror if mirrored.
void cm_orient_turns(cm_orient_t o, int *quarter_turns, bool *mirrored);
// The orientation that makes the frame upright on the webcam image, given the one in use
// (now) and the rotation and mirror a registration found with it. *residual_deg: the tilt left
// over (within 45 degrees), which only turning the camera can take out.
cm_orient_t cm_orient_correct(cm_orient_t now, double rotation_deg, bool mirrored, double *residual_deg);
// The registration map for the same camera after changing its orientation (straight-line part
// only; refine it with cm_register_from). raw_w, raw_h: frame size in the old orientation.
void cm_warp_reorient(const cm_warp_t *w, double raw_w, double raw_h, cm_orient_t from, cm_orient_t to, cm_warp_t *out);

// ---- Angled telescope arm ----

// The telescope arm is turned from the camera's axis by the grating's diffraction angle. With the
// grating out the light goes straight on, so the camera looks past the slit and the slit's image
// misses the sensor. This is where the slit falls on the webcam all the same, worked out from the
// registration and the arm angle.
typedef struct {
    int side;                 // the slit is off the left (-1) or right (1) edge of the frame, or 0:
                              // the camera looked straight along the telescope, nothing to correct
    double cy;                // webcam position for raw row y (grating back in) =
    double col[2], row[2];    // col[0] + col[1] * (y - cy), row[0] + row[1] * (y - cy)
} cm_arm_line_t;

// reg: a registration of an upright frame (cm_orient_correct done). arm_deg: the arm's angle.
// lens_px: focal length of the camera lens in raw pixels. The webcam points along the telescope,
// so of no arm angle, left and right the one that puts the slit nearest the middle of the webcam
// image is taken. Returns 0, or -1 if the registration gives no usable map.
int cm_arm_line(const cm_reg_result_t *reg, double raw_w, double raw_h, double webcam_w, double webcam_h, double arm_deg,
                double lens_px, cm_arm_line_t *out);

// ---- Lenses and grating ----

// Focal lengths in mm. The objective images the scene on the slit, the collimator sends the slit's
// light to the grating as a parallel beam, the camera lens images the spectrum on the sensor.
typedef struct {
    double objective, collimator, camera;
    double lines_per_mm;      // the grating's
    double tilt_deg;          // grating to the telescope arm
    double arm_deg;           // telescope arm to the camera's axis: how far the grating bends the light
                              // that lands in the middle of the frame. 0: straight, no design to go by
} cm_optics_t;

// These turn a calibration measured with one set of optics into what it should be with another,
// everything else unchanged and every lens centred on its axis. A real swap also moves things a
// little, so the result is an estimate until the shot is taken again. pixel_mm: raw pixel size.

// Registration: warp, the part of the frame it holds for (becomes the whole frame), the arm line
// and the scale. The slit stays where it is on the webcam; the field around it changes size.
// Returns 0, or -1 (nothing changed) if the registration gives no usable map.
int cm_registration_relens(cm_warp_t *warp, double matched[4], cm_arm_line_t *arm, double *scale, double raw_w,
                           double raw_h, double webcam_w, double webcam_h, double pixel_mm, const cm_optics_t *from,
                           const cm_optics_t *to);

// Wavelength (first order, nm) that lands dx_mm from the middle of the sensor, away from the side
// the slit is on.
double cm_grating_nm(const cm_optics_t *o, double dx_mm);

// ---- Slit position (optional shot: slit in, grating out) ----

// Finds the bright vertical slit line on a picam luminance image. Writes the raw column of
// the slit at raw row cy and its slope (raw columns per raw row). Returns 0 on success.
int cm_find_slit(const cm_img_t *picam, double cy, double *x_at_cy, double *dxdy, double *contrast, char *error,
                 int error_len);

// Where the slit is on the webcam image, from a sweep of the scanner past a lamp with the slit in. The
// lamp crosses the webcam image and lights the slit just once, when it is on the slit: so the slit is
// at the place on the webcam that brightens and dims in step with the light through the slit.
// web: nf small grey webcam images of gw x gh, one after another. sig: the light through one height
// of the slit in each of the nf frames. Only rows row_lo..row_hi - 1 of the small images are looked
// at, and columns col_lo..col_hi - 1. The lamp must be the brightest thing there.
// *col: the slit there, in small image pixels. *match: how closely it goes in step, 0 to 1.
// Returns 0, or -1 with the reason in error.
int cm_slit_from_sweep(const uint8_t *web, int gw, int gh, int nf, const float *sig, int row_lo, int row_hi, int col_lo,
                       int col_hi, double *col, double *match, char *error, int errlen);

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
// y_first even so the Bayer phase is known). The spectrum runs along the rows. A monochrome
// frame works unchanged: its column parities are matched as two "colours" and averaged.
// Rows are grouped into blocks of block_rows; each block's spectrum is matched against the
// centre rows, colour by colour, and a polynomial of the given degree is fitted to the shifts.
// A row's spectrum sits shift(y) pixels to the right of the reference rows' spectrum.
int cm_smile_measure(const uint16_t *raw, int stride, int ncols, int nrows, int x_first, int y_first, int block_rows,
                     int max_shift_px, int degree, cm_smile_t *out);
double cm_smile_shift(const cm_smile_t *s, double y);
// The smile with other optics (see cm_registration_relens). It is set by the angles after the grating:
// the camera lens turns them into pixels, and the grating's bend sets how strong it is.
void cm_smile_relens(cm_smile_t *s, double raw_h, const cm_optics_t *from, const cm_optics_t *to);

// ---- Wavelength (fluorescent lamp) ----

#define CM_WL_MAX_DEGREE 3
#define CM_WL_MAX_PEAKS 40
#define CM_WL_MAX_LINES 16

typedef struct {
    float x;                  // raw column of the line centre (reference rows of the smile)
    float height;             // above the background, both colour channels added
    float fwhm_px;
    float snr;
    int line;                 // index into cm_wl_t.lines, -1 = not matched
} cm_wl_peak_t;

typedef struct {
    float nm;                 // reference wavelength (for an unresolved pair, their weighted mean)
    float x;                  // measured raw column
    float resid_nm;           // measured - fit
    float weight;             // 0 = rejected as an outlier
    char name[24];            // "Hg 435.8", or "Tb 542.4 + Hg 546.1" for an unresolved pair
} cm_wl_line_t;

typedef struct {
    int degree;
    double xc, xs;            // nm(x) = sum c[k] * ((x - xc) / xs)^k, x in raw columns
    double c[CM_WL_MAX_DEGREE + 1];
    double rms_nm;            // fit residual over the matched lines
    double nm_per_px;         // dispersion at xc
    double fwhm_nm;           // median width of the matched lines: the spectral resolution
    int hg_lines;             // matched mercury lines (exact wavelengths)
    int npeaks;
    cm_wl_peak_t peaks[CM_WL_MAX_PEAKS];
    int nlines;               // lines matched (including rejected ones, weight 0)
    cm_wl_line_t lines[CM_WL_MAX_LINES];
    double score, lead;       // of the first rough match, and by how much it beat the next best place
    char error[96];           // on failure c still holds the best guess so far (degree 0: none)
} cm_wl_t;

double cm_wl_nm(const cm_wl_t *w, double x);
// The wavelength map with other optics (see cm_registration_relens). The camera lens spreads the
// spectrum out from the middle of the frame, the grating sets which wavelength goes to which angle,
// and the collimator only changes the resolution. The matched lines and the peaks stay as measured.
// Returns 0, or -1 (nothing changed) if that light would not leave the grating.
int cm_wl_relens(cm_wl_t *w, double raw_w, const cm_optics_t *from, const cm_optics_t *to);

// One frame of the calibration scan. raw is a strip of the frame as for cm_smile_measure (x_first
// and y_first even). Each row is first shifted back by its smile (smile may be NULL), keeping
// the Bayer colours apart (cfa 2; cfa 1 for a monochrome sensor resamples between neighbouring
// pixels), then each pair of rows (the two rows of a Bayer cell) is added, black subtracted.
// Each row pair is scored by how sharply its spectrum peaks (emission lines); the pairs that
// see the lamp are added into spec[ncols]. Row pairs with a pixel at or above sat are skipped.
// work: nrows/2 * ncols floats, or NULL to allocate.
// Returns the number of row pairs added; *score is the best pair's score (about 10 or more
// means emission lines), *saturated the number of saturated row pairs.
int cm_wl_frame_spectrum(const uint16_t *raw, int stride, int ncols, int nrows, int x_first, int y_first,
                         const cm_smile_t *smile, int cfa, int black, int sat, float *work, float *spec, float *score,
                         int *saturated);

// Adds the spectra of the frames that saw the lamp best (score at least half the best) into
// out[ncols]. specs: nframes * ncols. Returns the number of frames used.
int cm_wl_combine(const float *specs, const float *scores, int nframes, int ncols, float *out);

// Finds the emission lines in spec (columns x_first..x_first+ncols-1) and fits the wavelength
// of each column. The prior (nm at column prior_x, nm per column) only sets where to look:
// the dispersion may be 30% off and the offset up to 200 nm, as long as the lamp's lines from 436
// to 612 nm are in the strip. A match that fits nearly as well in another place is refused. degree: 1 or 2 (2 needs 5 lines,
// otherwise 1 is used). Returns 0 on success; on failure out->error says why.
int cm_wl_fit(const float *spec, int ncols, int x_first, double prior_nm, double prior_x, double prior_nm_per_px,
              int degree, cm_wl_t *out);

#ifdef __cplusplus
}
#endif
