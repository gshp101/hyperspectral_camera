#pragma once
// Pi calibration, loaded from /sdcard/hsi/calibration.json (made by tools/convert_calibration.py).
// Without the file, the Kconfig defaults are used.
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "calib_math.h"

// Raw coordinates are pixels of the hyperspectral camera's frame: 2028x1080 for the HQ camera
// (IMX477), 1280x800 for the OV9281. Each calibration shot records the sensor it was taken
// with ("sensor" in its section of calibration.json; sections without one are from the HQ
// camera). A section from another sensor is ignored, and the window is moved to the same patch
// of the new sensor (same distance from the frame centre, scaled by pixel size) until it is set
// again. Load after hsi_camera_init so the sensor is known.

// Camera orientation, found by the registration snapshot: how captured frames are turned so that
// the slit runs along the columns and the spectrum along the rows. calibration_load gives it to
// the camera. Every other section records the orientation it was taken in ("orientation" in
// calibration.json; sections without one are from the menuconfig default) and is ignored in any
// other, like one from another sensor.
typedef struct {
    bool measured;                    // false: the menuconfig default
    cm_orient_t orient;
    float tilt_deg;                   // left over after the quarter turns
    char time[24];
} cal_orientation_t;

// Optics: lenses and grating. The ones fitted now are set on the web page. Every section records the
// ones it was measured with ("optics" in calibration.json; sections without it are from the menuconfig
// ones). The file always keeps what was measured; a section from other optics is converted to the
// present ones as it is loaded (adjusted = true below), so going back to the old ones gives back the
// measured calibration.

typedef enum { CAL_SLIT_CALCULATED, CAL_SLIT_LAMP, CAL_SLIT_HAND } cal_slit_how_t;
typedef struct {
    cal_slit_how_t how;               // CAL_SLIT_CALCULATED: no such point
    double col, row;                  // webcam pixels
    char time[24];
} cal_slit_at_t;

// Registration snapshot (slit and grating out): picam raw pixel -> webcam pixel.
typedef struct {
    bool valid;
    cm_optics_t optics;               // measured with these
    bool adjusted;                    // converted from them to the present ones
    cm_warp_t warp;
    uint16_t webcam_w, webcam_h;      // webcam frame size it was made with
    float ncc, overlap, scale, rotation_deg;
    bool mirrored;
    double matched[4];                // x0,y0,x1,y1: the lit part of the frame it was fitted on
    cm_arm_line_t arm;                // side != 0: where the slit falls, for an angled telescope arm
    uint32_t exposure_us;
    char time[24];
    // A point of the webcam image that the slit was seen to be on, which moves the calculated slit
    // line sideways: the slit and its holder do not go in at quite the same place each time, and the
    // map is carried on a long way from the matched part. Goes with this registration.
    cal_slit_at_t slit_at;
} cal_registration_t;

// Where the slit falls on the picam frame when the grating is out.
typedef struct {
    bool measured;                    // true after a slit shot, false = default or set by hand
    cm_optics_t optics;
    bool adjusted;
    double x, dxdy, cy;               // raw column at raw row cy, and raw columns per raw row
    float contrast;
    char time[24];
} cal_slit_t;

// Smile shot (broadband source through slit and grating): spectral shift of each raw row.
typedef struct {
    bool valid;
    cm_optics_t optics;
    bool adjusted;
    cm_smile_t fit;
    uint16_t x0, x1, y0, y1;          // strip it was measured on
    uint32_t exposure_us;
    char time[24];
} cal_smile_t;

// Wavelength scan (fluorescent lamp in the scene, slit and grating in): wavelength of each raw
// column, for rows with the smile taken out (the smile's reference rows).
typedef struct {
    bool valid;
    cm_optics_t optics;
    bool adjusted;
    cm_wl_t fit;
    bool smile_applied;               // the smile was taken out before the lines were measured
    uint16_t x0, x1, y0, y1;          // strip it was measured on
    uint16_t frames, frames_used;
    float angle_deg;
    uint32_t exposure_us;             // exposure of the best frame
    char time[24];
} cal_wavelength_t;

typedef struct {
    bool loaded;                 // true when calibration.json was read
    char sensor[8];              // sensor the raw coordinates below are for ("imx477", "ov9281")
    uint16_t raw_w, raw_h;       // its frame size, as turned by the orientation
    cal_orientation_t orientation;
    cm_optics_t optics;          // fitted now
    char optics_time[24];        // when they were set, empty: the menuconfig ones
    bool window_mapped;          // window moved over from another sensor, orientation or camera lens
    char ignored[64];            // sections taken with another sensor or orientation, e.g. "smile wavelength"
    char source[64];             // pickle the JSON was converted from
    uint16_t win_x0, win_y0, win_x1, win_y1;   // raw window (even numbers)
    int16_t target_x, target_y, target_r;      // viewfinder target circle (webcam pixels)
    int16_t offset_x, offset_y;                // webcam offset added to the target
    cal_registration_t reg;
    cal_slit_t slit;
    cal_smile_t smile;
    cal_wavelength_t wl;
    // Wavelength list carried over from the Pi pickle ("wavelengths_nm"), as a line: nm at
    // column pi_wl_x0 plus pi_wl_step per column. pi_wl_n = 0 when the file had none.
    int pi_wl_n;
    double pi_wl_x0, pi_wl_nm0, pi_wl_step;
} calibration_t;

esp_err_t calibration_load(void);              // call after storage_init; never fails hard
const calibration_t *calibration_get(void);
// Sets the webcam offset so that the target lands on (col,row), like the Pi's setWebcamOffset,
// and writes it back to calibration.json.
esp_err_t calibration_set_offset_at(int col, int row);

// Each of these updates the calibration in memory and writes calibration.json (creating it
// if there was none). The other fields in the file are kept.
esp_err_t calibration_save_registration(const cal_registration_t *reg);
// Sets reg.slit_at (time is filled in); CAL_SLIT_CALCULATED goes back to the calculated line.
// ESP_ERR_INVALID_STATE without a registration, ESP_ERR_INVALID_ARG if the point is off its webcam image.
esp_err_t calibration_save_slit_at(cal_slit_how_t how, double col, double row);
// Sets the camera's orientation (it must accept it) and works out the rest of the calibration
// again for it: sections taken in another orientation are ignored but stay in the file.
esp_err_t calibration_save_orientation(const cal_orientation_t *o);
// Sets the lenses and the grating. relabel = false: a part was changed, so what was measured is
// converted to the new optics. relabel = true: the parts are the same and the old numbers were wrong,
// so what was taken for them is kept as measured and only labelled with the new ones (the slit line
// for the angled arm, which was worked out from the camera lens and the arm angle, is worked out again).
// ESP_ERR_INVALID_ARG if a number is outside these limits (tilt and arm angle also added together).
#define CAL_LENS_MIN_MM 1
#define CAL_LENS_MAX_MM 200
#define CAL_GRATING_MIN_LINES 50
#define CAL_GRATING_MAX_LINES 2400
#define CAL_ANGLE_MAX_DEG 80
esp_err_t calibration_save_optics(const cm_optics_t *optics, bool relabel);
esp_err_t calibration_save_slit(const cal_slit_t *slit);
esp_err_t calibration_save_smile(const cal_smile_t *smile);
esp_err_t calibration_save_wavelength(const cal_wavelength_t *wl);
// Sets the scan window (raw pixels of this sensor's frame; even numbers, x1/y1 exclusive).
esp_err_t calibration_save_window(int x0, int y0, int x1, int y1);
// what = "registration", "slit", "smile", "wavelength" or "orientation". The slit goes back to the
// frame centre, the orientation to the menuconfig default.
esp_err_t calibration_clear(const char *what);

// True if the registration found the camera looking past the slit along an angled arm.
bool calibration_arm_angled(void);
// Raw column of the slit at raw row y.
double calibration_slit_x(double y);
// Webcam pixel that sees the same point as raw row y of the hyperspectral frame. With an angled
// telescope arm it comes from the registration's arm line and the slit section is not used.
// False if there is no registration.
bool calibration_webcam_point(double y, double *col, double *row);
// How far reg.slit_at moved the slit line to the right, in webcam pixels (included in the above).
double calibration_slit_shift(void);
// Outline of the hyperspectral camera's whole frame on the webcam image, as the registration saw
// it: 4 * per_edge points (see cm_warp_outline). False if there is no registration.
bool calibration_field_outline(int per_edge, double (*pts)[2]);
// Best guess of the wavelength map before a wavelength scan, as nm at column x0 plus nm_per_px
// per column: the last wavelength fit, else worked out from the grating and the camera lens
// (printed spectrograph, with its angled arm), else the Pi's list, else the Pi's numbers.
void calibration_wavelength_prior(double *x0, double *nm0, double *nm_per_px);

// What the present optics should give, worked out from the design (for the web page).
typedef struct {
    double nm_per_px;            // at the middle of the frame
    double nm_mid, nm_lo, nm_hi;         // spectrum that fits across the frame
    double field_deg;            // field of view along the slit, if the slit fills the frame's height
} cal_expected_t;
void calibration_expected(cal_expected_t *e);
