#pragma once
// Pi calibration, loaded from /sdcard/hsi/calibration.json (made by tools/convert_calibration.py).
// Without the file, the Kconfig defaults are used.
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "calib_math.h"

// HQ camera frame size in the scan mode (2028x1080). The slit defaults to the frame centre.
#define CAL_RAW_W 2028
#define CAL_RAW_H 1080

// Registration snapshot (slit and grating out): picam raw pixel -> webcam pixel.
typedef struct {
    bool valid;
    cm_warp_t warp;
    uint16_t webcam_w, webcam_h;      // webcam frame size it was made with
    float ncc, overlap, scale, rotation_deg;
    bool mirrored;
    uint32_t exposure_us;
    char time[24];
} cal_registration_t;

// Where the slit falls on the picam frame when the grating is out.
typedef struct {
    bool measured;                    // true after a slit shot, false = default or set by hand
    double x, dxdy, cy;               // raw column at raw row cy, and raw columns per raw row
    float contrast;
    char time[24];
} cal_slit_t;

// Smile shot (broadband source through slit and grating): spectral shift of each raw row.
typedef struct {
    bool valid;
    cm_smile_t fit;
    uint16_t x0, x1, y0, y1;          // strip it was measured on
    uint32_t exposure_us;
    char time[24];
} cal_smile_t;

typedef struct {
    bool loaded;                 // true when calibration.json was read
    char source[64];             // pickle the JSON was converted from
    uint16_t win_x0, win_y0, win_x1, win_y1;   // raw window (even numbers)
    int16_t band_top, band_bottom;             // scan band rows on the webcam image
    int16_t target_x, target_y, target_r;      // viewfinder target circle (webcam pixels)
    int16_t offset_x, offset_y;                // webcam offset added to the target
    cal_registration_t reg;
    cal_slit_t slit;
    cal_smile_t smile;
} calibration_t;

esp_err_t calibration_load(void);              // call after storage_init; never fails hard
const calibration_t *calibration_get(void);
// Sets the webcam offset so that the target lands on (col,row), like the Pi's setWebcamOffset,
// and writes it back to calibration.json.
esp_err_t calibration_set_offset_at(int col, int row);

// Each of these updates the calibration in memory and writes calibration.json (creating it
// if there was none). The other fields in the file are kept.
esp_err_t calibration_save_registration(const cal_registration_t *reg);
esp_err_t calibration_save_slit(const cal_slit_t *slit);
esp_err_t calibration_save_smile(const cal_smile_t *smile);
// what = "registration", "slit" or "smile". The slit goes back to the frame centre.
esp_err_t calibration_clear(const char *what);

// Raw column of the slit at raw row y.
double calibration_slit_x(double y);
// Webcam pixel that sees the same point as raw row y of the hyperspectral frame.
// False if there is no registration.
bool calibration_webcam_point(double y, double *col, double *row);
