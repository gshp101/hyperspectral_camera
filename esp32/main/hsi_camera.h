// Hyperspectral camera capture over MIPI CSI. Two sensors are supported, picked at start-up
// (menuconfig: Hyperspectral scanner > Hyperspectral camera > Sensor):
//   IMX477  Raspberry Pi HQ Camera, colour (Bayer), 2028x1080 2x2-binned mode, RAW12
//   OV9281  1 MP monochrome global shutter, 1280x800, RAW10
// Frames are kept packed exactly as the sensor sent them; raw_unpack.h turns rows into
// 12-bit values for either sensor (10-bit samples are shifted up by 2).
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "calib_math.h"

typedef enum {
    HSI_SENSOR_NONE = 0,
    HSI_SENSOR_IMX477,
    HSI_SENSOR_OV9281,
} hsi_sensor_t;

// Same numbers as the IMX477's test pattern register. The OV9281 has one pattern (grey bars),
// used for every value but HSI_TEST_PATTERN_OFF.
typedef enum {
    HSI_TEST_PATTERN_OFF = 0,
    HSI_TEST_PATTERN_SOLID = 1,
    HSI_TEST_PATTERN_COLOR_BARS = 2,
    HSI_TEST_PATTERN_GREY_BARS = 3,
    HSI_TEST_PATTERN_PN9 = 4,
} hsi_test_pattern_t;

// Black level of the unpacked 12-bit values; the same for both sensors (IMX477 256 at 12 bits,
// OV9281 64 at 10 bits).
#define HSI_BLACK_LEVEL 256
#define HSI_MAX_WIDTH 2028   // widest frame of any supported sensor mode

typedef struct {
    uint32_t exposure_us;          // requested exposure
    float analog_gain;             // 1.0 = no gain (what the Pi scanner uses)
    hsi_test_pattern_t pattern;    // HSI_TEST_PATTERN_OFF for real images
} hsi_capture_params_t;

typedef struct {
    const uint8_t *data;           // packed CSI-2 RAW12 (2 pixels in 3 bytes) or RAW10 (4 in 5)
    size_t len;
    uint16_t width, height;        // as turned by the orientation below
    cm_orient_t orient;
    uint8_t bits;                  // packing and native bit depth: 12 or 10
    bool mono;                     // true: no colour filter (OV9281)
    uint32_t exposure_us;          // exposure actually applied
    float analog_gain;
    const char *bayer;             // e.g. "BGGR", or "mono"
    const char *sensor;            // "imx477" or "ov9281"
    int64_t capture_time_us;       // esp_timer time at end of frame
} hsi_frame_t;

esp_err_t hsi_camera_init(void);
bool hsi_camera_ready(void);
uint16_t hsi_camera_chip_id(void);
hsi_sensor_t hsi_camera_sensor(void);
// The sensor found, or before one is found the one chosen in menuconfig (IMX477 for "detect").
hsi_sensor_t hsi_camera_sensor_assumed(void);
// "imx477", "ov9281", or "none" before a sensor was found.
const char *hsi_camera_sensor_name(void);
const char *hsi_sensor_name(hsi_sensor_t sensor);
hsi_sensor_t hsi_sensor_from_name(const char *name);   // HSI_SENSOR_NONE if unknown
// Frame size of the sensor in use. Before a sensor is found: the sensor chosen in menuconfig,
// or the IMX477 when it is set to detect.
void hsi_sensor_frame_size(hsi_sensor_t sensor, uint16_t *width, uint16_t *height);
// Frame size of the sensor in use as captures return it: sides swapped when the orientation
// swaps rows and columns.
uint16_t hsi_camera_width(void);
uint16_t hsi_camera_height(void);
// How captured frames are turned, so that the slit runs along the columns and the spectrum along
// the rows however the camera is mounted. Starts as the menuconfig choice (180 degrees or none);
// the registration shot finds the right one and calibration.json keeps it. The sensor does the
// flips; swapping rows and columns is done here after each frame. Same calling rules as
// hsi_camera_capture. Without a camera it only sets what hsi_camera_width/height report.
esp_err_t hsi_camera_set_orientation(cm_orient_t o);
cm_orient_t hsi_camera_orientation(void);
cm_orient_t hsi_camera_default_orientation(void);
// Pixel size in micrometres as the frame sees it (IMX477 binned 2x2: 3.1; OV9281: 3.0).
float hsi_sensor_pixel_um(hsi_sensor_t sensor);
bool hsi_camera_mono(void);
// Colour filter period along a row: 2 for a Bayer sensor, 1 for mono.
int hsi_camera_cfa(void);
// File extension for saved raw frames: "r12" or "r10"; and the "format" written beside them.
const char *hsi_frame_ext(const hsi_frame_t *fr);
const char *hsi_frame_format(const hsi_frame_t *fr);

// What the web page shows to tell whether the camera works.
typedef struct {
    bool ready;
    const char *stage;       // start-up step reached ("running" when ready, else where it stopped)
    const char *error;       // error name from start-up ("ESP_OK" when ready)
    const char *i2c_found;   // addresses that answered on the camera I2C bus, e.g. "0x1a"
    uint32_t frames_ok;      // captures that got a frame
    uint32_t frames_failed;  // captures where no frame arrived over MIPI CSI
} hsi_camera_diag_t;
void hsi_camera_diag(hsi_camera_diag_t *d);
// Captures one frame with the given settings. The returned buffer stays valid
// until the next call. Not thread safe: call from one task at a time.
esp_err_t hsi_camera_capture(const hsi_capture_params_t *params, hsi_frame_t *frame);
