// Driver for the OmniVision OV9281 (1 MP monochrome global shutter) on the ESP32-P4, as sold
// on Raspberry Pi style boards (Arducam, Innomaker, Waveshare, ...) with the 15-pin camera
// connector and an on-board 24 MHz oscillator. Talks to the sensor over I2C only; image data
// arrives on MIPI CSI and is received by the application (see main/hsi_camera.c).
//
// One mode: the full 1280x800 array, RAW10, 2 lanes at 800 Mbit/s each. RAW10 is the sensor's
// full bit depth (the esp_cam_sensor driver in ESP-IDF only offers RAW8 at 1280x720 or less,
// and no exposure longer than one frame time, which is why this driver exists).
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

#define OV9281_I2C_ADDR         0x60        // SID pin low, as on the Pi boards; 0x70 with SID high
#define OV9281_I2C_ADDR_ALT     0x70
#define OV9281_CHIP_ID          0x9281
#define OV9281_LINK_FREQ_HZ     400000000u  // CSI-2 clock; lane bit rate is twice this
#define OV9281_LANE_MBPS        (OV9281_LINK_FREQ_HZ * 2 / 1000000)
#define OV9281_DATA_LANES       2
#define OV9281_BITS_PER_PIXEL   10
// Pixel rate for RAW10 over 2 lanes: link * 2 * lanes / 10.
#define OV9281_PIXEL_RATE_HZ    (OV9281_LINK_FREQ_HZ * 2 * OV9281_DATA_LANES / OV9281_BITS_PER_PIXEL)
#define OV9281_WIDTH            1280
#define OV9281_HEIGHT           800
#define OV9281_BLACK_LEVEL      64          // 10-bit black level target (register 0x4003)
// Size of one pixel, in micrometres (for comparing with other sensors behind the same optics).
#define OV9281_PIXEL_UM         3.0f

typedef enum {
    OV9281_TEST_PATTERN_OFF = 0,
    OV9281_TEST_PATTERN_BARS = 1,   // vertical grey bars
} ov9281_test_pattern_t;

typedef struct {
    i2c_master_bus_handle_t bus;   // I2C bus the camera connector is on
    uint32_t scl_speed_hz;         // 0 selects 400 kHz
    int enable_gpio;               // CAM_GPIO / power enable pin on the camera connector, -1 if not wired
    uint16_t i2c_addr;             // 0 selects OV9281_I2C_ADDR
} ov9281_config_t;

typedef struct ov9281_dev *ov9281_handle_t;

esp_err_t ov9281_new(const ov9281_config_t *config, ov9281_handle_t *ret);
void ov9281_del(ov9281_handle_t dev);

esp_err_t ov9281_read_chip_id(ov9281_handle_t dev, uint16_t *chip_id);

// Resets the sensor and writes the 1280x800 RAW10 settings. Sensor stays in standby.
esp_err_t ov9281_init_mode(ov9281_handle_t dev);

// Exposure in microseconds. The frame length is stretched when the exposure needs it; the
// longest exposure is about 476 ms. Returns the exposure actually applied (whole lines) in
// *applied_us if not NULL.
esp_err_t ov9281_set_exposure_us(ov9281_handle_t dev, uint32_t exposure_us, uint32_t *applied_us);
// Analogue gain, 1.0 to 15.9 in steps of 1/16.
esp_err_t ov9281_set_analog_gain(ov9281_handle_t dev, float gain);
esp_err_t ov9281_set_orientation(ov9281_handle_t dev, bool hflip, bool vflip);
esp_err_t ov9281_set_test_pattern(ov9281_handle_t dev, ov9281_test_pattern_t pattern);
esp_err_t ov9281_stream(ov9281_handle_t dev, bool on);

// Raw register access for bring-up and debugging.
esp_err_t ov9281_write_reg8(ov9281_handle_t dev, uint16_t reg, uint8_t val);
esp_err_t ov9281_read_reg8(ov9281_handle_t dev, uint16_t reg, uint8_t *val);

#ifdef __cplusplus
}
#endif
