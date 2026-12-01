#include <inttypes.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_check.h"
#include "ov9281.h"
#include "ov9281_regs.h"

static const char *TAG = "ov9281";

#define REG_MODE_SELECT      0x0100
#define REG_SW_RESET         0x0103
#define REG_CHIP_ID_H        0x300a
#define REG_CHIP_ID_L        0x300b
#define REG_EXPOSURE         0x3500   // 24 bit: lines << 4 (low 4 bits are fractions of a line)
#define REG_GAIN             0x3509   // gain = code / 16 (0x3503 bit 3 set)
#define REG_HTS              0x380c   // 16 bit: line length in units of 2 pixels
#define REG_VTS              0x380e   // 16 bit: frame length in lines
#define REG_TIMING_FORMAT_1  0x3820   // bit 2: vertical flip
#define REG_TIMING_FORMAT_2  0x3821   // bit 2: horizontal mirror
#define REG_MIPI_CTRL00      0x4800   // bit 5: gated (non-continuous) clock
#define REG_TEST_PATTERN     0x5e00   // bit 7: enable

#define FLIP_BIT             0x04
// Line length 1456 pixels (the 1280 active plus the shortest blanking the Linux driver allows
// with a continuous clock): 9.1 us per line at 160 MHz.
#define LINE_LENGTH_PIX      1456
// Frame length for 60 fps, and the longest the sensor takes (Linux: height + 51540).
#define FRAME_LENGTH_MIN     1822
#define FRAME_LENGTH_MAX     (OV9281_HEIGHT + 51540)
#define EXPOSURE_OFFSET      25       // exposure must be at least this many lines below frame length
#define EXPOSURE_MIN         4
#define GAIN_CODE_MIN        0x10
#define GAIN_CODE_MAX        0xff

struct ov9281_dev {
    i2c_master_dev_handle_t i2c;
    int enable_gpio;
    bool hflip, vflip;
};

esp_err_t ov9281_write_reg8(ov9281_handle_t dev, uint16_t reg, uint8_t val)
{
    uint8_t buf[3] = {reg >> 8, reg & 0xff, val};
    return i2c_master_transmit(dev->i2c, buf, sizeof(buf), 100);
}

static esp_err_t write_reg16(ov9281_handle_t dev, uint16_t reg, uint16_t val)
{
    uint8_t buf[4] = {reg >> 8, reg & 0xff, val >> 8, val & 0xff};
    return i2c_master_transmit(dev->i2c, buf, sizeof(buf), 100);
}

esp_err_t ov9281_read_reg8(ov9281_handle_t dev, uint16_t reg, uint8_t *val)
{
    uint8_t addr[2] = {reg >> 8, reg & 0xff};
    return i2c_master_transmit_receive(dev->i2c, addr, 2, val, 1, 100);
}

static esp_err_t write_table(ov9281_handle_t dev, const ov9281_reg_t *regs, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        esp_err_t err = ov9281_write_reg8(dev, regs[i].addr, regs[i].val);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "write 0x%04x failed: %s", regs[i].addr, esp_err_to_name(err));
            return err;
        }
    }
    return ESP_OK;
}

esp_err_t ov9281_new(const ov9281_config_t *config, ov9281_handle_t *ret)
{
    ESP_RETURN_ON_FALSE(config && config->bus && ret, ESP_ERR_INVALID_ARG, TAG, "bad args");
    struct ov9281_dev *dev = calloc(1, sizeof(*dev));
    ESP_RETURN_ON_FALSE(dev, ESP_ERR_NO_MEM, TAG, "no mem");
    dev->enable_gpio = config->enable_gpio;

    if (dev->enable_gpio >= 0) {
        gpio_config_t io = {.pin_bit_mask = 1ULL << dev->enable_gpio, .mode = GPIO_MODE_OUTPUT};
        gpio_config(&io);
        gpio_set_level(dev->enable_gpio, 0);
        vTaskDelay(pdMS_TO_TICKS(10));
        gpio_set_level(dev->enable_gpio, 1);
        vTaskDelay(pdMS_TO_TICKS(20));  // regulators, oscillator and the sensor's own reset
    }

    i2c_device_config_t dcfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = config->i2c_addr ? config->i2c_addr : OV9281_I2C_ADDR,
        .scl_speed_hz = config->scl_speed_hz ? config->scl_speed_hz : 400000,
    };
    esp_err_t err = i2c_master_bus_add_device(config->bus, &dcfg, &dev->i2c);
    if (err != ESP_OK) {
        free(dev);
        return err;
    }

    uint16_t id = 0;
    err = ov9281_read_chip_id(dev, &id);
    if (err != ESP_OK || id != OV9281_CHIP_ID) {
        ESP_LOGE(TAG, "sensor not found at 0x%02x (err %s, id 0x%04x)", dcfg.device_address, esp_err_to_name(err), id);
        ov9281_del(dev);
        return err != ESP_OK ? err : ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "found OV9281 at 0x%02x, chip id 0x%04x", dcfg.device_address, id);
    *ret = dev;
    return ESP_OK;
}

void ov9281_del(ov9281_handle_t dev)
{
    if (!dev) {
        return;
    }
    if (dev->i2c) {
        ov9281_write_reg8(dev, REG_MODE_SELECT, 0);
        i2c_master_bus_rm_device(dev->i2c);
    }
    if (dev->enable_gpio >= 0) {
        gpio_set_level(dev->enable_gpio, 0);
    }
    free(dev);
}

esp_err_t ov9281_read_chip_id(ov9281_handle_t dev, uint16_t *chip_id)
{
    uint8_t hi = 0, lo = 0;
    ESP_RETURN_ON_ERROR(ov9281_read_reg8(dev, REG_CHIP_ID_H, &hi), TAG, "read id");
    ESP_RETURN_ON_ERROR(ov9281_read_reg8(dev, REG_CHIP_ID_L, &lo), TAG, "read id");
    *chip_id = (hi << 8) | lo;
    return ESP_OK;
}

esp_err_t ov9281_init_mode(ov9281_handle_t dev)
{
    ESP_RETURN_ON_ERROR(ov9281_write_reg8(dev, REG_SW_RESET, 1), TAG, "reset");
    vTaskDelay(pdMS_TO_TICKS(5));
    ESP_RETURN_ON_ERROR(ov9281_write_reg8(dev, REG_MODE_SELECT, 0), TAG, "standby");
    // Continuous MIPI clock (the P4's CSI receiver handles either).
    ESP_RETURN_ON_ERROR(ov9281_write_reg8(dev, REG_MIPI_CTRL00, 0), TAG, "mipi ctrl");
    ESP_RETURN_ON_ERROR(write_table(dev, ov9281_common_regs, OV9281_COMMON_REGS_LEN), TAG, "common regs");
    ESP_RETURN_ON_ERROR(write_table(dev, ov9281_raw10_regs, OV9281_RAW10_REGS_LEN), TAG, "raw10 regs");
    ESP_RETURN_ON_ERROR(write_table(dev, ov9281_mode_1280x800_regs, OV9281_MODE_1280X800_REGS_LEN), TAG, "mode regs");
    ESP_RETURN_ON_ERROR(write_reg16(dev, REG_HTS, LINE_LENGTH_PIX / 2), TAG, "line length");
    ESP_RETURN_ON_ERROR(write_reg16(dev, REG_VTS, FRAME_LENGTH_MIN), TAG, "frame length");
    ESP_RETURN_ON_ERROR(ov9281_set_orientation(dev, dev->hflip, dev->vflip), TAG, "orientation");
    ESP_LOGI(TAG, "mode %ux%u RAW10 set", OV9281_WIDTH, OV9281_HEIGHT);
    return ESP_OK;
}

esp_err_t ov9281_set_exposure_us(ov9281_handle_t dev, uint32_t exposure_us, uint32_t *applied_us)
{
    // line time = LINE_LENGTH_PIX / pixel rate
    uint64_t lines = ((uint64_t)exposure_us * (OV9281_PIXEL_RATE_HZ / 1000000u)) / LINE_LENGTH_PIX;
    if (lines < EXPOSURE_MIN) {
        lines = EXPOSURE_MIN;
    }
    if (lines > FRAME_LENGTH_MAX - EXPOSURE_OFFSET) {
        ESP_LOGW(TAG, "exposure %" PRIu32 " us too long, clamping", exposure_us);
        lines = FRAME_LENGTH_MAX - EXPOSURE_OFFSET;
    }
    uint32_t frame_length = lines + EXPOSURE_OFFSET;
    if (frame_length < FRAME_LENGTH_MIN) {
        frame_length = FRAME_LENGTH_MIN;
    }
    // No group hold: the caller drops the frames that straddle the change.
    esp_err_t err = write_reg16(dev, REG_VTS, (uint16_t)frame_length);
    uint32_t e = (uint32_t)lines << 4;
    if (err == ESP_OK) {
        err = ov9281_write_reg8(dev, REG_EXPOSURE, (e >> 16) & 0x0f);
    }
    if (err == ESP_OK) {
        err = ov9281_write_reg8(dev, REG_EXPOSURE + 1, (e >> 8) & 0xff);
    }
    if (err == ESP_OK) {
        err = ov9281_write_reg8(dev, REG_EXPOSURE + 2, e & 0xff);
    }
    if (applied_us) {
        *applied_us = (uint32_t)(lines * LINE_LENGTH_PIX / (OV9281_PIXEL_RATE_HZ / 1000000u));
    }
    return err;
}

esp_err_t ov9281_set_analog_gain(ov9281_handle_t dev, float gain)
{
    int code = (int)(gain * 16.0f + 0.5f);
    code = code < GAIN_CODE_MIN ? GAIN_CODE_MIN : code > GAIN_CODE_MAX ? GAIN_CODE_MAX : code;
    return ov9281_write_reg8(dev, REG_GAIN, (uint8_t)code);
}

esp_err_t ov9281_set_orientation(ov9281_handle_t dev, bool hflip, bool vflip)
{
    dev->hflip = hflip;
    dev->vflip = vflip;
    // The mode table leaves 0x3820 at 0x40 and 0x3821 at 0x00; only the flip bits change.
    ESP_RETURN_ON_ERROR(ov9281_write_reg8(dev, REG_TIMING_FORMAT_1, 0x40 | (vflip ? FLIP_BIT : 0)), TAG, "vflip");
    return ov9281_write_reg8(dev, REG_TIMING_FORMAT_2, hflip ? FLIP_BIT : 0);
}

esp_err_t ov9281_set_test_pattern(ov9281_handle_t dev, ov9281_test_pattern_t pattern)
{
    return ov9281_write_reg8(dev, REG_TEST_PATTERN, pattern == OV9281_TEST_PATTERN_OFF ? 0x00 : 0x80);
}

esp_err_t ov9281_stream(ov9281_handle_t dev, bool on)
{
    return ov9281_write_reg8(dev, REG_MODE_SELECT, on ? 1 : 0);
}
