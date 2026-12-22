#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_timer.h"
#include "esp_cache.h"
#include "esp_heap_caps.h"
#include "esp_ldo_regulator.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/isp.h"
#include "esp_cam_ctlr.h"
#include "esp_cam_ctlr_csi.h"
#include "sdkconfig.h"
#include "imx477.h"
#include "ov9281.h"
#include "hsi_camera.h"
#include "raw_unpack.h"

static const char *TAG = "hsi_camera";

// Frames to throw away after changing exposure or gain, so the new settings
// have taken effect in the frame we keep.
#define SETTLE_FRAMES 2

static struct {
    bool ready;
    hsi_sensor_t sensor;
    uint16_t chip_id;
    imx477_handle_t imx;
    ov9281_handle_t ov;
    uint16_t width, height;
    uint8_t bits;
    esp_cam_ctlr_handle_t csi;
    isp_proc_handle_t isp;
    uint8_t *buf;
    size_t buf_len;
    size_t buf_alloc_len;     // buf_len rounded up to whole cache lines
    cm_orient_t orient;
    bool orient_set;          // false: still the menuconfig default
    bool orient_changed;      // the frame in flight may have the old flips
    uint8_t *turned;          // frame with rows and columns swapped, when the orientation asks for it
    SemaphoreHandle_t done;
    volatile int64_t done_time;
    hsi_capture_params_t current;
    uint32_t applied_exposure_us;
    // diagnostics: where start-up stopped, and which I2C addresses answered
    const char *stage;
    esp_err_t init_err;
    char i2c_found[64];
    uint32_t frames_ok, frames_failed;
} s;

// Lists the 7-bit addresses that answer on the camera I2C bus, e.g. "0x1a 0x50".
static void scan_i2c(i2c_master_bus_handle_t bus)
{
    size_t o = 0;
    s.i2c_found[0] = 0;
    for (uint16_t a = 0x08; a < 0x78; a++) {
        if (i2c_master_probe(bus, a, 20) == ESP_OK && o + 6 < sizeof(s.i2c_found)) {
            o += snprintf(s.i2c_found + o, sizeof(s.i2c_found) - o, "%s0x%02x", o ? " " : "", a);
        }
    }
    ESP_LOGI(TAG, "I2C devices on the camera bus (SDA %d, SCL %d): %s", CONFIG_HSI_CAM_I2C_SDA,
             CONFIG_HSI_CAM_I2C_SCL, o ? s.i2c_found : "none");
}

static bool IRAM_ATTR on_trans_finished(esp_cam_ctlr_handle_t handle, esp_cam_ctlr_trans_t *trans, void *user_data)
{
    if (trans->buffer != s.buf) {
        return false;  // a frame that landed in the driver's own backup buffer
    }
    BaseType_t woken = pdFALSE;
    s.done_time = esp_timer_get_time();
    xSemaphoreGiveFromISR(s.done, &woken);
    return woken == pdTRUE;
}

const char *hsi_sensor_name(hsi_sensor_t sensor)
{
    return sensor == HSI_SENSOR_IMX477 ? "imx477" : sensor == HSI_SENSOR_OV9281 ? "ov9281" : "none";
}

hsi_sensor_t hsi_sensor_from_name(const char *name)
{
    if (name && strcmp(name, "imx477") == 0) {
        return HSI_SENSOR_IMX477;
    }
    if (name && strcmp(name, "ov9281") == 0) {
        return HSI_SENSOR_OV9281;
    }
    return HSI_SENSOR_NONE;
}

// The sensor to assume while none has been found.
static hsi_sensor_t expected_sensor(void)
{
#if CONFIG_HSI_CAM_SENSOR_OV9281
    return HSI_SENSOR_OV9281;
#else
    return HSI_SENSOR_IMX477;
#endif
}

void hsi_sensor_frame_size(hsi_sensor_t sensor, uint16_t *width, uint16_t *height)
{
    if (sensor == HSI_SENSOR_NONE) {
        sensor = expected_sensor();
    }
    if (sensor == HSI_SENSOR_OV9281) {
        *width = OV9281_WIDTH;
        *height = OV9281_HEIGHT;
    } else {
        imx477_mode_info_t mi;
        imx477_get_mode_info(IMX477_MODE_2028x1080, &mi);
        *width = mi.width;
        *height = mi.height;
    }
}

float hsi_sensor_pixel_um(hsi_sensor_t sensor)
{
    if (sensor == HSI_SENSOR_NONE) {
        sensor = expected_sensor();
    }
    return sensor == HSI_SENSOR_OV9281 ? OV9281_PIXEL_UM : 3.1f;   // IMX477: 1.55 um, binned 2x2
}

uint16_t hsi_camera_width(void)
{
    uint16_t w, h;
    hsi_sensor_frame_size(s.sensor, &w, &h);
    return hsi_camera_orientation().transpose ? h : w;
}

uint16_t hsi_camera_height(void)
{
    uint16_t w, h;
    hsi_sensor_frame_size(s.sensor, &w, &h);
    return hsi_camera_orientation().transpose ? w : h;
}

cm_orient_t hsi_camera_default_orientation(void)
{
#if CONFIG_HSI_CAM_ROTATE_180
    return (cm_orient_t){.hflip = true, .vflip = true};
#else
    return (cm_orient_t){0};
#endif
}

cm_orient_t hsi_camera_orientation(void)
{
    return s.orient_set ? s.orient : hsi_camera_default_orientation();
}

static esp_err_t sensor_set_flips(cm_orient_t o)
{
    return s.sensor == HSI_SENSOR_OV9281 ? ov9281_set_orientation(s.ov, o.hflip, o.vflip)
                                         : imx477_set_orientation(s.imx, o.hflip, o.vflip);
}

esp_err_t hsi_camera_set_orientation(cm_orient_t o)
{
    if (cm_orient_code(o) == cm_orient_code(hsi_camera_orientation())) {
        return ESP_OK;
    }
    if (s.ready) {
        if (o.transpose && !s.turned) {
            s.turned = heap_caps_malloc(s.buf_len, MALLOC_CAP_SPIRAM);
            ESP_RETURN_ON_FALSE(s.turned, ESP_ERR_NO_MEM, TAG, "no PSRAM to turn frames");
        }
        ESP_RETURN_ON_ERROR(sensor_set_flips(o), TAG, "flip");
        s.orient_changed = true;
    }
    s.orient = o;
    s.orient_set = true;
    int turns;
    bool mirrored;
    cm_orient_turns(o, &turns, &mirrored);
    ESP_LOGI(TAG, "frames are now turned %d deg clockwise%s: %ux%u", 90 * turns, mirrored ? " and mirrored" : "",
             hsi_camera_width(), hsi_camera_height());
    return ESP_OK;
}

hsi_sensor_t hsi_camera_sensor(void)
{
    return s.sensor;
}

hsi_sensor_t hsi_camera_sensor_assumed(void)
{
    return s.sensor == HSI_SENSOR_NONE ? expected_sensor() : s.sensor;
}

const char *hsi_camera_sensor_name(void)
{
    return hsi_sensor_name(s.sensor);
}

bool hsi_camera_mono(void)
{
    return hsi_camera_sensor_assumed() == HSI_SENSOR_OV9281;
}

int hsi_camera_cfa(void)
{
    return hsi_camera_mono() ? 1 : 2;
}

const char *hsi_frame_ext(const hsi_frame_t *fr)
{
    return fr->bits == 10 ? "r10" : "r12";
}

const char *hsi_frame_format(const hsi_frame_t *fr)
{
    return fr->bits == 10 ? "csi2_raw10_packed" : "csi2_raw12_packed";
}

// Finds the sensor on the camera connector. With the menuconfig choice "detect", the IMX477's
// address is tried first, then the OV9281's two addresses.
static esp_err_t open_sensor(i2c_master_bus_handle_t bus)
{
    bool try_imx = true, try_ov = true;
#if CONFIG_HSI_CAM_SENSOR_IMX477
    try_ov = false;
#elif CONFIG_HSI_CAM_SENSOR_OV9281
    try_imx = false;
#endif
    // Power the connector first so the probes can see the sensor (each driver then cycles it).
#if CONFIG_HSI_CAM_ENABLE_GPIO >= 0
    gpio_config_t io = {.pin_bit_mask = 1ULL << CONFIG_HSI_CAM_ENABLE_GPIO, .mode = GPIO_MODE_OUTPUT};
    gpio_config(&io);
    gpio_set_level(CONFIG_HSI_CAM_ENABLE_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(30));
#endif
    bool detect = try_imx && try_ov;
    if (try_imx && (!detect || i2c_master_probe(bus, IMX477_I2C_ADDR, 50) == ESP_OK)) {
        imx477_config_t cfg = {.bus = bus, .scl_speed_hz = 400000, .enable_gpio = CONFIG_HSI_CAM_ENABLE_GPIO};
        if (imx477_new(&cfg, &s.imx) == ESP_OK) {
            s.sensor = HSI_SENSOR_IMX477;
            imx477_read_chip_id(s.imx, &s.chip_id);
            return ESP_OK;
        }
    }
    if (try_ov) {
        const uint16_t addrs[2] = {CONFIG_HSI_OV9281_I2C_ADDR,
                                   CONFIG_HSI_OV9281_I2C_ADDR == OV9281_I2C_ADDR ? OV9281_I2C_ADDR_ALT : OV9281_I2C_ADDR};
        for (int i = 0; i < 2; i++) {
            if (detect && i2c_master_probe(bus, addrs[i], 50) != ESP_OK) {
                continue;
            }
            ov9281_config_t cfg = {.bus = bus, .scl_speed_hz = 400000, .enable_gpio = CONFIG_HSI_CAM_ENABLE_GPIO,
                                   .i2c_addr = addrs[i]};
            if (ov9281_new(&cfg, &s.ov) == ESP_OK) {
                s.sensor = HSI_SENSOR_OV9281;
                ov9281_read_chip_id(s.ov, &s.chip_id);
                return ESP_OK;
            }
        }
    }
    ESP_LOGE(TAG, "no %s found on the camera I2C bus (SDA %d, SCL %d)",
             detect ? "IMX477 or OV9281" : try_imx ? "IMX477" : "OV9281", CONFIG_HSI_CAM_I2C_SDA, CONFIG_HSI_CAM_I2C_SCL);
    return ESP_ERR_NOT_FOUND;
}

static esp_err_t sensor_set_exposure(uint32_t us, uint32_t *applied)
{
    return s.sensor == HSI_SENSOR_OV9281 ? ov9281_set_exposure_us(s.ov, us, applied)
                                         : imx477_set_exposure_us(s.imx, us, applied);
}

static esp_err_t sensor_set_gain(float gain)
{
    return s.sensor == HSI_SENSOR_OV9281 ? ov9281_set_analog_gain(s.ov, gain) : imx477_set_analog_gain(s.imx, gain);
}

static esp_err_t sensor_set_pattern(hsi_test_pattern_t p)
{
    if (s.sensor == HSI_SENSOR_OV9281) {
        return ov9281_set_test_pattern(s.ov, p == HSI_TEST_PATTERN_OFF ? OV9281_TEST_PATTERN_OFF : OV9281_TEST_PATTERN_BARS);
    }
    return imx477_set_test_pattern(s.imx, (imx477_test_pattern_t)p);
}

static const char *sensor_bayer(void)
{
    if (s.sensor == HSI_SENSOR_OV9281) {
        return "mono";
    }
    const char *order = imx477_bayer_order(s.imx);
    if (hsi_camera_orientation().transpose) {   // the two greens swap places
        order = strcmp(order, "GRBG") == 0 ? "GBRG" : strcmp(order, "GBRG") == 0 ? "GRBG" : order;
    }
    return order;
}

static esp_err_t camera_init(void);

esp_err_t hsi_camera_init(void)
{
    s.init_err = camera_init();
    if (s.init_err != ESP_OK) {
        ESP_LOGE(TAG, "camera start-up stopped at \"%s\": %s", s.stage, esp_err_to_name(s.init_err));
    }
    return s.init_err;
}

static esp_err_t camera_init(void)
{
    s.stage = "MIPI PHY power (LDO)";
    // MIPI CSI PHY supply from the P4's internal LDO.
    esp_ldo_channel_handle_t ldo = NULL;
    esp_ldo_channel_config_t ldo_cfg = {
        .chan_id = CONFIG_HSI_MIPI_LDO_CHAN,
        .voltage_mv = CONFIG_HSI_MIPI_LDO_MV,
    };
    ESP_RETURN_ON_ERROR(esp_ldo_acquire_channel(&ldo_cfg, &ldo), TAG, "MIPI LDO");

    s.stage = "I2C bus";
    i2c_master_bus_handle_t bus = NULL;
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = CONFIG_HSI_CAM_I2C_PORT,
        .sda_io_num = CONFIG_HSI_CAM_I2C_SDA,
        .scl_io_num = CONFIG_HSI_CAM_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_cfg, &bus), TAG, "camera I2C bus");
#if CONFIG_HSI_CAM_SENSOR_IMX477
    s.stage = "IMX477 on I2C (address 0x1a)";
#elif CONFIG_HSI_CAM_SENSOR_OV9281
    s.stage = "OV9281 on I2C (address 0x60 or 0x70)";
#else
    s.stage = "sensor detection on I2C (IMX477 0x1a, OV9281 0x60/0x70)";
#endif
    esp_err_t found = open_sensor(bus);
    scan_i2c(bus);   // after open_sensor, which powers the camera up if an enable pin is set
    ESP_RETURN_ON_ERROR(found, TAG, "camera not found; check cable, power enable and I2C pins");
    s.stage = "sensor mode registers";

    int lanes, lane_mbps;
    cam_ctlr_color_t csi_color;
    isp_color_t isp_color;
    if (s.sensor == HSI_SENSOR_OV9281) {
        // Full 1280x800 RAW10, rotated like the HQ camera until the calibration says otherwise.
        ESP_RETURN_ON_ERROR(sensor_set_flips(hsi_camera_orientation()), TAG, "flip");
        ESP_RETURN_ON_ERROR(ov9281_init_mode(s.ov), TAG, "mode");
        s.width = OV9281_WIDTH;
        s.height = OV9281_HEIGHT;
        s.bits = 10;
        lanes = OV9281_DATA_LANES;
        lane_mbps = OV9281_LANE_MBPS;
        csi_color = CAM_CTLR_COLOR_RAW10;
        isp_color = ISP_COLOR_RAW10;
    } else {
        // Same mode and orientation as the Pi scanner (2028x1080, rotated 180 degrees),
        // so the calibration window from the Pi still applies.
        imx477_mode_info_t mi;
        ESP_RETURN_ON_ERROR(imx477_set_mode(s.imx, IMX477_MODE_2028x1080), TAG, "mode");
        imx477_get_mode_info(IMX477_MODE_2028x1080, &mi);
        ESP_RETURN_ON_ERROR(sensor_set_flips(hsi_camera_orientation()), TAG, "flip");
        s.width = mi.width;
        s.height = mi.height;
        s.bits = IMX477_BITS_PER_PIXEL;
        lanes = IMX477_DATA_LANES;
        lane_mbps = IMX477_LANE_MBPS;
        csi_color = CAM_CTLR_COLOR_RAW12;
        isp_color = ISP_COLOR_RAW12;
    }

    s.stage = "MIPI CSI controller";
    esp_cam_ctlr_csi_config_t csi_cfg = {
        .ctlr_id = 0,
        .h_res = s.width,
        .v_res = s.height,
        .data_lane_num = lanes,
        .lane_bit_rate_mbps = lane_mbps,
        .input_data_color_type = csi_color,
        .output_data_color_type = csi_color,
        .queue_items = 1,
        .byte_swap_en = false,
        .bk_buffer_dis = false,   // frames we don't ask for go to the driver's backup buffer
    };
    ESP_RETURN_ON_ERROR(esp_cam_new_csi_ctlr(&csi_cfg, &s.csi), TAG, "CSI controller");

    // RAW data straight to memory: the ISP is bypassed but must still be set up.
    s.stage = "ISP";
    esp_isp_processor_cfg_t isp_cfg = {
        .clk_hz = 80 * 1000 * 1000,
        .input_data_source = ISP_INPUT_DATA_SOURCE_CSI,
        .input_data_color_type = isp_color,
        .output_data_color_type = isp_color,
        .has_line_start_packet = false,
        .has_line_end_packet = false,
        .h_res = s.width,
        .v_res = s.height,
        .flags.bypass_isp = true,
    };
    ESP_RETURN_ON_ERROR(esp_isp_new_processor(&isp_cfg, &s.isp), TAG, "ISP");
    // No esp_isp_enable(): ESP-IDF refuses it for a bypassed ISP (ESP_ERR_INVALID_STATE).
    // Creating the processor already sets up the input path the CSI data goes through.

    s.stage = "frame buffer";
    s.done = xSemaphoreCreateBinary();
    esp_cam_ctlr_evt_cbs_t cbs = {
        // No on_get_new_trans: the driver then takes buffers from esp_cam_ctlr_receive()'s
        // queue, and uses its backup buffer when nothing is queued.
        .on_trans_finished = on_trans_finished,
    };
    ESP_RETURN_ON_ERROR(esp_cam_ctlr_register_event_callbacks(s.csi, &cbs, NULL), TAG, "callbacks");
    ESP_RETURN_ON_ERROR(esp_cam_ctlr_enable(s.csi), TAG, "CSI enable");

    ESP_RETURN_ON_ERROR(esp_cam_ctlr_get_frame_buffer_len(s.csi, &s.buf_len), TAG, "fb len");
    // The CSI driver syncs the cache over the whole buffer after every frame, and that
    // asserts unless the buffer starts and ends on a cache line (64 bytes in PSRAM).
    // esp_cam_ctlr_alloc_buffer() doesn't align it, so allocate it here.
    const size_t align = 128;   // a multiple of the P4's cache line sizes
    size_t alloc_len = (s.buf_len + align - 1) / align * align;
    s.buf = heap_caps_aligned_calloc(align, 1, alloc_len, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
    s.buf_alloc_len = alloc_len;
    ESP_RETURN_ON_FALSE(s.buf, ESP_ERR_NO_MEM, TAG, "no PSRAM for %u byte frame", (unsigned)s.buf_len);

    s.current = (hsi_capture_params_t){.exposure_us = 66666, .analog_gain = 1.0f, .pattern = HSI_TEST_PATTERN_OFF};
    sensor_set_exposure(s.current.exposure_us, &s.applied_exposure_us);
    sensor_set_gain(s.current.analog_gain);
    sensor_set_pattern(s.current.pattern);

    s.stage = "start streaming";
    ESP_RETURN_ON_ERROR(esp_cam_ctlr_start(s.csi), TAG, "CSI start");
    esp_err_t err = s.sensor == HSI_SENSOR_OV9281 ? ov9281_stream(s.ov, true) : imx477_stream(s.imx, true);
    ESP_RETURN_ON_ERROR(err, TAG, "stream on");

    s.stage = "running";
    s.ready = true;
    ESP_LOGI(TAG, "camera ready: %s %ux%u RAW%u, %u byte frames, %s", hsi_camera_sensor_name(), s.width, s.height,
             s.bits, (unsigned)s.buf_len, sensor_bayer());
    return ESP_OK;
}

bool hsi_camera_ready(void)
{
    return s.ready;
}

uint16_t hsi_camera_chip_id(void)
{
    return s.chip_id;
}

void hsi_camera_diag(hsi_camera_diag_t *d)
{
    *d = (hsi_camera_diag_t){
        .ready = s.ready,
        .stage = s.stage ? s.stage : "not started",
        .error = esp_err_to_name(s.init_err),
        .i2c_found = s.i2c_found,
        .frames_ok = s.frames_ok,
        .frames_failed = s.frames_failed,
    };
}

static esp_err_t grab_one(uint32_t timeout_ms)
{
    esp_cam_ctlr_trans_t trans = {.buffer = s.buf, .buflen = s.buf_alloc_len};
    xSemaphoreTake(s.done, 0);
    ESP_RETURN_ON_ERROR(esp_cam_ctlr_receive(s.csi, &trans, timeout_ms), TAG, "receive");
    if (xSemaphoreTake(s.done, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

esp_err_t hsi_camera_capture(const hsi_capture_params_t *params, hsi_frame_t *frame)
{
    ESP_RETURN_ON_FALSE(s.ready, ESP_ERR_INVALID_STATE, TAG, "camera not ready");
    int settle = s.orient_changed ? SETTLE_FRAMES : 0;
    if (params->exposure_us != s.current.exposure_us) {
        ESP_RETURN_ON_ERROR(sensor_set_exposure(params->exposure_us, &s.applied_exposure_us), TAG, "exposure");
        settle = SETTLE_FRAMES;
    }
    if (params->analog_gain != s.current.analog_gain) {
        ESP_RETURN_ON_ERROR(sensor_set_gain(params->analog_gain), TAG, "gain");
        settle = SETTLE_FRAMES;
    }
    if (params->pattern != s.current.pattern) {
        ESP_RETURN_ON_ERROR(sensor_set_pattern(params->pattern), TAG, "pattern");
        settle = SETTLE_FRAMES;
    }
    s.current = *params;

    // Allow two frame times plus margin per grab.
    uint32_t timeout_ms = 2 * (s.applied_exposure_us / 1000) + 500;
    for (int i = 0; i <= settle; i++) {
        esp_err_t err = grab_one(timeout_ms);
        if (err != ESP_OK) {
            s.frames_failed++;
            ESP_LOGE(TAG, "no frame from the sensor over MIPI CSI (%s)", esp_err_to_name(err));
            return err;
        }
    }
    s.frames_ok++;
    s.orient_changed = false;
    esp_cache_msync(s.buf, s.buf_alloc_len, ESP_CACHE_MSYNC_FLAG_DIR_M2C);
    const cm_orient_t orient = hsi_camera_orientation();
    if (orient.transpose) {
        raw_transpose(s.buf, s.width, s.height, s.bits, s.turned);
    }

    *frame = (hsi_frame_t){
        .data = orient.transpose ? s.turned : s.buf,
        .len = s.buf_len,
        .width = orient.transpose ? s.height : s.width,
        .height = orient.transpose ? s.width : s.height,
        .orient = orient,
        .bits = s.bits,
        .mono = s.sensor == HSI_SENSOR_OV9281,
        .exposure_us = s.applied_exposure_us,
        .analog_gain = params->analog_gain,
        .bayer = sensor_bayer(),
        .sensor = hsi_camera_sensor_name(),
        .capture_time_us = s.done_time,
    };
    return ESP_OK;
}
