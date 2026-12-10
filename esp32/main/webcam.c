#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "usb/usb_host.h"
#include "usb/uvc_host.h"
#include "driver/jpeg_decode.h"
#include "sdkconfig.h"
#include "webcam.h"
#include "usb_diag.h"

static const char *TAG = "webcam";

#define LATEST_BUF_SIZE (512 * 1024)   // generous for 640x480 MJPEG (typically 30-100 KB)

static struct {
    SemaphoreHandle_t lock;        // protects latest/latest_len/seq
    SemaphoreHandle_t new_frame;   // given on each new frame (binary, for waiters)
    uint8_t *latest;
    size_t latest_len;
    volatile uint32_t seq;
    volatile bool connected;
    uint16_t width, height;
    float fps;
    // decoding
    jpeg_decoder_handle_t jpeg;
    uint8_t *dec_in;
    size_t dec_in_size;
    uint8_t *dec_out;
    size_t dec_out_size;
    uint16_t dec_w, dec_h, dec_stride;
    // diagnostics for the web page
    volatile int usb_devices;      // devices the USB host has enumerated (hub included)
    volatile bool uvc_seen;        // a UVC (video) device was found
    char state[96];                // what the webcam code is doing / why there is no picture
    char formats[384];             // the MJPEG sizes the camera offers
} s;

static void set_state(const char *msg)
{
    if (strncmp(s.state, msg, sizeof(s.state)) != 0) {
        strlcpy(s.state, msg, sizeof(s.state));
        usb_diag_note("webcam: %s", msg);
    }
}

static bool frame_cb(const uvc_host_frame_t *frame, void *user_ctx)
{
    if (frame->data_len > 0 && frame->data_len <= LATEST_BUF_SIZE) {
        xSemaphoreTake(s.lock, portMAX_DELAY);
        memcpy(s.latest, frame->data, frame->data_len);
        s.latest_len = frame->data_len;
        s.seq++;
        xSemaphoreGive(s.lock);
        xSemaphoreGive(s.new_frame);
    }
    return true;   // frame buffer can be reused straight away
}

static void stream_cb(const uvc_host_stream_event_data_t *event, void *user_ctx)
{
    switch (event->type) {
    case UVC_HOST_DEVICE_DISCONNECTED:
        s.connected = false;
        s.uvc_seen = false;
        set_state("webcam disconnected");
        uvc_host_stream_close(event->device_disconnected.stream_hdl);
        break;
    case UVC_HOST_TRANSFER_ERROR:
        ESP_LOGE(TAG, "USB transfer error %d", event->transfer_error.error);
        break;
    default:
        break;
    }
}

static void usb_lib_task(void *arg)
{
    while (true) {
        uint32_t flags = 0;
        usb_host_lib_handle_events(pdMS_TO_TICKS(500), &flags);
        if (flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            usb_host_device_free_all();
        }
        // Count enumerated devices, so the page can tell "nothing plugged in" from
        // "something is there but it is not a usable webcam".
        uint8_t addrs[16];
        int n = 0;
        if (usb_host_device_addr_list_fill(sizeof(addrs), addrs, &n) == ESP_OK && n != s.usb_devices) {
            usb_diag_note("USB devices enumerated: %d", n);
            s.usb_devices = n;
            usb_diag_describe_all();
        }
    }
}

static const char *format_name(enum uvc_host_stream_format f)
{
    switch (f) {
    case UVC_VS_FORMAT_MJPEG: return "MJPEG";
    case UVC_VS_FORMAT_YUY2: return "YUY2";
    case UVC_VS_FORMAT_H264: return "H264";
    case UVC_VS_FORMAT_H265: return "H265";
    case UVC_VS_FORMAT_NV12: return "NV12";
    default: return "?";
    }
}

// Logs every frame size the camera offers and keeps the MJPEG ones for the page.
// Picks the MJPEG size closest to the configured one as a fallback.
static uvc_host_frame_info_t s_frames[32];
static size_t s_frame_count;

static void driver_event_cb(const uvc_host_driver_event_data_t *event, void *user_ctx)
{
    if (event->type != UVC_HOST_DRIVER_EVENT_DEVICE_CONNECTED) {
        return;
    }
    s.uvc_seen = true;
    size_t n = sizeof(s_frames) / sizeof(s_frames[0]);
    if (uvc_host_get_frame_list(event->device_connected.dev_addr, event->device_connected.uvc_stream_index,
                                (uvc_host_frame_info_t (*)[])s_frames, &n) != ESP_OK) {
        n = 0;
    }
    s_frame_count = n;
    usb_diag_note("UVC camera at USB address %u offers %u frame sizes", event->device_connected.dev_addr,
                  (unsigned)n);
    size_t o = 0;
    s.formats[0] = 0;
    for (size_t i = 0; i < n; i++) {
        const uvc_host_frame_info_t *f = &s_frames[i];
        float fps = f->default_interval ? 1e7f / f->default_interval : 0;
        ESP_LOGI(TAG, "  %s %ux%u, default %.1f fps", format_name(f->format), f->h_res, f->v_res, fps);
        if (f->format == UVC_VS_FORMAT_MJPEG && o + 16 < sizeof(s.formats)) {
            o += snprintf(s.formats + o, sizeof(s.formats) - o, "%s%ux%u", o ? " " : "", f->h_res, f->v_res);
        }
    }
    if (o == 0) {
        strlcpy(s.formats, "none (camera has no MJPEG mode)", sizeof(s.formats));
    }
}

// The MJPEG size nearest to the configured one, or false if the camera has none.
static bool nearest_mjpeg(unsigned *w, unsigned *h)
{
    long best = -1;
    for (size_t i = 0; i < s_frame_count; i++) {
        const uvc_host_frame_info_t *f = &s_frames[i];
        if (f->format != UVC_VS_FORMAT_MJPEG) {
            continue;
        }
        long d = labs((long)(f->h_res * f->v_res) - (long)CONFIG_HSI_WEBCAM_WIDTH * CONFIG_HSI_WEBCAM_HEIGHT);
        if (best < 0 || d < best) {
            best = d;
            *w = f->h_res;
            *h = f->v_res;
        }
    }
    return best >= 0;
}

static esp_err_t try_open(unsigned w, unsigned h, float fps, uvc_host_stream_hdl_t *stream)
{
    const uvc_host_stream_config_t cfg = {
        .event_cb = stream_cb,
        .frame_cb = frame_cb,
        .usb = {.vid = UVC_HOST_ANY_VID, .pid = UVC_HOST_ANY_PID, .uvc_stream_index = 0},
        .vs_format = {
            .h_res = w,
            .v_res = h,
            .fps = fps,
            .format = UVC_VS_FORMAT_MJPEG,
        },
        .advanced = {
            .number_of_frame_buffers = 3,
            .frame_size = 0,                    // from the camera's negotiated maximum
            .frame_heap_caps = MALLOC_CAP_SPIRAM,
            .number_of_urbs = 4,
            .urb_size = 10 * 1024,
        },
    };
    return uvc_host_stream_open(&cfg, pdMS_TO_TICKS(2000), stream);
}

// Keeps (re)opening the webcam so it can be plugged in at any time.
// Tries the configured size and frame rate, then the camera's default frame rate,
// then the camera's MJPEG size closest to the configured one.
static void webcam_task(void *arg)
{
    char msg[96];
    while (true) {
        if (s.connected) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        if (s.usb_devices == 0) {
            set_state("no USB device: check the port, the USB jumper and the webcam's power");
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        uvc_host_stream_hdl_t stream = NULL;
        unsigned w = CONFIG_HSI_WEBCAM_WIDTH, h = CONFIG_HSI_WEBCAM_HEIGHT;
        esp_err_t err = try_open(w, h, CONFIG_HSI_WEBCAM_FPS, &stream);
        if (err != ESP_OK && CONFIG_HSI_WEBCAM_FPS != 0) {
            err = try_open(w, h, 0, &stream);
        }
        if (err != ESP_OK && nearest_mjpeg(&w, &h) && (w != CONFIG_HSI_WEBCAM_WIDTH || h != CONFIG_HSI_WEBCAM_HEIGHT)) {
            err = try_open(w, h, 0, &stream);
        }
        if (err != ESP_OK) {
            if (!s.uvc_seen) {
                snprintf(msg, sizeof(msg), "%d USB device(s) found, but none is a UVC webcam", s.usb_devices);
            } else {
                snprintf(msg, sizeof(msg), "webcam found but MJPEG %ux%u would not open (%s)",
                         CONFIG_HSI_WEBCAM_WIDTH, CONFIG_HSI_WEBCAM_HEIGHT, esp_err_to_name(err));
            }
            set_state(msg);
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }
        uvc_host_stream_format_t got = {0};
        uvc_host_stream_format_get(stream, &got);
        s.width = got.h_res;
        s.height = got.v_res;
        s.fps = got.fps;
        err = uvc_host_stream_start(stream);
        if (err == ESP_OK) {
            s.connected = true;
            snprintf(msg, sizeof(msg), "streaming %ux%u MJPEG at %.1f fps", s.width, s.height, s.fps);
            set_state(msg);
        } else {
            snprintf(msg, sizeof(msg), "webcam opened but would not start streaming (%s)", esp_err_to_name(err));
            set_state(msg);
            uvc_host_stream_close(stream);
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }
}

esp_err_t webcam_init(void)
{
    s.lock = xSemaphoreCreateMutex();
    s.new_frame = xSemaphoreCreateBinary();
    s.latest = heap_caps_malloc(LATEST_BUF_SIZE, MALLOC_CAP_SPIRAM);
    ESP_RETURN_ON_FALSE(s.latest, ESP_ERR_NO_MEM, TAG, "no PSRAM for frame");
    set_state("starting USB host");

    jpeg_decode_engine_cfg_t jcfg = {.timeout_ms = 100};
    ESP_RETURN_ON_ERROR(jpeg_new_decoder_engine(&jcfg, &s.jpeg), TAG, "JPEG decoder");
    jpeg_decode_memory_alloc_cfg_t in_cfg = {.buffer_direction = JPEG_DEC_ALLOC_INPUT_BUFFER};
    s.dec_in = jpeg_alloc_decoder_mem(LATEST_BUF_SIZE, &in_cfg, &s.dec_in_size);
    ESP_RETURN_ON_FALSE(s.dec_in, ESP_ERR_NO_MEM, TAG, "no memory for decoder input");

    usb_host_config_t host_cfg = {.intr_flags = ESP_INTR_FLAG_LOWMED};   // default = high-speed port
    ESP_RETURN_ON_ERROR(usb_host_install(&host_cfg), TAG, "USB host");
    xTaskCreate(usb_lib_task, "usb_lib", 4096, NULL, 10, NULL);
    if (usb_diag_start() != ESP_OK) {
        ESP_LOGW(TAG, "USB diagnostics not available");
    }

    uvc_host_driver_config_t uvc_cfg = {
        .driver_task_stack_size = 4096,
        .driver_task_priority = 11,
        .xCoreID = tskNO_AFFINITY,
        .create_background_task = true,
        .event_cb = driver_event_cb,
    };
    ESP_RETURN_ON_ERROR(uvc_host_install(&uvc_cfg), TAG, "UVC driver");
    xTaskCreate(webcam_task, "webcam", 4096, NULL, 8, NULL);
    return ESP_OK;
}

bool webcam_connected(void)
{
    return s.connected;
}

const char *webcam_state(void)
{
    return s.state;
}

const char *webcam_formats(void)
{
    return s.formats;
}

int webcam_usb_devices(void)
{
    return s.usb_devices;
}

void webcam_get_info(uint16_t *width, uint16_t *height, float *fps, uint32_t *frames)
{
    *width = s.width;
    *height = s.height;
    *fps = s.fps;
    *frames = s.seq;
}

static esp_err_t wait_newer(uint32_t seq, uint32_t timeout_ms)
{
    TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    while (s.seq == seq) {
        TickType_t now = xTaskGetTickCount();
        if (now >= deadline || xSemaphoreTake(s.new_frame, deadline - now) != pdTRUE) {
            if (s.seq == seq) {
                return ESP_ERR_TIMEOUT;
            }
        }
    }
    return ESP_OK;
}

esp_err_t webcam_get_jpeg(uint8_t *buf, size_t buf_size, size_t *len, uint32_t *seq, uint32_t timeout_ms)
{
    ESP_RETURN_ON_ERROR(wait_newer(*seq, timeout_ms), TAG, "no new frame");
    esp_err_t err = ESP_OK;
    xSemaphoreTake(s.lock, portMAX_DELAY);
    if (s.latest_len > buf_size) {
        err = ESP_ERR_INVALID_SIZE;
    } else {
        memcpy(buf, s.latest, s.latest_len);
        *len = s.latest_len;
    }
    *seq = s.seq;
    xSemaphoreGive(s.lock);
    return err;
}

esp_err_t webcam_copy_latest_jpeg(uint8_t *buf, size_t buf_size, size_t *len)
{
    esp_err_t err = ESP_OK;
    xSemaphoreTake(s.lock, portMAX_DELAY);
    if (s.latest_len == 0) {
        err = ESP_ERR_NOT_FOUND;
    } else if (s.latest_len > buf_size) {
        err = ESP_ERR_INVALID_SIZE;
    } else {
        memcpy(buf, s.latest, s.latest_len);
        *len = s.latest_len;
    }
    xSemaphoreGive(s.lock);
    return err;
}

esp_err_t webcam_decode(uint32_t *seq, uint32_t timeout_ms, const uint8_t **rgb,
                        uint16_t *width, uint16_t *height, uint16_t *stride)
{
    size_t len = 0;
    ESP_RETURN_ON_ERROR(webcam_get_jpeg(s.dec_in, s.dec_in_size, &len, seq, timeout_ms), TAG, "frame");
    jpeg_decode_picture_info_t info;
    ESP_RETURN_ON_ERROR(jpeg_decoder_get_info(s.dec_in, len, &info), TAG, "JPEG header");
    // The decoder writes whole 16x16 blocks, so size the output for the padded image.
    uint32_t pw = (info.width + 15) & ~15u, ph = (info.height + 15) & ~15u;
    size_t need = pw * ph * 3;
    if (need > s.dec_out_size) {
        if (s.dec_out) {
            free(s.dec_out);
        }
        jpeg_decode_memory_alloc_cfg_t out_cfg = {.buffer_direction = JPEG_DEC_ALLOC_OUTPUT_BUFFER};
        s.dec_out = jpeg_alloc_decoder_mem(need, &out_cfg, &s.dec_out_size);
        ESP_RETURN_ON_FALSE(s.dec_out, ESP_ERR_NO_MEM, TAG, "no memory for decoded frame");
    }
    jpeg_decode_cfg_t dcfg = {
        .output_format = JPEG_DECODE_OUT_FORMAT_RGB888,
        .rgb_order = JPEG_DEC_RGB_ELEMENT_ORDER_RGB,
        .conv_std = JPEG_YUV_RGB_CONV_STD_BT601,
    };
    uint32_t out_len = 0;
    ESP_RETURN_ON_ERROR(jpeg_decoder_process(s.jpeg, &dcfg, s.dec_in, len, s.dec_out, s.dec_out_size, &out_len),
                        TAG, "decode");
    *rgb = s.dec_out;
    *width = info.width;
    *height = info.height;
    *stride = pw;
    return ESP_OK;
}

esp_err_t webcam_grab_center_column(uint8_t *line, size_t line_size, uint16_t *pixels, uint32_t timeout_ms)
{
    static uint32_t seq;
    const uint8_t *rgb;
    uint16_t w, h, stride;
    ESP_RETURN_ON_ERROR(webcam_decode(&seq, timeout_ms, &rgb, &w, &h, &stride), TAG, "decode");
    ESP_RETURN_ON_FALSE(line_size >= (size_t)h * 3, ESP_ERR_INVALID_SIZE, TAG, "line buffer too small");
    const uint8_t *p = rgb + (size_t)(w / 2) * 3;
    for (uint16_t y = 0; y < h; y++, p += (size_t)stride * 3) {
        line[y * 3 + 0] = p[0];
        line[y * 3 + 1] = p[1];
        line[y * 3 + 2] = p[2];
    }
    *pixels = h;
    return ESP_OK;
}

esp_err_t webcam_grab_points(const float *cols, const float *rows, uint16_t n, uint8_t *line, size_t line_size,
                             uint32_t timeout_ms)
{
    static uint32_t seq;
    const uint8_t *rgb;
    uint16_t w, h, stride;
    ESP_RETURN_ON_FALSE(line_size >= (size_t)n * 3, ESP_ERR_INVALID_SIZE, TAG, "line buffer too small");
    ESP_RETURN_ON_ERROR(webcam_decode(&seq, timeout_ms, &rgb, &w, &h, &stride), TAG, "decode");
    for (uint16_t k = 0; k < n; k++) {
        float x = cols[k], y = rows[k];
        uint8_t *o = line + k * 3;
        if (!(x >= 0 && y >= 0 && x <= w - 1 && y <= h - 1)) {
            o[0] = o[1] = o[2] = 0;   // outside the webcam picture
            continue;
        }
        int x0 = (int)x, y0 = (int)y;
        x0 = x0 >= w - 1 ? w - 2 : x0;
        y0 = y0 >= h - 1 ? h - 2 : y0;
        float fx = x - x0, fy = y - y0;
        const uint8_t *p = rgb + ((size_t)y0 * stride + x0) * 3, *q = p + (size_t)stride * 3;
        for (int c = 0; c < 3; c++) {
            float a = p[c] + fx * (p[c + 3] - p[c]);
            float b = q[c] + fx * (q[c + 3] - q[c]);
            o[c] = (uint8_t)(a + fy * (b - a) + 0.5f);
        }
    }
    return ESP_OK;
}
