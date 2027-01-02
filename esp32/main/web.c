#include <ctype.h>
#include <math.h>
#include <dirent.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"
#include "hsi_camera.h"
#include "raw_unpack.h"
#include "stepper.h"
#include "webcam.h"
#include "usb_diag.h"
#include "scan.h"
#include "calibration.h"
#include "cal_steps.h"
#include "esp_heap_caps.h"
#include "storage.h"
#include "net.h"
#include "web.h"
#include "c6_update.h"
#include "huff_deflate.h"

static const char *TAG = "web";
static SemaphoreHandle_t s_capture_lock;

extern const char index_html_start[] asm("_binary_index_html_start");
extern const char index_html_end[] asm("_binary_index_html_end");

static void url_decode(char *s)
{
    char *o = s;
    for (; *s; s++) {
        if (*s == '+') {
            *o++ = ' ';
        } else if (*s == '%' && isxdigit((unsigned char)s[1]) && isxdigit((unsigned char)s[2])) {
            char hex[3] = {s[1], s[2], 0};
            *o++ = (char)strtol(hex, NULL, 16);
            s += 2;
        } else {
            *o++ = *s;
        }
    }
    *o = 0;
}

static bool query_param(httpd_req_t *req, const char *key, char *val, size_t len)
{
    char q[256];
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK) {
        return false;
    }
    if (httpd_query_key_value(q, key, val, len) != ESP_OK) {
        return false;
    }
    url_decode(val);
    return true;
}

static void json_escape(const char *in, char *out, size_t len)
{
    size_t o = 0;
    for (; *in && o + 7 < len; in++) {
        unsigned char c = (unsigned char)*in;
        if (c == '"' || c == '\\') {
            out[o++] = '\\';
            out[o++] = c;
        } else if (c < 0x20) {
            o += snprintf(out + o, len - o, "\\u%04x", c);
        } else {
            out[o++] = c;
        }
    }
    out[o] = 0;
}

static esp_err_t send_json(httpd_req_t *req, const char *status, const char *body)
{
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, body);
}

static esp_err_t index_get(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, index_html_start, index_html_end - index_html_start);
}

static esp_err_t status_get(httpd_req_t *req)
{
    hsi_camera_diag_t cam;
    hsi_camera_diag(&cam);
    uint64_t total = 0, free_b = 0;
    if (storage_ready()) {
        storage_space(&total, &free_b);
    }
    char ts[32];
    time_t now = time(NULL);
    strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M:%S", localtime(&now));
    char body[768];
    snprintf(body, sizeof(body),
             "{\"camera\":%s,\"sensor\":\"%s\",\"raw_size\":[%u,%u],\"mono\":%s,\"chip_id\":\"0x%04x\","
             "\"camera_stage\":\"%s\",\"camera_error\":\"%s\",\"camera_i2c_found\":\"%s\","
             "\"camera_frames_ok\":%lu,\"camera_frames_failed\":%lu,"
             "\"sd\":%s,\"sd_total_mb\":%llu,\"sd_free_mb\":%llu,"
             "\"wifi\":\"%s\",\"ip\":\"%s\",\"time\":\"%s\",\"uptime_s\":%lld}",
             hsi_camera_ready() ? "true" : "false", hsi_camera_sensor_name(), hsi_camera_width(), hsi_camera_height(),
             hsi_camera_mono() ? "true" : "false", hsi_camera_chip_id(), cam.stage, cam.error, cam.i2c_found,
             (unsigned long)cam.frames_ok, (unsigned long)cam.frames_failed, storage_ready() ? "true" : "false",
             total >> 20, free_b >> 20, net_mode(), net_ip(), ts,
             esp_timer_get_time() / 1000000);
    return send_json(req, "200 OK", body);
}

// Lets the browser set the clock when there is no internet for SNTP (access point mode).
static esp_err_t time_post(httpd_req_t *req)
{
    char v[24];
    if (!query_param(req, "epoch_ms", v, sizeof(v))) {
        return send_json(req, "400 Bad Request", "{\"error\":\"epoch_ms missing\"}");
    }
    long long ms = atoll(v);
    struct timeval tv = {.tv_sec = ms / 1000, .tv_usec = (ms % 1000) * 1000};
    settimeofday(&tv, NULL);
    return send_json(req, "200 OK", "{\"ok\":true}");
}

static esp_err_t write_file(const char *path, const void *data, size_t len)
{
    FILE *f = fopen(path, "wb");
    if (!f) {
        return ESP_FAIL;
    }
    size_t n = fwrite(data, 1, len, f);
    fclose(f);
    return n == len ? ESP_OK : ESP_FAIL;
}

// GET /api/capture?exposure=66666&gain=1.0&pattern=0&comment=...
// Captures one raw frame and saves IMG_nnnnn.r12 (HQ camera, packed RAW12) or IMG_nnnnn.r10
// (OV9281, packed RAW10), and IMG_nnnnn.json.
static esp_err_t capture_get(httpd_req_t *req)
{
    if (!hsi_camera_ready() || !storage_ready()) {
        return send_json(req, "503 Service Unavailable", "{\"error\":\"camera or SD card not ready\"}");
    }
    if (scan_running() || calsteps_busy()) {
        return send_json(req, "409 Conflict", "{\"error\":\"a scan or calibration shot is running\"}");
    }
    char v[128];
    hsi_capture_params_t p = {.exposure_us = 66666, .analog_gain = 1.0f, .pattern = HSI_TEST_PATTERN_OFF};
    if (query_param(req, "exposure", v, sizeof(v))) {
        long e = atol(v);
        if (e >= 100 && e <= 1000000) {
            p.exposure_us = e;
        }
    }
    if (query_param(req, "gain", v, sizeof(v))) {
        float g = strtof(v, NULL);
        if (g >= 1.0f && g <= 22.0f) {
            p.analog_gain = g;
        }
    }
    if (query_param(req, "pattern", v, sizeof(v))) {
        int t = atoi(v);
        if (t >= 0 && t <= 4) {
            p.pattern = (hsi_test_pattern_t)t;
        }
    }
    char comment[128] = "";
    query_param(req, "comment", comment, sizeof(comment));

    if (xSemaphoreTake(s_capture_lock, pdMS_TO_TICKS(100)) != pdTRUE) {
        return send_json(req, "409 Conflict", "{\"error\":\"capture already running\"}");
    }
    int64_t t0 = esp_timer_get_time();
    hsi_frame_t fr;
    esp_err_t err = hsi_camera_capture(&p, &fr);
    int64_t t1 = esp_timer_get_time();
    char name[16], path[64], body[576], esc[256];
    int number = 0;
    if (err == ESP_OK) {
        err = storage_next_name(name, sizeof(name), &number);
    }
    if (err == ESP_OK) {
        snprintf(path, sizeof(path), STORAGE_DIR "/%s.%s", name, hsi_frame_ext(&fr));
        err = write_file(path, fr.data, fr.len);
    }
    int64_t t2 = esp_timer_get_time();
    if (err == ESP_OK) {
        char ts[32];
        time_t now = time(NULL);
        strftime(ts, sizeof(ts), "%Y-%m-%dT%H:%M:%S", localtime(&now));
        json_escape(comment, esc, sizeof(esc));
        int n = snprintf(body, sizeof(body),
                         "{\"file\":\"%s.%s\",\"format\":\"%s\",\"width\":%u,\"height\":%u,\"bits\":%u,"
                         "\"bayer\":\"%s\",\"exposure_us\":%lu,\"analog_gain\":%.3f,\"test_pattern\":%d,"
                         "\"sensor\":\"%s\",\"mode\":\"%ux%u\",\"orientation\":%d,\"time\":\"%s\",\"comment\":\"%s\"}",
                         name, hsi_frame_ext(&fr), hsi_frame_format(&fr), fr.width, fr.height, fr.bits, fr.bayer,
                         (unsigned long)fr.exposure_us, fr.analog_gain, (int)p.pattern, fr.sensor, fr.width, fr.height,
                         cm_orient_code(fr.orient), ts, esc);
        snprintf(path, sizeof(path), STORAGE_DIR "/%s.json", name);
        err = write_file(path, body, n);
        snprintf(path, sizeof(path), "%s.%s", name, hsi_frame_ext(&fr));
        storage_index_add(number, path, comment);
    }
    xSemaphoreGive(s_capture_lock);
    if (err != ESP_OK) {
        snprintf(body, sizeof(body), "{\"error\":\"%s\"}", esp_err_to_name(err));
        return send_json(req, "500 Internal Server Error", body);
    }
    ESP_LOGI(TAG, "%s: capture %lld ms, SD write %lld ms", name, (t1 - t0) / 1000, (t2 - t1) / 1000);
    snprintf(body, sizeof(body), "{\"name\":\"%s\",\"capture_ms\":%lld,\"write_ms\":%lld,\"bytes\":%u}",
             name, (t1 - t0) / 1000, (t2 - t1) / 1000, (unsigned)fr.len);
    return send_json(req, "200 OK", body);
}

// GET /api/camera/preview?exposure=66666&gain=1.0&pattern=0
// Bring-up check of the camera without the SD card: captures one frame, debayers it
// (IMX477) and bins 4x4 raw pixels into one output pixel (2028x1080 -> 507x270, OV9281
// 1280x800 -> 320x200), stretches the
// brightness, and returns a BMP. Raw statistics come back in X-Raw-* headers.
#define PV_BIN 4
static uint32_t s_hist[4096];
static esp_err_t camera_preview_get(httpd_req_t *req)
{
    if (!hsi_camera_ready()) {
        hsi_camera_diag_t d;
        hsi_camera_diag(&d);
        char body[256];
        snprintf(body, sizeof(body), "{\"error\":\"camera did not start: stopped at %s (%s); I2C answered: %s\"}",
                 d.stage, d.error, d.i2c_found[0] ? d.i2c_found : "nothing");
        return send_json(req, "503 Service Unavailable", body);
    }
    if (scan_running() || calsteps_busy()) {
        return send_json(req, "409 Conflict", "{\"error\":\"a scan or calibration shot is running\"}");
    }
    char v[32];
    hsi_capture_params_t p = {.exposure_us = 66666, .analog_gain = 1.0f, .pattern = HSI_TEST_PATTERN_OFF};
    if (query_param(req, "exposure", v, sizeof(v))) {
        long e = atol(v);
        if (e >= 100 && e <= 1000000) {
            p.exposure_us = e;
        }
    }
    if (query_param(req, "gain", v, sizeof(v))) {
        float g = strtof(v, NULL);
        if (g >= 1.0f && g <= 22.0f) {
            p.analog_gain = g;
        }
    }
    if (query_param(req, "pattern", v, sizeof(v))) {
        int t = atoi(v);
        if (t >= 0 && t <= 4) {
            p.pattern = t;
        }
    }
    // zoom=1: the centre of the frame at full resolution (same picture size), for focusing.
    bool zoom = query_param(req, "zoom", v, sizeof(v)) && atoi(v) == 1;
    if (xSemaphoreTake(s_capture_lock, pdMS_TO_TICKS(100)) != pdTRUE) {
        return send_json(req, "409 Conflict", "{\"error\":\"capture already running\"}");
    }
    int64_t t0 = esp_timer_get_time();
    hsi_frame_t fr;
    esp_err_t err = hsi_camera_capture(&p, &fr);
    int64_t t1 = esp_timer_get_time();
    if (err != ESP_OK) {
        xSemaphoreGive(s_capture_lock);
        char body[200];
        snprintf(body, sizeof(body),
                 "{\"error\":\"the sensor answers on I2C but no frame arrived over MIPI CSI (%s): "
                 "check the ribbon cable (orientation, both ends seated)\"}", esp_err_to_name(err));
        return send_json(req, "500 Internal Server Error", body);
    }

    // Output size is a quarter of the frame each way. Normally every output pixel is a 4x4 block
    // of the whole frame; zoomed, it is one pixel (mono) or one 2x2 Bayer quad of the centre.
    const int ow = fr.width / PV_BIN, oh = fr.height / PV_BIN;
    const int nb = zoom ? (fr.mono ? 1 : 2) : PV_BIN;
    const int span = ow * nb;
    const int x0 = ((fr.width - span) / 2) & ~1, y0 = ((fr.height - oh * nb) / 2) & ~1;
    uint16_t *bin = heap_caps_malloc((size_t)ow * oh * 3 * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
    uint16_t *rows = heap_caps_malloc((size_t)PV_BIN * fr.width * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
    uint8_t *line = malloc(((size_t)ow * 3 + 3) & ~3u);
    if (!bin || !rows || !line) {
        free(bin);
        free(rows);
        free(line);
        xSemaphoreGive(s_capture_lock);
        return httpd_resp_send_500(req);
    }
    // Which colour each position of a 2x2 Bayer quad holds: 0 = R, 1 = G, 2 = B.
    // A mono sensor (OV9281) puts every pixel in all three, so it comes out grey.
    int chan[4] = {1, 1, 1, 1};
    for (int i = 0; i < 4 && !fr.mono; i++) {
        chan[i] = fr.bayer[i] == 'R' ? 0 : fr.bayer[i] == 'B' ? 2 : 1;
    }
    uint32_t raw_min = 4095, raw_max = 0, saturated = 0;
    uint64_t raw_sum = 0;
    memset(s_hist, 0, sizeof(s_hist));
    for (int oy = 0; oy < oh; oy++) {
        for (int k = 0; k < nb; k++) {
            raw_unpack_row(fr.data, fr.width, fr.bits, y0 + oy * nb + k, x0, span, rows + (size_t)k * span);
        }
        for (int ox = 0; ox < ow; ox++) {
            uint32_t sum[3] = {0}, cnt[3] = {0};
            for (int k = 0; k < nb; k++) {
                const uint16_t *r = rows + (size_t)k * span + ox * nb;
                for (int x = 0; x < nb; x++) {
                    uint16_t val = r[x];
                    if (fr.mono) {
                        for (int c = 0; c < 3; c++) {
                            sum[c] += val;
                            cnt[c]++;
                        }
                    } else {
                        int c = chan[(k & 1) * 2 + (x & 1)];
                        sum[c] += val;
                        cnt[c]++;
                    }
                    raw_sum += val;
                    raw_min = val < raw_min ? val : raw_min;
                    raw_max = val > raw_max ? val : raw_max;
                    saturated += val >= 4000;
                }
            }
            uint16_t *o = bin + ((size_t)oy * ow + ox) * 3;
            for (int c = 0; c < 3; c++) {
                o[c] = sum[c] / cnt[c];
                s_hist[o[c] & 4095]++;
            }
        }
    }
    xSemaphoreGive(s_capture_lock);   // the binned copy is all we need from here on

    // Focus score: gradient energy of the picture divided by its brightness squared, so it
    // doesn't change with exposure. Higher is sharper; only compare scores of the same scene.
    double grad = 0, level = 0;
    for (int oy = 0; oy + 1 < oh; oy++) {
        for (int ox = 0; ox + 1 < ow; ox++) {
            const uint16_t *a = bin + ((size_t)oy * ow + ox) * 3;
            const uint16_t *r = a + 3, *d = a + (size_t)ow * 3;
            int l = a[0] + a[1] + a[2];
            int dx = r[0] + r[1] + r[2] - l, dy = d[0] + d[1] + d[2] - l;
            grad += (double)dx * dx + (double)dy * dy;
            level += l - 3 * HSI_BLACK_LEVEL;
        }
    }
    const double npx = (double)(ow - 1) * (oh - 1);
    const double mean_level = level / npx;
    const double focus = mean_level > 3 ? 1000.0 * (grad / npx) / (mean_level * mean_level) : 0;

    // Stretch: black level of the sensor to 0, the 99.5th percentile to white, then a
    // square-root curve so dim scenes are still visible.
    const uint32_t black = HSI_BLACK_LEVEL, total = (uint32_t)ow * oh * 3;
    uint32_t acc = 0, white = 4095;
    for (int i = 0; i < 4096; i++) {
        acc += s_hist[i];
        if (acc >= total - total / 200) {
            white = i;
            break;
        }
    }
    if (white < black + 16) {
        white = black + 16;
    }
    static uint8_t lut[4096];
    for (int i = 0; i < 4096; i++) {
        float f = i <= (int)black ? 0.f : (float)(i - black) / (white - black);
        lut[i] = f >= 1.f ? 255 : (uint8_t)(sqrtf(f) * 255.f + 0.5f);
    }

    // 24-bit BMP, top-down (negative height), rows padded to 4 bytes.
    const uint32_t stride = ((uint32_t)ow * 3 + 3) & ~3u, img = stride * oh;
    uint8_t hdr[54] = {'B', 'M'};
    #define PUT32(off, val) do { uint32_t _v = (val); memcpy(hdr + (off), &_v, 4); } while (0)
    PUT32(2, 54 + img);
    PUT32(10, 54);
    PUT32(14, 40);
    PUT32(18, ow);
    PUT32(22, (uint32_t)-oh);
    hdr[26] = 1;
    hdr[28] = 24;
    PUT32(34, img);
    #undef PUT32

    char h_cap[24], h_min[12], h_mean[24], h_max[12], h_sat[24], h_exp[16], h_white[12];
    snprintf(h_cap, sizeof(h_cap), "%lld", (t1 - t0) / 1000);
    snprintf(h_min, sizeof(h_min), "%lu", (unsigned long)raw_min);
    snprintf(h_mean, sizeof(h_mean), "%.1f", (double)raw_sum / ((double)ow * oh * nb * nb));
    snprintf(h_max, sizeof(h_max), "%lu", (unsigned long)raw_max);
    snprintf(h_sat, sizeof(h_sat), "%.3f", 100.0 * saturated / ((double)ow * oh * nb * nb));
    snprintf(h_exp, sizeof(h_exp), "%lu", (unsigned long)fr.exposure_us);
    snprintf(h_white, sizeof(h_white), "%lu", (unsigned long)white);
    httpd_resp_set_type(req, "image/bmp");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "X-Capture-Ms", h_cap);
    httpd_resp_set_hdr(req, "X-Raw-Min", h_min);
    httpd_resp_set_hdr(req, "X-Raw-Mean", h_mean);
    httpd_resp_set_hdr(req, "X-Raw-Max", h_max);
    httpd_resp_set_hdr(req, "X-Saturated-Pct", h_sat);
    httpd_resp_set_hdr(req, "X-Exposure-Us", h_exp);
    httpd_resp_set_hdr(req, "X-White-Level", h_white);
    httpd_resp_set_hdr(req, "X-Bayer", fr.bayer);
    httpd_resp_set_hdr(req, "X-Sensor", fr.sensor);
    char h_focus[24];
    snprintf(h_focus, sizeof(h_focus), "%.2f", focus);
    httpd_resp_set_hdr(req, "X-Focus", h_focus);
    httpd_resp_set_hdr(req, "X-Zoom", zoom ? "1" : "0");

    err = httpd_resp_send_chunk(req, (const char *)hdr, sizeof(hdr));
    memset(line, 0, stride);
    for (int oy = 0; oy < oh && err == ESP_OK; oy++) {
        const uint16_t *b = bin + (size_t)oy * ow * 3;
        for (int ox = 0; ox < ow; ox++, b += 3) {
            line[ox * 3 + 0] = lut[b[2]];   // BMP stores B, G, R
            line[ox * 3 + 1] = lut[b[1]];
            line[ox * 3 + 2] = lut[b[0]];
        }
        err = httpd_resp_send_chunk(req, (const char *)line, stride);
    }
    free(bin);
    free(rows);
    free(line);
    if (err == ESP_OK) {
        err = httpd_resp_send_chunk(req, NULL, 0);
    }
    ESP_LOGD(TAG, "camera preview: capture %s ms, raw min %s mean %s max %s, %s%% saturated", h_cap, h_min, h_mean,
             h_max, h_sat);
    return err;
}

static esp_err_t files_get(httpd_req_t *req)
{
    httpd_resp_set_type(req, "application/json");
    DIR *d = storage_ready() ? opendir(STORAGE_DIR) : NULL;
    httpd_resp_sendstr_chunk(req, "[");
    if (d) {
        struct dirent *e;
        bool first = true;
        char line[320], path[300];
        while ((e = readdir(d)) != NULL) {
            if (e->d_name[0] == '.') {
                continue;
            }
            struct stat st;
            snprintf(path, sizeof(path), STORAGE_DIR "/%s", e->d_name);
            if (stat(path, &st) != 0 || !S_ISREG(st.st_mode)) {
                continue;
            }
            snprintf(line, sizeof(line), "%s{\"name\":\"%s\",\"bytes\":%ld}", first ? "" : ",", e->d_name, (long)st.st_size);
            httpd_resp_sendstr_chunk(req, line);
            first = false;
        }
        closedir(d);
    }
    httpd_resp_sendstr_chunk(req, "]");
    return httpd_resp_sendstr_chunk(req, NULL);
}

// Copies <name> out of /files/<name>. False when it is not a plain file name.
static bool file_name(httpd_req_t *req, char *clean, size_t len)
{
    const char *name = req->uri + strlen("/files/");
    size_t i = 0;
    for (; name[i] && name[i] != '?'; i++) {
        char c = name[i];
        if (i >= len - 1 || !(isalnum((unsigned char)c) || c == '_' || c == '-' || c == '.')) {
            return false;
        }
        clean[i] = c;
    }
    clean[i] = 0;
    return i > 0 && !strstr(clean, "..");
}

// DELETE /files/<name> deletes a scan file (SCAN_*) from the card, for tools/scan_db.py clean.
static esp_err_t file_delete(httpd_req_t *req)
{
    char clean[64];
    if (!file_name(req, clean, sizeof(clean))) {
        return send_json(req, "400 Bad Request", "{\"error\":\"bad file name\"}");
    }
    if (strncmp(clean, "SCAN_", 5) != 0) {
        return send_json(req, "403 Forbidden", "{\"error\":\"only scan files can be deleted\"}");
    }
    if (scan_running() || calsteps_busy()) {
        return send_json(req, "409 Conflict", "{\"error\":\"a scan or calibration is running\"}");
    }
    char path[96];
    snprintf(path, sizeof(path), STORAGE_DIR "/%s", clean);
    struct stat st;
    if (!storage_ready() || stat(path, &st) != 0) {
        return send_json(req, "404 Not Found", "{\"error\":\"no such file\"}");
    }
    if (unlink(path) != 0) {
        return send_json(req, "500 Internal Server Error", "{\"error\":\"could not delete the file\"}");
    }
    ESP_LOGI(TAG, "deleted %s", clean);
    return send_json(req, "200 OK", "{\"ok\":true}");
}

static char s_last_download[240] = "{}";

// GET /api/download/last: how the last big download went, and which part of it was slow.
static esp_err_t download_last_get(httpd_req_t *req)
{
    return send_json(req, "200 OK", s_last_download);
}

// GET /files/<name> streams a file from the card. Scans and raw captures go out compressed to
// clients that take it (browsers and scan_db.py do), as Wi-Fi is the slowest part by far.
static esp_err_t file_get(httpd_req_t *req)
{
    char clean[64];
    if (!file_name(req, clean, sizeof(clean))) {
        return send_json(req, "400 Bad Request", "{\"error\":\"bad file name\"}");
    }
    char path[96];
    snprintf(path, sizeof(path), STORAGE_DIR "/%s", clean);
    int fd = open(path, O_RDONLY);
    if (fd < 0) {
        return send_json(req, "404 Not Found", "{\"error\":\"no such file\"}");
    }
    httpd_resp_set_type(req, strstr(clean, ".json") ? "application/json" : "application/octet-stream");
    char disp[96];
    snprintf(disp, sizeof(disp), "attachment; filename=\"%s\"", clean);
    httpd_resp_set_hdr(req, "Content-Disposition", disp);
    // Plain read() into a DMA-capable buffer: whole runs of sectors go straight from the card
    // to buf. fread() would fetch them 4 KB at a time and copy each one.
    size_t chunk = 32 * 1024;
    uint8_t *buf = heap_caps_aligned_alloc(128, chunk, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!buf) {
        chunk = 8 * 1024;
        buf = heap_caps_aligned_alloc(128, chunk, MALLOC_CAP_DEFAULT);
    }
    esp_err_t err = buf ? ESP_OK : ESP_ERR_NO_MEM;
    hd_t *hd = NULL;
    uint8_t *packed = NULL;
    char accept[64] = "";
    httpd_req_get_hdr_value_str(req, "Accept-Encoding", accept, sizeof(accept));   // too long: cut off, still useful
    if (buf && strstr(accept, "deflate") && (strstr(clean, ".hsi") || strstr(clean, ".r10"))) {
        hd = heap_caps_malloc_prefer(sizeof(*hd), 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT, MALLOC_CAP_DEFAULT);
        packed = heap_caps_malloc_prefer(HD_OUT_SIZE(chunk), 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT, MALLOC_CAP_DEFAULT);
        if (hd && packed) {
            hd_init(hd);
            httpd_resp_set_hdr(req, "Content-Encoding", "deflate");
        } else {   // short of memory: send it as it is
            free(hd);
            free(packed);
            hd = NULL;
            packed = NULL;
        }
    }
    int64_t total = 0, sent = 0, card_us = 0, pack_us = 0;
    const int64_t start = esp_timer_get_time();
    bool end = false;
    while (err == ESP_OK && !end) {
        int64_t t = esp_timer_get_time();
        const ssize_t n = read(fd, buf, chunk);
        card_us += esp_timer_get_time() - t;
        if (n < 0) {
            ESP_LOGE(TAG, "%s: card read failed at byte %lld", clean, total);
            err = ESP_FAIL;   // closes the connection, so the client sees a cut-off file
            break;
        }
        end = n == 0;
        total += n;
        const uint8_t *out = buf;
        size_t len = n;
        if (hd) {
            t = esp_timer_get_time();
            len = hd_block(hd, buf, n, end, packed);
            pack_us += esp_timer_get_time() - t;
            out = packed;
        }
        if (len) {
            err = httpd_resp_send_chunk(req, (const char *)out, len);
            sent += len;
        }
    }
    free(packed);
    free(hd);
    free(buf);
    close(fd);
    if (err == ESP_OK) {
        err = httpd_resp_send_chunk(req, NULL, 0);
    }
    const int64_t us = esp_timer_get_time() - start;
    if (total > 1000000) {
        // Says which side is slow when a download is: the card, the compression or the network.
        const double net_s = (us - card_us - pack_us) / 1e6;
        ESP_LOGI(TAG, "%s: %.1f MB as %.1f MB in %.1f s, %.2f MB/s (card %.1f s, compression %.1f s, network %.1f s)%s", clean,
                 total / 1e6, sent / 1e6, us / 1e6, (double)total / us, card_us / 1e6, pack_us / 1e6, net_s,
                 err == ESP_OK ? "" : ", cut off");
        snprintf(s_last_download, sizeof(s_last_download),
                 "{\"file\":\"%s\",\"ok\":%s,\"bytes\":%lld,\"sent\":%lld,\"seconds\":%.1f,\"card_s\":%.1f,"
                 "\"compress_s\":%.1f,\"network_s\":%.1f}",
                 clean, err == ESP_OK ? "true" : "false", total, sent, us / 1e6, card_us / 1e6, pack_us / 1e6, net_s);
    }
    return err;
}

// ---- Scan motor ----
// Motor jobs (calibrate takes ~30 s) run in their own task so the web page stays live.

typedef enum { JOB_NONE, JOB_CALIBRATE, JOB_MOVE } motor_job_t;
static volatile motor_job_t s_motor_job;
static volatile float s_motor_target;
static char s_motor_result[96] = "";

static void motor_task(void *arg)
{
    motor_job_t job = (motor_job_t)(uintptr_t)arg;
    if (job == JOB_CALIBRATE) {
        esp_err_t err = stepper_calibrate(true);
        snprintf(s_motor_result, sizeof(s_motor_result), "calibrate: %s", err == ESP_OK ? "ok" : "failed");
    } else if (job == JOB_MOVE) {
        stepper_set_fine(true);
        stepper_result_t r = stepper_rotate_to(s_motor_target, 10);
        snprintf(s_motor_result, sizeof(s_motor_result), "move to %.2f: %s", s_motor_target,
                 r == STEPPER_OK ? "ok" : r == STEPPER_SWITCH_HIT ? "stopped by limit switch" : "motor disabled");
    }
    s_motor_job = JOB_NONE;
    vTaskDelete(NULL);
}

static bool start_motor_job(motor_job_t job)
{
    if (s_motor_job != JOB_NONE || scan_running() || calsteps_busy()) {
        return false;
    }
    s_motor_job = job;
    if (xTaskCreate(motor_task, "motor", 4096, (void *)(uintptr_t)job, 5, NULL) != pdPASS) {
        s_motor_job = JOB_NONE;
        return false;
    }
    return true;
}

static esp_err_t motor_status_get(httpd_req_t *req)
{
    stepper_status_t st;
    stepper_get_status(&st);
    char err[128], res[128], body[512];
    json_escape(st.last_error, err, sizeof(err));
    json_escape(s_motor_result, res, sizeof(res));
    const char *busy = s_motor_job == JOB_CALIBRATE ? "calibrating" : s_motor_job == JOB_MOVE ? "moving" : "idle";
    snprintf(body, sizeof(body),
             "{\"state\":\"%s\",\"calibrated\":%s,\"angle_deg\":%.4f,\"deg_per_step\":%.4f,\"sleeping\":%s,"
             "\"disabled\":%s,\"switch_a\":%s,\"switch_b\":%s,\"switch_glitches\":%lu,\"last_error\":\"%s\",\"last_result\":\"%s\"}",
             busy, st.calibrated ? "true" : "false", st.angle_deg, st.deg_per_step, st.sleeping ? "true" : "false",
             st.disabled ? "true" : "false", st.switch_a ? "true" : "false", st.switch_b ? "true" : "false",
             (unsigned long)st.switch_glitches, err, res);
    return send_json(req, "200 OK", body);
}

static esp_err_t motor_calibrate_post(httpd_req_t *req)
{
    if (!start_motor_job(JOB_CALIBRATE)) {
        return send_json(req, "409 Conflict", "{\"error\":\"motor busy\"}");
    }
    return send_json(req, "202 Accepted", "{\"started\":\"calibrate\"}");
}

// POST /api/motor/move?angle=-45  (absolute degrees, 0 = centre)
static esp_err_t motor_move_post(httpd_req_t *req)
{
    char v[24];
    if (!query_param(req, "angle", v, sizeof(v))) {
        return send_json(req, "400 Bad Request", "{\"error\":\"angle missing\"}");
    }
    float a = strtof(v, NULL);
    if (a < -90.0f || a > 90.0f) {
        return send_json(req, "400 Bad Request", "{\"error\":\"angle must be within +/-90\"}");
    }
    s_motor_target = a;
    if (!start_motor_job(JOB_MOVE)) {
        return send_json(req, "409 Conflict", "{\"error\":\"motor busy\"}");
    }
    return send_json(req, "202 Accepted", "{\"started\":\"move\"}");
}

static esp_err_t motor_sleep_post(httpd_req_t *req)
{
    if (s_motor_job != JOB_NONE || scan_running() || calsteps_busy()) {
        return send_json(req, "409 Conflict", "{\"error\":\"motor busy\"}");
    }
    stepper_sleep();
    return send_json(req, "200 OK", "{\"ok\":true}");
}

// ---- USB webcam ----

static esp_err_t webcam_status_get(httpd_req_t *req)
{
    uint16_t w, h;
    float fps;
    uint32_t frames;
    webcam_get_info(&w, &h, &fps, &frames);
    char state[128], formats[512];
    json_escape(webcam_state(), state, sizeof(state));
    json_escape(webcam_formats(), formats, sizeof(formats));
    const size_t size = 8192;
    char *body = malloc(size);
    if (!body) {
        return httpd_resp_send_500(req);
    }
    int n = snprintf(body, size,
             "{\"connected\":%s,\"width\":%u,\"height\":%u,\"fps\":%.1f,\"frames\":%lu,"
             "\"stream_port\":%d,\"state\":\"%s\",\"usb_devices\":%d,"
             "\"mjpeg_sizes\":\"%s\",\"usb_log\":",
             webcam_connected() ? "true" : "false", w, h, fps, (unsigned long)frames,
             CONFIG_HSI_HTTP_PORT + 1, state, webcam_usb_devices(), formats);
    n += usb_diag_events_json(body + n, size - n - 2);
    snprintf(body + n, size - n, "}");
    esp_err_t err = send_json(req, "200 OK", body);
    free(body);
    return err;
}

// Bring-up check of the scan path: decode one frame in hardware and take its centre column.
static esp_err_t webcam_test_get(httpd_req_t *req)
{
    if (!webcam_connected()) {
        return send_json(req, "503 Service Unavailable", "{\"error\":\"no webcam\"}");
    }
    if (scan_running() || calsteps_busy()) {
        return send_json(req, "409 Conflict", "{\"error\":\"a scan or calibration shot is running\"}");
    }
    static uint8_t line[3 * 2160];
    uint16_t n = 0;
    int64_t t0 = esp_timer_get_time();
    esp_err_t err = webcam_grab_center_column(line, sizeof(line), &n, 1000);
    int64_t t1 = esp_timer_get_time();
    if (err != ESP_OK) {
        char body[96];
        snprintf(body, sizeof(body), "{\"error\":\"%s\"}", esp_err_to_name(err));
        return send_json(req, "500 Internal Server Error", body);
    }
    unsigned long sum[3] = {0};
    for (int i = 0; i < n; i++) {
        for (int c = 0; c < 3; c++) {
            sum[c] += line[i * 3 + c];
        }
    }
    char body[160];
    snprintf(body, sizeof(body), "{\"pixels\":%u,\"grab_decode_ms\":%lld,\"mean_rgb\":[%lu,%lu,%lu]}",
             n, (t1 - t0) / 1000, n ? sum[0] / n : 0, n ? sum[1] / n : 0, n ? sum[2] / n : 0);
    return send_json(req, "200 OK", body);
}

// Viewfinder. The page asks for one JPEG after another instead of holding an endless MJPEG
// stream open: esp_http_server handles one request at a time, so a stream shuts out every
// other viewer. It has its own server (port + 1) so waiting for a frame doesn't delay the page.
//
// GET /webcam.jpg?after=N : the newest webcam frame, once there is one other than number N.
// The frame's number is in X-Frame-Seq.
static esp_err_t webcam_jpg_get(httpd_req_t *req)
{
    const size_t cap = 512 * 1024;
    static uint8_t *buf;   // kept: this server has a single task
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Access-Control-Expose-Headers", "X-Frame-Seq");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    if (!buf) {
        buf = heap_caps_malloc(cap, MALLOC_CAP_SPIRAM);
    }
    if (!buf) {
        return send_json(req, "500 Internal Server Error", "{\"error\":\"no memory for the picture\"}");
    }
    uint32_t seq = 0;
    char v[16];
    if (query_param(req, "after", v, sizeof(v))) {
        seq = strtoul(v, NULL, 10);
    }
    size_t len = 0;
    esp_err_t err = webcam_get_jpeg(buf, cap, &len, &seq, 1000);
    if (err == ESP_ERR_TIMEOUT) {
        return send_json(req, "503 Service Unavailable", "{\"error\":\"the webcam has stopped sending frames\"}");
    }
    if (err != ESP_OK) {
        char body[96];
        snprintf(body, sizeof(body), "{\"error\":\"%s\"}", esp_err_to_name(err));
        return send_json(req, "500 Internal Server Error", body);
    }
    snprintf(v, sizeof(v), "%lu", (unsigned long)seq);
    httpd_resp_set_hdr(req, "X-Frame-Seq", v);
    httpd_resp_set_type(req, "image/jpeg");
    return httpd_resp_send(req, (const char *)buf, len);
}

static esp_err_t start_viewfinder_server(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = CONFIG_HSI_HTTP_PORT + 1;
    cfg.ctrl_port = cfg.ctrl_port + 1;
    cfg.max_uri_handlers = 2;
    // Each viewer keeps a connection or two; a new one pushes out the least recently used.
    cfg.max_open_sockets = 6;
    cfg.lru_purge_enable = true;
    httpd_handle_t server = NULL;
    esp_err_t err = httpd_start(&server, &cfg);
    if (err != ESP_OK) {
        return err;
    }
    httpd_uri_t u = {.uri = "/webcam.jpg", .method = HTTP_GET, .handler = webcam_jpg_get};
    return httpd_register_uri_handler(server, &u);
}

// ---- Calibration ----

#define FIELD_PER_EDGE 8   // points on each edge of the camera's outline on the viewfinder

static int optics_json(char *out, size_t size, const cm_optics_t *o)
{
    return snprintf(out, size,
                    "{\"objective_mm\":%g,\"collimator_mm\":%g,\"camera_mm\":%g,\"grating_lines_per_mm\":%g,"
                    "\"grating_tilt_deg\":%g,\"arm_angle_deg\":%g}",
                    o->objective, o->collimator, o->camera, o->lines_per_mm, o->tilt_deg, o->arm_deg);
}

// The optics a section was measured with, as the rest of its JSON object.
static int made_with(char *out, size_t size, const cm_optics_t *o, bool adjusted)
{
    int n = snprintf(out, size, ",\"adjusted\":%s,\"optics\":", adjusted ? "true" : "false");
    n += optics_json(out + n, size - n, o);
    return n + snprintf(out + n, size - n, "}");
}

static esp_err_t calibration_get_handler(httpd_req_t *req)
{
    const calibration_t *c = calibration_get();
    char src[2 * sizeof(c->source)];
    json_escape(c->source, src, sizeof(src));
    const size_t size = 8192;
    char *body = malloc(size);
    if (!body) {
        return httpd_resp_send_500(req);
    }
    int turns;
    bool mirrored;
    cm_orient_turns(c->orientation.orient, &turns, &mirrored);
    int n = snprintf(body, size,
                     "{\"loaded\":%s,\"source\":\"%s\",\"sensor\":\"%s\",\"raw_size\":[%u,%u],\"ignored\":\"%s\","
                     "\"orientation\":{\"measured\":%s,\"code\":%d,\"turned_deg\":%d,\"mirrored\":%s,\"tilt_deg\":%.2f,"
                     "\"time\":\"%s\"},"
                     "\"arm_angle_deg\":%.1f,\"window\":{\"ul\":[%u,%u],\"lr\":[%u,%u],\"mapped\":%s},"
                     "\"target\":{\"center\":[%d,%d],\"radius\":%d},\"webcam_offset\":[%d,%d],"
                     "\"slit\":{\"x\":%.2f,\"cy\":%.1f,\"dxdy\":%.5f,\"measured\":%s,\"time\":\"%s\"",
                     c->loaded ? "true" : "false", src, c->sensor, c->raw_w, c->raw_h, c->ignored,
                     c->orientation.measured ? "true" : "false", cm_orient_code(c->orientation.orient), 90 * turns,
                     mirrored ? "true" : "false", c->orientation.tilt_deg, c->orientation.time, c->optics.arm_deg,
                     c->win_x0, c->win_y0,
                     c->win_x1, c->win_y1, c->window_mapped ? "true" : "false",
                     c->target_x, c->target_y, c->target_r, c->offset_x, c->offset_y, c->slit.x,
                     c->slit.cy, c->slit.dxdy, c->slit.measured ? "true" : "false", c->slit.time);
    n += made_with(body + n, size - n, &c->slit.optics, c->slit.adjusted);
    cal_expected_t ex;
    calibration_expected(&ex);
    n += snprintf(body + n, size - n, ",\"optics\":");
    n += optics_json(body + n, size - n, &c->optics);
    n += snprintf(body + n, size - n,
                  ",\"optics_time\":\"%s\",\"expected\":{\"nm_per_px\":%.3f,\"middle_nm\":%.0f,\"frame_nm\":[%.0f,%.0f],"
                  "\"field_deg\":%.1f}",
                  c->optics_time, ex.nm_per_px, ex.nm_mid, ex.nm_lo, ex.nm_hi, ex.field_deg);
    const cal_registration_t *r = &c->reg;
    if (r->valid) {
        n += snprintf(body + n, size - n,
                      ",\"registration\":{\"time\":\"%s\",\"ncc\":%.3f,\"overlap\":%.2f,\"scale\":%.4f,"
                      "\"rotation_deg\":%.2f,\"mirrored\":%s,\"arm_side\":%d,\"webcam_size\":[%u,%u],"
                      "\"slit_how\":\"%s\",\"slit_shift\":%.1f,\"slit_time\":\"%s\"",
                      r->time, r->ncc, r->overlap, r->scale, r->rotation_deg, r->mirrored ? "true" : "false",
                      r->arm.side, r->webcam_w, r->webcam_h,
                      r->slit_at.how == CAL_SLIT_LAMP ? "lamp" : r->slit_at.how == CAL_SLIT_HAND ? "hand" : "calculated",
                      calibration_slit_shift(), r->slit_at.time);
        n += made_with(body + n, size - n, &r->optics, r->adjusted);
        n += snprintf(body + n, size - n, ",\"slit_line\":[");
        // Where the slit falls on the viewfinder: 9 points from the top to the bottom window row.
        for (int k = 0; k <= 8; k++) {
            double col, row, y = c->win_y0 + (c->win_y1 - 1 - c->win_y0) * k / 8.0;
            calibration_webcam_point(y, &col, &row);
            n += snprintf(body + n, size - n, "%s[%.1f,%.1f]", k ? "," : "", col, row);
        }
        // The outline of its whole frame, as it looked with the grating out.
        double field[4 * FIELD_PER_EDGE][2];
        calibration_field_outline(FIELD_PER_EDGE, field);
        n += snprintf(body + n, size - n, "],\"field\":[");
        for (int k = 0; k < 4 * FIELD_PER_EDGE; k++) {
            n += snprintf(body + n, size - n, "%s[%.1f,%.1f]", k ? "," : "", field[k][0], field[k][1]);
        }
        n += snprintf(body + n, size - n, "]");
    } else {
        n += snprintf(body + n, size - n, ",\"registration\":null");
    }
    const cal_smile_t *sm = &c->smile;
    if (sm->valid) {
        n += snprintf(body + n, size - n,
                      ",\"smile\":{\"time\":\"%s\",\"max_abs_px\":%.3f,\"rms_px\":%.3f,\"y_ref\":%.1f,"
                      "\"shift_first_row\":%.3f,\"shift_last_row\":%.3f",
                      sm->time, sm->fit.max_abs_px, sm->fit.rms_px, sm->fit.y_ref,
                      cm_smile_shift(&sm->fit, c->win_y0), cm_smile_shift(&sm->fit, c->win_y1 - 1));
        n += made_with(body + n, size - n, &sm->optics, sm->adjusted);
    } else {
        n += snprintf(body + n, size - n, ",\"smile\":null");
    }
    const cal_wavelength_t *wl = &c->wl;
    if (wl->valid) {
        int used = 0;
        for (int i = 0; i < wl->fit.nlines; i++) {
            used += wl->fit.lines[i].weight > 0;
        }
        n += snprintf(body + n, size - n,
                      ",\"wavelength\":{\"time\":\"%s\",\"rms_nm\":%.3f,\"nm_per_px\":%.4f,\"fwhm_nm\":%.2f,"
                      "\"lines\":%d,\"hg_lines\":%d,\"smile_applied\":%s,\"window_nm\":[%.2f,%.2f]",
                      wl->time, wl->fit.rms_nm, wl->fit.nm_per_px, wl->fit.fwhm_nm, used, wl->fit.hg_lines,
                      wl->smile_applied ? "true" : "false", cm_wl_nm(&wl->fit, c->win_x0),
                      cm_wl_nm(&wl->fit, c->win_x1 - 1));
        n += made_with(body + n, size - n, &wl->optics, wl->adjusted);
    } else {
        n += snprintf(body + n, size - n, ",\"wavelength\":null");
    }
    snprintf(body + n, size - n, "}");
    esp_err_t err = send_json(req, "200 OK", body);
    free(body);
    return err;
}

// ---- Calibration shots ----

static esp_err_t calibrate_status_get(httpd_req_t *req)
{
    calsteps_status_t st;
    calsteps_get_status(&st);
    char msg[2 * sizeof(st.message)], body[2 * sizeof(st.message) + 200];
    json_escape(st.message, msg, sizeof(msg));
    snprintf(body, sizeof(body),
             "{\"state\":\"%s\",\"step\":\"%s\",\"exposure_us\":%lu,\"elapsed_s\":%.1f,\"frames\":%d,"
             "\"frames_expected\":%d,\"message\":\"%s\"}",
             calsteps_state_name(st.state), calsteps_step_name(st.step), (unsigned long)st.exposure_us,
             st.elapsed_ms / 1000.0, st.frames, st.frames_expected, msg);
    return send_json(req, "200 OK", body);
}

// POST /api/calibrate/start?step=registration|slit|smile|wavelength&exposure=0 (0 = automatic)
// The wavelength scan also takes angle=30 (its sweep in degrees; 0 = hold still on the lamp).
static esp_err_t calibrate_start_post(httpd_req_t *req)
{
    char v[24];
    if (!query_param(req, "step", v, sizeof(v))) {
        return send_json(req, "400 Bad Request", "{\"error\":\"step missing\"}");
    }
    calstep_t step;
    if (strcmp(v, "registration") == 0) {
        step = CALSTEP_REGISTRATION;
    } else if (strcmp(v, "slit") == 0) {
        step = CALSTEP_SLIT;
    } else if (strcmp(v, "smile") == 0) {
        step = CALSTEP_SMILE;
    } else if (strcmp(v, "wavelength") == 0) {
        step = CALSTEP_WAVELENGTH;
    } else {
        return send_json(req, "400 Bad Request",
                         "{\"error\":\"step must be registration, slit, smile or wavelength\"}");
    }
    float angle = 30;
    if (query_param(req, "angle", v, sizeof(v))) {
        angle = strtof(v, NULL);
        if (!(angle >= 0 && angle <= 90)) {
            return send_json(req, "400 Bad Request", "{\"error\":\"angle must be between 0 and 90\"}");
        }
    }
    uint32_t exposure = 0;
    if (query_param(req, "exposure", v, sizeof(v))) {
        long e = atol(v);
        exposure = (e >= 100 && e <= 1000000) ? e : 0;
    }
    if (s_motor_job != JOB_NONE) {
        return send_json(req, "409 Conflict", "{\"error\":\"motor busy\"}");
    }
    if (xSemaphoreTake(s_capture_lock, pdMS_TO_TICKS(100)) != pdTRUE) {
        return send_json(req, "409 Conflict", "{\"error\":\"capture running\"}");
    }
    esp_err_t err = calsteps_start(step, exposure, angle);
    xSemaphoreGive(s_capture_lock);
    if (err == ESP_ERR_INVALID_STATE) {
        return send_json(req, "409 Conflict", "{\"error\":\"a scan or calibration shot is running\"}");
    }
    if (err != ESP_OK) {
        return send_json(req, "500 Internal Server Error", "{\"error\":\"could not start\"}");
    }
    return send_json(req, "202 Accepted", "{\"started\":true}");
}

// POST /api/calibrate/cancel : stops a wavelength scan.
static esp_err_t calibrate_cancel_post(httpd_req_t *req)
{
    calsteps_cancel();
    return send_json(req, "200 OK", "{\"ok\":true}");
}

// POST /api/calibrate/clear?what=registration|slit|smile|wavelength|orientation
static esp_err_t calibrate_clear_post(httpd_req_t *req)
{
    char v[24];
    if (!query_param(req, "what", v, sizeof(v))) {
        return send_json(req, "400 Bad Request", "{\"error\":\"what missing\"}");
    }
    if (calsteps_busy() || scan_running()) {
        return send_json(req, "409 Conflict", "{\"error\":\"a scan or calibration shot is running\"}");
    }
    esp_err_t err = calibration_clear(v);
    if (err == ESP_ERR_INVALID_ARG) {
        return send_json(req, "400 Bad Request",
                         "{\"error\":\"what must be registration, slit, smile, wavelength or orientation\"}");
    }
    if (err != ESP_OK) {
        return send_json(req, "500 Internal Server Error", "{\"error\":\"could not save calibration.json\"}");
    }
    return calibration_get_handler(req);
}

// POST /api/calibrate/slit?x=1014&dxdy=0 : set the slit position by hand (raw column at the
// frame's centre row, and its tilt).
static esp_err_t calibrate_slit_post(httpd_req_t *req)
{
    char v[24];
    if (!query_param(req, "x", v, sizeof(v))) {
        return send_json(req, "400 Bad Request", "{\"error\":\"x missing\"}");
    }
    if (calibration_arm_angled()) {
        return send_json(req, "409 Conflict", "{\"error\":\"not used: the registration worked out the slit for the angled arm\"}");
    }
    const calibration_t *cal = calibration_get();
    cal_slit_t slit = {.x = strtod(v, NULL), .cy = cal->raw_h / 2.0, .measured = false};
    if (query_param(req, "dxdy", v, sizeof(v))) {
        slit.dxdy = strtod(v, NULL);
    }
    if (slit.x < 0 || slit.x >= cal->raw_w || fabs(slit.dxdy) > 0.5) {
        return send_json(req, "400 Bad Request", "{\"error\":\"x must be inside the frame\"}");
    }
    time_t now = time(NULL);
    strftime(slit.time, sizeof(slit.time), "%Y-%m-%dT%H:%M:%S", localtime(&now));
    if (calibration_save_slit(&slit) != ESP_OK) {
        return send_json(req, "500 Internal Server Error", "{\"error\":\"could not save calibration.json\"}");
    }
    return calibration_get_handler(req);
}

// A number from the query; false if it is missing or not a plain number.
static bool query_number(httpd_req_t *req, const char *key, double *out)
{
    char v[16], *end;
    if (!query_param(req, key, v, sizeof(v))) {
        return false;
    }
    *out = strtod(v, &end);
    return end != v && *end == 0;
}

// POST /api/calibrate/slit_line?col=401&row=220 : a webcam pixel that the slit is on; the slit line is
// moved sideways to go through it. Without col and row: back to the calculated line.
static esp_err_t calibrate_slit_line_post(httpd_req_t *req)
{
    double col = 0, row = 0;
    const bool c = query_number(req, "col", &col), r = query_number(req, "row", &row);
    if (c != r) {
        return send_json(req, "400 Bad Request", "{\"error\":\"col and row must be numbers\"}");
    }
    if (scan_running() || calsteps_busy()) {
        return send_json(req, "409 Conflict", "{\"error\":\"a scan or calibration shot is running\"}");
    }
    const esp_err_t err = calibration_save_slit_at(c ? CAL_SLIT_HAND : CAL_SLIT_CALCULATED, col, row);
    if (err == ESP_ERR_INVALID_STATE) {
        return send_json(req, "409 Conflict", "{\"error\":\"take the registration snapshot first\"}");
    }
    if (err == ESP_ERR_INVALID_ARG) {
        return send_json(req, "400 Bad Request", "{\"error\":\"that point is outside the webcam picture\"}");
    }
    if (err != ESP_OK) {
        return send_json(req, "500 Internal Server Error", "{\"error\":\"could not save calibration.json\"}");
    }
    return calibration_get_handler(req);
}

// POST /api/calibration/optics?objective=6&collimator=12&camera=16&lines=300&tilt=10&arm=9.8[&relabel=1]
// The lenses (mm) and the grating (lines per mm, degrees) fitted now; one that is left out stays as it
// is. What was calibrated with other optics is converted to them. relabel=1: no part was changed, only
// the numbers were wrong.
static esp_err_t calibration_optics_post(httpd_req_t *req)
{
    cm_optics_t o = calibration_get()->optics;
    const struct {
        const char *key;
        double *value;
    } params[] = {{"objective", &o.objective}, {"collimator", &o.collimator}, {"camera", &o.camera},
                  {"lines", &o.lines_per_mm}, {"tilt", &o.tilt_deg}, {"arm", &o.arm_deg}};
    char v[16];
    for (size_t i = 0; i < sizeof(params) / sizeof(params[0]); i++) {
        if (query_param(req, params[i].key, v, sizeof(v)) && !query_number(req, params[i].key, params[i].value)) {
            snprintf(v, sizeof(v), "%s", params[i].key);
            char body[64];
            snprintf(body, sizeof(body), "{\"error\":\"%s must be a number\"}", v);
            return send_json(req, "400 Bad Request", body);
        }
    }
    const bool relabel = query_param(req, "relabel", v, sizeof(v)) && atoi(v) != 0;
    if (calsteps_busy() || scan_running()) {
        return send_json(req, "409 Conflict", "{\"error\":\"a scan or calibration shot is running\"}");
    }
    esp_err_t err = calibration_save_optics(&o, relabel);
    if (err == ESP_ERR_INVALID_ARG) {
        return send_json(req, "400 Bad Request",
                         "{\"error\":\"focal lengths must be 1 to 200 mm, the grating 50 to 2400 lines per mm, and tilt plus arm "
                         "angle 0 to 80 degrees\"}");
    }
    if (err != ESP_OK) {
        return send_json(req, "500 Internal Server Error", "{\"error\":\"could not save calibration.json\"}");
    }
    return calibration_get_handler(req);
}

// POST /api/calibration/window?ul=466,198&lr=738,786 : the scan window, in raw pixels of this
// sensor's frame (even numbers, lr exclusive). Kept in calibration.json.
static esp_err_t calibration_window_post(httpd_req_t *req)
{
    char ul[24], lr[24];
    int a, b, c, d;
    if (!query_param(req, "ul", ul, sizeof(ul)) || !query_param(req, "lr", lr, sizeof(lr)) ||
        sscanf(ul, "%d,%d", &a, &b) != 2 || sscanf(lr, "%d,%d", &c, &d) != 2) {
        return send_json(req, "400 Bad Request", "{\"error\":\"ul=x0,y0 and lr=x1,y1 are needed\"}");
    }
    if (calsteps_busy() || scan_running()) {
        return send_json(req, "409 Conflict", "{\"error\":\"a scan or calibration shot is running\"}");
    }
    esp_err_t err = calibration_save_window(a, b, c, d);
    if (err == ESP_ERR_INVALID_ARG) {
        return send_json(req, "400 Bad Request", "{\"error\":\"window must be even numbers inside the frame\"}");
    }
    if (err != ESP_OK) {
        return send_json(req, "500 Internal Server Error", "{\"error\":\"could not save calibration.json\"}");
    }
    return calibration_get_handler(req);
}

// POST /api/calibration/offset?col=..&row=.. : the point on the webcam image the HQ camera
// target really is, like setWebcamOffset on the Pi page.
static esp_err_t calibration_offset_post(httpd_req_t *req)
{
    char v[16];
    if (!query_param(req, "col", v, sizeof(v))) {
        return send_json(req, "400 Bad Request", "{\"error\":\"col and row are needed\"}");
    }
    int col = atoi(v);
    if (!query_param(req, "row", v, sizeof(v))) {
        return send_json(req, "400 Bad Request", "{\"error\":\"col and row are needed\"}");
    }
    int row = atoi(v);
    esp_err_t err = calibration_set_offset_at(col, row);
    if (err == ESP_ERR_INVALID_STATE) {
        return send_json(req, "409 Conflict", "{\"error\":\"no calibration.json loaded\"}");
    }
    if (err != ESP_OK) {
        return send_json(req, "500 Internal Server Error", "{\"error\":\"could not save calibration.json\"}");
    }
    return calibration_get_handler(req);
}

// ---- Scan ----

// POST /api/scan/start?angle=90&exposure=66666&gain=1&comment=...&window=466,198,738,786
static esp_err_t scan_start_post(httpd_req_t *req)
{
    if (s_motor_job != JOB_NONE) {
        return send_json(req, "409 Conflict", "{\"error\":\"motor busy\"}");
    }
    scan_params_t p = {
        .angle_deg = CONFIG_HSI_SCAN_ANGLE_DEG,
        .exposure_us = 66666,
        .analog_gain = 1.0f,
        .win_x0 = calibration_get()->win_x0,
        .win_y0 = calibration_get()->win_y0,
        .win_x1 = calibration_get()->win_x1,
        .win_y1 = calibration_get()->win_y1,
        .use_registration = true,
        .use_smile = true,
    };
    char v[96];
    if (query_param(req, "angle", v, sizeof(v))) {
        p.angle_deg = strtof(v, NULL);
    }
    if (query_param(req, "exposure", v, sizeof(v))) {
        long e = atol(v);
        if (e >= 100 && e <= 1000000) {
            p.exposure_us = e;
        }
    }
    if (query_param(req, "gain", v, sizeof(v))) {
        float g = strtof(v, NULL);
        if (g >= 1.0f && g <= 22.0f) {
            p.analog_gain = g;
        }
    }
    if (query_param(req, "window", v, sizeof(v))) {
        unsigned a, b, c, d;
        if (sscanf(v, "%u,%u,%u,%u", &a, &b, &c, &d) == 4) {
            p.win_x0 = a;
            p.win_y0 = b;
            p.win_x1 = c;
            p.win_y1 = d;
        }
    }
    if (query_param(req, "smile", v, sizeof(v))) {
        p.use_smile = atoi(v) != 0;
    }
    if (query_param(req, "line", v, sizeof(v))) {
        p.use_registration = strcmp(v, "centre") != 0 && strcmp(v, "center") != 0;
    }
    if (calsteps_busy()) {
        return send_json(req, "409 Conflict", "{\"error\":\"a calibration shot is running\"}");
    }
    query_param(req, "comment", p.comment, sizeof(p.comment));
    esp_err_t err = scan_start(&p);
    if (err == ESP_ERR_INVALID_STATE) {
        return send_json(req, "409 Conflict", "{\"error\":\"scan already running\"}");
    }
    if (err == ESP_ERR_INVALID_ARG) {
        return send_json(req, "400 Bad Request", "{\"error\":\"angle must be between 0 and 90\"}");
    }
    if (err != ESP_OK) {
        return send_json(req, "500 Internal Server Error", "{\"error\":\"could not start scan\"}");
    }
    return send_json(req, "202 Accepted", "{\"started\":\"scan\"}");
}

static esp_err_t scan_status_get(httpd_req_t *req)
{
    scan_status_t st;
    scan_get_status(&st);
    char err[128], body[384];
    json_escape(st.error, err, sizeof(err));
    snprintf(body, sizeof(body),
             "{\"state\":\"%s\",\"frames\":%d,\"frames_expected\":%d,\"angle_deg\":%.3f,\"elapsed_s\":%.1f,"
             "\"last_step_ms\":%lu,\"file\":\"%s\",\"error\":\"%s\"}",
             scan_state_name(st.state), st.frames, st.frames_expected, st.angle_deg, st.elapsed_ms / 1000.0,
             (unsigned long)st.last_step_ms, st.file, err);
    return send_json(req, "200 OK", body);
}

static esp_err_t scan_cancel_post(httpd_req_t *req)
{
    scan_cancel();
    return send_json(req, "200 OK", "{\"ok\":true}");
}

esp_err_t web_start(void)
{
    s_capture_lock = xSemaphoreCreateMutex();
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = CONFIG_HSI_HTTP_PORT;
    cfg.uri_match_fn = httpd_uri_match_wildcard;
    cfg.stack_size = 8192;
    cfg.max_uri_handlers = 40;
    // Browsers open several connections and keep them; close the least recently used
    // one instead of refusing new ones. Sockets: 12 + 3 here, 6 + 3 for the viewfinder, of
    // CONFIG_LWIP_MAX_SOCKETS (sdkconfig.defaults).
    cfg.max_open_sockets = 12;
    cfg.lru_purge_enable = true;
    httpd_handle_t server = NULL;
    esp_err_t err = httpd_start(&server, &cfg);
    if (err != ESP_OK) {
        return err;
    }
    const httpd_uri_t uris[] = {
        {.uri = "/", .method = HTTP_GET, .handler = index_get},
        {.uri = "/api/status", .method = HTTP_GET, .handler = status_get},
        {.uri = "/api/time", .method = HTTP_POST, .handler = time_post},
        {.uri = "/api/capture", .method = HTTP_GET, .handler = capture_get},
        {.uri = "/api/camera/preview", .method = HTTP_GET, .handler = camera_preview_get},
        {.uri = "/api/files", .method = HTTP_GET, .handler = files_get},
        {.uri = "/files/*", .method = HTTP_GET, .handler = file_get},
        {.uri = "/api/download/last", .method = HTTP_GET, .handler = download_last_get},
        {.uri = "/files/*", .method = HTTP_DELETE, .handler = file_delete},
        {.uri = "/api/motor/status", .method = HTTP_GET, .handler = motor_status_get},
        {.uri = "/api/motor/calibrate", .method = HTTP_POST, .handler = motor_calibrate_post},
        {.uri = "/api/motor/move", .method = HTTP_POST, .handler = motor_move_post},
        {.uri = "/api/motor/sleep", .method = HTTP_POST, .handler = motor_sleep_post},
        {.uri = "/api/webcam/status", .method = HTTP_GET, .handler = webcam_status_get},
        {.uri = "/api/webcam/test", .method = HTTP_GET, .handler = webcam_test_get},
        {.uri = "/api/scan/start", .method = HTTP_POST, .handler = scan_start_post},
        {.uri = "/api/scan/status", .method = HTTP_GET, .handler = scan_status_get},
        {.uri = "/api/scan/cancel", .method = HTTP_POST, .handler = scan_cancel_post},
        {.uri = "/api/calibration", .method = HTTP_GET, .handler = calibration_get_handler},
        {.uri = "/api/calibration/offset", .method = HTTP_POST, .handler = calibration_offset_post},
        {.uri = "/api/calibration/optics", .method = HTTP_POST, .handler = calibration_optics_post},
        {.uri = "/api/calibration/window", .method = HTTP_POST, .handler = calibration_window_post},
        {.uri = "/api/calibrate/start", .method = HTTP_POST, .handler = calibrate_start_post},
        {.uri = "/api/calibrate/status", .method = HTTP_GET, .handler = calibrate_status_get},
        {.uri = "/api/calibrate/clear", .method = HTTP_POST, .handler = calibrate_clear_post},
        {.uri = "/api/calibrate/cancel", .method = HTTP_POST, .handler = calibrate_cancel_post},
        {.uri = "/api/calibrate/slit_line", .method = HTTP_POST, .handler = calibrate_slit_line_post},
        {.uri = "/api/calibrate/slit", .method = HTTP_POST, .handler = calibrate_slit_post},
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        httpd_register_uri_handler(server, &uris[i]);
    }
    if (c6_update_register(server) != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi chip update page failed to register");
    }
    if (start_viewfinder_server() != ESP_OK) {
        ESP_LOGE(TAG, "viewfinder server failed to start");
    }
    ESP_LOGI(TAG, "web server on port %d, viewfinder on port %d", CONFIG_HSI_HTTP_PORT, CONFIG_HSI_HTTP_PORT + 1);
    return ESP_OK;
}
