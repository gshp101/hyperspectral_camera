#include "cal_steps.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "calib_math.h"
#include "calibration.h"
#include "hsi_camera.h"
#include "raw12.h"
#include "scan.h"
#include "storage.h"
#include "webcam.h"

static const char *TAG = "cal_steps";

#define BLACK_LEVEL 256          // IMX477 12-bit black level
#define SAT_LEVEL 4000
#define SMILE_MARGIN 32          // extra columns each side of the window for the smile shot
#define JPEG_MAX (512 * 1024)

static calsteps_status_t s_st;
static TaskHandle_t s_task;
static uint32_t s_req_exposure;

const char *calsteps_step_name(calstep_t step)
{
    static const char *names[] = {"registration", "slit", "smile"};
    return step <= CALSTEP_SMILE ? names[step] : "?";
}

const char *calsteps_state_name(calstate_t state)
{
    static const char *names[] = {"idle", "capturing", "computing", "done", "failed"};
    return state <= CALSTATE_FAILED ? names[state] : "?";
}

bool calsteps_busy(void)
{
    return s_task != NULL;
}

void calsteps_get_status(calsteps_status_t *st)
{
    *st = s_st;
}

static void now_str(char *buf, size_t len)
{
    time_t now = time(NULL);
    strftime(buf, len, "%Y-%m-%dT%H:%M:%S", localtime(&now));
}

// Brightness of a region: the 99.5th percentile and the saturated fraction.
static void measure(const hsi_frame_t *fr, int x0, int y0, int x1, int y1, uint16_t *row, int *p995, float *sat)
{
    static uint32_t hist[4096];
    memset(hist, 0, sizeof(hist));
    uint32_t n = 0;
    for (int y = y0; y < y1; y += 4) {
        raw12_unpack_row(fr->data, fr->width, y, x0, x1 - x0, row);
        for (int x = 0; x < x1 - x0; x++) {
            hist[row[x] & 0xfff]++;
        }
        n += x1 - x0;
    }
    uint32_t want = n - n / 200, acc = 0, satn = 0;
    *p995 = 4095;
    for (int v = 0; v < 4096; v++) {
        acc += hist[v];
        if (acc >= want) {
            *p995 = v;
            break;
        }
    }
    for (int v = SAT_LEVEL; v < 4096; v++) {
        satn += hist[v];
    }
    *sat = n ? (float)satn / n : 0;
}

// Captures a frame. With exposure 0, adjusts the exposure until the brightest part of the
// region is at about three quarters of full scale.
static esp_err_t capture_exposed(uint32_t req_us, int x0, int y0, int x1, int y1, hsi_frame_t *fr, int *p995,
                                 float *sat)
{
    uint16_t *row = malloc(CAL_RAW_W * sizeof(uint16_t));
    ESP_RETURN_ON_FALSE(row, ESP_ERR_NO_MEM, TAG, "no memory");
    hsi_capture_params_t cp = {.exposure_us = req_us ? req_us : 20000, .analog_gain = 1.0f,
                               .pattern = IMX477_TEST_PATTERN_OFF};
    esp_err_t err = ESP_OK;
    for (int it = 0; it < 8; it++) {
        err = hsi_camera_capture(&cp, fr);
        if (err != ESP_OK) {
            break;
        }
        if (x1 > fr->width) {
            x1 = fr->width;
        }
        if (y1 > fr->height) {
            y1 = fr->height;
        }
        measure(fr, x0, y0, x1, y1, row, p995, sat);
        s_st.exposure_us = fr->exposure_us;
        if (req_us) {
            break;
        }
        uint32_t e = cp.exposure_us;
        if (*sat > 0.002f || *p995 >= 3900) {
            e /= 4;
        } else if (*p995 < 2400) {
            float k = (3000.0f - BLACK_LEVEL) / fmaxf(*p995 - BLACK_LEVEL, 8.0f);
            e = (uint32_t)(e * fminf(k, 8.0f));
        } else {
            break;
        }
        e = e < 100 ? 100 : e > 1000000 ? 1000000 : e;
        if (e == cp.exposure_us) {
            break;   // at the limit
        }
        cp.exposure_us = e;
    }
    free(row);
    return err;
}

static esp_err_t save_raw(const char *base, const hsi_frame_t *fr, const char *comment)
{
    char path[64], body[384], ts[32];
    snprintf(path, sizeof(path), STORAGE_DIR "/%s.r12", base);
    FILE *f = fopen(path, "wb");
    ESP_RETURN_ON_FALSE(f, ESP_FAIL, TAG, "cannot write %s", path);
    bool ok = fwrite(fr->data, 1, fr->len, f) == fr->len;
    ok = fclose(f) == 0 && ok;
    now_str(ts, sizeof(ts));
    int n = snprintf(body, sizeof(body),
                     "{\"file\":\"%s.r12\",\"format\":\"csi2_raw12_packed\",\"width\":%u,\"height\":%u,"
                     "\"bayer\":\"%s\",\"exposure_us\":%lu,\"analog_gain\":%.3f,\"test_pattern\":0,"
                     "\"sensor\":\"imx477\",\"mode\":\"2028x1080\",\"time\":\"%s\",\"comment\":\"%s\"}",
                     base, fr->width, fr->height, fr->bayer, (unsigned long)fr->exposure_us, fr->analog_gain, ts,
                     comment);
    snprintf(path, sizeof(path), STORAGE_DIR "/%s.json", base);
    f = fopen(path, "wb");
    if (f) {
        ok = fwrite(body, 1, n, f) == (size_t)n && ok;
        ok = fclose(f) == 0 && ok;
    }
    return ok ? ESP_OK : ESP_FAIL;
}

// 2x2 Bayer sums: one luminance pixel per Bayer cell (scale 2, offset 0.5 in raw pixels).
static esp_err_t binned_luma(const hsi_frame_t *fr, cm_img_t *P)
{
    int w = fr->width / 2, h = fr->height / 2;
    ESP_RETURN_ON_FALSE(cm_img_alloc(P, w, h, 2, 0.5), ESP_ERR_NO_MEM, TAG, "no memory");
    uint16_t *r0 = malloc(fr->width * 2 * sizeof(uint16_t));
    if (!r0) {
        cm_img_free(P);
        return ESP_ERR_NO_MEM;
    }
    uint16_t *r1 = r0 + fr->width;
    for (int j = 0; j < h; j++) {
        raw12_unpack_row(fr->data, fr->width, 2 * j, 0, fr->width, r0);
        raw12_unpack_row(fr->data, fr->width, 2 * j + 1, 0, fr->width, r1);
        float *o = P->px + (size_t)j * w;
        for (int i = 0; i < w; i++) {
            o[i] = (float)(r0[2 * i] + r0[2 * i + 1] + r1[2 * i] + r1[2 * i + 1] - 4 * BLACK_LEVEL);
        }
    }
    free(r0);
    return ESP_OK;
}

static esp_err_t webcam_luma(cm_img_t *W, uint16_t *ww, uint16_t *wh)
{
    uint16_t w, h, stride;
    float fps;
    uint32_t seq;
    webcam_get_info(&w, &h, &fps, &seq);
    const uint8_t *rgb;
    ESP_RETURN_ON_ERROR(webcam_decode(&seq, 2000, &rgb, &w, &h, &stride), TAG, "webcam frame");
    ESP_RETURN_ON_FALSE(cm_img_alloc(W, w, h, 1, 0), ESP_ERR_NO_MEM, TAG, "no memory");
    for (int j = 0; j < h; j++) {
        const uint8_t *p = rgb + (size_t)j * stride * 3;
        for (int i = 0; i < w; i++, p += 3) {
            W->px[(size_t)j * w + i] = 0.299f * p[0] + 0.587f * p[1] + 0.114f * p[2];
        }
    }
    *ww = w;
    *wh = h;
    // Keep the webcam snapshot too, for checking the registration on a computer.
    uint8_t *jpeg = heap_caps_malloc(JPEG_MAX, MALLOC_CAP_SPIRAM);
    size_t len = 0;
    if (jpeg && webcam_copy_latest_jpeg(jpeg, JPEG_MAX, &len) == ESP_OK) {
        FILE *f = fopen(STORAGE_DIR "/CAL_REG.jpg", "wb");
        if (f) {
            fwrite(jpeg, 1, len, f);
            fclose(f);
        }
    }
    free(jpeg);
    return ESP_OK;
}

static void fail(const char *msg)
{
    ESP_LOGE(TAG, "%s: %s", calsteps_step_name(s_st.step), msg);
    strlcpy(s_st.message, msg, sizeof(s_st.message));
    s_st.state = CALSTATE_FAILED;
}

static void exposure_note(int p995, float sat, char *out, size_t len)
{
    out[0] = 0;
    if (sat > 0.002f) {
        snprintf(out, len, " Warning: %.1f%% of pixels saturated; lower the exposure.", sat * 100);
    } else if (p995 < 800) {
        snprintf(out, len, " Warning: the image is dim (peak %d of 4095); raise the exposure or add light.", p995);
    }
}

static void do_registration(void)
{
    hsi_frame_t fr;
    int p995;
    float sat;
    cm_img_t P = {0}, W = {0};
    uint16_t ww = 0, wh = 0;
    if (!webcam_connected()) {
        fail("no webcam connected");
        return;
    }
    if (capture_exposed(s_req_exposure, 0, 0, CAL_RAW_W, CAL_RAW_H, &fr, &p995, &sat) != ESP_OK) {
        fail("camera capture failed");
        return;
    }
    if (webcam_luma(&W, &ww, &wh) != ESP_OK) {
        fail("no webcam frame");
        return;
    }
    save_raw("CAL_REG", &fr, "registration snapshot, slit and grating out");
    if (binned_luma(&fr, &P) != ESP_OK) {
        cm_img_free(&W);
        fail("out of memory");
        return;
    }
    s_st.state = CALSTATE_COMPUTING;
    cm_reg_result_t *res = calloc(1, sizeof(*res));
    if (!res) {
        cm_img_free(&P);
        cm_img_free(&W);
        fail("out of memory");
        return;
    }
    int64_t t0 = esp_timer_get_time();
    int rc = cm_register(&P, &W, fr.width, fr.height, res);
    ESP_LOGI(TAG, "registration took %lld ms: ncc %.3f overlap %.2f scale %.4f rotation %.2f mirrored %d",
             (esp_timer_get_time() - t0) / 1000, res->ncc, res->overlap, res->scale, res->rotation_deg, res->mirrored);
    cm_img_free(&P);
    cm_img_free(&W);
    if (rc != 0) {
        fail(res->error);
        free(res);
        return;
    }
    cal_registration_t reg = {
        .valid = true,
        .warp = res->warp,
        .webcam_w = ww,
        .webcam_h = wh,
        .ncc = res->ncc,
        .overlap = res->overlap,
        .scale = res->scale,
        .rotation_deg = res->rotation_deg,
        .mirrored = res->mirrored,
        .exposure_us = fr.exposure_us,
    };
    now_str(reg.time, sizeof(reg.time));
    free(res);
    if (calibration_save_registration(&reg) != ESP_OK) {
        fail("could not write calibration.json");
        return;
    }
    const calibration_t *cal = calibration_get();
    double c0, r0, c1, r1;
    calibration_webcam_point(cal->win_y0, &c0, &r0);
    calibration_webcam_point(cal->win_y1, &c1, &r1);
    char note[96];
    exposure_note(p995, sat, note, sizeof(note));
    snprintf(s_st.message, sizeof(s_st.message),
             "Registered: match %.2f, %.3f webcam px per HQ px, rotated %.1f deg%s. The slit runs from webcam "
             "(%.0f,%.0f) to (%.0f,%.0f).%s",
             reg.ncc, reg.scale, reg.rotation_deg, reg.mirrored ? ", mirrored" : "", c0, r0, c1, r1, note);
    s_st.state = CALSTATE_DONE;
}

static void do_slit(void)
{
    hsi_frame_t fr;
    int p995;
    float sat;
    cm_img_t P = {0};
    if (capture_exposed(s_req_exposure, 0, 0, CAL_RAW_W, CAL_RAW_H, &fr, &p995, &sat) != ESP_OK) {
        fail("camera capture failed");
        return;
    }
    save_raw("CAL_SLIT", &fr, "slit shot, slit in and grating out");
    if (binned_luma(&fr, &P) != ESP_OK) {
        fail("out of memory");
        return;
    }
    s_st.state = CALSTATE_COMPUTING;
    cal_slit_t slit = {.measured = true, .cy = fr.height / 2.0};
    double contrast = 0;
    char err[96] = "";
    int rc = cm_find_slit(&P, slit.cy, &slit.x, &slit.dxdy, &contrast, err, sizeof(err));
    cm_img_free(&P);
    if (rc != 0) {
        fail(err);
        return;
    }
    slit.contrast = contrast;
    now_str(slit.time, sizeof(slit.time));
    if (calibration_save_slit(&slit) != ESP_OK) {
        fail("could not write calibration.json");
        return;
    }
    snprintf(s_st.message, sizeof(s_st.message), "Slit at raw column %.1f (row %.0f), tilt %.4f px per row, contrast %.1f.",
             slit.x, slit.cy, slit.dxdy, contrast);
    s_st.state = CALSTATE_DONE;
}

static void do_smile(void)
{
    const calibration_t *cal = calibration_get();
    int x0 = cal->win_x0 - SMILE_MARGIN, x1 = cal->win_x1 + SMILE_MARGIN;
    int y0 = cal->win_y0, y1 = cal->win_y1;
    x0 = x0 < 0 ? 0 : x0 & ~1;
    x1 = x1 > CAL_RAW_W ? CAL_RAW_W : x1 & ~1;
    hsi_frame_t fr;
    int p995;
    float sat;
    if (capture_exposed(s_req_exposure, x0, y0, x1, y1, &fr, &p995, &sat) != ESP_OK) {
        fail("camera capture failed");
        return;
    }
    save_raw("CAL_SMILE", &fr, "smile shot, broadband source through slit and grating");
    s_st.state = CALSTATE_COMPUTING;
    int nc = x1 - x0, nr = y1 - y0;
    uint16_t *strip = heap_caps_malloc((size_t)nc * nr * 2, MALLOC_CAP_SPIRAM);
    cal_smile_t *sm = calloc(1, sizeof(*sm));
    if (!strip || !sm) {
        free(strip);
        free(sm);
        fail("out of memory");
        return;
    }
    for (int r = 0; r < nr; r++) {
        raw12_unpack_row(fr.data, fr.width, y0 + r, x0, nc, strip + (size_t)r * nc);
    }
    int rc = cm_smile_measure(strip, nc, nc, nr, x0, y0, 8, 2 * SMILE_MARGIN - 4, 2, &sm->fit);
    free(strip);
    if (rc != 0) {
        fail(sm->fit.error);
        free(sm);
        return;
    }
    sm->valid = true;
    sm->x0 = x0;
    sm->x1 = x1;
    sm->y0 = y0;
    sm->y1 = y1;
    sm->exposure_us = fr.exposure_us;
    now_str(sm->time, sizeof(sm->time));
    if (calibration_save_smile(sm) != ESP_OK) {
        free(sm);
        fail("could not write calibration.json");
        return;
    }
    char note[96];
    exposure_note(p995, sat, note, sizeof(note));
    snprintf(s_st.message, sizeof(s_st.message),
             "Smile measured on %d of %d row blocks: up to %.2f px from the centre rows, fit within %.3f px rms.%s",
             sm->fit.nused, sm->fit.nblocks, sm->fit.max_abs_px, sm->fit.rms_px, note);
    s_st.state = CALSTATE_DONE;
    free(sm);
}

static void calsteps_task(void *arg)
{
    int64_t t0 = esp_timer_get_time();
    if (!hsi_camera_ready() || !storage_ready()) {
        fail("camera or SD card not ready");
    } else if (s_st.step == CALSTEP_REGISTRATION) {
        do_registration();
    } else if (s_st.step == CALSTEP_SLIT) {
        do_slit();
    } else {
        do_smile();
    }
    s_st.elapsed_ms = (uint32_t)((esp_timer_get_time() - t0) / 1000);
    ESP_LOGI(TAG, "%s %s in %lu ms: %s", calsteps_step_name(s_st.step), calsteps_state_name(s_st.state),
             (unsigned long)s_st.elapsed_ms, s_st.message);
    s_task = NULL;
    vTaskDelete(NULL);
}

esp_err_t calsteps_start(calstep_t step, uint32_t exposure_us)
{
    ESP_RETURN_ON_FALSE(!calsteps_busy() && !scan_running(), ESP_ERR_INVALID_STATE, TAG, "busy");
    ESP_RETURN_ON_FALSE(step <= CALSTEP_SMILE, ESP_ERR_INVALID_ARG, TAG, "bad step");
    memset(&s_st, 0, sizeof(s_st));
    s_st.step = step;
    s_st.state = CALSTATE_CAPTURING;
    s_req_exposure = exposure_us;
    if (xTaskCreate(calsteps_task, "calsteps", 12288, NULL, 5, &s_task) != pdPASS) {
        s_task = NULL;
        s_st.state = CALSTATE_IDLE;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
