#include "cal_steps.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "calib_math.h"
#include "calibration.h"
#include "hsi_camera.h"
#include "raw_unpack.h"
#include "scan.h"
#include "stepper.h"
#include "storage.h"
#include "webcam.h"

static const char *TAG = "cal_steps";

#define BLACK_LEVEL HSI_BLACK_LEVEL   // 12-bit scale, both sensors
#define SAT_LEVEL 4000
#define SMILE_MARGIN 32          // extra columns each side of the window for the smile shot
#define JPEG_MAX (512 * 1024)
#define WL_MARGIN 48             // extra columns each side of the window for the wavelength scan
#define WL_STILL_FRAMES 16       // frames added up when the wavelength sweep is 0
#define WL_START_EXPOSURE 20000  // automatic exposure: start here, halve on saturation
#define WL_MAX_ANGLE 90.0f
#define STEP_PERIOD_MS 10
// Finding the slit on the webcam during the wavelength sweep (cm_slit_from_sweep).
#define SWEEP_CELL_W 4           // webcam pixels averaged into one of the small images kept
#define SWEEP_CELL_H 8
#define SWEEP_MAX_FRAMES 400     // of them; a longer sweep keeps every second one, and so on
#define SWEEP_WEBCAM_MS 500      // longest wait for a webcam picture
#define SWEEP_MAX_MISSED 10      // give up on the webcam after this many steps in a row without one
#define SWEEP_BLOCK 32           // raw rows added up as one height of the slit

static calsteps_status_t s_st;
static TaskHandle_t s_task;
static uint32_t s_req_exposure;
static float s_req_angle;
static volatile bool s_cancel;

const char *calsteps_step_name(calstep_t step)
{
    static const char *names[] = {"registration", "slit", "smile", "wavelength"};
    return step <= CALSTEP_WAVELENGTH ? names[step] : "?";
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
        raw_unpack_row(fr->data, fr->width, fr->bits, y, x0, x1 - x0, row);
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
    uint16_t *row = malloc(HSI_MAX_WIDTH * sizeof(uint16_t));
    ESP_RETURN_ON_FALSE(row, ESP_ERR_NO_MEM, TAG, "no memory");
    hsi_capture_params_t cp = {.exposure_us = req_us ? req_us : 20000, .analog_gain = 1.0f,
                               .pattern = HSI_TEST_PATTERN_OFF};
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
    char path[64], body[512], ts[32];
    snprintf(path, sizeof(path), STORAGE_DIR "/%s.%s", base, hsi_frame_ext(fr));
    FILE *f = fopen(path, "wb");
    ESP_RETURN_ON_FALSE(f, ESP_FAIL, TAG, "cannot write %s", path);
    bool ok = fwrite(fr->data, 1, fr->len, f) == fr->len;
    ok = fclose(f) == 0 && ok;
    now_str(ts, sizeof(ts));
    int n = snprintf(body, sizeof(body),
                     "{\"file\":\"%s.%s\",\"format\":\"%s\",\"width\":%u,\"height\":%u,\"bits\":%u,"
                     "\"bayer\":\"%s\",\"exposure_us\":%lu,\"analog_gain\":%.3f,\"test_pattern\":0,"
                     "\"sensor\":\"%s\",\"mode\":\"%ux%u\",\"orientation\":%d,\"time\":\"%s\",\"comment\":\"%s\"}",
                     base, hsi_frame_ext(fr), hsi_frame_format(fr), fr->width, fr->height, fr->bits, fr->bayer,
                     (unsigned long)fr->exposure_us, fr->analog_gain, fr->sensor, fr->width, fr->height,
                     cm_orient_code(fr->orient), ts, comment);
    snprintf(path, sizeof(path), STORAGE_DIR "/%s.json", base);
    f = fopen(path, "wb");
    if (f) {
        ok = fwrite(body, 1, n, f) == (size_t)n && ok;
        ok = fclose(f) == 0 && ok;
    }
    return ok ? ESP_OK : ESP_FAIL;
}

// 2x2 sums: one luminance pixel per Bayer cell (scale 2, offset 0.5 in raw pixels). The mono
// OV9281 is binned the same way: the registration works at this scale either way.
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
        raw_unpack_row(fr->data, fr->width, fr->bits, 2 * j, 0, fr->width, r0);
        raw_unpack_row(fr->data, fr->width, fr->bits, 2 * j + 1, 0, fr->width, r1);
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
    if (msg != s_st.message) {
        strlcpy(s_st.message, msg, sizeof(s_st.message));
    }
    s_st.state = CALSTATE_FAILED;
}

static void exposure_note(int p995, float sat, char *out, size_t len)
{
    out[0] = 0;
    if (sat > 0.002f) {
        snprintf(out, len, " Warning: %.1f%% of pixels saturated; lower the exposure.", sat * 100);
    } else if (p995 < 800) {
        snprintf(out, len, " Warning: the image is dim (peak %d of 4095, 12-bit scale); raise the exposure or add light.", p995);
    }
}

// The hyperspectral camera's half of the registration shot: a frame, saved on the card, and its
// luminance for cm_register.
static bool registration_frame(uint32_t exposure_us, hsi_frame_t *fr, cm_img_t *P, int *p995, float *sat)
{
    if (capture_exposed(exposure_us, 0, 0, hsi_camera_width(), hsi_camera_height(), fr, p995, sat) != ESP_OK) {
        fail("camera capture failed");
        return false;
    }
    save_raw("CAL_REG", fr, "registration snapshot, slit and grating out");
    if (binned_luma(fr, P) != ESP_OK) {
        fail("out of memory");
        return false;
    }
    return true;
}

#define MAX_TILT_DEG 30        // further from square than this, a quarter turn is anyone's guess
#define ORIENT_MIN_MATCH 0.5   // match needed before the camera's orientation is changed

// Finds the map between the cameras and, from it, which way up the hyperspectral camera is
// mounted. If its frames do not stand upright on the webcam image, the camera is set to turn
// them, and a second frame checks that it worked and gives the map that is kept.
static void do_registration(void)
{
    hsi_frame_t fr;
    int p995;
    float sat;
    cm_img_t P = {0}, W = {0};
    uint16_t ww = 0, wh = 0;
    const cm_orient_t before = hsi_camera_orientation();
    cm_orient_t orient = before;
    cm_reg_result_t *res = calloc(1, sizeof(*res));
    bool saved = false;
    if (!res) {
        fail("out of memory");
        return;
    }
    if (!webcam_connected()) {
        fail("no webcam connected");
        goto end;
    }
    if (!registration_frame(s_req_exposure, &fr, &P, &p995, &sat)) {
        goto end;
    }
    if (webcam_luma(&W, &ww, &wh) != ESP_OK) {
        fail("no webcam frame");
        goto end;
    }
    s_st.state = CALSTATE_COMPUTING;
    strlcpy(s_st.message, "matching the two pictures; this can take a few minutes", sizeof(s_st.message));
    int64_t t0 = esp_timer_get_time();
    int rc = cm_register(&P, &W, fr.width, fr.height, res);
    ESP_LOGI(TAG, "registration took %lld ms: ncc %.3f detail %.3f overlap %.2f scale %.4f rotation %.2f mirrored %d",
             (esp_timer_get_time() - t0) / 1000, res->ncc, res->detail, res->overlap, res->scale, res->rotation_deg, res->mirrored);
    if (rc != 0) {
        fail(res->error);
        goto end;
    }
    double tilt;
    orient = cm_orient_correct(before, res->rotation_deg, res->mirrored, &tilt);
    if (fabs(tilt) > MAX_TILT_DEG) {
        snprintf(s_st.message, sizeof(s_st.message),
                 "the hyperspectral camera is turned %.0f deg from the webcam, too far from a quarter turn to correct; "
                 "square it up and take the snapshot again", res->rotation_deg);
        fail(s_st.message);
        goto end;
    }
    const bool turn = cm_orient_code(orient) != cm_orient_code(before);
    if (turn) {
        if (res->ncc < ORIENT_MIN_MATCH) {
            snprintf(s_st.message, sizeof(s_st.message),
                     "the camera looks turned %.0f deg%s, but the match is too poor to trust (%.2f, %.1f needed); use a "
                     "well lit, detailed scene", res->rotation_deg, res->mirrored ? " and mirrored" : "", res->ncc,
                     ORIENT_MIN_MATCH);
            fail(s_st.message);
            goto end;
        }
        cm_warp_t start;
        cm_warp_reorient(&res->warp, fr.width, fr.height, before, orient, &start);
        cm_img_free(&P);
        s_st.state = CALSTATE_CAPTURING;
        if (hsi_camera_set_orientation(orient) != ESP_OK) {
            fail("the camera did not accept its new orientation");
            goto end;
        }
        if (!registration_frame(fr.exposure_us, &fr, &P, &p995, &sat)) {
            goto end;
        }
        s_st.state = CALSTATE_COMPUTING;
        double left;
        if (cm_register_from(&P, &W, &start, res) != 0 || res->ncc < ORIENT_MIN_MATCH ||
            cm_orient_code(cm_orient_correct(orient, res->rotation_deg, res->mirrored, &left)) != cm_orient_code(orient)) {
            snprintf(s_st.message, sizeof(s_st.message),
                     "the camera is turned, but its picture did not come out upright after correcting it (match %.2f). "
                     "Keep the scanner and the scene still and take the snapshot again", res->ncc);
            fail(s_st.message);
            goto end;
        }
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
        .matched = {res->x0, res->y0, res->x1, res->y1},
        .exposure_us = fr.exposure_us,
    };
    const cm_optics_t *optics = &calibration_get()->optics;
    const double lens_px = optics->camera * 1000.0 / hsi_sensor_pixel_um(hsi_camera_sensor());
    if (cm_arm_line(res, fr.width, fr.height, ww, wh, optics->arm_deg, lens_px, &reg.arm) != 0) {
        fail("the two pictures overlap too little to place the slit; aim the webcam along the telescope and try again");
        goto end;
    }
    now_str(reg.time, sizeof(reg.time));
    cal_orientation_t co = {.measured = true, .orient = orient, .tilt_deg = res->rotation_deg};
    strlcpy(co.time, reg.time, sizeof(co.time));
    // The orientation first: the registration is recorded as taken in it.
    if (calibration_save_orientation(&co) != ESP_OK || calibration_save_registration(&reg) != ESP_OK) {
        fail("could not write calibration.json");
        goto end;
    }
    saved = true;
    const calibration_t *cal = calibration_get();
    double c0, r0, c1, r1;
    calibration_webcam_point(cal->win_y0, &c0, &r0);
    calibration_webcam_point(cal->win_y1, &c1, &r1);
    int turns;
    bool mirrored;
    cm_orient_turns(orient, &turns, &mirrored);
    char note[96], tip[200] = "", place[260];
    exposure_note(p995, sat, note, sizeof(note));
    int pl = reg.arm.side ? snprintf(place, sizeof(place), " Corrected for the telescope arm's %.1f deg to the %s.",
                                     optics->arm_deg, reg.arm.side > 0 ? "right" : "left")
                          : snprintf(place, sizeof(place), " No arm angle found.");
    const double off = (c0 + c1) / 2 - ww / 2.0;
    if (fabs(off) > 0.1 * ww) {
        pl += snprintf(place + pl, sizeof(place) - pl, " Warning: the slit is %.0f px from the middle of the webcam picture; "
                       "check the webcam points along the telescope.", fabs(off));
    }
    if (res->lit < 0.25) {
        snprintf(place + pl, sizeof(place) - pl, " Warning: only %.0f%% of the frame was lit, so the slit line may be off.",
                 res->lit * 100);
    }
    if (turn) {
        snprintf(tip, sizeof(tip), " This is a new orientation: frames are now %ux%u, window %u,%u-%u,%u. Take the %ssmile "
                 "and wavelength shots again.", cal->raw_w, cal->raw_h, cal->win_x0, cal->win_y0, cal->win_x1, cal->win_y1,
                 reg.arm.side ? "" : "slit, ");
    }
    char msg[900];
    snprintf(msg, sizeof(msg),
             "Camera orientation: its picture is turned %d deg clockwise%s to stand upright, tilt left %.1f deg.%s "
             "Registered: match %.2f, %.3f webcam px per camera px. The slit runs from webcam (%.0f,%.0f) to (%.0f,%.0f).%s%s",
             90 * turns, mirrored ? " after mirroring" : "", reg.rotation_deg, tip, reg.ncc, reg.scale, c0, r0, c1, r1, place,
             note);
    strlcpy(s_st.message, msg, sizeof(s_st.message));
    s_st.state = CALSTATE_DONE;
end:
    if (!saved) {
        // Whatever calibration.json says still goes.
        hsi_camera_set_orientation(calibration_get()->orientation.orient);
    }
    cm_img_free(&P);
    cm_img_free(&W);
    free(res);
}

// True if the bright line in a slit shot runs along the rows instead of down the columns.
static bool slit_is_sideways(const cm_img_t *P)
{
    cm_img_t t = {0};
    if (!cm_img_alloc(&t, P->h, P->w, P->scale, P->offset)) {
        return false;
    }
    for (int j = 0; j < P->h; j++) {
        for (int i = 0; i < P->w; i++) {
            t.px[(size_t)i * t.w + j] = P->px[(size_t)j * P->w + i];
        }
    }
    double x, d, c;
    char err[96];
    int rc = cm_find_slit(&t, P->w * P->scale / 2, &x, &d, &c, err, sizeof(err));
    cm_img_free(&t);
    return rc == 0;
}

static void do_slit(void)
{
    hsi_frame_t fr;
    int p995;
    float sat;
    cm_img_t P = {0};
    if (calibration_arm_angled()) {
        fail("not needed: with the angled telescope arm the slit is out of the camera's view while the grating is out. The "
             "registration snapshot already worked out where it falls");
        return;
    }
    if (capture_exposed(s_req_exposure, 0, 0, hsi_camera_width(), hsi_camera_height(), &fr, &p995, &sat) != ESP_OK) {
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
    if (rc != 0 && slit_is_sideways(&P)) {
        strlcpy(err, "the slit runs sideways: the camera has been turned. Take the registration snapshot first", sizeof(err));
    }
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
    x1 = x1 > hsi_camera_width() ? hsi_camera_width() : x1 & ~1;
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
        raw_unpack_row(fr.data, fr.width, fr.bits, y0 + r, x0, nc, strip + (size_t)r * nc);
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

// Lamp spectrum, for checking on a computer: column, wavelength, counts (per 10 ms exposure).
static void save_wl_csv(const float *spec, int nc, int x0, const cm_wl_t *fit, bool fitted)
{
    FILE *f = fopen(STORAGE_DIR "/CAL_WL.csv", "wb");
    if (!f) {
        return;
    }
    double px0, nm0, d;
    calibration_wavelength_prior(&px0, &nm0, &d);
    fprintf(f, "column,nm%s,counts\n", fitted ? "" : "_prior");
    for (int c = 0; c < nc; c++) {
        int x = x0 + c;
        fprintf(f, "%d,%.3f,%.1f\n", x, fitted ? cm_wl_nm(fit, x) : nm0 + d * (x - px0), spec[c]);
    }
    fclose(f);
}

// Where the lamp fit started looking (a successful one replaces it in the calibration).
static struct {
    double x, nm, d;
} s_wl_prior;

// What the lamp scan saw and made of it, whether it worked or not, to find out why one failed:
// CAL_WL_LINES.json. The wavelengths of a failed fit are its best guess. message: what the page shows.
static void save_wl_report(const float *spec, int nc, int x0, const cm_wl_t *fit, bool ok, int frames, int used,
                           float score, const char *message)
{
    FILE *f = fopen(STORAGE_DIR "/CAL_WL_LINES.json", "wb");
    if (!f) {
        ESP_LOGW(TAG, "could not write CAL_WL_LINES.json");
        return;
    }
    const calibration_t *cal = calibration_get();
    const cm_optics_t *o = &cal->optics;
    const bool guess = fit->degree > 0;
    char now[32];
    now_str(now, sizeof(now));
    fprintf(f, "{\"time\":\"%s\",\"ok\":%s,\"message\":\"", now, ok ? "true" : "false");
    for (const char *p = message; *p; p++) {
        if (*p == '"' || *p == '\\') {
            fputc('\\', f);
        }
        fputc((unsigned char)*p < ' ' ? ' ' : *p, f);
    }
    fprintf(f, "\",\n\"sensor\":\"%s\",\"frame\":[%d,%d],\"first_column\":%d,\"columns\":%d,\"rows\":[%d,%d],\n", cal->sensor,
            (int)cal->raw_w, (int)cal->raw_h, x0, nc, cal->win_y0, cal->win_y1);
    fprintf(f, "\"frames\":%d,\"frames_used\":%d,\"best_frame_score\":%.1f,\"exposure_us\":%lu,\"smile_applied\":%s,\n",
            frames, used, score, (unsigned long)s_st.exposure_us, cal->smile.valid ? "true" : "false");
    fprintf(f, "\"optics\":{\"objective_mm\":%.2f,\"collimator_mm\":%.2f,\"camera_mm\":%.2f,\"lines_per_mm\":%.1f,"
            "\"tilt_deg\":%.2f,\"arm_deg\":%.2f},\n",
            o->objective, o->collimator, o->camera, o->lines_per_mm, o->tilt_deg, o->arm_deg);
    fprintf(f, "\"expected\":{\"nm\":%.2f,\"at_column\":%.1f,\"nm_per_px\":%.4f},\n", s_wl_prior.nm, s_wl_prior.x, s_wl_prior.d);
    if (guess) {
        const double mid = x0 + nc / 2.0;
        fprintf(f, "\"%s\":{\"nm\":%.2f,\"at_column\":%.1f,\"nm_per_px\":%.4f,\"score\":%.2f,\"lead\":%.2f,\"rms_nm\":%.3f},\n",
                ok ? "fit" : "best_guess", cm_wl_nm(fit, mid), mid, cm_wl_nm(fit, mid + 0.5) - cm_wl_nm(fit, mid - 0.5),
                fit->score, fit->lead, fit->rms_nm);
    }
    fprintf(f, "\"peaks\":[");
    for (int i = 0; i < fit->npeaks; i++) {   // strongest first
        const cm_wl_peak_t *p = &fit->peaks[i];
        fprintf(f, "%s\n{\"column\":%.2f,\"height\":%.1f,\"width_px\":%.2f,\"snr\":%.1f", i ? "," : "", p->x, p->height,
                p->fwhm_px, p->snr);
        if (guess) {
            fprintf(f, ",\"nm\":%.2f", cm_wl_nm(fit, p->x));
        }
        fprintf(f, "}");
    }
    fprintf(f, "],\n\"matched\":[");
    for (int i = 0; i < fit->nlines; i++) {
        const cm_wl_line_t *l = &fit->lines[i];
        fprintf(f, "%s\n{\"line\":\"%s\",\"nm\":%.3f,\"column\":%.2f,\"error_nm\":%.3f,\"used\":%s}", i ? "," : "", l->name,
                l->nm, l->x, l->resid_nm, l->weight > 0 ? "true" : "false");
    }
    fprintf(f, "],\n\"spectrum\":[");
    for (int c = 0; c < nc; c++) {
        fprintf(f, "%s%.1f", c ? "," : "", spec[c]);
    }
    fprintf(f, "]}\n");
    fclose(f);
}

typedef struct {
    uint8_t *web;                // nf small webcam images
    float *sig;                  // nf rows of nb: light through each height of the slit
    int gw, gh, nb, nf, every;
    uint32_t seq;
    int missed, missed_row;      // steps without a webcam picture: in all, and the last ones in a row
    bool on;
    char why[96];                // when not on
} sweep_t;

static void sweep_begin(sweep_t *s, int nmax, int nr)
{
    memset(s, 0, sizeof(*s));
    const cal_registration_t *reg = &calibration_get()->reg;
    uint16_t w, h;
    float fps;
    uint32_t frames;
    webcam_get_info(&w, &h, &fps, &frames);
    if (!reg->valid) {
        strlcpy(s->why, "there is no registration yet", sizeof(s->why));
    } else if (!webcam_connected()) {
        strlcpy(s->why, "no webcam connected", sizeof(s->why));
    } else if (w != reg->webcam_w || h != reg->webcam_h) {
        strlcpy(s->why, "the registration was made at another webcam size", sizeof(s->why));
    } else {
        s->gw = w / SWEEP_CELL_W;
        s->gh = h / SWEEP_CELL_H;
        s->nb = nr / SWEEP_BLOCK;
        s->every = (nmax + SWEEP_MAX_FRAMES - 1) / SWEEP_MAX_FRAMES;
        s->web = heap_caps_malloc((size_t)SWEEP_MAX_FRAMES * s->gw * s->gh, MALLOC_CAP_SPIRAM);
        s->sig = heap_caps_malloc((size_t)SWEEP_MAX_FRAMES * (s->nb + 1) * sizeof(float), MALLOC_CAP_SPIRAM);
        s->on = s->web && s->sig && s->nb >= 4;
        if (!s->on) {
            strlcpy(s->why, "out of memory", sizeof(s->why));
        }
    }
}

// Keeps what both cameras see at step n of the sweep. strip: nc x nr raw pixels; k: brings its
// counts to one exposure.
static void sweep_add(sweep_t *s, int n, const uint16_t *strip, int nc, float k)
{
    if (!s->on || n % s->every || s->nf >= SWEEP_MAX_FRAMES) {
        return;
    }
    const uint8_t *rgb;
    uint16_t w, h, stride;
    // A late or damaged picture now and then only costs that step.
    const esp_err_t err = webcam_decode(&s->seq, SWEEP_WEBCAM_MS, &rgb, &w, &h, &stride);
    if (err != ESP_OK) {
        s->missed++;
        ESP_LOGW(TAG, "no webcam picture at step %d (%s)", n, esp_err_to_name(err));
        if (++s->missed_row >= SWEEP_MAX_MISSED) {
            s->on = false;
            snprintf(s->why, sizeof(s->why), "no usable webcam picture for %d steps (%s)", s->missed_row, esp_err_to_name(err));
        }
        return;
    }
    s->missed_row = 0;
    if (w / SWEEP_CELL_W != s->gw || h / SWEEP_CELL_H != s->gh) {
        s->on = false;
        strlcpy(s->why, "the webcam changed its picture size", sizeof(s->why));
        return;
    }
    uint8_t *o = s->web + (size_t)s->nf * s->gw * s->gh;
    for (int j = 0; j < s->gh; j++) {
        for (int i = 0; i < s->gw; i++) {
            uint32_t sum = 0;
            for (int y = 0; y < SWEEP_CELL_H; y++) {
                const uint8_t *p = rgb + ((size_t)(j * SWEEP_CELL_H + y) * stride + i * SWEEP_CELL_W) * 3;
                for (int x = 0; x < SWEEP_CELL_W; x++, p += 3) {
                    sum += p[0] + 2 * p[1] + p[2];
                }
            }
            *o++ = (uint8_t)(sum / (4 * SWEEP_CELL_W * SWEEP_CELL_H));
        }
    }
    float *sig = s->sig + (size_t)s->nf * s->nb;
    float lo1 = 1e30f, lo2 = 1e30f;
    for (int b = 0; b < s->nb; b++) {
        uint32_t sum = 0;
        for (int r = b * SWEEP_BLOCK; r < (b + 1) * SWEEP_BLOCK; r += 2) {
            const uint16_t *p = strip + (size_t)r * nc;
            for (int c = 0; c < nc; c++) {
                sum += p[c];
            }
        }
        sig[b] = k * ((float)sum / (SWEEP_BLOCK / 2 * nc) - BLACK_LEVEL);
        if (sig[b] < lo1) {
            lo2 = lo1;
            lo1 = sig[b];
        } else if (sig[b] < lo2) {
            lo2 = sig[b];
        }
    }
    // Against the darkest height but one, so that what the whole frame does cancels out.
    for (int b = 0; b < s->nb; b++) {
        sig[b] -= lo2;
    }
    s->nf++;
}

// Finds the slit from the sweep and saves it. Writes what came of it to note.
static void sweep_end(sweep_t *s, int y0, char *note, size_t len)
{
    char err[120];
    strlcpy(err, s->why, sizeof(err));
    float *t = s->on ? malloc((s->nf + 1) * sizeof(float)) : NULL;
    if (s->on && !t) {
        strlcpy(err, "out of memory", sizeof(err));
    } else if (s->on) {
        // The height that saw the lamp best.
        int bb = 0;
        float btop = -1;
        for (int b = 0; b < s->nb; b++) {
            float hi = -1e30f, lo = 1e30f;
            for (int i = 0; i < s->nf; i++) {
                const float v = s->sig[(size_t)i * s->nb + b];
                hi = fmaxf(hi, v);
                lo = fminf(lo, v);
            }
            if (hi - lo > btop) {
                btop = hi - lo;
                bb = b;
            }
        }
        for (int i = 0; i < s->nf; i++) {
            t[i] = s->sig[(size_t)i * s->nb + bb];
        }
        double c0, row, col, match = 0;
        calibration_webcam_point(y0 + (bb + 0.5) * SWEEP_BLOCK, &c0, &row);
        const int gc = (int)(c0 / SWEEP_CELL_W), gr = (int)(row / SWEEP_CELL_H), reach = s->gh / 5;   // the two cameras' heights agree roughly
        const int rc = cm_slit_from_sweep(s->web, s->gw, s->gh, s->nf, t, gr - reach, gr + reach + 1,
                                          gc - s->gw / 4, gc + s->gw / 4 + 1, &col, &match, err, sizeof(err));
        ESP_LOGI(TAG, "slit from the sweep: rc %d, raw rows from %d, webcam col %.1f row %.0f, match %.2f, %d frames, %d missed", rc,
                 y0 + bb * SWEEP_BLOCK, rc ? 0 : (col + 0.5) * SWEEP_CELL_W - 0.5, row, match, s->nf, s->missed);
        if (rc == 0) {
            col = (col + 0.5) * SWEEP_CELL_W - 0.5;
            const esp_err_t e = calibration_save_slit_at(CAL_SLIT_LAMP, col, row);
            if (e == ESP_OK) {
                snprintf(note, len, " Slit line measured: at webcam column %.0f, %.0f px %s of where it was drawn.", col,
                         fabs(col - c0), col >= c0 ? "right" : "left");
                free(t);
                return;
            }
            strlcpy(err, e == ESP_ERR_INVALID_ARG ? "the lamp is above or below the webcam picture" : "could not write calibration.json",
                    sizeof(err));
        }
    }
    free(t);
    snprintf(note, len, " Slit line not measured: %s.", err);
}

static void do_wavelength(void)
{
    const calibration_t *cal = calibration_get();
    int x0 = cal->win_x0 - WL_MARGIN, x1 = cal->win_x1 + WL_MARGIN;
    int y0 = cal->win_y0 & ~1, y1 = cal->win_y1 & ~1;
    x0 = x0 < 0 ? 0 : x0 & ~1;
    x1 = x1 > hsi_camera_width() ? hsi_camera_width() : x1 & ~1;
    const int nc = x1 - x0, nr = y1 - y0;
    const cm_smile_t *smile = cal->smile.valid ? &cal->smile.fit : NULL;
    const float angle = s_req_angle, half = angle / 2;
    const bool sweep = angle > 0;
    uint16_t *strip = NULL;
    uint8_t *best_raw = NULL;
    float *work = NULL, *specs = NULL, *scores = NULL, *spec = NULL;
    cm_wl_t *fit = NULL;
    bool moved = false;
    sweep_t sw = {0};
    char slit_note[200] = "";

    if (sweep) {
        if (!stepper_is_calibrated()) {
            strlcpy(s_st.message, "calibrating the motor first", sizeof(s_st.message));
            if (stepper_calibrate(false) != ESP_OK) {
                fail("motor calibration failed");
                return;
            }
            s_st.message[0] = 0;
        }
        stepper_set_fine(true);
    }
    const int nmax = sweep ? (int)(angle / stepper_deg_per_step()) + 2 : WL_STILL_FRAMES;
    s_st.frames_expected = sweep ? nmax - 1 : nmax;
    strip = heap_caps_malloc((size_t)nc * nr * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
    work = heap_caps_malloc((size_t)(nr / 2) * nc * sizeof(float), MALLOC_CAP_SPIRAM);
    specs = heap_caps_calloc((size_t)nmax * nc, sizeof(float), MALLOC_CAP_SPIRAM);
    scores = calloc(nmax, sizeof(float));
    spec = malloc(nc * sizeof(float));
    fit = calloc(1, sizeof(*fit));
    if (!strip || !work || !specs || !scores || !spec || !fit) {
        fail("out of memory");
        goto end;
    }

    hsi_capture_params_t cp = {.exposure_us = s_req_exposure ? s_req_exposure : WL_START_EXPOSURE,
                               .analog_gain = 1.0f, .pattern = HSI_TEST_PATTERN_OFF};
    if (sweep) {
        sweep_begin(&sw, nmax, nr);
        moved = true;
        if (stepper_rotate_to(half, STEP_PERIOD_MS) != STEPPER_OK) {
            fail("limit switch hit while moving to the start angle");
            goto end;
        }
    }
    hsi_frame_t fr, best_fr = {0};
    float best_score = -1;
    int n = 0, sat_frames = 0;
    while (n < nmax) {
        if (s_cancel) {
            fail("cancelled");
            goto end;
        }
        if (hsi_camera_capture(&cp, &fr) != ESP_OK) {
            fail("camera capture failed");
            goto end;
        }
        s_st.exposure_us = fr.exposure_us;
        for (int r = 0; r < nr; r++) {
            raw_unpack_row(fr.data, fr.width, fr.bits, y0 + r, x0, nc, strip + (size_t)r * nc);
        }
        float sc = 0;
        int satd = 0;
        float *sp = specs + (size_t)n * nc;
        cm_wl_frame_spectrum(strip, nc, nc, nr, x0, y0, smile, hsi_camera_cfa(), BLACK_LEVEL, SAT_LEVEL, work, sp, &sc,
                             &satd);
        // Counts per 10 ms, so frames taken after an exposure change add up fairly.
        float k = 10000.0f / (float)(fr.exposure_us ? fr.exposure_us : 1);
        for (int c = 0; c < nc; c++) {
            sp[c] *= k;
        }
        sweep_add(&sw, n, strip, nc, k);
        scores[n] = sc;
        if (sc > best_score) {
            if (!best_raw) {
                best_raw = heap_caps_malloc(fr.len, MALLOC_CAP_SPIRAM);
            }
            if (best_raw) {
                memcpy(best_raw, fr.data, fr.len);
                best_fr = fr;
                best_fr.data = best_raw;
            }
            best_score = sc;
        }
        if (satd > 0) {
            sat_frames++;
            if (!s_req_exposure && cp.exposure_us > 100) {
                cp.exposure_us = cp.exposure_us / 2 < 100 ? 100 : cp.exposure_us / 2;   // for the next frames
            }
        }
        n++;
        s_st.frames = n;
        if (sweep) {
            if (stepper_angle() <= -half) {
                break;
            }
            stepper_result_t r = stepper_step(-1, STEP_PERIOD_MS);
            if (r != STEPPER_OK) {
                fail(r == STEPPER_SWITCH_HIT ? "limit switch hit during the scan" : "motor disabled during the scan");
                goto end;
            }
        }
    }
    if (sweep) {
        stepper_rotate_to(0, STEP_PERIOD_MS);
        moved = false;
    }

    s_st.state = CALSTATE_COMPUTING;
    if (best_fr.data) {
        save_raw("CAL_WL", &best_fr, "wavelength scan, the frame that saw the fluorescent lamp best");
    }
    if (sweep) {
        sweep_end(&sw, y0, slit_note, sizeof(slit_note));
    }
    calibration_wavelength_prior(&s_wl_prior.x, &s_wl_prior.nm, &s_wl_prior.d);
    int used = cm_wl_combine(specs, scores, n, nc, spec);
    if (used == 0) {
        save_wl_csv(spec, nc, x0, NULL, false);
        char msg[400];
        snprintf(msg, sizeof(msg),
                 "no emission lines in any of %d frames (best score %.1f, 10 needed). Put a fluorescent lamp in "
                 "the swept view, or raise the exposure.%s",
                 n, best_score, slit_note);
        save_wl_report(spec, nc, x0, fit, false, n, used, best_score, msg);
        fail(msg);
        goto end;
    }
    int64_t t0 = esp_timer_get_time();
    int rc = cm_wl_fit(spec, nc, x0, s_wl_prior.nm, s_wl_prior.x, s_wl_prior.d, 2, fit);
    ESP_LOGI(TAG, "wavelength fit took %lld ms: %d peaks, %d lines, rms %.3f nm", (esp_timer_get_time() - t0) / 1000,
             fit->npeaks, fit->nlines, fit->rms_nm);
    save_wl_csv(spec, nc, x0, fit, rc == 0);
    if (rc != 0) {
        char msg[400];
        snprintf(msg, sizeof(msg), "%s.%s", fit->error, slit_note);
        save_wl_report(spec, nc, x0, fit, false, n, used, best_score, msg);
        fail(msg);
        goto end;
    }
    cal_wavelength_t *w = calloc(1, sizeof(*w));
    if (!w) {
        fail("out of memory");
        goto end;
    }
    w->valid = true;
    w->fit = *fit;
    w->smile_applied = smile != NULL;
    w->x0 = x0;
    w->x1 = x1;
    w->y0 = y0;
    w->y1 = y1;
    w->frames = n;
    w->frames_used = used;
    w->angle_deg = angle;
    w->exposure_us = best_fr.exposure_us;
    now_str(w->time, sizeof(w->time));
    esp_err_t err = calibration_save_wavelength(w);
    free(w);
    if (err != ESP_OK) {
        fail("could not write calibration.json");
        goto end;
    }
    // Where the matched lines stop, the map is extrapolated.
    float lo = 1e9f, hi = -1e9f;
    for (int i = 0; i < fit->nlines; i++) {
        if (fit->lines[i].weight > 0) {
            lo = fminf(lo, fit->lines[i].x);
            hi = fmaxf(hi, fit->lines[i].x);
        }
    }
    char note[160] = "";
    int nl = 0;
    if (!smile) {
        nl += snprintf(note + nl, sizeof(note) - nl, " No smile calibration yet: take the smile shot first, then this again.");
    }
    if (sat_frames && nl < (int)sizeof(note)) {
        nl += snprintf(note + nl, sizeof(note) - nl, " %d frame%s partly saturated (those rows left out).", sat_frames,
                       sat_frames == 1 ? "" : "s");
    }
    int used_lines = 0;
    for (int i = 0; i < fit->nlines; i++) {
        used_lines += fit->lines[i].weight > 0;
    }
    char msg[800];
    snprintf(msg, sizeof(msg),
             "Fitted %d lamp lines (%d mercury) from %d of %d frames, %.2f nm rms. Window %.1f-%.1f nm, %.3f nm per "
             "column, resolution %.1f nm. The lines cover columns %.0f-%.0f; beyond them it is extrapolated.%s%s",
             used_lines, fit->hg_lines, used, n, fit->rms_nm, cm_wl_nm(fit, cal->win_x0), cm_wl_nm(fit, cal->win_x1 - 1),
             fit->nm_per_px, fit->fwhm_nm, lo, hi, slit_note, note);
    save_wl_report(spec, nc, x0, fit, true, n, used, best_score, msg);
    strlcpy(s_st.message, msg, sizeof(s_st.message));
    s_st.state = CALSTATE_DONE;
end:
    if (moved) {
        stepper_rotate_to(0, STEP_PERIOD_MS);
    }
    free(sw.web);
    free(sw.sig);
    free(strip);
    free(best_raw);
    free(work);
    free(specs);
    free(scores);
    free(spec);
    free(fit);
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
    } else if (s_st.step == CALSTEP_SMILE) {
        do_smile();
    } else {
        do_wavelength();
    }
    s_st.elapsed_ms = (uint32_t)((esp_timer_get_time() - t0) / 1000);
    ESP_LOGI(TAG, "%s %s in %lu ms: %s", calsteps_step_name(s_st.step), calsteps_state_name(s_st.state),
             (unsigned long)s_st.elapsed_ms, s_st.message);
    s_task = NULL;
    vTaskDelete(NULL);
}

void calsteps_cancel(void)
{
    s_cancel = true;
}

esp_err_t calsteps_start(calstep_t step, uint32_t exposure_us, float angle_deg)
{
    ESP_RETURN_ON_FALSE(!calsteps_busy() && !scan_running(), ESP_ERR_INVALID_STATE, TAG, "busy");
    ESP_RETURN_ON_FALSE(step <= CALSTEP_WAVELENGTH, ESP_ERR_INVALID_ARG, TAG, "bad step");
    ESP_RETURN_ON_FALSE(angle_deg >= 0 && angle_deg <= WL_MAX_ANGLE, ESP_ERR_INVALID_ARG, TAG, "bad sweep");
    memset(&s_st, 0, sizeof(s_st));
    s_st.step = step;
    s_st.state = CALSTATE_CAPTURING;
    s_req_exposure = exposure_us;
    s_req_angle = angle_deg;
    s_cancel = false;
    if (xTaskCreate(calsteps_task, "calsteps", 12288, NULL, 5, &s_task) != pdPASS) {
        s_task = NULL;
        s_st.state = CALSTATE_IDLE;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
