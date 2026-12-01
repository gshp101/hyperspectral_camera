#include "calibration.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "cJSON.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "sdkconfig.h"
#include "storage.h"

static const char *TAG = "calibration";
#define CAL_PATH STORAGE_DIR "/calibration.json"
#define CAL_MAX_BYTES (64 * 1024)

static calibration_t s_cal;
static cJSON *s_json;   // the whole file, kept so a save keeps the fields we do not use
static SemaphoreHandle_t s_lock;

static void slit_default(cal_slit_t *s)
{
    memset(s, 0, sizeof(*s));
    s->x = CAL_RAW_W / 2.0;
    s->cy = CAL_RAW_H / 2.0;
}

static void set_defaults(void)
{
    memset(&s_cal, 0, sizeof(s_cal));
    s_cal.win_x0 = CONFIG_HSI_WINDOW_X0;
    s_cal.win_y0 = CONFIG_HSI_WINDOW_Y0;
    s_cal.win_x1 = CONFIG_HSI_WINDOW_X1;
    s_cal.win_y1 = CONFIG_HSI_WINDOW_Y1;
    s_cal.band_top = CONFIG_HSI_FOV_BAND_TOP;
    s_cal.band_bottom = CONFIG_HSI_FOV_BAND_BOTTOM;
    s_cal.target_x = -1;   // no target until a calibration is loaded
    s_cal.target_y = -1;
    slit_default(&s_cal.slit);
}

static bool get_pair(const cJSON *obj, const char *key, int *a, int *b)
{
    const cJSON *arr = cJSON_GetObjectItemCaseSensitive(obj, key);
    if (!cJSON_IsArray(arr) || cJSON_GetArraySize(arr) < 2) {
        return false;
    }
    const cJSON *x = cJSON_GetArrayItem(arr, 0), *y = cJSON_GetArrayItem(arr, 1);
    if (!cJSON_IsNumber(x) || !cJSON_IsNumber(y)) {
        return false;
    }
    *a = (int)x->valuedouble;
    *b = (int)y->valuedouble;
    return true;
}

static double get_num(const cJSON *obj, const char *key, double def)
{
    const cJSON *v = cJSON_GetObjectItemCaseSensitive(obj, key);
    return cJSON_IsNumber(v) ? v->valuedouble : def;
}

// Reads up to n numbers from an array; returns how many were read.
static int get_nums(const cJSON *obj, const char *key, double *out, int n)
{
    const cJSON *arr = cJSON_GetObjectItemCaseSensitive(obj, key);
    if (!cJSON_IsArray(arr)) {
        return 0;
    }
    int k = 0;
    const cJSON *e;
    cJSON_ArrayForEach(e, arr) {
        if (k >= n || !cJSON_IsNumber(e)) {
            break;
        }
        out[k++] = e->valuedouble;
    }
    return k;
}

static void get_str(const cJSON *obj, const char *key, char *out, size_t len)
{
    const cJSON *v = cJSON_GetObjectItemCaseSensitive(obj, key);
    if (cJSON_IsString(v)) {
        strlcpy(out, v->valuestring, len);
    }
}

static char *read_file(const char *path, size_t *len)
{
    FILE *f = fopen(path, "rb");
    if (!f) {
        return NULL;
    }
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    char *buf = NULL;
    if (n > 0 && n < CAL_MAX_BYTES) {
        buf = malloc(n + 1);
        if (buf && fread(buf, 1, n, f) == (size_t)n) {
            buf[n] = 0;
            *len = n;
        } else {
            free(buf);
            buf = NULL;
        }
    }
    fclose(f);
    return buf;
}

static void load_registration(const cJSON *o)
{
    cal_registration_t *r = &s_cal.reg;
    cm_warp_t *w = &r->warp;
    w->degree = (int)get_num(o, "degree", 0);
    w->cx = get_num(o, "cx", CAL_RAW_W / 2.0);
    w->cy = get_num(o, "cy", CAL_RAW_H / 2.0);
    w->norm = get_num(o, "norm", CAL_RAW_W / 2.0);
    int nb = w->degree >= 2 ? 6 : 3;
    int w_ok = 0, h_ok = 0;
    if ((w->degree != 1 && w->degree != 2) || w->norm <= 0 || get_nums(o, "col", w->col, CM_BASIS) < nb ||
        get_nums(o, "row", w->row, CM_BASIS) < nb || !get_pair(o, "webcam_size", &w_ok, &h_ok)) {
        ESP_LOGW(TAG, "registration in %s is incomplete, ignored", CAL_PATH);
        return;
    }
    r->webcam_w = w_ok;
    r->webcam_h = h_ok;
    r->ncc = get_num(o, "ncc", 0);
    r->overlap = get_num(o, "overlap", 0);
    r->scale = get_num(o, "scale", 0);
    r->rotation_deg = get_num(o, "rotation_deg", 0);
    r->mirrored = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(o, "mirrored"));
    r->exposure_us = get_num(o, "exposure_us", 0);
    get_str(o, "time", r->time, sizeof(r->time));
    r->valid = true;
}

static void load_smile(const cJSON *o)
{
    cal_smile_t *s = &s_cal.smile;
    cm_smile_t *f = &s->fit;
    f->degree = (int)get_num(o, "degree", -1);
    f->yc = get_num(o, "yc", 0);
    f->ys = get_num(o, "ys", 0);
    if (f->degree < 0 || f->degree > CM_SMILE_MAX_DEGREE || f->ys <= 0 ||
        get_nums(o, "coeffs", f->c, CM_SMILE_MAX_DEGREE + 1) < f->degree + 1) {
        ESP_LOGW(TAG, "smile in %s is incomplete, ignored", CAL_PATH);
        return;
    }
    f->y_ref = get_num(o, "y_ref", f->yc);
    f->rms_px = get_num(o, "rms_px", 0);
    f->max_abs_px = get_num(o, "max_abs_px", 0);
    int a, b, c, d;
    if (get_pair(o, "columns", &a, &b) && get_pair(o, "rows", &c, &d)) {
        s->x0 = a;
        s->x1 = b;
        s->y0 = c;
        s->y1 = d;
    }
    s->exposure_us = get_num(o, "exposure_us", 0);
    get_str(o, "time", s->time, sizeof(s->time));
    s->valid = true;
}

static void load_wavelength(const cJSON *o)
{
    cal_wavelength_t *w = &s_cal.wl;
    cm_wl_t *f = &w->fit;
    f->degree = (int)get_num(o, "degree", -1);
    f->xc = get_num(o, "xc", 0);
    f->xs = get_num(o, "xs", 0);
    if (f->degree < 1 || f->degree > CM_WL_MAX_DEGREE || f->xs <= 0 ||
        get_nums(o, "coeffs", f->c, CM_WL_MAX_DEGREE + 1) < f->degree + 1) {
        ESP_LOGW(TAG, "wavelength in %s is incomplete, ignored", CAL_PATH);
        memset(w, 0, sizeof(*w));
        return;
    }
    f->rms_nm = get_num(o, "rms_nm", 0);
    f->nm_per_px = get_num(o, "nm_per_px", f->c[1] / f->xs);
    f->fwhm_nm = get_num(o, "fwhm_nm", 0);
    f->hg_lines = (int)get_num(o, "hg_lines", 0);
    // Matched lines: [column, nm, residual, weight, name].
    const cJSON *lines = cJSON_GetObjectItemCaseSensitive(o, "lines"), *e;
    cJSON_ArrayForEach(e, lines) {
        if (f->nlines >= CM_WL_MAX_LINES || !cJSON_IsArray(e) || cJSON_GetArraySize(e) < 5) {
            break;
        }
        cm_wl_line_t *l = &f->lines[f->nlines++];
        l->x = (float)cJSON_GetNumberValue(cJSON_GetArrayItem(e, 0));
        l->nm = (float)cJSON_GetNumberValue(cJSON_GetArrayItem(e, 1));
        l->resid_nm = (float)cJSON_GetNumberValue(cJSON_GetArrayItem(e, 2));
        l->weight = (float)cJSON_GetNumberValue(cJSON_GetArrayItem(e, 3));
        const char *nm = cJSON_GetStringValue(cJSON_GetArrayItem(e, 4));
        strlcpy(l->name, nm ? nm : "", sizeof(l->name));
    }
    w->smile_applied = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(o, "smile_applied"));
    int a, b, c, d;
    if (get_pair(o, "columns", &a, &b) && get_pair(o, "rows", &c, &d)) {
        w->x0 = a;
        w->x1 = b;
        w->y0 = c;
        w->y1 = d;
    }
    if (get_pair(o, "frames", &a, &b)) {
        w->frames_used = a;
        w->frames = b;
    }
    w->angle_deg = get_num(o, "angle", 0);
    w->exposure_us = get_num(o, "exposure_us", 0);
    get_str(o, "time", w->time, sizeof(w->time));
    w->valid = true;
}

// The Pi's wavelength list (one per column of its unpadded window, which starts 2 columns
// inside ours; convert_calibration.py now writes the first column too).
static void load_pi_wavelengths(const cJSON *root)
{
    const cJSON *arr = cJSON_GetObjectItemCaseSensitive(root, "wavelengths_nm");
    int n = cJSON_IsArray(arr) ? cJSON_GetArraySize(arr) : 0;
    if (n < 2) {
        return;
    }
    double first = cJSON_GetNumberValue(cJSON_GetArrayItem(arr, 0));
    double last = cJSON_GetNumberValue(cJSON_GetArrayItem(arr, n - 1));
    if (isnan(first) || isnan(last) || first == last) {
        return;
    }
    s_cal.pi_wl_n = n;
    s_cal.pi_wl_nm0 = first;
    s_cal.pi_wl_step = (last - first) / (n - 1);
    s_cal.pi_wl_x0 = get_num(root, "wavelengths_first_column", s_cal.win_x0 + 2);
}

esp_err_t calibration_load(void)
{
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
    }
    set_defaults();
    size_t len = 0;
    char *text = read_file(CAL_PATH, &len);
    if (!text) {
        ESP_LOGW(TAG, "no %s, using the Kconfig window and band", CAL_PATH);
        return ESP_ERR_NOT_FOUND;
    }
    cJSON *root = cJSON_ParseWithLength(text, len);
    free(text);
    if (!root) {
        ESP_LOGE(TAG, "%s is not valid JSON, using defaults", CAL_PATH);
        return ESP_ERR_INVALID_ARG;
    }
    int a, b, c, d;
    const cJSON *win = cJSON_GetObjectItemCaseSensitive(root, "window");
    if (get_pair(win, "ul", &a, &b) && get_pair(win, "lr", &c, &d) && a >= 0 && b >= 0 && c > a && d > b) {
        s_cal.win_x0 = a & ~1;
        s_cal.win_y0 = b & ~1;
        s_cal.win_x1 = (c + 1) & ~1;
        s_cal.win_y1 = (d + 1) & ~1;
    }
    if (get_pair(root, "scan_band", &a, &b) && b > a) {
        s_cal.band_top = a;
        s_cal.band_bottom = b;
    }
    const cJSON *target = cJSON_GetObjectItemCaseSensitive(root, "target");
    if (get_pair(target, "center", &a, &b)) {
        s_cal.target_x = a;
        s_cal.target_y = b;
        const cJSON *r = cJSON_GetObjectItemCaseSensitive(target, "radius");
        s_cal.target_r = cJSON_IsNumber(r) ? (int)r->valuedouble : 4;
    }
    if (get_pair(root, "webcam_offset", &a, &b)) {
        s_cal.offset_x = a;
        s_cal.offset_y = b;
    }
    const cJSON *src = cJSON_GetObjectItemCaseSensitive(root, "source");
    if (cJSON_IsString(src)) {
        strlcpy(s_cal.source, src->valuestring, sizeof(s_cal.source));
    }
    const cJSON *o = cJSON_GetObjectItemCaseSensitive(root, "registration");
    if (cJSON_IsObject(o)) {
        load_registration(o);
    }
    o = cJSON_GetObjectItemCaseSensitive(root, "slit");
    if (cJSON_IsObject(o)) {
        s_cal.slit.x = get_num(o, "x", s_cal.slit.x);
        s_cal.slit.cy = get_num(o, "cy", s_cal.slit.cy);
        s_cal.slit.dxdy = get_num(o, "dxdy", 0);
        s_cal.slit.contrast = get_num(o, "contrast", 0);
        s_cal.slit.measured = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(o, "measured"));
        get_str(o, "time", s_cal.slit.time, sizeof(s_cal.slit.time));
    }
    o = cJSON_GetObjectItemCaseSensitive(root, "smile");
    if (cJSON_IsObject(o)) {
        load_smile(o);
    }
    o = cJSON_GetObjectItemCaseSensitive(root, "wavelength");
    if (cJSON_IsObject(o)) {
        load_wavelength(o);
    }
    load_pi_wavelengths(root);
    s_cal.loaded = true;
    s_json = root;
    ESP_LOGI(TAG, "loaded %s: window %u,%u-%u,%u band %d-%d target %d,%d offset %d,%d, registration %s, smile %s",
             CAL_PATH, s_cal.win_x0, s_cal.win_y0, s_cal.win_x1, s_cal.win_y1, s_cal.band_top, s_cal.band_bottom,
             s_cal.target_x, s_cal.target_y, s_cal.offset_x, s_cal.offset_y, s_cal.reg.valid ? "yes" : "no",
             s_cal.smile.valid ? "yes" : "no", s_cal.wl.valid ? "yes" : "no");
    return ESP_OK;
}

const calibration_t *calibration_get(void)
{
    return &s_cal;
}

// Writes s_json to the card. A temporary file first, so a power cut cannot leave a
// half-written calibration. Call with s_lock held.
static esp_err_t save_locked(void)
{
    char *text = cJSON_Print(s_json);
    esp_err_t err = ESP_FAIL;
    if (text) {
        FILE *f = fopen(CAL_PATH ".tmp", "wb");
        if (f) {
            size_t n = strlen(text);
            bool ok = fwrite(text, 1, n, f) == n;
            ok = (fclose(f) == 0) && ok;
            if (ok) {
                remove(CAL_PATH);
                err = rename(CAL_PATH ".tmp", CAL_PATH) == 0 ? ESP_OK : ESP_FAIL;
            }
        }
        cJSON_free(text);
    }
    if (err == ESP_OK) {
        s_cal.loaded = true;
    }
    return err;
}

// Starts a new calibration.json when the card had none.
static void ensure_json_locked(void)
{
    if (!s_json) {
        s_json = cJSON_CreateObject();
        cJSON_AddStringToObject(s_json, "source", "esp32");
        cJSON_AddNumberToObject(s_json, "version", 1);
        strlcpy(s_cal.source, "esp32", sizeof(s_cal.source));
    }
}

static void put_item_locked(const char *key, cJSON *item)
{
    ensure_json_locked();
    if (cJSON_GetObjectItemCaseSensitive(s_json, key)) {
        cJSON_ReplaceItemInObjectCaseSensitive(s_json, key, item);
    } else {
        cJSON_AddItemToObject(s_json, key, item);
    }
}

static cJSON *doubles(const double *v, int n)
{
    return cJSON_CreateDoubleArray(v, n);
}

esp_err_t calibration_set_offset_at(int col, int row)
{
    if (!s_cal.loaded || s_cal.target_x < 0) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cal.offset_x = col - s_cal.target_x;
    s_cal.offset_y = row - s_cal.target_y;
    put_item_locked("webcam_offset", cJSON_CreateIntArray((const int[]){s_cal.offset_x, s_cal.offset_y}, 2));
    esp_err_t err = save_locked();
    xSemaphoreGive(s_lock);
    ESP_LOGI(TAG, "webcam offset set to %d,%d (%s)", s_cal.offset_x, s_cal.offset_y, esp_err_to_name(err));
    return err;
}

esp_err_t calibration_save_registration(const cal_registration_t *r)
{
    const cm_warp_t *w = &r->warp;
    int nb = w->degree >= 2 ? 6 : 3;
    cJSON *o = cJSON_CreateObject();
    cJSON_AddStringToObject(o, "about", "picam raw (x,y) -> webcam (col,row): sum coeff[k]*phi_k(xn,yn), "
                                        "xn=(x-cx)/norm, yn=(y-cy)/norm, phi=1,xn,yn,xn^2,xn*yn,yn^2");
    cJSON_AddNumberToObject(o, "degree", w->degree);
    cJSON_AddNumberToObject(o, "cx", w->cx);
    cJSON_AddNumberToObject(o, "cy", w->cy);
    cJSON_AddNumberToObject(o, "norm", w->norm);
    cJSON_AddItemToObject(o, "col", doubles(w->col, nb));
    cJSON_AddItemToObject(o, "row", doubles(w->row, nb));
    cJSON_AddItemToObject(o, "webcam_size", cJSON_CreateIntArray((const int[]){r->webcam_w, r->webcam_h}, 2));
    cJSON_AddItemToObject(o, "picam_size", cJSON_CreateIntArray((const int[]){CAL_RAW_W, CAL_RAW_H}, 2));
    cJSON_AddNumberToObject(o, "ncc", r->ncc);
    cJSON_AddNumberToObject(o, "overlap", r->overlap);
    cJSON_AddNumberToObject(o, "scale", r->scale);
    cJSON_AddNumberToObject(o, "rotation_deg", r->rotation_deg);
    cJSON_AddBoolToObject(o, "mirrored", r->mirrored);
    cJSON_AddNumberToObject(o, "exposure_us", r->exposure_us);
    cJSON_AddStringToObject(o, "time", r->time);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cal.reg = *r;
    s_cal.reg.valid = true;
    put_item_locked("registration", o);
    esp_err_t err = save_locked();
    xSemaphoreGive(s_lock);
    return err;
}

static cJSON *slit_json(const cal_slit_t *s)
{
    cJSON *o = cJSON_CreateObject();
    cJSON_AddStringToObject(o, "about", "slit raw column = x + dxdy*(y-cy) with the grating out");
    cJSON_AddNumberToObject(o, "x", s->x);
    cJSON_AddNumberToObject(o, "cy", s->cy);
    cJSON_AddNumberToObject(o, "dxdy", s->dxdy);
    cJSON_AddBoolToObject(o, "measured", s->measured);
    cJSON_AddNumberToObject(o, "contrast", s->contrast);
    cJSON_AddStringToObject(o, "time", s->time);
    return o;
}

esp_err_t calibration_save_slit(const cal_slit_t *s)
{
    cJSON *o = slit_json(s);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cal.slit = *s;
    put_item_locked("slit", o);
    esp_err_t err = save_locked();
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t calibration_save_smile(const cal_smile_t *s)
{
    const cm_smile_t *f = &s->fit;
    cJSON *o = cJSON_CreateObject();
    cJSON_AddStringToObject(o, "about", "spectrum of raw row y sits shift(y) pixels right of row y_ref: "
                                        "shift = sum coeffs[k]*((y-yc)/ys)^k");
    cJSON_AddNumberToObject(o, "degree", f->degree);
    cJSON_AddNumberToObject(o, "yc", f->yc);
    cJSON_AddNumberToObject(o, "ys", f->ys);
    cJSON_AddItemToObject(o, "coeffs", doubles(f->c, f->degree + 1));
    cJSON_AddNumberToObject(o, "y_ref", f->y_ref);
    cJSON_AddNumberToObject(o, "rms_px", f->rms_px);
    cJSON_AddNumberToObject(o, "max_abs_px", f->max_abs_px);
    cJSON_AddItemToObject(o, "columns", cJSON_CreateIntArray((const int[]){s->x0, s->x1}, 2));
    cJSON_AddItemToObject(o, "rows", cJSON_CreateIntArray((const int[]){s->y0, s->y1}, 2));
    cJSON_AddNumberToObject(o, "exposure_us", s->exposure_us);
    cJSON_AddStringToObject(o, "time", s->time);
    // Measured block shifts, for checking the fit: [row, shift px, weight (0 = rejected)].
    cJSON *pts = cJSON_CreateArray();
    for (int b = 0; b < f->nblocks; b++) {
        cJSON *p = cJSON_CreateArray();
        cJSON_AddItemToArray(p, cJSON_CreateNumber(roundf(f->block_y[b] * 10) / 10));
        cJSON_AddItemToArray(p, cJSON_CreateNumber(roundf(f->block_shift[b] * 1000) / 1000));
        cJSON_AddItemToArray(p, cJSON_CreateNumber(roundf(f->block_weight[b] * 100) / 100));
        cJSON_AddItemToArray(pts, p);
    }
    cJSON_AddItemToObject(o, "blocks", pts);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cal.smile = *s;
    s_cal.smile.valid = true;
    put_item_locked("smile", o);
    esp_err_t err = save_locked();
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t calibration_save_wavelength(const cal_wavelength_t *w)
{
    const cm_wl_t *f = &w->fit;
    cJSON *o = cJSON_CreateObject();
    cJSON_AddStringToObject(o, "about", "wavelength (nm) of raw column x, on rows with the smile taken out: "
                                        "sum coeffs[k]*((x-xc)/xs)^k");
    cJSON_AddNumberToObject(o, "degree", f->degree);
    cJSON_AddNumberToObject(o, "xc", f->xc);
    cJSON_AddNumberToObject(o, "xs", f->xs);
    cJSON_AddItemToObject(o, "coeffs", doubles(f->c, f->degree + 1));
    cJSON_AddNumberToObject(o, "rms_nm", roundf(f->rms_nm * 1000) / 1000);
    cJSON_AddNumberToObject(o, "nm_per_px", roundf(f->nm_per_px * 1e5) / 1e5);
    cJSON_AddNumberToObject(o, "fwhm_nm", roundf(f->fwhm_nm * 100) / 100);
    cJSON_AddNumberToObject(o, "hg_lines", f->hg_lines);
    cJSON_AddBoolToObject(o, "smile_applied", w->smile_applied);
    cJSON_AddItemToObject(o, "columns", cJSON_CreateIntArray((const int[]){w->x0, w->x1}, 2));
    cJSON_AddItemToObject(o, "rows", cJSON_CreateIntArray((const int[]){w->y0, w->y1}, 2));
    cJSON_AddItemToObject(o, "frames", cJSON_CreateIntArray((const int[]){w->frames_used, w->frames}, 2));
    cJSON_AddNumberToObject(o, "angle", w->angle_deg);
    cJSON_AddNumberToObject(o, "exposure_us", w->exposure_us);
    cJSON_AddStringToObject(o, "time", w->time);
    // Wavelength at the first and last column of the scan window, for a quick look.
    const double ends[2] = {cm_wl_nm(f, s_cal.win_x0), cm_wl_nm(f, s_cal.win_x1 - 1)};
    cJSON *we = cJSON_CreateArray();
    for (int k = 0; k < 2; k++) {
        cJSON_AddItemToArray(we, cJSON_CreateNumber(round(ends[k] * 100) / 100));
    }
    cJSON_AddItemToObject(o, "window_nm", we);
    // Matched lines: [column, nm, residual nm, weight (0 = rejected), name].
    cJSON *ls = cJSON_CreateArray();
    for (int i = 0; i < f->nlines; i++) {
        const cm_wl_line_t *l = &f->lines[i];
        cJSON *e = cJSON_CreateArray();
        cJSON_AddItemToArray(e, cJSON_CreateNumber(roundf(l->x * 1000) / 1000));
        cJSON_AddItemToArray(e, cJSON_CreateNumber(roundf(l->nm * 1000) / 1000));
        cJSON_AddItemToArray(e, cJSON_CreateNumber(roundf(l->resid_nm * 1000) / 1000));
        cJSON_AddItemToArray(e, cJSON_CreateNumber(roundf(l->weight * 100) / 100));
        cJSON_AddItemToArray(e, cJSON_CreateString(l->name));
        cJSON_AddItemToArray(ls, e);
    }
    cJSON_AddItemToObject(o, "lines", ls);
    // Every emission peak found: [column, height, fwhm px, matched line index or -1].
    cJSON *ps = cJSON_CreateArray();
    for (int i = 0; i < f->npeaks; i++) {
        const cm_wl_peak_t *p = &f->peaks[i];
        cJSON *e = cJSON_CreateArray();
        cJSON_AddItemToArray(e, cJSON_CreateNumber(roundf(p->x * 1000) / 1000));
        cJSON_AddItemToArray(e, cJSON_CreateNumber(roundf(p->height)));
        cJSON_AddItemToArray(e, cJSON_CreateNumber(roundf(p->fwhm_px * 100) / 100));
        cJSON_AddItemToArray(e, cJSON_CreateNumber(p->line));
        cJSON_AddItemToArray(ps, e);
    }
    cJSON_AddItemToObject(o, "peaks", ps);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cal.wl = *w;
    s_cal.wl.valid = true;
    put_item_locked("wavelength", o);
    esp_err_t err = save_locked();
    xSemaphoreGive(s_lock);
    return err;
}

void calibration_wavelength_prior(double *x0, double *nm0, double *nm_per_px)
{
    if (s_cal.wl.valid) {
        *x0 = s_cal.wl.fit.xc;
        *nm0 = s_cal.wl.fit.c[0];
        *nm_per_px = s_cal.wl.fit.c[1] / s_cal.wl.fit.xs;
    } else if (s_cal.pi_wl_n >= 2) {
        *x0 = s_cal.pi_wl_x0;
        *nm0 = s_cal.pi_wl_nm0;
        *nm_per_px = s_cal.pi_wl_step;
    } else {
        // pi2web_calibration2.pkl: 401.08 nm at column 468, 1.1135 nm per column.
        *x0 = 468;
        *nm0 = 401.08;
        *nm_per_px = 1.1135;
    }
}

esp_err_t calibration_clear(const char *what)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    esp_err_t err = ESP_OK;
    if (strcmp(what, "registration") == 0) {
        memset(&s_cal.reg, 0, sizeof(s_cal.reg));
    } else if (strcmp(what, "smile") == 0) {
        memset(&s_cal.smile, 0, sizeof(s_cal.smile));
    } else if (strcmp(what, "slit") == 0) {
        slit_default(&s_cal.slit);
    } else if (strcmp(what, "wavelength") == 0) {
        memset(&s_cal.wl, 0, sizeof(s_cal.wl));
    } else {
        err = ESP_ERR_INVALID_ARG;
    }
    if (err == ESP_OK && s_json) {
        cJSON_DeleteItemFromObjectCaseSensitive(s_json, what);
        err = save_locked();
    }
    xSemaphoreGive(s_lock);
    return err;
}

double calibration_slit_x(double y)
{
    return s_cal.slit.x + s_cal.slit.dxdy * (y - s_cal.slit.cy);
}

bool calibration_webcam_point(double y, double *col, double *row)
{
    if (!s_cal.reg.valid) {
        return false;
    }
    cm_warp_apply(&s_cal.reg.warp, calibration_slit_x(y), y, col, row);
    return true;
}
