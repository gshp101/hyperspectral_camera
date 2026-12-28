#include "calibration.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "cJSON.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "sdkconfig.h"
#include "hsi_camera.h"
#include "storage.h"

static const char *TAG = "calibration";
#define CAL_PATH STORAGE_DIR "/calibration.json"
#define CAL_MAX_BYTES (64 * 1024)

static calibration_t s_cal;
static cJSON *s_json;   // the whole file, kept so a save keeps the fields we do not use
static SemaphoreHandle_t s_lock;

static cm_optics_t default_optics(void)
{
    return (cm_optics_t){
        .objective = CONFIG_HSI_OBJ_LENS_TENTHS_MM / 10.0,
        .collimator = CONFIG_HSI_COLL_LENS_TENTHS_MM / 10.0,
        .camera = CONFIG_HSI_CAM_LENS_TENTHS_MM / 10.0,
        .lines_per_mm = CONFIG_HSI_GRATING_LINES_PER_MM,
        .tilt_deg = CONFIG_HSI_GRATING_TILT_TENTHS / 10.0,
        .arm_deg = CONFIG_HSI_ARM_ANGLE_TENTHS / 10.0,
    };
}

static bool same(double a, double b)
{
    return fabs(a - b) < 0.005;
}

// The same optics as far as the registration goes (the grating is out).
static bool same_view(const cm_optics_t *a, const cm_optics_t *b)
{
    return same(a->objective, b->objective) && same(a->collimator, b->collimator) && same(a->camera, b->camera) &&
           same(a->arm_deg, b->arm_deg);
}

// The same from the slit to the camera, grating out: all that counts for the slit shot.
static bool same_bench(const cm_optics_t *a, const cm_optics_t *b)
{
    return same(a->collimator, b->collimator) && same(a->camera, b->camera) && same(a->arm_deg, b->arm_deg);
}

// The same with the grating in: all that counts for the smile and the wavelengths.
static bool same_spectrometer(const cm_optics_t *a, const cm_optics_t *b)
{
    return same_bench(a, b) && same(a->lines_per_mm, b->lines_per_mm) && same(a->tilt_deg, b->tilt_deg);
}

static bool same_optics(const cm_optics_t *a, const cm_optics_t *b)
{
    return same(a->objective, b->objective) && same_spectrometer(a, b);
}

// False for NaN too.
static bool in_range(double v, double lo, double hi)
{
    return v >= lo && v <= hi;
}

static bool optics_ok(const cm_optics_t *o)
{
    return in_range(o->objective, CAL_LENS_MIN_MM, CAL_LENS_MAX_MM) && in_range(o->collimator, CAL_LENS_MIN_MM, CAL_LENS_MAX_MM) &&
           in_range(o->camera, CAL_LENS_MIN_MM, CAL_LENS_MAX_MM) &&
           in_range(o->lines_per_mm, CAL_GRATING_MIN_LINES, CAL_GRATING_MAX_LINES) &&
           in_range(o->tilt_deg, 0, CAL_ANGLE_MAX_DEG) && in_range(o->arm_deg, 0, CAL_ANGLE_MAX_DEG) &&
           o->tilt_deg + o->arm_deg <= CAL_ANGLE_MAX_DEG;
}

static double pixel_mm(void)
{
    return hsi_sensor_pixel_um(hsi_camera_sensor_assumed()) / 1000.0;
}

static void slit_default(cal_slit_t *s)
{
    memset(s, 0, sizeof(*s));
    s->x = s_cal.raw_w / 2.0;
    s->cy = s_cal.raw_h / 2.0;
}

// A frame that raw coordinates can be in: a sensor's, as it reads out or turned on its side.
typedef struct {
    uint16_t w, h;
    float pixel_um;
} raw_frame_t;

static raw_frame_t sensor_frame(hsi_sensor_t sensor)
{
    raw_frame_t f;
    hsi_sensor_frame_size(sensor, &f.w, &f.h);
    f.pixel_um = hsi_sensor_pixel_um(sensor);
    return f;
}

// The frames captures return now.
static raw_frame_t current_frame(void)
{
    return (raw_frame_t){hsi_camera_width(), hsi_camera_height(), hsi_sensor_pixel_um(hsi_camera_sensor_assumed())};
}

// Moves a raw coordinate from another frame to the current one: same distance from the frame
// centre on the sensor surface (the optics stay put, so the spectrum lands in the same place).
static double map_coord(double v, const raw_frame_t *from, bool vertical)
{
    const raw_frame_t to = current_frame();
    double k = from->pixel_um / to.pixel_um;
    return vertical ? to.h / 2.0 + (v - from->h / 2.0) * k : to.w / 2.0 + (v - from->w / 2.0) * k;
}

// Sets the window from coordinates on the given frame, moved to the current one and kept inside
// it (even numbers).
static void set_window(int x0, int y0, int x1, int y1, const raw_frame_t *from)
{
    int a = (int)lround(map_coord(x0, from, false)), b = (int)lround(map_coord(y0, from, true));
    int c = (int)lround(map_coord(x1, from, false)), d = (int)lround(map_coord(y1, from, true));
    const raw_frame_t to = current_frame();
    const int w = c - a, h = d - b;
    s_cal.window_mapped = from->w != to.w || from->h != to.h || from->pixel_um != to.pixel_um;
    a = a < 0 ? 0 : a;
    b = b < 0 ? 0 : b;
    c = c > s_cal.raw_w ? s_cal.raw_w : c;
    d = d > s_cal.raw_h ? s_cal.raw_h : d;
    // Nothing sensible left, or most of it fell off a frame that is now the other way up: whole frame.
    if (c - a < 16 || d - b < 16 || c - a < w / 2 || d - b < h / 2) {
        a = b = 0;
        c = s_cal.raw_w;
        d = s_cal.raw_h;
    }
    s_cal.win_x0 = a & ~1;
    s_cal.win_y0 = b & ~1;
    s_cal.win_x1 = (c + 1) & ~1;
    s_cal.win_y1 = (d + 1) & ~1;
    if (s_cal.win_x1 > s_cal.raw_w) {
        s_cal.win_x1 = s_cal.raw_w & ~1;
    }
    if (s_cal.win_y1 > s_cal.raw_h) {
        s_cal.win_y1 = s_cal.raw_h & ~1;
    }
}

// Sensor a section of calibration.json was made with (no "sensor" key: the HQ camera, as
// everything written before the OV9281 was supported), and the camera orientation (no
// "orientation" key: the menuconfig default). Notes the section when it is ignored.
static bool section_matches(const cJSON *o, const char *what)
{
    const cJSON *v = cJSON_GetObjectItemCaseSensitive(o, "sensor");
    const char *name = cJSON_IsString(v) ? v->valuestring : "imx477";
    const cJSON *t = cJSON_GetObjectItemCaseSensitive(o, "orientation");
    int code = cm_orient_code(hsi_camera_default_orientation());
    code = cJSON_IsNumber(t) ? (int)t->valuedouble : code;
    const int now = cm_orient_code(s_cal.orientation.orient);
    if (strcmp(name, s_cal.sensor) == 0 && code == now) {
        return true;
    }
    ESP_LOGW(TAG, "%s in %s was taken with the %s in orientation %d, the camera is the %s in orientation %d: ignored, take it again",
             what, CAL_PATH, name, code, s_cal.sensor, now);
    size_t n = strlen(s_cal.ignored);
    snprintf(s_cal.ignored + n, sizeof(s_cal.ignored) - n, "%s%s", n ? " " : "", what);
    return false;
}

static void set_defaults(void)
{
    memset(&s_cal, 0, sizeof(s_cal));
    hsi_sensor_t sensor = hsi_camera_sensor_assumed();
    strlcpy(s_cal.sensor, hsi_sensor_name(sensor), sizeof(s_cal.sensor));
    s_cal.raw_w = hsi_camera_width();
    s_cal.raw_h = hsi_camera_height();
    s_cal.orientation.orient = hsi_camera_orientation();
    s_cal.optics = default_optics();
    // The Kconfig window is in HQ camera coordinates.
    const raw_frame_t hq = sensor_frame(HSI_SENSOR_IMX477);
    set_window(CONFIG_HSI_WINDOW_X0, CONFIG_HSI_WINDOW_Y0, CONFIG_HSI_WINDOW_X1, CONFIG_HSI_WINDOW_Y1, &hq);
    if (CONFIG_HSI_WINDOW_X1 == 0 && CONFIG_HSI_WINDOW_Y1 == 0) {
        s_cal.win_x0 = s_cal.win_y0 = s_cal.win_x1 = s_cal.win_y1 = 0;   // whole frames
        s_cal.window_mapped = false;
    }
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

// Optics from calibration.json; what is not given is the menuconfig value.
static cm_optics_t get_optics(const cJSON *v)
{
    cm_optics_t o = default_optics();
    const cm_optics_t def = o;
    o.objective = get_num(v, "objective_mm", o.objective);
    o.collimator = get_num(v, "collimator_mm", o.collimator);
    o.camera = get_num(v, "camera_mm", o.camera);
    o.lines_per_mm = get_num(v, "grating_lines_per_mm", o.lines_per_mm);
    o.tilt_deg = get_num(v, "grating_tilt_deg", o.tilt_deg);
    o.arm_deg = get_num(v, "arm_angle_deg", o.arm_deg);
    return optics_ok(&o) ? o : def;
}

// The optics a section was measured with (no "optics" key: the menuconfig ones).
static cm_optics_t section_optics(const cJSON *o)
{
    return get_optics(cJSON_GetObjectItemCaseSensitive(o, "optics"));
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
    w->cx = get_num(o, "cx", s_cal.raw_w / 2.0);
    w->cy = get_num(o, "cy", s_cal.raw_h / 2.0);
    w->norm = get_num(o, "norm", s_cal.raw_w / 2.0);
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
    // Files from before "matched" was kept: take the whole frame.
    double *m = r->matched;
    if (get_nums(o, "matched", m, 4) != 4 || m[2] <= m[0] || m[3] <= m[1]) {
        m[0] = m[1] = 0;
        m[2] = s_cal.raw_w;
        m[3] = s_cal.raw_h;
    }
    const cJSON *arm = cJSON_GetObjectItemCaseSensitive(o, "arm");
    if (get_nums(arm, "col", r->arm.col, 2) == 2 && get_nums(arm, "row", r->arm.row, 2) == 2) {
        r->arm.cy = get_num(arm, "cy", s_cal.raw_h / 2.0);
        r->arm.side = (int)get_num(arm, "side", 0);
    }
    const cJSON *at = cJSON_GetObjectItemCaseSensitive(o, "slit_at");
    double p[2];
    if (get_nums(at, "point", p, 2) == 2) {
        r->slit_at.how = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(at, "by_hand")) ? CAL_SLIT_HAND : CAL_SLIT_LAMP;
        r->slit_at.col = p[0];
        r->slit_at.row = p[1];
        get_str(at, "time", r->slit_at.time, sizeof(r->slit_at.time));
    }
    r->exposure_us = get_num(o, "exposure_us", 0);
    get_str(o, "time", r->time, sizeof(r->time));
    r->optics = section_optics(o);
    if (!same_view(&r->optics, &s_cal.optics)) {
        double scale = r->scale;
        if (cm_registration_relens(&r->warp, r->matched, &r->arm, &scale, s_cal.raw_w, s_cal.raw_h, r->webcam_w, r->webcam_h,
                                   pixel_mm(), &r->optics, &s_cal.optics) != 0) {
            ESP_LOGW(TAG, "registration in %s cannot be converted to the present optics, ignored", CAL_PATH);
            memset(r, 0, sizeof(*r));
            return;
        }
        r->scale = scale;
        r->adjusted = true;
    }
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
    s->optics = section_optics(o);
    if (!same_spectrometer(&s->optics, &s_cal.optics)) {
        cm_smile_relens(f, s_cal.raw_h, &s->optics, &s_cal.optics);
        s->adjusted = true;
    }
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
    w->optics = section_optics(o);
    if (!same_spectrometer(&w->optics, &s_cal.optics)) {
        if (cm_wl_relens(f, s_cal.raw_w, &w->optics, &s_cal.optics) != 0) {
            ESP_LOGW(TAG, "wavelength in %s cannot be converted to the present grating, ignored", CAL_PATH);
            memset(w, 0, sizeof(*w));
            return;
        }
        w->adjusted = true;
    }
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
    // The Pi's list is in HQ camera columns (convert_calibration.py); the window may have been moved.
    const cJSON *win = cJSON_GetObjectItemCaseSensitive(root, "window");
    const cJSON *ul = cJSON_GetObjectItemCaseSensitive(win, "ul");
    double first_col = cJSON_IsArray(ul) ? cJSON_GetNumberValue(cJSON_GetArrayItem(ul, 0)) + 2 : CONFIG_HSI_WINDOW_X0 + 2;
    if (isnan(first_col)) {
        first_col = CONFIG_HSI_WINDOW_X0 + 2;
    }
    first_col = get_num(root, "wavelengths_first_column", first_col);
    const raw_frame_t hq = sensor_frame(HSI_SENSOR_IMX477);
    double k = hq.pixel_um / hsi_sensor_pixel_um(hsi_camera_sensor_assumed());
    s_cal.pi_wl_x0 = map_coord(first_col, &hq, false);
    s_cal.pi_wl_step /= k;
}

// Gives the camera the orientation in the file (the menuconfig default without one).
static void apply_orientation(const cJSON *root)
{
    cal_orientation_t c = {.orient = hsi_camera_default_orientation()};
    const cJSON *o = cJSON_GetObjectItemCaseSensitive(root, "orientation");
    const cJSON *v = cJSON_GetObjectItemCaseSensitive(o, "sensor");
    // The sensor's own readout direction is part of it, so it only holds for that sensor.
    if (cJSON_IsObject(o) && cJSON_IsString(v) &&
        strcmp(v->valuestring, hsi_sensor_name(hsi_camera_sensor_assumed())) == 0) {
        int code = (int)get_num(o, "code", -1);
        if (code >= 0 && code <= 7) {
            c.measured = true;
            c.orient = cm_orient_from_code(code);
            c.tilt_deg = get_num(o, "tilt_deg", 0);
            get_str(o, "time", c.time, sizeof(c.time));
        }
    }
    if (hsi_camera_set_orientation(c.orient) != ESP_OK) {
        ESP_LOGE(TAG, "the camera did not take the orientation in %s", CAL_PATH);
        c = (cal_orientation_t){.orient = hsi_camera_orientation()};
    }
    set_defaults();   // in the frame size of this orientation
    s_cal.orientation = c;
}

static void apply_json(const cJSON *root);
static void apply_sections(const cJSON *root);

esp_err_t calibration_load(void)
{
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
    }
    set_defaults();
    size_t len = 0;
    char *text = read_file(CAL_PATH, &len);
    if (!text) {
        ESP_LOGW(TAG, "no %s, using the Kconfig window", CAL_PATH);
        return ESP_ERR_NOT_FOUND;
    }
    cJSON *root = cJSON_ParseWithLength(text, len);
    free(text);
    if (!root) {
        ESP_LOGE(TAG, "%s is not valid JSON, using defaults", CAL_PATH);
        return ESP_ERR_INVALID_ARG;
    }
    s_json = root;
    apply_json(root);
    ESP_LOGI(TAG, "loaded %s for the %s: window %u,%u-%u,%u%s target %d,%d offset %d,%d, registration %s, smile %s, "
             "wavelength %s",
             CAL_PATH, s_cal.sensor, s_cal.win_x0, s_cal.win_y0, s_cal.win_x1, s_cal.win_y1,
             s_cal.window_mapped ? " (moved from another frame)" : "",
             s_cal.target_x, s_cal.target_y, s_cal.offset_x, s_cal.offset_y, s_cal.reg.valid ? "yes" : "no",
             s_cal.smile.valid ? "yes" : "no", s_cal.wl.valid ? "yes" : "no");
    return ESP_OK;
}

// Works out s_cal from the whole file.
static void apply_json(const cJSON *root)
{
    apply_orientation(root);
    apply_sections(root);
}

// Everything but the orientation, on top of set_defaults.
static void apply_sections(const cJSON *root)
{
    int a, b, c, d;
    const cJSON *op = cJSON_GetObjectItemCaseSensitive(root, "optics");
    if (cJSON_IsObject(op)) {
        s_cal.optics = get_optics(op);
        get_str(op, "time", s_cal.optics_time, sizeof(s_cal.optics_time));
    }
    const cJSON *win = cJSON_GetObjectItemCaseSensitive(root, "window");
    if (get_pair(win, "ul", &a, &b) && get_pair(win, "lr", &c, &d) && a >= 0 && b >= 0 && c > a && d > b) {
        // "sensor" in the window object: the frame it is in (Pi files have none: the HQ camera).
        const cJSON *ws = cJSON_GetObjectItemCaseSensitive(win, "sensor");
        hsi_sensor_t from = cJSON_IsString(ws) ? hsi_sensor_from_name(ws->valuestring) : HSI_SENSOR_IMX477;
        raw_frame_t f = sensor_frame(from == HSI_SENSOR_NONE ? HSI_SENSOR_IMX477 : from);
        int fw, fh;
        if (get_pair(win, "frame", &fw, &fh) && fw > 0 && fh > 0) {
            f.w = fw;
            f.h = fh;
        }
        if (cJSON_IsString(ws)) {
            // Set on this scanner: with another camera lens the same wavelengths and slit heights
            // are further from or closer to the middle. (The Pi's window has no known lenses.)
            const cm_optics_t was = section_optics(win);
            if (!same(was.camera, s_cal.optics.camera)) {
                f.pixel_um *= s_cal.optics.camera / was.camera;
            }
        }
        set_window(a, b, c, d, &f);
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
    if (cJSON_IsObject(o) && section_matches(o, "registration")) {
        load_registration(o);
    }
    o = cJSON_GetObjectItemCaseSensitive(root, "slit");
    if (cJSON_IsObject(o) && section_matches(o, "slit")) {
        s_cal.slit.x = get_num(o, "x", s_cal.slit.x);
        s_cal.slit.cy = get_num(o, "cy", s_cal.slit.cy);
        s_cal.slit.dxdy = get_num(o, "dxdy", 0);
        s_cal.slit.contrast = get_num(o, "contrast", 0);
        s_cal.slit.measured = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(o, "measured"));
        get_str(o, "time", s_cal.slit.time, sizeof(s_cal.slit.time));
        s_cal.slit.optics = section_optics(o);
        if (!same_bench(&s_cal.slit.optics, &s_cal.optics)) {
            const double k = s_cal.optics.camera / s_cal.slit.optics.camera;
            const double cx = (s_cal.raw_w - 1) / 2.0, cy = (s_cal.raw_h - 1) / 2.0;
            s_cal.slit.x = cx + (s_cal.slit.x - cx) * k;
            s_cal.slit.cy = cy + (s_cal.slit.cy - cy) * k;
            s_cal.slit.adjusted = true;
        }
    }
    o = cJSON_GetObjectItemCaseSensitive(root, "smile");
    if (cJSON_IsObject(o) && section_matches(o, "smile")) {
        load_smile(o);
    }
    o = cJSON_GetObjectItemCaseSensitive(root, "wavelength");
    if (cJSON_IsObject(o) && section_matches(o, "wavelength")) {
        load_wavelength(o);
    }
    load_pi_wavelengths(root);
    s_cal.loaded = true;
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

static cJSON *optics_json(const cm_optics_t *v)
{
    cJSON *o = cJSON_CreateObject();
    cJSON_AddNumberToObject(o, "objective_mm", v->objective);
    cJSON_AddNumberToObject(o, "collimator_mm", v->collimator);
    cJSON_AddNumberToObject(o, "camera_mm", v->camera);
    cJSON_AddNumberToObject(o, "grating_lines_per_mm", v->lines_per_mm);
    cJSON_AddNumberToObject(o, "grating_tilt_deg", v->tilt_deg);
    cJSON_AddNumberToObject(o, "arm_angle_deg", v->arm_deg);
    return o;
}

static void set_item(cJSON *o, const char *key, cJSON *item)
{
    if (cJSON_GetObjectItemCaseSensitive(o, key)) {
        cJSON_ReplaceItemInObjectCaseSensitive(o, key, item);
    } else {
        cJSON_AddItemToObject(o, key, item);
    }
}

static void put_item_locked(const char *key, cJSON *item)
{
    ensure_json_locked();
    set_item(s_json, key, item);
}

// Marks a section with what its raw coordinates depend on (see section_matches).
static void tag_section(cJSON *o)
{
    cJSON_AddStringToObject(o, "sensor", s_cal.sensor);
    cJSON_AddNumberToObject(o, "orientation", cm_orient_code(s_cal.orientation.orient));
    cJSON_AddItemToObject(o, "optics", optics_json(&s_cal.optics));
}

static cJSON *doubles(const double *v, int n)
{
    return cJSON_CreateDoubleArray(v, n);
}

static cJSON *arm_json(const cm_arm_line_t *l, double arm_deg)
{
    cJSON *a = cJSON_CreateObject();
    cJSON_AddStringToObject(a, "about", "angled telescope arm: slit at raw row y = webcam col[0]+col[1]*(y-cy), "
                                        "row[0]+row[1]*(y-cy)");
    cJSON_AddNumberToObject(a, "angle_deg", arm_deg);
    cJSON_AddNumberToObject(a, "side", l->side);
    cJSON_AddNumberToObject(a, "cy", l->cy);
    cJSON_AddItemToObject(a, "col", doubles(l->col, 2));
    cJSON_AddItemToObject(a, "row", doubles(l->row, 2));
    return a;
}

// The slit line of a registration that is as measured, worked out again for other optics.
static bool arm_again(const cal_registration_t *r, const cm_optics_t *o, cm_arm_line_t *arm)
{
    const double *m = r->matched;
    cm_reg_result_t *res = calloc(1, sizeof(*res));
    if (!res) {
        return false;
    }
    res->warp = r->warp;
    res->x0 = m[0];
    res->y0 = m[1];
    res->x1 = m[2];
    res->y1 = m[3];
    int rc = cm_arm_line(res, s_cal.raw_w, s_cal.raw_h, r->webcam_w, r->webcam_h, o->arm_deg,
                         o->camera / pixel_mm(), arm);
    free(res);
    return rc == 0;
}

esp_err_t calibration_save_optics(const cm_optics_t *v, bool relabel)
{
    if (!optics_ok(v)) {
        return ESP_ERR_INVALID_ARG;
    }
    const cm_optics_t old = s_cal.optics;
    cm_arm_line_t arm;
    const bool new_arm = relabel && s_cal.reg.valid && !s_cal.reg.adjusted &&
                         !(same(old.camera, v->camera) && same(old.arm_deg, v->arm_deg));
    if (new_arm && !arm_again(&s_cal.reg, v, &arm)) {
        return ESP_FAIL;
    }
    char ts[24];
    time_t now = time(NULL);
    strftime(ts, sizeof(ts), "%Y-%m-%dT%H:%M:%S", localtime(&now));
    cJSON *o = optics_json(v);
    cJSON_AddStringToObject(o, "about", "lenses and grating fitted now. Each section below says which it was measured with "
                                        "and is converted when it is loaded");
    cJSON_AddStringToObject(o, "time", ts);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    put_item_locked("optics", o);
    // Label every section measured here, so that it no longer hangs on the menuconfig values.
    static const char *const sections[] = {"window", "registration", "slit", "smile", "wavelength"};
    for (size_t i = 0; i < sizeof(sections) / sizeof(sections[0]); i++) {
        cJSON *s = cJSON_GetObjectItemCaseSensitive(s_json, sections[i]);
        if (!cJSON_IsObject(s) || (i == 0 && !cJSON_GetObjectItemCaseSensitive(s, "sensor"))) {
            continue;   // not there, or the Pi's window
        }
        const cm_optics_t was = section_optics(s);
        set_item(s, "optics", optics_json(relabel && same_optics(&was, &old) ? v : &was));
    }
    if (new_arm) {
        cJSON *s = cJSON_GetObjectItemCaseSensitive(s_json, "registration");
        cJSON_DeleteItemFromObjectCaseSensitive(s, "arm");
        if (arm.side) {
            cJSON_AddItemToObject(s, "arm", arm_json(&arm, v->arm_deg));
        }
    }
    esp_err_t err = save_locked();
    const cal_orientation_t orientation = s_cal.orientation;
    set_defaults();
    s_cal.orientation = orientation;
    apply_sections(s_json);
    xSemaphoreGive(s_lock);
    ESP_LOGI(TAG, "optics set to %g / %g / %g mm, grating %g/mm at %g deg, arm %g deg (%s)", v->objective, v->collimator,
             v->camera, v->lines_per_mm, v->tilt_deg, v->arm_deg, esp_err_to_name(err));
    return err;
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
    cJSON_AddItemToObject(o, "picam_size", cJSON_CreateIntArray((const int[]){s_cal.raw_w, s_cal.raw_h}, 2));
    cJSON_AddItemToObject(o, "matched", doubles(r->matched, 4));
    cJSON_AddNumberToObject(o, "ncc", r->ncc);
    cJSON_AddNumberToObject(o, "overlap", r->overlap);
    cJSON_AddNumberToObject(o, "scale", r->scale);
    cJSON_AddNumberToObject(o, "rotation_deg", r->rotation_deg);
    cJSON_AddBoolToObject(o, "mirrored", r->mirrored);
    if (r->arm.side) {
        cJSON_AddItemToObject(o, "arm", arm_json(&r->arm, s_cal.optics.arm_deg));
    }
    cJSON_AddNumberToObject(o, "exposure_us", r->exposure_us);
    cJSON_AddStringToObject(o, "time", r->time);
    tag_section(o);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cal.reg = *r;
    s_cal.reg.valid = true;
    s_cal.reg.optics = s_cal.optics;
    s_cal.reg.adjusted = false;
    put_item_locked("registration", o);
    esp_err_t err = save_locked();
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t calibration_save_slit_at(cal_slit_how_t how, double col, double row)
{
    const cal_registration_t *r = &s_cal.reg;
    if (!r->valid) {
        return ESP_ERR_INVALID_STATE;
    }
    cal_slit_at_t at = {.how = how};
    if (how != CAL_SLIT_CALCULATED) {
        if (!in_range(col, 0, r->webcam_w - 1) || !in_range(row, 0, r->webcam_h - 1)) {
            return ESP_ERR_INVALID_ARG;
        }
        at.col = col;
        at.row = row;
        time_t now = time(NULL);
        strftime(at.time, sizeof(at.time), "%Y-%m-%dT%H:%M:%S", localtime(&now));
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    cJSON *o = cJSON_GetObjectItemCaseSensitive(s_json, "registration");
    esp_err_t err = ESP_ERR_INVALID_STATE;
    if (cJSON_IsObject(o)) {
        cJSON_DeleteItemFromObjectCaseSensitive(o, "slit_at");
        if (how != CAL_SLIT_CALCULATED) {
            cJSON *a = cJSON_CreateObject();
            cJSON_AddStringToObject(a, "about", "webcam (col,row) that the slit was seen to be on; the slit line is moved "
                                                "sideways to go through it");
            cJSON_AddItemToObject(a, "point", doubles((const double[]){col, row}, 2));
            cJSON_AddBoolToObject(a, "by_hand", how == CAL_SLIT_HAND);
            cJSON_AddStringToObject(a, "time", at.time);
            cJSON_AddItemToObject(o, "slit_at", a);
        }
        s_cal.reg.slit_at = at;
        err = save_locked();
    }
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t calibration_save_window(int x0, int y0, int x1, int y1)
{
    if ((x0 | y0 | x1 | y1) & 1 || x0 < 0 || y0 < 0 || x1 <= x0 || y1 <= y0 || x1 > s_cal.raw_w || y1 > s_cal.raw_h) {
        return ESP_ERR_INVALID_ARG;
    }
    cJSON *o = cJSON_CreateObject();
    cJSON_AddItemToObject(o, "ul", cJSON_CreateIntArray((const int[]){x0, y0}, 2));
    cJSON_AddItemToObject(o, "lr", cJSON_CreateIntArray((const int[]){x1, y1}, 2));
    cJSON_AddItemToObject(o, "frame", cJSON_CreateIntArray((const int[]){s_cal.raw_w, s_cal.raw_h}, 2));
    tag_section(o);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cal.win_x0 = x0;
    s_cal.win_y0 = y0;
    s_cal.win_x1 = x1;
    s_cal.win_y1 = y1;
    s_cal.window_mapped = false;
    put_item_locked("window", o);
    esp_err_t err = save_locked();
    xSemaphoreGive(s_lock);
    return err;
}

esp_err_t calibration_save_orientation(const cal_orientation_t *c)
{
    int turns;
    bool mirrored;
    cm_orient_turns(c->orient, &turns, &mirrored);
    cJSON *o = cJSON_CreateObject();
    cJSON_AddStringToObject(o, "about", "how the sensor's own image is turned to stand upright on the webcam image: mirrored "
                                        "left-right first if so, then turned clockwise. code: 1 hflip + 2 vflip, then "
                                        "+ 4 rows and columns swapped");
    cJSON_AddNumberToObject(o, "code", cm_orient_code(c->orient));
    cJSON_AddNumberToObject(o, "turned_deg", 90 * turns);
    cJSON_AddBoolToObject(o, "mirrored", mirrored);
    cJSON_AddNumberToObject(o, "tilt_deg", roundf(c->tilt_deg * 100) / 100);
    cJSON_AddStringToObject(o, "time", c->time);
    cJSON_AddStringToObject(o, "sensor", s_cal.sensor);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    put_item_locked("orientation", o);
    esp_err_t err = save_locked();
    apply_json(s_json);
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
    tag_section(o);
    return o;
}

esp_err_t calibration_save_slit(const cal_slit_t *s)
{
    cJSON *o = slit_json(s);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cal.slit = *s;
    s_cal.slit.optics = s_cal.optics;
    s_cal.slit.adjusted = false;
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
    tag_section(o);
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
    s_cal.smile.optics = s_cal.optics;
    s_cal.smile.adjusted = false;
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
    tag_section(o);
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
    s_cal.wl.optics = s_cal.optics;
    s_cal.wl.adjusted = false;
    put_item_locked("wavelength", o);
    esp_err_t err = save_locked();
    xSemaphoreGive(s_lock);
    return err;
}

// True for the printed spectrograph, whose spectrum follows from the grating and the lenses. The
// registration saw whether the arm is angled. Before one, the arm angle that was set counts, unless the
// Pi's own wavelength list is there for the Pi's camera.
static bool design_known(void)
{
    if (s_cal.optics.arm_deg <= 0) {
        return false;
    }
    if (s_cal.reg.valid) {
        return s_cal.reg.arm.side != 0;
    }
    return s_cal.pi_wl_n < 2 || hsi_camera_sensor_assumed() != HSI_SENSOR_IMX477;
}

void calibration_expected(cal_expected_t *e)
{
    const cm_optics_t *l = &s_cal.optics;
    const double p = pixel_mm(), half = (s_cal.raw_w - 1) / 2.0 * p;
    e->nm_per_px = cm_grating_nm(l, p / 2) - cm_grating_nm(l, -p / 2);
    e->nm_mid = cm_grating_nm(l, 0);
    e->nm_lo = cm_grating_nm(l, -half);
    e->nm_hi = cm_grating_nm(l, half);
    e->field_deg = 2 * atan(s_cal.raw_h * p / 2 * l->collimator / l->camera / l->objective) * 180 / M_PI;
}

void calibration_wavelength_prior(double *x0, double *nm0, double *nm_per_px)
{
    if (s_cal.wl.valid) {
        *x0 = s_cal.wl.fit.xc;
        *nm0 = s_cal.wl.fit.c[0];
        *nm_per_px = s_cal.wl.fit.c[1] / s_cal.wl.fit.xs;
    } else if (design_known()) {
        cal_expected_t e;
        calibration_expected(&e);
        *x0 = (s_cal.raw_w - 1) / 2.0;
        *nm0 = cm_grating_nm(&s_cal.optics, 0);
        // Longer wavelengths are bent further, away from the side the slit is on.
        *nm_per_px = s_cal.reg.valid && s_cal.reg.arm.side > 0 ? -e.nm_per_px : e.nm_per_px;
    } else if (s_cal.pi_wl_n >= 2) {
        *x0 = s_cal.pi_wl_x0;
        *nm0 = s_cal.pi_wl_nm0;
        *nm_per_px = s_cal.pi_wl_step;
    } else {
        // pi2web_calibration2.pkl: 401.08 nm at HQ camera column 468, 1.1135 nm per column;
        // on another sensor the same place on the sensor surface.
        const raw_frame_t hq = sensor_frame(HSI_SENSOR_IMX477);
        *x0 = map_coord(468, &hq, false);
        *nm0 = 401.08;
        *nm_per_px = 1.1135 * hsi_sensor_pixel_um(hsi_camera_sensor_assumed()) / hsi_sensor_pixel_um(HSI_SENSOR_IMX477);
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
    } else if (strcmp(what, "orientation") != 0) {
        err = ESP_ERR_INVALID_ARG;
    }
    if (err == ESP_OK && s_json) {
        cJSON_DeleteItemFromObjectCaseSensitive(s_json, what);
        err = save_locked();
        if (strcmp(what, "orientation") == 0) {
            apply_json(s_json);
        }
    }
    xSemaphoreGive(s_lock);
    return err;
}

bool calibration_arm_angled(void)
{
    return s_cal.reg.valid && s_cal.reg.arm.side != 0;
}

double calibration_slit_x(double y)
{
    return s_cal.slit.x + s_cal.slit.dxdy * (y - s_cal.slit.cy);
}

// The slit line as calculated from the registration.
static void slit_line(double y, double *col, double *row)
{
    const cm_arm_line_t *a = &s_cal.reg.arm;
    if (a->side) {
        *col = a->col[0] + a->col[1] * (y - a->cy);
        *row = a->row[0] + a->row[1] * (y - a->cy);
        return;
    }
    cm_warp_apply(&s_cal.reg.warp, calibration_slit_x(y), y, col, row);
}

double calibration_slit_shift(void)
{
    const cal_slit_at_t *at = &s_cal.reg.slit_at;
    double c0, r0, c1, r1;
    if (!s_cal.reg.valid || at->how == CAL_SLIT_CALCULATED) {
        return 0;
    }
    slit_line(0, &c0, &r0);
    slit_line(s_cal.raw_h - 1, &c1, &r1);
    if (fabs(r1 - r0) < 1) {
        return 0;
    }
    return at->col - (c0 + (c1 - c0) * (at->row - r0) / (r1 - r0));
}

bool calibration_webcam_point(double y, double *col, double *row)
{
    if (!s_cal.reg.valid) {
        return false;
    }
    slit_line(y, col, row);
    *col += calibration_slit_shift();
    return true;
}

bool calibration_field_outline(int per_edge, double (*pts)[2])
{
    if (!s_cal.reg.valid) {
        return false;
    }
    cm_warp_outline(&s_cal.reg.warp, s_cal.raw_w, s_cal.raw_h, s_cal.reg.matched, per_edge, pts);
    return true;
}
