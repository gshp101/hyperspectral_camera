// Host-side OTA of the ESP32-C6's ESP-Hosted firmware: see c6_update.h.
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_app_format.h"   // image header (bootloader_support)
#include "esp_app_desc.h"
#include "esp_hosted.h"
#include "esp_hosted_ota.h"
#include "c6_update.h"

static const char *TAG = "c6_update";

// The C6 image, built by tools/build_c6_firmware.sh and embedded by main/CMakeLists.txt.
extern const uint8_t c6_fw_start[] asm("_binary_esp_hosted_c6_bin_start");
extern const uint8_t c6_fw_end[] asm("_binary_esp_hosted_c6_bin_end");

// Bytes per OTA write call. Older ESP-Hosted releases take 1400 at most.
#if defined(EH_HOST_CP_OTA_CHUNK_MAX)
#define CHUNK (EH_HOST_CP_OTA_CHUNK_MAX < 1400 ? EH_HOST_CP_OTA_CHUNK_MAX : 1400)
#else
#define CHUNK 1400
#endif

typedef enum { ST_IDLE, ST_RUNNING, ST_DONE, ST_FAILED } state_t;

static volatile state_t s_state = ST_IDLE;
static volatile size_t s_sent;
static char s_msg[96] = "";
static TaskHandle_t s_task;

static size_t image_size(void) { return c6_fw_end - c6_fw_start; }

// Checks the built-in image is an ESP32-C6 app and reads its version string (set to the
// ESP-Hosted version by the build script). Returns false if the image looks wrong.
static bool image_info(char *version, size_t len)
{
    const esp_image_header_t *h = (const esp_image_header_t *)c6_fw_start;
    snprintf(version, len, "?");
    if (image_size() < sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t) + sizeof(esp_app_desc_t)) {
        return false;
    }
    if (h->magic != ESP_IMAGE_HEADER_MAGIC || h->chip_id != ESP_CHIP_ID_ESP32C6) {
        return false;
    }
    const esp_app_desc_t *d = (const esp_app_desc_t *)(c6_fw_start + sizeof(esp_image_header_t) +
                                                      sizeof(esp_image_segment_header_t));
    if (d->magic_word != ESP_APP_DESC_MAGIC_WORD) {
        return false;
    }
    snprintf(version, len, "%.31s", d->version);
    return true;
}

// The C6's version, asked over RPC. Old C6 firmware does not answer (reported as 0.0.0).
static bool cp_version(uint32_t *major, uint32_t *minor, uint32_t *patch)
{
    esp_hosted_coprocessor_fwver_t v = {0};
    if (esp_hosted_get_coprocessor_fwversion(&v) != ESP_OK) {
        return false;
    }
    *major = v.major1;
    *minor = v.minor1;
    *patch = v.patch1;
    return true;
}

static void fail(const char *what, esp_err_t err)
{
    snprintf(s_msg, sizeof(s_msg), "%s failed: %s", what, esp_err_to_name(err));
    ESP_LOGE(TAG, "%s", s_msg);
    s_state = ST_FAILED;
}

static void update_task(void *arg)
{
    const size_t total = image_size();
    ESP_LOGW(TAG, "updating the C6 with the built-in image (%u bytes)", (unsigned)total);
    snprintf(s_msg, sizeof(s_msg), "erasing the Wi-Fi chip's update area");
    esp_err_t err = esp_hosted_slave_ota_begin();   // the C6 erases its spare slot first (can take ~10 s)
    if (err != ESP_OK) {
        fail("start", err);
        goto out;
    }
    snprintf(s_msg, sizeof(s_msg), "sending");
    for (s_sent = 0; s_sent < total;) {
        size_t n = total - s_sent < CHUNK ? total - s_sent : CHUNK;
        err = esp_hosted_slave_ota_write((uint8_t *)(c6_fw_start + s_sent), n);
        if (err != ESP_OK) {
            fail("send", err);
            esp_hosted_slave_ota_end();
            goto out;
        }
        s_sent += n;
        if ((s_sent / CHUNK) % 100 == 0) {
            ESP_LOGI(TAG, "sent %u of %u bytes", (unsigned)s_sent, (unsigned)total);
        }
    }
    err = esp_hosted_slave_ota_end();   // the C6 checks the image here
    if (err != ESP_OK) {
        fail("check", err);
        goto out;
    }
    // ESP-Hosted 2.6 and later want an explicit activate; older C6 firmware switches at
    // the end step and does not know this call, so a failure here is only logged.
    err = esp_hosted_slave_ota_activate();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "activate: %s (fine for old C6 firmware)", esp_err_to_name(err));
    }
    snprintf(s_msg, sizeof(s_msg), "done, restarting the board");
    s_state = ST_DONE;
    ESP_LOGW(TAG, "C6 update written; restarting so both chips start on the new version");
    // Give the C6 time to switch and boot (a reset during its first-boot check would make
    // it roll back) and the browser time to see "done". The P4 resets the C6 at start-up.
    vTaskDelay(pdMS_TO_TICKS(4000));
    esp_restart();
out:
    s_task = NULL;
    vTaskDelete(NULL);
}

static esp_err_t status_get(httpd_req_t *req)
{
    char img[32];
    bool img_ok = image_info(img, sizeof(img));
    uint32_t ma = 0, mi = 0, pa = 0;
    bool quiet = s_state == ST_IDLE || s_state == ST_FAILED;   // no RPCs during an update
    bool known = quiet && cp_version(&ma, &mi, &pa);
    char cp[24];
    if (known) {
        snprintf(cp, sizeof(cp), "%lu.%lu.%lu", (unsigned long)ma, (unsigned long)mi, (unsigned long)pa);
    } else {
        snprintf(cp, sizeof(cp), "%s", quiet ? "unknown" : "busy");
    }
    bool match = known && ma == ESP_HOSTED_VERSION_MAJOR_1 && mi == ESP_HOSTED_VERSION_MINOR_1;
    static const char *names[] = {"idle", "running", "done", "failed"};
    char body[384];
    snprintf(body, sizeof(body),
             "{\"host\":\"%d.%d.%d\",\"chip\":\"%s\",\"match\":%s,\"image\":\"%s\",\"image_ok\":%s,"
             "\"image_bytes\":%u,\"state\":\"%s\",\"sent\":%u,\"message\":\"%s\"}",
             ESP_HOSTED_VERSION_MAJOR_1, ESP_HOSTED_VERSION_MINOR_1, ESP_HOSTED_VERSION_PATCH_1, cp,
             match ? "true" : "false", img, img_ok ? "true" : "false", (unsigned)image_size(),
             names[s_state], (unsigned)s_sent, s_msg);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, body);
}

static esp_err_t update_post(httpd_req_t *req)
{
    char v[32];
    httpd_resp_set_type(req, "application/json");
    if (!image_info(v, sizeof(v))) {
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, "{\"error\":\"the built-in Wi-Fi chip image is not an ESP32-C6 app\"}");
    }
    if (s_task != NULL || s_state == ST_DONE) {
        httpd_resp_set_status(req, "409 Conflict");
        return httpd_resp_sendstr(req, "{\"error\":\"an update is already running\"}");
    }
    s_state = ST_RUNNING;
    s_sent = 0;
    s_msg[0] = 0;
    if (xTaskCreate(update_task, "c6_update", 6144, NULL, 5, &s_task) != pdPASS) {
        s_state = ST_FAILED;
        httpd_resp_set_status(req, "500 Internal Server Error");
        return httpd_resp_sendstr(req, "{\"error\":\"no memory for the update task\"}");
    }
    return httpd_resp_sendstr(req, "{\"ok\":true}");
}

esp_err_t c6_update_register(httpd_handle_t server)
{
    char v[32];
    if (image_info(v, sizeof(v))) {
        ESP_LOGI(TAG, "built-in Wi-Fi chip image: ESP-Hosted %s (%u bytes); host is %d.%d.%d", v,
                 (unsigned)image_size(), ESP_HOSTED_VERSION_MAJOR_1, ESP_HOSTED_VERSION_MINOR_1,
                 ESP_HOSTED_VERSION_PATCH_1);
    } else {
        ESP_LOGE(TAG, "built-in Wi-Fi chip image is not an ESP32-C6 app; updates disabled");
    }
    const httpd_uri_t uris[] = {
        {.uri = "/api/c6", .method = HTTP_GET, .handler = status_get},
        {.uri = "/api/c6/update", .method = HTTP_POST, .handler = update_post},
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        esp_err_t err = httpd_register_uri_handler(server, &uris[i]);
        if (err != ESP_OK) {
            return err;
        }
    }
    return ESP_OK;
}
