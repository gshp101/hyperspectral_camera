#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_timer.h"
#include "usb/usb_host.h"
#include "sdkconfig.h"
#include "usb_diag.h"

static const char *TAG = "usb_diag";

#define EVENTS 16
#define EVENT_LEN 112

static struct {
    SemaphoreHandle_t lock;
    char ev[EVENTS][EVENT_LEN];
    int next, count;
    usb_host_client_handle_t client;
} s;

void usb_diag_note(const char *fmt, ...)
{
    char msg[EVENT_LEN - 12];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);
    ESP_LOGI(TAG, "%s", msg);
    if (!s.lock) {
        return;
    }
    xSemaphoreTake(s.lock, portMAX_DELAY);
    snprintf(s.ev[s.next], EVENT_LEN, "%7.1fs %s", esp_timer_get_time() / 1e6, msg);
    s.next = (s.next + 1) % EVENTS;
    if (s.count < EVENTS) {
        s.count++;
    }
    xSemaphoreGive(s.lock);
}

size_t usb_diag_events_json(char *out, size_t len)
{
    size_t o = 0;
    o += snprintf(out + o, len - o, "[");
    if (s.lock) {
        xSemaphoreTake(s.lock, portMAX_DELAY);
        for (int i = 0; i < s.count && o + EVENT_LEN * 2 + 4 < len; i++) {
            const char *e = s.ev[(s.next - s.count + i + EVENTS) % EVENTS];
            o += snprintf(out + o, len - o, "%s\"", i ? "," : "");
            for (; *e && o + 3 < len; e++) {
                if (*e == '"' || *e == '\\') {
                    out[o++] = '\\';
                }
                out[o++] = (*e >= 0x20 && *e < 0x7f) ? *e : '?';
            }
            out[o++] = '"';
        }
        xSemaphoreGive(s.lock);
    }
    o += snprintf(out + o, len - o, "]");
    return o;
}

static const char *speed_name(usb_speed_t sp)
{
    return sp == USB_SPEED_HIGH ? "high speed" : sp == USB_SPEED_FULL ? "full speed" : "low speed";
}

static const char *class_name(uint8_t c)
{
    switch (c) {
    case 0x01: return "audio";
    case 0x02: return "CDC";
    case 0x03: return "HID";
    case 0x08: return "mass storage";
    case 0x09: return "hub";
    case 0x0e: return "video";
    case 0xef: return "misc";
    case 0xff: return "vendor";
    default: return "other";
    }
}

// Copies an ASCII version of a USB string descriptor.
static void str_desc(const usb_str_desc_t *d, char *out, size_t len)
{
    size_t o = 0;
    if (d) {
        int n = (d->bLength - 2) / 2;
        for (int i = 0; i < n && o + 1 < len; i++) {
            uint16_t c = d->wData[i];
            out[o++] = (c >= 0x20 && c < 0x7f) ? (char)c : '?';
        }
    }
    out[o] = 0;
}

static void describe(uint8_t addr)
{
    usb_device_handle_t dev;
    esp_err_t err = usb_host_device_open(s.client, addr, &dev);
    if (err != ESP_OK) {
        usb_diag_note("device at address %u: could not open (%s)", addr, esp_err_to_name(err));
        return;
    }
    usb_device_info_t info;
    const usb_device_desc_t *dd = NULL;
    const usb_config_desc_t *cd = NULL;
    usb_host_device_info(dev, &info);
    usb_host_get_device_descriptor(dev, &dd);
    usb_host_get_active_config_descriptor(dev, &cd);
    char prod[40];
    str_desc(info.str_desc_product, prod, sizeof(prod));

    // Interface classes, to tell a webcam (video, 0x0e) from anything else.
    bool video = false;
    char classes[48] = "";
    size_t o = 0;
    if (cd) {
        int offset = 0;
        const usb_standard_desc_t *d = (const usb_standard_desc_t *)cd;
        while ((d = usb_parse_next_descriptor_of_type(d, cd->wTotalLength, USB_B_DESCRIPTOR_TYPE_INTERFACE,
                                                       &offset)) != NULL) {
            const usb_intf_desc_t *intf = (const usb_intf_desc_t *)d;
            if (intf->bAlternateSetting != 0) {
                continue;
            }
            video |= intf->bInterfaceClass == 0x0e;
            if (o + 16 < sizeof(classes) && !strstr(classes, class_name(intf->bInterfaceClass))) {
                o += snprintf(classes + o, sizeof(classes) - o, "%s%s", o ? "+" : "", class_name(intf->bInterfaceClass));
            }
        }
    }
    bool hub = dd && dd->bDeviceClass == 0x09;
    usb_diag_note("device addr %u %04x:%04x \"%s\", %s, %s%s, %s", addr, dd ? dd->idVendor : 0,
                  dd ? dd->idProduct : 0, prod, speed_name(info.speed), info.parent.dev_hdl ? "behind a hub, " : "",
                  classes[0] ? classes : "no interfaces",
                  hub ? "a USB hub (the board's own, if 1a86:xxxx); a webcam plugged into it should show up next"
                      : video ? "a webcam" : "not a webcam");
    usb_host_device_close(s.client, dev);
}

void usb_diag_describe_all(void)
{
    if (!s.client) {
        return;
    }
    uint8_t addrs[16];
    int n = 0;
    if (usb_host_device_addr_list_fill(sizeof(addrs), addrs, &n) != ESP_OK) {
        return;
    }
    for (int i = 0; i < n; i++) {
        describe(addrs[i]);
    }
}

static void client_cb(const usb_host_client_event_msg_t *msg, void *arg)
{
    if (msg->event == USB_HOST_CLIENT_EVENT_NEW_DEV) {
        // Hubs never come through here (the hub driver keeps them), see usb_diag_describe_all().
        usb_diag_note("new device at address %u", msg->new_dev.address);
    } else if (msg->event == USB_HOST_CLIENT_EVENT_DEV_GONE) {
        usb_diag_note("device unplugged");
    }
}

static void client_task(void *arg)
{
    int quiet = 0;
    while (true) {
        usb_host_client_handle_events(s.client, pdMS_TO_TICKS(1000));
        // While nothing is attached, say so every 30 s so a long log still shows it.
        usb_host_lib_info_t li;
        if (usb_host_lib_info(&li) == ESP_OK && li.num_devices == 0) {
            if (++quiet % 30 == 0) {
                usb_diag_note("still no USB device after %d s: nothing has connected on the USB-A ports", quiet);
            }
        } else {
            quiet = 0;
        }
    }
}

esp_err_t usb_diag_start(void)
{
    s.lock = xSemaphoreCreateMutex();
#if CONFIG_HSI_USB_VERBOSE_LOG
    // The USB host stack's own debug messages: port connect/reset, enumeration steps, hub.
    const char *tags[] = {"USBH", "HUB", "ENUM", "EXT_HUB", "EXT_PORT", "USB HOST", "HCD DWC", "uvc", "uvc-control"};
    for (size_t i = 0; i < sizeof(tags) / sizeof(tags[0]); i++) {
        esp_log_level_set(tags[i], ESP_LOG_DEBUG);
    }
#endif
    usb_diag_note("USB host started on the high-speed port, hub support %s",
#if CONFIG_USB_HOST_HUBS_SUPPORTED
                  "on"
#else
                  "OFF (delete sdkconfig and rebuild to pick up sdkconfig.defaults)"
#endif
    );
    const usb_host_client_config_t cfg = {
        .is_synchronous = false,
        .max_num_event_msg = 8,
        .async = {.client_event_callback = client_cb, .callback_arg = NULL},
    };
    ESP_RETURN_ON_ERROR(usb_host_client_register(&cfg, &s.client), TAG, "client");
    xTaskCreate(client_task, "usb_diag", 4096, NULL, 5, NULL);
    return ESP_OK;
}
