#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_netif_sntp.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "mdns.h"
#include "esp_wifi.h"     // provided by esp_wifi_remote on the P4, which has no radio of its own
#include "sdkconfig.h"
#include "net.h"

static const char *TAG = "net";

#define CONNECTED_BIT BIT0
#define FAILED_BIT    BIT1
#define MAX_RETRIES   5

static EventGroupHandle_t s_events;
static int s_retries;
static bool s_station;
static const char *s_mode = "starting";
static char s_ip[16] = "0.0.0.0";

typedef enum {
    LED_OFF,      // joined a network
    LED_BLINK,    // setting up or reconnecting
    LED_ON,       // running as a hub
} led_mode_t;

static volatile led_mode_t s_led = LED_BLINK;

#if CONFIG_HSI_WIFI_LED_GPIO >= 0
#define LED_BLINK_US 250000   // half a blink, so 2 blinks a second

static void led_write(bool on)
{
#ifndef CONFIG_HSI_WIFI_LED_ACTIVE_HIGH
    on = !on;
#endif
    gpio_set_level(CONFIG_HSI_WIFI_LED_GPIO, on);
}

// The only place that drives the pin after start-up, so a change of mode can't race a blink.
static void led_tick(void *arg)
{
    static bool phase;
    phase = !phase;
    led_write(s_led == LED_ON || (s_led == LED_BLINK && phase));
}
#endif

// Starts the status LED blinking. A missing LED never stops the scanner.
static void led_start(void)
{
#if CONFIG_HSI_WIFI_LED_GPIO >= 0
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << CONFIG_HSI_WIFI_LED_GPIO,
        .mode = GPIO_MODE_OUTPUT,
    };
    const esp_timer_create_args_t args = {.callback = led_tick, .name = "wifi_led"};
    esp_timer_handle_t timer;
    esp_err_t err = gpio_config(&io);
    if (err == ESP_OK) {
        led_write(true);
        err = esp_timer_create(&args, &timer);
    }
    if (err == ESP_OK) {
        err = esp_timer_start_periodic(timer, LED_BLINK_US);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "no Wi-Fi LED on GPIO%d (%s)", CONFIG_HSI_WIFI_LED_GPIO, esp_err_to_name(err));
    }
#endif
}

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_station) {
            s_led = LED_BLINK;   // lost the network we had joined
        }
        if (s_retries++ < MAX_RETRIES) {
            esp_wifi_connect();
        } else {
            xEventGroupSetBits(s_events, FAILED_BIT);
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *ev = data;
        snprintf(s_ip, sizeof(s_ip), IPSTR, IP2STR(&ev->ip_info.ip));
        s_retries = 0;
        if (s_station) {
            s_led = LED_OFF;     // back on it
        }
        xEventGroupSetBits(s_events, CONNECTED_BIT);
    }
}

static esp_err_t start_ap(void)
{
    esp_netif_t *netif = esp_netif_create_default_wifi_ap();
    wifi_config_t ap = {
        .ap = {
            .ssid = CONFIG_HSI_AP_SSID,
            .ssid_len = strlen(CONFIG_HSI_AP_SSID),
            .password = CONFIG_HSI_AP_PASSWORD,
            .channel = CONFIG_HSI_AP_CHANNEL,
            .max_connection = CONFIG_HSI_AP_MAX_CLIENTS,
            .authmode = strlen(CONFIG_HSI_AP_PASSWORD) >= 8 ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN,
        },
    };
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_AP), TAG, "AP mode");
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_AP, &ap), TAG, "AP config");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "AP start");
    // The interface comes up from an event after esp_wifi_start() returns. Wait for it, or
    // mDNS can start too early and not answer for the .local name on this network.
    for (int ms = 0; !esp_netif_is_netif_up(netif); ms += 20) {
        ESP_RETURN_ON_FALSE(ms < 10000, ESP_ERR_TIMEOUT, TAG, "access point did not come up");
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    strcpy(s_ip, "192.168.4.1");
    s_led = LED_ON;
    ESP_LOGI(TAG, "access point \"%s\" started, browse to http://%s/", CONFIG_HSI_AP_SSID, s_ip);
    return ESP_OK;
}

// Answers for "<hostname>.local" (Bonjour/mDNS). The hostname set on the network interface is
// only sent to the router with the DHCP request; .local names are answered by the device
// itself. The name is a convenience, so a failure here never stops the scanner.
static void start_mdns(void)
{
    esp_err_t err = mdns_init();
    if (err == ESP_OK) {
        err = mdns_hostname_set(CONFIG_HSI_HOSTNAME);
    }
    if (err == ESP_OK) {
        err = mdns_service_add("Hyperspectral scanner", "_http", "_tcp", CONFIG_HSI_HTTP_PORT, NULL, 0);
    }
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "also answering at http://%s.local/", CONFIG_HSI_HOSTNAME);
    } else {
        ESP_LOGW(TAG, "no %s.local name (%s), use the IP address", CONFIG_HSI_HOSTNAME, esp_err_to_name(err));
    }
}

// Reads the hub/station switch once at boot. Returns true for hub mode.
static bool hub_switch_on(void)
{
#if CONFIG_HSI_WIFI_MODE_GPIO >= 0
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << CONFIG_HSI_WIFI_MODE_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    if (gpio_config(&io) != ESP_OK) {
        ESP_LOGW(TAG, "hub switch GPIO%d unusable, ignoring it", CONFIG_HSI_WIFI_MODE_GPIO);
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(5));   // let the pull-up settle
    // Majority of 5 reads, 2 ms apart, so switch bounce at power-up can't flip the mode.
    int high = 0;
    for (int i = 0; i < 5; i++) {
        high += gpio_get_level(CONFIG_HSI_WIFI_MODE_GPIO);
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    bool closed = high < 3;   // closed switch pulls the pin to GND
#ifdef CONFIG_HSI_WIFI_HUB_WHEN_CLOSED
    bool hub = closed;
#else
    bool hub = !closed;
#endif
    ESP_LOGI(TAG, "mode switch on GPIO%d is %s: %s mode", CONFIG_HSI_WIFI_MODE_GPIO,
             closed ? "closed" : "open", hub ? "hub" : "station");
    return hub;
#else
    return false;
#endif
}

static esp_err_t connect_or_start_ap(void)
{
    led_start();
    bool hub = hub_switch_on();

    // In both modes: hub mode gets its clock from the browser and needs the time zone too.
    setenv("TZ", CONFIG_HSI_TIMEZONE, 1);
    tzset();

    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "netif");
    esp_err_t err = esp_event_loop_create_default();
    ESP_RETURN_ON_FALSE(err == ESP_OK || err == ESP_ERR_INVALID_STATE, err, TAG, "event loop");
    s_events = xEventGroupCreate();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&cfg), TAG, "wifi init (is the C6 running ESP-Hosted slave firmware?)");
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL));

    // Station mode joins the configured network. Hub mode (switch, or no network set)
    // skips it and runs the scanner's own access point straight away.
    if (hub) {
        s_mode = "hub";
    } else if (strlen(CONFIG_HSI_WIFI_SSID) == 0) {
        s_mode = "hub";
        ESP_LOGI(TAG, "no network set in menuconfig, running as a hub");
    } else {
        esp_netif_t *sta = esp_netif_create_default_wifi_sta();
        esp_netif_set_hostname(sta, CONFIG_HSI_HOSTNAME);
        wifi_config_t wc = {0};
        strlcpy((char *)wc.sta.ssid, CONFIG_HSI_WIFI_SSID, sizeof(wc.sta.ssid));
        strlcpy((char *)wc.sta.password, CONFIG_HSI_WIFI_PASSWORD, sizeof(wc.sta.password));
        ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG, "STA mode");
        ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_STA, &wc), TAG, "STA config");
        ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "STA start");
        // The default power save lets the radio sleep between the router's beacons, which adds
        // delay to every download and page request.
        esp_err_t ps = esp_wifi_set_ps(WIFI_PS_NONE);
        if (ps != ESP_OK) {
            ESP_LOGW(TAG, "Wi-Fi power save stays on: %s", esp_err_to_name(ps));
        }
        EventBits_t bits = xEventGroupWaitBits(s_events, CONNECTED_BIT | FAILED_BIT, pdFALSE, pdFALSE, pdMS_TO_TICKS(20000));
        if (bits & CONNECTED_BIT) {
            s_station = true;
            s_mode = "station";
            s_led = LED_OFF;
            ESP_LOGI(TAG, "joined \"%s\", browse to http://%s/", CONFIG_HSI_WIFI_SSID, s_ip);
            esp_sntp_config_t sntp = ESP_NETIF_SNTP_DEFAULT_CONFIG(CONFIG_HSI_NTP_SERVER);
            esp_netif_sntp_init(&sntp);
            return ESP_OK;
        }
        ESP_LOGW(TAG, "could not join \"%s\", falling back to access point", CONFIG_HSI_WIFI_SSID);
        esp_wifi_stop();
        esp_netif_destroy_default_wifi(sta);
        s_mode = "hub (fallback)";
    }
    return start_ap();
}

esp_err_t net_init(void)
{
    ESP_RETURN_ON_ERROR(connect_or_start_ap(), TAG, "network");
    start_mdns();   // on whichever interface came up: the joined network or our access point
    return ESP_OK;
}

bool net_is_station(void)
{
    return s_station;
}

const char *net_mode(void)
{
    return s_mode;
}

const char *net_ip(void)
{
    return s_ip;
}
