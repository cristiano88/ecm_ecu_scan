#include "wifi_ap.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_mac.h"       /* MACSTR, MAC2STR  (ESP-IDF ≥ v5.0) */
#include "esp_log.h"
#include "lwip/inet.h"     /* inet_addr()                        */
#include <string.h>

static const char *TAG = "WIFI_AP";

static void on_sta_connect(void *arg, esp_event_base_t base,
                           int32_t id, void *data)
{
    wifi_event_ap_staconnected_t *e = (wifi_event_ap_staconnected_t *)data;
    ESP_LOGI(TAG, "Client connected  " MACSTR "  aid=%d",
             MAC2STR(e->mac), e->aid);
}

static void on_sta_disconnect(void *arg, esp_event_base_t base,
                              int32_t id, void *data)
{
    wifi_event_ap_stadisconnected_t *e = (wifi_event_ap_stadisconnected_t *)data;
    ESP_LOGI(TAG, "Client disconnected  " MACSTR, MAC2STR(e->mac));
}

esp_err_t wifi_ap_init(void)
{
    /* esp_netif_init() and esp_event_loop_create_default()
       are called once in main() before this function. */
    esp_netif_t *netif = esp_netif_create_default_wifi_ap();

    /* ---- Set static IP 192.168.4.1 --------------------------------
     * inet_addr() returns the address in network byte order (uint32_t),
     * which is exactly what esp_ip4_addr_t.addr expects.
     * This avoids using IP4_ADDR() whose pointer type (ip4_addr_t*)
     * differs from esp_ip4_addr_t* in some ESP-IDF versions.
     * --------------------------------------------------------------- */
    esp_netif_ip_info_t ip_info = {};
    ip_info.ip.addr      = inet_addr("192.168.4.1");
    ip_info.gw.addr      = inet_addr("192.168.4.1");
    ip_info.netmask.addr = inet_addr("255.255.255.0");

    esp_netif_dhcps_stop(netif);
    ESP_ERROR_CHECK(esp_netif_set_ip_info(netif, &ip_info));
    esp_netif_dhcps_start(netif);

    /* ---- WiFi init ------------------------------------------------ */
    wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init_cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, WIFI_EVENT_AP_STACONNECTED,
        on_sta_connect,    NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, WIFI_EVENT_AP_STADISCONNECTED,
        on_sta_disconnect, NULL, NULL));

    /* ---- AP configuration ---------------------------------------- */
    const char *ssid = CONFIG_ECU_WIFI_SSID;
    const char *pass = CONFIG_ECU_WIFI_PASSWORD;

    wifi_config_t wifi_cfg = {};
    strlcpy((char *)wifi_cfg.ap.ssid,     ssid, sizeof(wifi_cfg.ap.ssid));
    wifi_cfg.ap.ssid_len      = (uint8_t)strlen(ssid);
    wifi_cfg.ap.channel       = CONFIG_ECU_WIFI_CHANNEL;
    wifi_cfg.ap.max_connection = CONFIG_ECU_WIFI_MAX_STA;

    if (strlen(pass) >= 8) {
        strlcpy((char *)wifi_cfg.ap.password, pass, sizeof(wifi_cfg.ap.password));
        wifi_cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
    } else {
        wifi_cfg.ap.authmode = WIFI_AUTH_OPEN;
    }

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "AP started  SSID=\"%s\"  IP=192.168.4.1", ssid);
    return ESP_OK;
}

const char *wifi_ap_get_ip(void)
{
    return "192.168.4.1";
}
