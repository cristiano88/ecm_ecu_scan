#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "obd2.h"
#include "wifi_ap.h"
#include "dns_server.h"
#include "http_server.h"

static const char *TAG = "MAIN";

void app_main(void)
{

    ESP_LOGI(TAG, "   ECU Scanner  OBD-II    ");
    ESP_LOGI(TAG, "   ESP32 + SN65HVD230     ");


    /* NVS – required by WiFi driver */
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_err);

    /* Network interface + event loop (shared by WiFi & TCP/IP stack) */
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    /* CAN/TWAI – continue even if the bus is not wired yet */
    ESP_LOGI(TAG, "Initialising OBD-II (TWAI)  TX=GPIO%d  RX=GPIO%d",
             CONFIG_ECU_CAN_TX_GPIO, CONFIG_ECU_CAN_RX_GPIO);
    esp_err_t can_err = obd2_init();
    if (can_err != ESP_OK) {
        ESP_LOGW(TAG, "OBD-II init failed (%s) – running in demo mode",
                 esp_err_to_name(can_err));
    }

    /* WiFi soft-AP */
    ESP_ERROR_CHECK(wifi_ap_init());

    /* DNS server – redirects all DNS queries to 192.168.4.1 */
    ESP_ERROR_CHECK(dns_server_start());

    /* HTTP server */
    ESP_ERROR_CHECK(http_server_start());

    /* OBD-II polling task (stack 4 KB, priority 5) */
    xTaskCreate(obd2_task, "obd2_poll", 4096, NULL, 5, NULL);

    ESP_LOGI(TAG, "Ready!  Connect to WiFi \"%s\" -> http://192.168.4.1",
             CONFIG_ECU_WIFI_SSID);
}
