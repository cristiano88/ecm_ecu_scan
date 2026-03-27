idf_component_register(
    SRCS
        "main.c"
        "obd2.c"
        "wifi_ap.c"
        "dns_server.c"
        "http_server.c"
    INCLUDE_DIRS "."
    EMBED_TXTFILES "index.html"
    REQUIRES
        nvs_flash
        esp_wifi
        esp_event
        esp_netif
        esp_http_server
        driver
        lwip
)
