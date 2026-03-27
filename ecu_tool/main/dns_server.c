#include "dns_server.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include <string.h>
#include <stdint.h>

#define DNS_PORT       53
#define DNS_BUF_SIZE  512

static const char *TAG = "DNS";
static TaskHandle_t s_task = NULL;

/*
 * Minimal DNS server: responds to every A-record query with
 * the captive-portal IP (192.168.4.1), causing all OS captive-portal
 * probes to be intercepted and redirected to the web UI.
 */

/* DNS header (network byte order) */
typedef struct __attribute__((packed)) {
    uint16_t id;
    uint16_t flags;
    uint16_t qdcount;
    uint16_t ancount;
    uint16_t nscount;
    uint16_t arcount;
} dns_hdr_t;

static void dns_task(void *arg)
{
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        ESP_LOGE(TAG, "socket() failed");
        vTaskDelete(NULL);
        return;
    }

    int opt = 1;
    setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in srv = {
        .sin_family      = AF_INET,
        .sin_port        = htons(DNS_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(sock, (struct sockaddr *)&srv, sizeof(srv)) < 0) {
        ESP_LOGE(TAG, "bind() failed");
        close(sock);
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "DNS server listening on :%d", DNS_PORT);

    static uint8_t buf[DNS_BUF_SIZE];

    while (1) {
        struct sockaddr_in cli;
        socklen_t cli_len = sizeof(cli);

        int len = recvfrom(sock, buf, sizeof(buf) - 32, 0,
                           (struct sockaddr *)&cli, &cli_len);
        if (len < (int)sizeof(dns_hdr_t)) continue;

        /* Flip QR=1, AA=1, RA=1, RCODE=0 */
        dns_hdr_t *hdr  = (dns_hdr_t *)buf;
        hdr->flags      = htons(0x8400);
        hdr->ancount    = htons(1);
        hdr->nscount    = 0;
        hdr->arcount    = 0;

        /* Skip past all question labels to find the end of the Question section */
        uint8_t *p   = buf + sizeof(dns_hdr_t);
        uint8_t *end = buf + len;

        while (p < end && *p != 0) {
            p += (size_t)(*p) + 1;
        }
        if (p >= end) continue;
        p++;      /* null label */
        p += 4;   /* QTYPE + QCLASS */

        /* Append Answer RR */
        /* NAME  – pointer back to question name at offset 12 (0xC00C) */
        *p++ = 0xC0; *p++ = 0x0C;
        /* TYPE A */
        *p++ = 0x00; *p++ = 0x01;
        /* CLASS IN */
        *p++ = 0x00; *p++ = 0x01;
        /* TTL 60 s */
        *p++ = 0x00; *p++ = 0x00; *p++ = 0x00; *p++ = 60;
        /* RDLENGTH 4 */
        *p++ = 0x00; *p++ = 0x04;
        /* RDATA: 192.168.4.1 */
        *p++ = 192; *p++ = 168; *p++ = 4; *p++ = 1;

        sendto(sock, buf, (size_t)(p - buf), 0,
               (struct sockaddr *)&cli, cli_len);
    }

    close(sock);
    vTaskDelete(NULL);
}

esp_err_t dns_server_start(void)
{
    BaseType_t ret = xTaskCreate(dns_task, "dns_task", 4096, NULL, 6, &s_task);
    return (ret == pdPASS) ? ESP_OK : ESP_FAIL;
}

void dns_server_stop(void)
{
    if (s_task) {
        vTaskDelete(s_task);
        s_task = NULL;
    }
}
