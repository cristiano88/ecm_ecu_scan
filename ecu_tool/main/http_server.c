#include "http_server.h"
#include "obd2.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

static const char *TAG = "HTTP";
static httpd_handle_t  s_srv     = NULL;
static TaskHandle_t    s_ws_task = NULL;

/* Embedded HTML (from index.html via EMBED_TXTFILES in CMakeLists) */
extern const uint8_t index_html_start[] asm("_binary_index_html_start");
extern const uint8_t index_html_end[]   asm("_binary_index_html_end");

/* ------------------------------------------------------------------ */
/*  JSON builder – shared by /api/data and WebSocket broadcast         */
/* ------------------------------------------------------------------ */
static int build_json(char *buf, size_t len)
{
    int jlen = 0;

    if (xSemaphoreTake(g_obd2_mutex, pdMS_TO_TICKS(150)) == pdTRUE) {
        obd2_data_t *d = &g_obd2_data;

        char dtcs[256] = "[";
        for (int i = 0; i < d->dtc_count && i < OBD2_MAX_DTCS; i++) {
            if (i > 0) strlcat(dtcs, ",", sizeof(dtcs));
            strlcat(dtcs, "\"",    sizeof(dtcs));
            strlcat(dtcs, d->dtcs[i], sizeof(dtcs));
            strlcat(dtcs, "\"",    sizeof(dtcs));
        }
        strlcat(dtcs, "]", sizeof(dtcs));

        /* Optional PIDs: serialize as JSON null when ECU doesn't support them */
        char s_oil[12], s_fuel[12], s_volt[12], s_eth[12];
        char s_lam1[12], s_lam2[12], s_inj[12];
        if (isnan(d->oil_temp))       snprintf(s_oil,  sizeof(s_oil),  "null");
        else                           snprintf(s_oil,  sizeof(s_oil),  "%.1f", d->oil_temp);
        if (isnan(d->fuel_level))     snprintf(s_fuel, sizeof(s_fuel), "null");
        else                           snprintf(s_fuel, sizeof(s_fuel), "%.1f", d->fuel_level);
        if (isnan(d->module_voltage)) snprintf(s_volt, sizeof(s_volt), "null");
        else                           snprintf(s_volt, sizeof(s_volt), "%.2f", d->module_voltage);
        if (isnan(d->ethanol_pct))    snprintf(s_eth,  sizeof(s_eth),  "null");
        else                           snprintf(s_eth,  sizeof(s_eth),  "%.1f", d->ethanol_pct);
        if (isnan(d->lambda1_mv))     snprintf(s_lam1, sizeof(s_lam1), "null");
        else                           snprintf(s_lam1, sizeof(s_lam1), "%.1f", d->lambda1_mv);
        if (isnan(d->lambda2_mv))     snprintf(s_lam2, sizeof(s_lam2), "null");
        else                           snprintf(s_lam2, sizeof(s_lam2), "%.1f", d->lambda2_mv);
        if (isnan(d->inj_time_ms))    snprintf(s_inj,  sizeof(s_inj),  "null");
        else                           snprintf(s_inj,  sizeof(s_inj),  "%.3f", d->inj_time_ms);

        jlen = snprintf(buf, len,
            "{"
            "\"connected\":%s,"
            "\"rpm\":%.0f,"
            "\"speed\":%.0f,"
            "\"coolant_temp\":%.1f,"
            "\"intake_temp\":%.1f,"
            "\"oil_temp\":%s,"
            "\"engine_load\":%.1f,"
            "\"throttle\":%.1f,"
            "\"fuel_level\":%s,"
            "\"intake_pressure\":%.1f,"
            "\"maf_rate\":%.2f,"
            "\"timing_advance\":%.1f,"
            "\"module_voltage\":%s,"
            "\"fuel_type\":%d,"
            "\"ethanol_pct\":%s,"
            "\"lambda1_mv\":%s,"
            "\"lambda2_mv\":%s,"
            "\"inj_time_ms\":%s,"
            "\"mil_on\":%s,"
            "\"dtc_count\":%d,"
            "\"dtcs\":%s"
            "}",
            d->connected ? "true" : "false",
            d->rpm, d->speed, d->coolant_temp, d->intake_temp,
            s_oil, d->engine_load, d->throttle, s_fuel,
            d->intake_pressure, d->maf_rate, d->timing_advance,
            s_volt,
            d->fuel_type, s_eth,
            s_lam1, s_lam2, s_inj,
            d->mil_on ? "true" : "false",
            d->dtc_count, dtcs);

        xSemaphoreGive(g_obd2_mutex);
    } else {
        jlen = snprintf(buf, len, "{\"connected\":false,\"error\":\"busy\"}");
    }

    return jlen;
}

/* ------------------------------------------------------------------ */
/*  WebSocket /ws                                                       */
/* ------------------------------------------------------------------ */
static esp_err_t ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET) {
        ESP_LOGI(TAG, "WS client connected, fd=%d", httpd_req_to_sockfd(req));
        return ESP_OK;
    }
    /* Drain any incoming frames (ping, close, etc.) */
    httpd_ws_frame_t pkt = {0};
    httpd_ws_recv_frame(req, &pkt, 0);
    return ESP_OK;
}

/* Runs inside the httpd task via httpd_queue_work – safe to send frames here */
static void ws_broadcast_cb(void *arg)
{
    char json[1300];
    int  jlen = build_json(json, sizeof(json));

    size_t n = 5;   /* CONFIG_ECU_MAX_STA (4) + 1 */
    int    fds[5];

    if (httpd_get_client_list(s_srv, &n, fds) != ESP_OK) return;

    for (size_t i = 0; i < n; i++) {
        if (httpd_ws_get_fd_info(s_srv, fds[i]) != HTTPD_WS_CLIENT_WEBSOCKET)
            continue;
        httpd_ws_frame_t f = {
            .type    = HTTPD_WS_TYPE_TEXT,
            .payload = (uint8_t *)json,
            .len     = (size_t)jlen,
            .final   = true,
        };
        httpd_ws_send_frame_async(s_srv, fds[i], &f);
    }
}

static void ws_broadcast_task(void *arg)
{
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(100));
        if (s_srv) httpd_queue_work(s_srv, ws_broadcast_cb, NULL);
    }
}

/* ------------------------------------------------------------------ */
/*  GET /                                                               */
/* ------------------------------------------------------------------ */
static esp_err_t handle_root(httpd_req_t *req)
{
    /* Captive-portal: redirect if Host != our IP */
    char host[64] = {0};
    if (httpd_req_get_hdr_value_str(req, "Host", host, sizeof(host)) == ESP_OK) {
        if (strncmp(host, "192.168.4.1", 11) != 0) {
            httpd_resp_set_status(req, "302 Found");
            httpd_resp_set_hdr(req, "Location", "http://192.168.4.1/");
            return httpd_resp_send(req, NULL, 0);
        }
    }

    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req,
                           (const char *)index_html_start,
                           (ssize_t)(index_html_end - index_html_start));
}

/* ------------------------------------------------------------------ */
/*  GET /api/data  – JSON snapshot of live OBD-II data                 */
/* ------------------------------------------------------------------ */
static esp_err_t handle_api_data(httpd_req_t *req)
{
    char json[1300];
    int  jlen = build_json(json, sizeof(json));

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, json, jlen);
}

/* ------------------------------------------------------------------ */
/*  POST /api/clear_dtc                                                 */
/* ------------------------------------------------------------------ */
static esp_err_t handle_clear_dtc(httpd_req_t *req)
{
    esp_err_t err = obd2_clear_dtcs();

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    if (err == ESP_OK) {
        return httpd_resp_sendstr(req,
            "{\"status\":\"ok\",\"message\":\"DTCs apagados com sucesso\"}");
    }
    return httpd_resp_sendstr(req,
        "{\"status\":\"error\",\"message\":\"Falha ao apagar DTCs\"}");
}

/* ------------------------------------------------------------------ */
/*  GET /api/diag/can  – diagnóstico do transceiver CAN                */
/* ------------------------------------------------------------------ */
static esp_err_t handle_diag_can(httpd_req_t *req)
{
    obd2_can_diag_t d;
    esp_err_t err = obd2_run_can_diag(&d);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    if (err != ESP_OK) {
        return httpd_resp_sendstr(req,
            "{\"result\":\"ERRO_BUS\","
            "\"message\":\"timeout ou falha interna\"}");
    }

    static const char *const result_str[] = {
        "OK",
        "SEM_ECU",
        "ERRO_BUS",
        "TRANSCEIVER_DESCONECTADO",
    };

    char json[512];
    snprintf(json, sizeof(json),
        "{"
        "\"result\":\"%s\","
        "\"bus_state\":%d,"
        "\"tx_error_counter\":%lu,"
        "\"rx_error_counter\":%lu,"
        "\"bus_error_count\":%lu,"
        "\"arb_lost_count\":%lu,"
        "\"rx_missed_count\":%lu,"
        "\"tx_queued\":%s,"
        "\"tx_err\":%d"
        "}",
        result_str[d.result],
        d.bus_state,
        (unsigned long)d.tx_error_counter,
        (unsigned long)d.rx_error_counter,
        (unsigned long)d.bus_error_count,
        (unsigned long)d.arb_lost_count,
        (unsigned long)d.rx_missed_count,
        d.tx_queued ? "true" : "false",
        (int)d.tx_err);

    return httpd_resp_sendstr(req, json);
}

/* ------------------------------------------------------------------ */
/*  POST /api/scan_m22  – inicia scan de PIDs proprietários Mode 22   */
/*  GET  /api/scan_m22  – retorna estado e resultados do scan         */
/* ------------------------------------------------------------------ */
static esp_err_t handle_scan_m22_post(httpd_req_t *req)
{
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    esp_err_t err = obd2_start_m22_scan();
    if (err == ESP_ERR_INVALID_STATE) {
        return httpd_resp_sendstr(req,
            "{\"status\":\"error\",\"message\":\"Scan já em andamento\"}");
    }
    if (err != ESP_OK) {
        return httpd_resp_sendstr(req,
            "{\"status\":\"error\",\"message\":\"Falha ao iniciar scan\"}");
    }
    return httpd_resp_sendstr(req, "{\"status\":\"started\"}");
}

static esp_err_t handle_scan_m22_get(httpd_req_t *req)
{
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    /* Copia snapshot do estado com mutex */
    obd2_m22_scan_t snap;
    if (xSemaphoreTake(g_m22_scan_mutex, pdMS_TO_TICKS(150)) == pdTRUE) {
        snap = g_m22_scan;
        xSemaphoreGive(g_m22_scan_mutex);
    } else {
        return httpd_resp_sendstr(req, "{\"status\":\"error\",\"message\":\"busy\"}");
    }

    static const char *const state_str[] = {"idle","running","done"};
    const char *st = (snap.state <= OBD2_SCAN_DONE)
                     ? state_str[snap.state] : "idle";

    /* Aloca buffer no heap para não estourar a stack do httpd */
    char *buf = malloc(4096);
    if (!buf) return httpd_resp_sendstr(req, "{\"status\":\"error\",\"message\":\"oom\"}");

    int pos = snprintf(buf, 4096,
        "{\"state\":\"%s\",\"scanned\":%u,\"total\":%u,"
        "\"found\":%u,\"duration_ms\":%lu,\"hits\":[",
        st, snap.scanned, snap.total,
        snap.found, (unsigned long)snap.duration_ms);

    for (int i = 0; i < snap.found && i < OBD2_M22_SCAN_MAX && pos < 3900; i++) {
        const obd2_m22_hit_t *h = &snap.hits[i];
        pos += snprintf(buf + pos, 4096 - pos,
            "%s{\"pid\":\"0x%04X\",\"raw\":\"%02X%02X%02X%02X\",\"len\":%d}",
            i ? "," : "",
            h->pid, h->raw[0], h->raw[1], h->raw[2], h->raw[3], h->len);
    }

    pos += snprintf(buf + pos, 4096 - pos, "]}");
    httpd_resp_send(req, buf, pos);
    free(buf);
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/*  Catch-all – redirect to captive portal                             */
/* ------------------------------------------------------------------ */
static esp_err_t handle_catchall(httpd_req_t *req)
{
    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", "http://192.168.4.1/");
    return httpd_resp_send(req, NULL, 0);
}

/* ------------------------------------------------------------------ */
/*  Start / stop                                                        */
/* ------------------------------------------------------------------ */
esp_err_t http_server_start(void)
{
    httpd_config_t cfg   = HTTPD_DEFAULT_CONFIG();
    cfg.max_uri_handlers = 10;
    cfg.uri_match_fn     = httpd_uri_match_wildcard;
    cfg.stack_size       = 6144;

    ESP_ERROR_CHECK(httpd_start(&s_srv, &cfg));

    static const httpd_uri_t routes[] = {
        { .uri = "/",              .method = HTTP_GET,
          .handler = handle_root,       .user_ctx = NULL },
        { .uri = "/ws",            .method = HTTP_GET,
          .handler = ws_handler,        .user_ctx = NULL,
          .is_websocket = true },
        { .uri = "/api/data",      .method = HTTP_GET,
          .handler = handle_api_data,   .user_ctx = NULL },
        { .uri = "/api/clear_dtc", .method = HTTP_POST,
          .handler = handle_clear_dtc,  .user_ctx = NULL },
        { .uri = "/api/diag/can",  .method = HTTP_GET,
          .handler = handle_diag_can,      .user_ctx = NULL },
        { .uri = "/api/scan_m22",  .method = HTTP_POST,
          .handler = handle_scan_m22_post, .user_ctx = NULL },
        { .uri = "/api/scan_m22",  .method = HTTP_GET,
          .handler = handle_scan_m22_get,  .user_ctx = NULL },
        { .uri = "/*",             .method = HTTP_GET,
          .handler = handle_catchall,      .user_ctx = NULL },
    };

    for (int i = 0; i < (int)(sizeof(routes)/sizeof(routes[0])); i++) {
        httpd_register_uri_handler(s_srv, &routes[i]);
    }

    xTaskCreate(ws_broadcast_task, "ws_bcast", 4096, NULL, 4, &s_ws_task);

    ESP_LOGI(TAG, "HTTP server running on http://192.168.4.1");
    return ESP_OK;
}

void http_server_stop(void)
{
    if (s_ws_task) {
        vTaskDelete(s_ws_task);
        s_ws_task = NULL;
    }
    if (s_srv) {
        httpd_stop(s_srv);
        s_srv = NULL;
    }
}
