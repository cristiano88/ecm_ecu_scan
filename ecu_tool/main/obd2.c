#include "obd2.h"
#include "driver/twai.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <string.h>
#include <stdio.h>
#include <math.h>

static const char *TAG = "OBD2";

obd2_data_t       g_obd2_data  = {0};
SemaphoreHandle_t g_obd2_mutex = NULL;

/* Semaphore used to serialise external clear-DTC requests with the poll task */
static SemaphoreHandle_t s_bus_mutex = NULL;

/* Mode 22 scan state — readable from http_server */
obd2_m22_scan_t   g_m22_scan       = {0};
SemaphoreHandle_t g_m22_scan_mutex = NULL;

/* ------------------------------------------------------------------ */
/*  Per-PID unsupported tracking                                       */
/*  Bit set = ECU replied 0x7F (negative) → skip on future cycles     */
/*  3×32 bits covers PIDs 0x00-0x5F                                   */
/* ------------------------------------------------------------------ */
static uint32_t s_unsupported[3] = {0};

/* Mode 22 injection time: set true when ECU replies NRC (not supported) */
static bool s_m22_inj_na = false;

static bool pid_is_unsupported(uint8_t pid)
{
    if (pid >= 96) return false;
    return (s_unsupported[pid >> 5] >> (pid & 0x1F)) & 1U;
}

static void mark_pid_unsupported(uint8_t pid)
{
    if (pid < 96) {
        s_unsupported[pid >> 5] |= (1U << (pid & 0x1F));
        ESP_LOGI(TAG, "PID 0x%02X marcado como não suportado", pid);
    }
}

static void reset_pid_support(void)
{
    memset(s_unsupported, 0, sizeof(s_unsupported));
}

/* ------------------------------------------------------------------ */
/*  Driver init                                                         */
/* ------------------------------------------------------------------ */
esp_err_t obd2_init(void)
{
    g_obd2_mutex     = xSemaphoreCreateMutex();
    s_bus_mutex      = xSemaphoreCreateMutex();
    g_m22_scan_mutex = xSemaphoreCreateMutex();
    if (!g_obd2_mutex || !s_bus_mutex || !g_m22_scan_mutex) {
        return ESP_ERR_NO_MEM;
    }

    twai_general_config_t g_cfg = TWAI_GENERAL_CONFIG_DEFAULT(
        CONFIG_ECU_CAN_TX_GPIO, CONFIG_ECU_CAN_RX_GPIO, TWAI_MODE_NORMAL);
    g_cfg.rx_queue_len = 20;
    g_cfg.tx_queue_len = 10;

    twai_timing_config_t  t_cfg = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t  f_cfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    esp_err_t err = twai_driver_install(&g_cfg, &t_cfg, &f_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "TWAI install failed: %s", esp_err_to_name(err));
        return err;
    }
    err = twai_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "TWAI start failed: %s", esp_err_to_name(err));
        twai_driver_uninstall();
        return err;
    }

    ESP_LOGI(TAG, "TWAI/CAN ready  TX=GPIO%d  RX=GPIO%d  500kbps",
             CONFIG_ECU_CAN_TX_GPIO, CONFIG_ECU_CAN_RX_GPIO);
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/*  Low-level OBD-II request/response                                  */
/* ------------------------------------------------------------------ */
static esp_err_t obd2_query(uint8_t mode, uint8_t pid,
                            uint8_t *data_out, uint8_t *len_out)
{
    /* Build ISO 15765-2 single-frame request */
    twai_message_t req = {
        .identifier       = 0x7DF,   /* OBD-II functional broadcast */
        .data_length_code = 8,
        .data = { 0x02, mode, pid, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA }
    };

    if (twai_transmit(&req, pdMS_TO_TICKS(100)) != ESP_OK) {
        return ESP_FAIL;
    }

    /* Wait for matching response (0x7E8–0x7EF) */
    twai_message_t rsp;
    uint32_t start   = xTaskGetTickCount();
    uint32_t timeout = pdMS_TO_TICKS(300);

    while ((xTaskGetTickCount() - start) < timeout) {
        if (twai_receive(&rsp, pdMS_TO_TICKS(20)) != ESP_OK) continue;

        if (rsp.identifier < 0x7E8 || rsp.identifier > 0x7EF) continue;

        /* Positive response service ID = mode + 0x40 */
        if (rsp.data[1] == (mode + 0x40U) && rsp.data[2] == pid) {
            if (len_out) *len_out = rsp.data[0];
            memcpy(data_out, rsp.data, 8);
            return ESP_OK;
        }
        /* Negative response */
        if (rsp.data[1] == 0x7F) {
            return ESP_FAIL;
        }
    }
    return ESP_ERR_TIMEOUT;
}

/* ------------------------------------------------------------------ */
/*  DTC helpers                                                         */
/* ------------------------------------------------------------------ */
static void decode_dtc(uint16_t raw, char *out6)
{
    static const char cats[] = "PCBU";
    char cat = cats[(raw >> 14) & 0x03];
    snprintf(out6, 6, "%c%u%X%X%X",
             cat,
             (raw >> 12) & 0x03,
             (raw >>  8) & 0x0F,
             (raw >>  4) & 0x0F,
              raw        & 0x0F);
}

/* Called while s_bus_mutex is held; updates temp struct directly */
static void poll_dtcs(obd2_data_t *d)
{
    uint8_t data[8], len;

    /* Mode 01 PID 01 – MIL + DTC count */
    if (obd2_query(0x01, 0x01, data, &len) == ESP_OK) {
        d->mil_on    = (data[3] & 0x80) != 0;
        d->dtc_count =  data[3] & 0x7F;
    }

    if (d->dtc_count == 0) {
        memset(d->dtcs, 0, sizeof(d->dtcs));
        return;
    }

    /* Mode 03 – request stored DTCs */
    twai_message_t req = {
        .identifier       = 0x7DF,
        .data_length_code = 8,
        .data = { 0x01, 0x03, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA }
    };
    if (twai_transmit(&req, pdMS_TO_TICKS(100)) != ESP_OK) return;

    twai_message_t rsp;
    uint8_t  idx   = 0;
    uint32_t start = xTaskGetTickCount();

    while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(600) &&
           idx < OBD2_MAX_DTCS) {
        if (twai_receive(&rsp, pdMS_TO_TICKS(50)) != ESP_OK) continue;
        if (rsp.identifier < 0x7E8 || rsp.identifier > 0x7EF) continue;
        if (rsp.data[1] != 0x43) continue;

        /* Single frame: up to 3 DTCs per message */
        for (int i = 0; i < 3 && idx < OBD2_MAX_DTCS; i++) {
            uint16_t raw = ((uint16_t)rsp.data[2 + i*2] << 8)
                          |           rsp.data[3 + i*2];
            if (raw != 0) {
                decode_dtc(raw, d->dtcs[idx++]);
            }
        }
    }
    d->dtc_count = idx;
}

/* ------------------------------------------------------------------ */
/*  Public clear-DTC (called from HTTP task)                           */
/* ------------------------------------------------------------------ */
esp_err_t obd2_clear_dtcs(void)
{
    /* Wait for polling task to finish its current cycle */
    if (xSemaphoreTake(s_bus_mutex, pdMS_TO_TICKS(3000)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    twai_message_t req = {
        .identifier       = 0x7DF,
        .data_length_code = 8,
        .data = { 0x01, 0x04, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA }
    };
    esp_err_t err = twai_transmit(&req, pdMS_TO_TICKS(100));
    if (err == ESP_OK) {
        twai_message_t rsp;
        err = ESP_ERR_TIMEOUT;
        if (twai_receive(&rsp, pdMS_TO_TICKS(400)) == ESP_OK &&
            rsp.data[1] == 0x44) {
            err = ESP_OK;
        }
    }

    if (err == ESP_OK) {
        if (xSemaphoreTake(g_obd2_mutex, pdMS_TO_TICKS(200)) == pdTRUE) {
            g_obd2_data.dtc_count = 0;
            g_obd2_data.mil_on    = false;
            memset(g_obd2_data.dtcs, 0, sizeof(g_obd2_data.dtcs));
            xSemaphoreGive(g_obd2_mutex);
        }
        ESP_LOGI(TAG, "DTCs cleared");
    } else {
        ESP_LOGW(TAG, "Clear DTC failed: %s", esp_err_to_name(err));
    }

    xSemaphoreGive(s_bus_mutex);
    return err;
}

/* ------------------------------------------------------------------ */
/*  Mode 22 — query e scan                                             */
/* ------------------------------------------------------------------ */

/* Requisição: [0x7DF] 03 22 HH LL AA AA AA AA
   Resposta:   [0x7E8] XX 62 HH LL D0 D1 D2 D3
               0x62 = 0x22+0x40 (positive response)                   */
static esp_err_t obd2_query_m22(uint16_t pid,
                                uint8_t *data_out, uint8_t *len_out)
{
    twai_message_t req = {
        .identifier       = 0x7DF,
        .data_length_code = 8,
        .data = { 0x03, 0x22,
                  (uint8_t)(pid >> 8), (uint8_t)(pid & 0xFF),
                  0xAA, 0xAA, 0xAA, 0xAA }
    };
    if (twai_transmit(&req, pdMS_TO_TICKS(100)) != ESP_OK) return ESP_FAIL;

    twai_message_t rsp;
    uint32_t start   = xTaskGetTickCount();
    uint32_t timeout = pdMS_TO_TICKS(120);

    while ((xTaskGetTickCount() - start) < timeout) {
        if (twai_receive(&rsp, pdMS_TO_TICKS(20)) != ESP_OK) continue;
        if (rsp.identifier < 0x7E8 || rsp.identifier > 0x7EF) continue;

        if (rsp.data[1] == 0x62 &&
            rsp.data[2] == (uint8_t)(pid >> 8) &&
            rsp.data[3] == (uint8_t)(pid & 0xFF)) {
            /* len = total_bytes - SID(1) - PID_H(1) - PID_L(1) */
            uint8_t dlen = (rsp.data[0] > 3) ? (rsp.data[0] - 3) : 0;
            if (dlen > 4) dlen = 4;
            if (len_out)  *len_out = dlen;
            if (data_out) memcpy(data_out, &rsp.data[4], 4);
            return ESP_OK;
        }
        /* Negative response */
        if (rsp.data[1] == 0x7F && rsp.data[2] == 0x22) {
            return ESP_FAIL;
        }
    }
    return ESP_ERR_TIMEOUT;
}

/* Faixas priorizadas para Ford/Siemens SIM:
   0x0200-0x021F  parâmetros elétricos
   0x1000-0x102F  temperaturas e sensores principais
   0x1100-0x115F  sensores adicionais e atuadores
   0x2900-0x291F  dados de diagnóstico
   0xF400-0xF40F  proprietário Ford                                   */
static const uint16_t k_m22_candidates[] = {
    0x0200,0x0201,0x0202,0x0203,0x0204,0x0205,0x0206,0x0207,
    0x0208,0x0209,0x020A,0x020B,0x020C,0x020D,0x020E,0x020F,
    0x0210,0x0211,0x0212,0x0213,0x0214,0x0215,0x0216,0x0217,
    0x0218,0x0219,0x021A,0x021B,0x021C,0x021D,0x021E,0x021F,
    0x1000,0x1001,0x1002,0x1003,0x1004,0x1005,0x1006,0x1007,
    0x1008,0x1009,0x100A,0x100B,0x100C,0x100D,0x100E,0x100F,
    0x1010,0x1011,0x1012,0x1013,0x1014,0x1015,0x1016,0x1017,
    0x1018,0x1019,0x101A,0x101B,0x101C,0x101D,0x101E,0x101F,
    0x1020,0x1021,0x1022,0x1023,0x1024,0x1025,0x1026,0x1027,
    0x1028,0x1029,0x102A,0x102B,0x102C,0x102D,0x102E,0x102F,
    0x1100,0x1101,0x1102,0x1103,0x1104,0x1105,0x1106,0x1107,
    0x1108,0x1109,0x110A,0x110B,0x110C,0x110D,0x110E,0x110F,
    0x1110,0x1111,0x1112,0x1113,0x1114,0x1115,0x1116,0x1117,
    0x1118,0x1119,0x111A,0x111B,0x111C,0x111D,0x111E,0x111F,
    /* faixa 0x1120-0x114F — atuadores e tempos (injeção, ignição IAW 4CFR) */
    0x1120,0x1121,0x1122,0x1123,0x1124,0x1125,0x1126,0x1127,
    0x1128,0x1129,0x112A,0x112B,0x112C,0x112D,0x112E,0x112F,
    0x1130,0x1131,0x1132,0x1133,0x1134,0x1135,0x1136,0x1137,
    0x1138,0x1139,0x113A,0x113B,0x113C,0x113D,0x113E,0x113F,
    0x1140,0x1141,0x1142,0x1143,0x1144,0x1145,0x1146,0x1147,
    0x1148,0x1149,0x114A,0x114B,0x114C,0x114D,0x114E,0x114F,
    0x1150,0x1151,0x1152,0x1153,0x1154,0x1155,0x1156,0x1157,
    0x1158,0x1159,0x115A,0x115B,0x115C,0x115D,0x115E,0x115F,
    /* faixa 0x1160-0x117F — lambda, posição borboleta, pressão adicional */
    0x1160,0x1161,0x1162,0x1163,0x1164,0x1165,0x1166,0x1167,
    0x1168,0x1169,0x116A,0x116B,0x116C,0x116D,0x116E,0x116F,
    0x1170,0x1171,0x1172,0x1173,0x1174,0x1175,0x1176,0x1177,
    0x1178,0x1179,0x117A,0x117B,0x117C,0x117D,0x117E,0x117F,
    0x2900,0x2901,0x2902,0x2903,0x2904,0x2905,0x2906,0x2907,
    0x2908,0x2909,0x290A,0x290B,0x290C,0x290D,0x290E,0x290F,
    0x2910,0x2911,0x2912,0x2913,0x2914,0x2915,0x2916,0x2917,
    0x2918,0x2919,0x291A,0x291B,0x291C,0x291D,0x291E,0x291F,
    0xF400,0xF401,0xF402,0xF403,0xF404,0xF405,0xF406,0xF407,
    0xF408,0xF409,0xF40A,0xF40B,0xF40C,0xF40D,0xF40E,0xF40F,
};
#define M22_CANDIDATE_COUNT \
    ((uint16_t)(sizeof(k_m22_candidates)/sizeof(k_m22_candidates[0])))

static void m22_scan_task(void *arg)
{
    uint32_t t_start = xTaskGetTickCount() * portTICK_PERIOD_MS;
    uint8_t  data[4];
    uint8_t  len;

    ESP_LOGI(TAG, "Scan Mode22 iniciado — %u PIDs candidatos", M22_CANDIDATE_COUNT);

    for (int i = 0; i < (int)M22_CANDIDATE_COUNT; i++) {
        uint16_t pid = k_m22_candidates[i];

        /* Atualiza progresso */
        if (xSemaphoreTake(g_m22_scan_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            g_m22_scan.scanned = (uint16_t)(i + 1);
            xSemaphoreGive(g_m22_scan_mutex);
        }

        /* Aguarda obd2_task terminar ciclo atual */
        if (xSemaphoreTake(s_bus_mutex, pdMS_TO_TICKS(500)) != pdTRUE) continue;
        esp_err_t r = obd2_query_m22(pid, data, &len);
        xSemaphoreGive(s_bus_mutex);

        if (r == ESP_OK) {
            ESP_LOGI(TAG, "Mode22 PID 0x%04X → %02X %02X %02X %02X (len=%d)",
                     pid, data[0], data[1], data[2], data[3], len);
            if (xSemaphoreTake(g_m22_scan_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                if (g_m22_scan.found < OBD2_M22_SCAN_MAX) {
                    obd2_m22_hit_t *h = &g_m22_scan.hits[g_m22_scan.found];
                    h->pid = pid;
                    h->len = len;
                    memcpy(h->raw, data, 4);
                    g_m22_scan.found++;
                }
                xSemaphoreGive(g_m22_scan_mutex);
            }
        }
    }

    uint32_t dur = xTaskGetTickCount() * portTICK_PERIOD_MS - t_start;
    if (xSemaphoreTake(g_m22_scan_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        g_m22_scan.duration_ms = dur;
        g_m22_scan.state       = OBD2_SCAN_DONE;
        xSemaphoreGive(g_m22_scan_mutex);
    }
    ESP_LOGI(TAG, "Scan Mode22 concluído: %d encontrados em %lu ms",
             g_m22_scan.found, (unsigned long)dur);
    vTaskDelete(NULL);
}

esp_err_t obd2_start_m22_scan(void)
{
    if (xSemaphoreTake(g_m22_scan_mutex, pdMS_TO_TICKS(200)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    if (g_m22_scan.state == OBD2_SCAN_RUNNING) {
        xSemaphoreGive(g_m22_scan_mutex);
        return ESP_ERR_INVALID_STATE;
    }
    memset(&g_m22_scan, 0, sizeof(g_m22_scan));
    g_m22_scan.state = OBD2_SCAN_RUNNING;
    g_m22_scan.total = M22_CANDIDATE_COUNT;
    xSemaphoreGive(g_m22_scan_mutex);

    BaseType_t ok = xTaskCreate(m22_scan_task, "m22_scan", 4096, NULL, 4, NULL);
    if (ok != pdPASS) {
        if (xSemaphoreTake(g_m22_scan_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            g_m22_scan.state = OBD2_SCAN_IDLE;
            xSemaphoreGive(g_m22_scan_mutex);
        }
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/*  CAN transceiver diagnostic (called from HTTP task)                 */
/* ------------------------------------------------------------------ */
esp_err_t obd2_run_can_diag(obd2_can_diag_t *out)
{
    if (!out) return ESP_ERR_INVALID_ARG;
    memset(out, 0, sizeof(*out));

    /* Bloqueia até o obd2_task terminar o ciclo atual (mesmo timeout do clear_dtcs) */
    if (xSemaphoreTake(s_bus_mutex, pdMS_TO_TICKS(3000)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    /* 1. Snapshot dos contadores TWAI — não-destrutivo, sempre seguro */
    twai_status_info_t st;
    esp_err_t err = twai_get_status_info(&st);
    if (err != ESP_OK) {
        xSemaphoreGive(s_bus_mutex);
        return err;
    }

    out->bus_state        = (int)st.state;
    out->tx_error_counter = st.tx_error_counter;
    out->rx_error_counter = st.rx_error_counter;
    out->bus_error_count  = st.bus_error_count;
    out->arb_lost_count   = st.arb_lost_count;
    out->rx_missed_count  = st.rx_missed_count;

    /* 2. Tentativa de transmissão de um frame OBD2 padrão.
          timeout=0: não bloqueia — só verifica se o periférico aceita o frame.
          A fila TX tem 10 slots e está vazia neste momento (obd2_task bloqueado),
          portanto ESP_ERR_TIMEOUT aqui significa falha real no transceiver. */
    twai_message_t probe = {
        .identifier       = 0x7DF,
        .data_length_code = 8,
        .data = { 0x02, 0x01, OBD2_PID_RPM,
                  0xAA, 0xAA, 0xAA, 0xAA, 0xAA }
    };
    out->tx_err    = twai_transmit(&probe, 0);
    out->tx_queued = (out->tx_err == ESP_OK);

    /* 3. Classificação do resultado */
    if (st.state == TWAI_STATE_BUS_OFF ||
        out->tx_err == ESP_ERR_INVALID_STATE) {
        /* Periférico em bus-off: barramento inutilizável */
        out->result = CAN_DIAG_ERRO_BUS;
    } else if (!out->tx_queued) {
        /* Frame não foi aceito — distingue fila cheia por acúmulo de erros
           (transceiver OK mas sem nó no barramento) de falha real de hardware.
           Se os contadores já estão elevados, a fila está cheia porque o
           obd2_task encheu com frames sem ACK → barramento sem nó.
           Se os contadores estão limpos, não há justificativa para a fila estar
           cheia → provavelmente o transceiver está desconectado. */
        if (st.tx_error_counter >= 96 || st.bus_error_count > 50) {
            out->result = CAN_DIAG_ERRO_BUS;
        } else {
            out->result = CAN_DIAG_TRANSCEIVER_DESCONECTADO;
        }
    } else if (st.tx_error_counter > 96 || st.rx_error_counter > 96 ||
               st.bus_error_count  > 50) {
        /* Frame aceito mas contadores já elevados (limiar error-passive = 128) */
        out->result = CAN_DIAG_ERRO_BUS;
    } else {
        /* Barramento saudável — distingue OK vs SEM_ECU pelo histórico do obd2_task */
        bool ecu_seen = false;
        if (xSemaphoreTake(g_obd2_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            ecu_seen = g_obd2_data.connected;
            xSemaphoreGive(g_obd2_mutex);
        }
        out->result = ecu_seen ? CAN_DIAG_OK : CAN_DIAG_SEM_ECU;
    }

    xSemaphoreGive(s_bus_mutex);
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/*  Main polling task                                                   */
/* ------------------------------------------------------------------ */
void obd2_task(void *arg)
{
    obd2_data_t temp = {0};
    uint8_t     data[8], len;
    uint16_t    dtc_ticks = 0;

    ESP_LOGI(TAG, "OBD-II polling task started");

    while (1) {
        /* Acquire bus mutex (blocks if clear-DTC is running) */
        if (xSemaphoreTake(s_bus_mutex, pdMS_TO_TICKS(200)) != pdTRUE) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        /* --- RPM: connectivity probe --- */
        temp.connected = false;
        if (obd2_query(0x01, OBD2_PID_RPM, data, &len) == ESP_OK) {
            temp.connected = true;
            temp.rpm = ((data[3] * 256.0f) + data[4]) / 4.0f;
        }

        if (temp.connected) {
/* Skip PID if ECU already returned 0x7F; on 0x7F mark it for future skips */
#define POLL(pid, expr) do { \
    if (!pid_is_unsupported(pid)) { \
        esp_err_t _r = obd2_query(0x01, (pid), data, &len); \
        if      (_r == ESP_OK)   { (expr); } \
        else if (_r == ESP_FAIL) { mark_pid_unsupported(pid); } \
    } \
} while(0)

            POLL(OBD2_PID_ENGINE_LOAD,
                 temp.engine_load    = (data[3] / 255.0f) * 100.0f);
            POLL(OBD2_PID_COOLANT_TEMP,
                 temp.coolant_temp   = (float)data[3] - 40.0f);
            POLL(OBD2_PID_INTAKE_PRESSURE,
                 temp.intake_pressure = (float)data[3]);
            POLL(OBD2_PID_SPEED,
                 temp.speed          = (float)data[3]);
            POLL(OBD2_PID_TIMING_ADVANCE,
                 temp.timing_advance = (data[3] / 2.0f) - 64.0f);
            POLL(OBD2_PID_INTAKE_TEMP,
                 temp.intake_temp    = (float)data[3] - 40.0f);
            POLL(OBD2_PID_MAF_RATE,
                 temp.maf_rate       = ((data[3] * 256.0f) + data[4]) / 100.0f);
            POLL(OBD2_PID_THROTTLE,
                 temp.throttle       = (data[3] / 255.0f) * 100.0f);
            POLL(OBD2_PID_FUEL_LEVEL,
                 temp.fuel_level     = (data[3] / 255.0f) * 100.0f);
            POLL(OBD2_PID_MODULE_VOLTAGE,
                 temp.module_voltage = ((data[3] * 256.0f) + data[4]) / 1000.0f);
            POLL(OBD2_PID_FUEL_TYPE,
                 temp.fuel_type      = data[3]);
            POLL(OBD2_PID_ETHANOL_PCT,
                 temp.ethanol_pct    = data[3] / 2.55f);
            POLL(OBD2_PID_OIL_TEMP,
                 temp.oil_temp       = (float)data[3] - 40.0f);
            /* Byte A: tensão O2 (0–1.275 V, resolução 5 mV/count → ×5 = mV)
               Byte B: STFT (não usado aqui)                                  */
            POLL(OBD2_PID_O2_B1S1,
                 temp.lambda1_mv     = data[3] * 5.0f);
            POLL(OBD2_PID_O2_B1S2,
                 temp.lambda2_mv     = data[3] * 5.0f);

#undef POLL

            /* ---- Mode 22 — Tempo de injeção (IAW 4CFR proprietário) ---- */
            if (!s_m22_inj_na) {
                uint8_t m22d[4] = {0};
                uint8_t m22len  = 0;
                esp_err_t m22r  = obd2_query_m22(M22_PID_INJ_TIME, m22d, &m22len);
                if (m22r == ESP_OK && m22len >= 2) {
                    /* Fórmula provável: raw16 × 0.001 ms (1 µs/count)
                       A confirmar após scan — ajuste M22_PID_INJ_TIME se necessário */
                    temp.inj_time_ms = ((m22d[0] * 256.0f) + m22d[1]) * 0.001f;
                } else if (m22r == ESP_FAIL) {
                    /* ECU respondeu NRC — PID não suportado nesta ECU */
                    s_m22_inj_na     = true;
                    temp.inj_time_ms = NAN;
                }
                /* timeout → mantém último valor válido, tenta no próximo ciclo */
            } else {
                temp.inj_time_ms = NAN;
            }

            /* Read DTCs every ~10 s (100 cycles × 100 ms) */
            if (++dtc_ticks >= 100) {
                dtc_ticks = 0;
                poll_dtcs(&temp);
            }
            /* Set NAN/0 for PIDs the ECU confirmed as not supported (0x7F) */
            if (pid_is_unsupported(OBD2_PID_OIL_TEMP))      temp.oil_temp       = NAN;
            if (pid_is_unsupported(OBD2_PID_FUEL_LEVEL))     temp.fuel_level     = NAN;
            if (pid_is_unsupported(OBD2_PID_MODULE_VOLTAGE)) temp.module_voltage = NAN;
            if (pid_is_unsupported(OBD2_PID_ETHANOL_PCT))    temp.ethanol_pct    = NAN;
            if (pid_is_unsupported(OBD2_PID_FUEL_TYPE))      temp.fuel_type      = 0;
            if (pid_is_unsupported(OBD2_PID_O2_B1S1))        temp.lambda1_mv     = NAN;
            if (pid_is_unsupported(OBD2_PID_O2_B1S2))        temp.lambda2_mv     = NAN;

        } else {
            /* Reset fast-moving values when disconnected */
            temp.rpm         = 0;
            temp.speed       = 0;
            temp.throttle    = 0;
            temp.fuel_type   = 0;
            temp.lambda1_mv  = NAN;
            temp.lambda2_mv  = NAN;
            temp.inj_time_ms = NAN;
            /* Clear unsupported flags so next connection re-probes each PID */
            reset_pid_support();
            s_m22_inj_na = false;
        }

        temp.last_update_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;

        xSemaphoreGive(s_bus_mutex);

        /* Publish to shared struct */
        if (xSemaphoreTake(g_obd2_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            memcpy(&g_obd2_data, &temp, sizeof(obd2_data_t));
            xSemaphoreGive(g_obd2_mutex);
        }

        vTaskDelay(pdMS_TO_TICKS(temp.connected ? 100 : 1000));
    }
}
