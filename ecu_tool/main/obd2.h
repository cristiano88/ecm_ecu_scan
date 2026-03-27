#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_err.h"
#include <stdint.h>
#include <stdbool.h>

/* ---------- OBD-II Service 01 PIDs ---------- */
#define OBD2_PID_ENGINE_LOAD      0x04
#define OBD2_PID_COOLANT_TEMP     0x05
#define OBD2_PID_O2_B1S1          0x14   /* Sonda lambda Banco1 Sensor1 — tensão (mV) */
#define OBD2_PID_O2_B1S2          0x15   /* Sonda lambda Banco1 Sensor2 — tensão (mV) */
#define OBD2_PID_INTAKE_PRESSURE  0x0B
#define OBD2_PID_RPM              0x0C
#define OBD2_PID_SPEED            0x0D
#define OBD2_PID_TIMING_ADVANCE   0x0E
#define OBD2_PID_INTAKE_TEMP      0x0F
#define OBD2_PID_MAF_RATE         0x10
#define OBD2_PID_THROTTLE         0x11
#define OBD2_PID_FUEL_LEVEL       0x2F
#define OBD2_PID_MODULE_VOLTAGE   0x42
#define OBD2_PID_FUEL_TYPE        0x51
#define OBD2_PID_ETHANOL_PCT      0x52
#define OBD2_PID_OIL_TEMP         0x5C

/* ---------- Mode 22 PIDs proprietários (IAW 4CFR.QR) ---------- */
/* Confirmar via scan — ajustar se necessário                      */
#define M22_PID_INJ_TIME          0x1122  /* Tempo de injeção — ms */

#define OBD2_MAX_DTCS  15

/* Shared live-data structure */
typedef struct {
    float   rpm;
    float   speed;           /* km/h  */
    float   coolant_temp;    /* °C    */
    float   intake_temp;     /* °C    */
    float   oil_temp;        /* °C    */
    float   engine_load;     /* %     */
    float   throttle;        /* %     */
    float   fuel_level;      /* %     */
    float   intake_pressure; /* kPa   */
    float   maf_rate;        /* g/s   */
    float   timing_advance;  /* °BTDC */
    float   module_voltage;  /* V     */
    float   ethanol_pct;     /* %     */
    float   lambda1_mv;      /* mV    — Mode 01 PID 0x14, B1S1; NAN=não suportado */
    float   lambda2_mv;      /* mV    — Mode 01 PID 0x15, B1S2; NAN=não suportado */
    float   inj_time_ms;     /* ms    — Mode 22 M22_PID_INJ_TIME; NAN=não confirmado */
    uint8_t fuel_type;       /* SAE J1979 code; 0 = não suportado */
    bool    mil_on;
    uint8_t dtc_count;
    char    dtcs[OBD2_MAX_DTCS][6]; /* "P0123\0" */
    bool    connected;
    uint32_t last_update_ms;
} obd2_data_t;

extern obd2_data_t       g_obd2_data;
extern SemaphoreHandle_t g_obd2_mutex;

esp_err_t obd2_init(void);
void      obd2_task(void *arg);
esp_err_t obd2_clear_dtcs(void);

/* ---------- Mode 22 Scan (PIDs proprietários) ---------- */
#define OBD2_M22_SCAN_MAX  64

typedef struct {
    uint16_t pid;
    uint8_t  raw[4];
    uint8_t  len;         /* bytes de dado válidos em raw[] */
} obd2_m22_hit_t;

typedef enum {
    OBD2_SCAN_IDLE    = 0,
    OBD2_SCAN_RUNNING = 1,
    OBD2_SCAN_DONE    = 2,
} obd2_scan_state_t;

typedef struct {
    obd2_scan_state_t state;
    uint16_t          scanned;      /* PIDs já testados */
    uint16_t          total;        /* total de candidatos */
    uint16_t          found;        /* PIDs que responderam */
    uint32_t          duration_ms;
    obd2_m22_hit_t    hits[OBD2_M22_SCAN_MAX];
} obd2_m22_scan_t;

extern obd2_m22_scan_t    g_m22_scan;
extern SemaphoreHandle_t  g_m22_scan_mutex;

esp_err_t obd2_start_m22_scan(void);

/* ---------- CAN transceiver diagnostic ---------- */

typedef enum {
    CAN_DIAG_OK = 0,                    /* Barramento ativo, ECU respondendo  */
    CAN_DIAG_SEM_ECU,                   /* Barramento OK, ECU não responde    */
    CAN_DIAG_ERRO_BUS,                  /* Bus-off ou contadores críticos     */
    CAN_DIAG_TRANSCEIVER_DESCONECTADO,  /* twai_transmit() rejeitado          */
} can_diag_result_t;

typedef struct {
    can_diag_result_t result;
    int      bus_state;         /* twai_state_t cast para int               */
    uint32_t tx_error_counter;
    uint32_t rx_error_counter;
    uint32_t bus_error_count;
    uint32_t arb_lost_count;
    uint32_t rx_missed_count;
    bool     tx_queued;         /* true se frame de teste foi aceito pelo TWAI */
    esp_err_t tx_err;           /* valor bruto retornado por twai_transmit()   */
} obd2_can_diag_t;

esp_err_t obd2_run_can_diag(obd2_can_diag_t *out);
