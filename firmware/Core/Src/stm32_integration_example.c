/**
 * @file stm32_integration_example.c
 * @brief How the telemetry task is wired into an STM32CubeIDE project.
 *
 * This file shows the integration points only (timer, UART DMA, GPS RX).
 * Peripheral names (htim6, huart1 = RF module, huart2 = GPS) follow the
 * CubeMX configuration described in docs/FIRMWARE.md. Sensor drivers and the
 * flight-state logic belong to the avionics firmware and are referenced
 * through extern functions.
 *
 * Build: add Core/Src/telemetry.c, gps_nmea.c, telemetry_task.c and this file
 * to the CubeIDE project and define USE_TELEMETRY_EXAMPLE.
 */
#ifdef USE_TELEMETRY_EXAMPLE

#include "main.h"            /* CubeMX generated: HAL handles, pins */
#include "gps_nmea.h"
#include "telemetry_task.h"

extern TIM_HandleTypeDef  htim6;   /* 10 Hz update interrupt              */
extern UART_HandleTypeDef huart1;  /* long range RF module, 57600 8N1      */
extern UART_HandleTypeDef huart2;  /* GPS receiver, 9600/115200 8N1        */

/* provided by the avionics firmware */
extern int     avionics_read_imu(imu_sample_t *out);
extern int     avionics_read_baro(baro_sample_t *out);
extern uint8_t avionics_flight_state(void);
extern uint8_t avionics_recovery_flags(void);
extern float   avionics_pad_pressure_pa(void);

static tlm_task_t     g_tlm;
static nmea_parser_t  g_nmea;
static volatile uint8_t g_tick_10hz;
static uint8_t        g_gps_byte;
static uint8_t        g_tx_buf[TLM_FRAME_SIZE];   /* DMA must not use a stack buffer */

static uint32_t board_millis(void) { return HAL_GetTick(); }

static int radio_send(const uint8_t *buf, uint16_t len)
{
    if (huart1.gState != HAL_UART_STATE_READY) return -1;   /* previous frame still in flight */
    for (uint16_t i = 0; i < len; ++i) g_tx_buf[i] = buf[i];
    return HAL_UART_Transmit_DMA(&huart1, g_tx_buf, len) == HAL_OK ? 0 : -1;
}

void telemetry_app_init(void)
{
    const tlm_hooks_t hooks = {
        .millis = board_millis,
        .read_imu = avionics_read_imu,
        .read_baro = avionics_read_baro,
        .flight_state = avionics_flight_state,
        .recovery_flags = avionics_recovery_flags,
        .radio_send = radio_send,
    };
    tlm_task_init(&g_tlm, &hooks, avionics_pad_pressure_pa());
    nmea_init(&g_nmea);
    HAL_UART_Receive_IT(&huart2, &g_gps_byte, 1);
    HAL_TIM_Base_Start_IT(&htim6);   /* PSC/ARR set for 10 Hz in CubeMX */
}

/* main loop: while (1) { telemetry_app_poll(); ...other avionics tasks... } */
void telemetry_app_poll(void)
{
    if (g_tick_10hz) {
        g_tick_10hz = 0;
        tlm_task_tick(&g_tlm);
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == htim6.Instance) g_tick_10hz = 1;   /* keep ISR short */
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == huart2.Instance) {
        gps_fix_t fix;
        if (nmea_feed(&g_nmea, (char)g_gps_byte, &fix)) tlm_task_on_gps(&g_tlm, &fix);
        HAL_UART_Receive_IT(&huart2, &g_gps_byte, 1);
    }
}

#endif /* USE_TELEMETRY_EXAMPLE */
