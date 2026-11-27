/**
 * @file telemetry_task.h
 * @brief 10 Hz telemetry scheduler on the STM32 flight computer.
 *
 * The sensor drivers belong to the avionics firmware; this module only needs
 * the small read interface below, which keeps it testable on the host.
 */
#ifndef TELEMETRY_TASK_H
#define TELEMETRY_TASK_H

#include <stdint.h>

#include "gps_nmea.h"
#include "telemetry.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float ax_g, ay_g, az_g;   /* body acceleration, g                    */
    int   ok;
} imu_sample_t;

typedef struct {
    float pressure_pa;
    float temp_c;
    int   ok;
} baro_sample_t;

/** Hooks implemented by the avionics firmware / board support package. */
typedef struct {
    uint32_t (*millis)(void);
    int      (*read_imu)(imu_sample_t *out);
    int      (*read_baro)(baro_sample_t *out);
    uint8_t  (*flight_state)(void);
    uint8_t  (*recovery_flags)(void);           /* TLM_F_DROGUE | TLM_F_MAIN */
    int      (*radio_send)(const uint8_t *buf, uint16_t len); /* non-blocking (DMA) */
} tlm_hooks_t;

typedef struct {
    tlm_hooks_t hooks;
    gps_fix_t   gps;
    uint32_t    gps_rx_ms;     /* time of last valid GGA                 */
    float       p0_pa;         /* pad reference pressure                 */
    float       last_alt_m;
    uint32_t    last_alt_ms;
    float       vz_filt;       /* low-pass vertical speed, m/s           */
    uint16_t    seq;
    uint32_t    sent;
    uint32_t    send_busy;     /* radio/DMA still busy -> frame skipped  */
} tlm_task_t;

void  tlm_task_init(tlm_task_t *t, const tlm_hooks_t *hooks, float pad_pressure_pa);
void  tlm_task_on_gps(tlm_task_t *t, const gps_fix_t *fix);
/** Call from the main loop when the 10 Hz timer flag is set. */
void  tlm_task_tick(tlm_task_t *t);

/** International barometric formula, metres above the reference pressure. */
float tlm_baro_altitude_m(float p_pa, float p0_pa);

#ifdef __cplusplus
}
#endif

#endif /* TELEMETRY_TASK_H */
