/**
 * @file telemetry_task.c
 * @brief Collect GPS / IMU / barometer data, pack and send at 10 Hz.
 */
#include "telemetry_task.h"

#include <math.h>
#include <string.h>

#define GPS_STALE_MS 2000u
#define VZ_ALPHA     0.3f   /* low-pass factor for baro vertical speed */

float tlm_baro_altitude_m(float p_pa, float p0_pa)
{
    if (p_pa <= 0.0f || p0_pa <= 0.0f) return 0.0f;
    return 44330.0f * (1.0f - powf(p_pa / p0_pa, 0.1902949f)); /* 1/5.255 */
}

void tlm_task_init(tlm_task_t *t, const tlm_hooks_t *hooks, float pad_pressure_pa)
{
    memset(t, 0, sizeof(*t));
    t->hooks = *hooks;
    t->p0_pa = pad_pressure_pa;
}

void tlm_task_on_gps(tlm_task_t *t, const gps_fix_t *fix)
{
    t->gps = *fix;
    t->gps_rx_ms = t->hooks.millis();
}

void tlm_task_tick(tlm_task_t *t)
{
    const uint32_t now = t->hooks.millis();
    tlm_flight_t d;
    memset(&d, 0, sizeof(d));
    d.seq = t->seq++;
    d.t_ms = now;

    imu_sample_t imu = { 0 };
    if (t->hooks.read_imu && t->hooks.read_imu(&imu) == 0 && imu.ok) {
        d.ax_mg = tlm_sat16(imu.ax_g * 1000.0f);
        d.ay_mg = tlm_sat16(imu.ay_g * 1000.0f);
        d.az_mg = tlm_sat16(imu.az_g * 1000.0f);
        d.flags |= TLM_F_IMU_OK;
    }

    baro_sample_t baro = { 0 };
    if (t->hooks.read_baro && t->hooks.read_baro(&baro) == 0 && baro.ok) {
        const float alt = tlm_baro_altitude_m(baro.pressure_pa, t->p0_pa);
        if (t->last_alt_ms != 0 && now > t->last_alt_ms) {
            const float vz = (alt - t->last_alt_m) * 1000.0f / (float)(now - t->last_alt_ms);
            t->vz_filt += VZ_ALPHA * (vz - t->vz_filt);
        }
        t->last_alt_m = alt;
        t->last_alt_ms = now;
        d.baro_alt_dm = tlm_round32(alt * 10.0);
        d.pressure_pa = (uint32_t)lrintf(baro.pressure_pa);
        d.temp_cdeg = tlm_sat16(baro.temp_c * 100.0f);
        d.vz_dms = tlm_sat16(t->vz_filt * 10.0f);
        d.flags |= TLM_F_BARO_OK;
    }

    if (t->gps_rx_ms != 0 && now - t->gps_rx_ms < GPS_STALE_MS && t->gps.fix > 0) {
        d.lat_e7 = t->gps.lat_e7;
        d.lon_e7 = t->gps.lon_e7;
        d.gps_alt_dm = t->gps.alt_dm;
        d.sats = t->gps.sats;
        d.fix = 3;
        d.flags |= TLM_F_GPS_OK;
    }

    if (t->hooks.flight_state) d.state = t->hooks.flight_state();
    if (t->hooks.recovery_flags) d.flags |= t->hooks.recovery_flags();

    uint8_t frame[TLM_FRAME_SIZE];
    tlm_pack(frame, &d);
    if (t->hooks.radio_send(frame, TLM_FRAME_SIZE) == 0) t->sent++;
    else t->send_busy++; /* previous DMA transfer not finished: drop, never block */
}
