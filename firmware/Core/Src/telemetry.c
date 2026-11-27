/**
 * @file telemetry.c
 * @brief Packing / unpacking of the rocket telemetry frame. HAL independent,
 *        compiled both for the STM32 target and for host unit tests.
 */
#include "telemetry.h"

#include <math.h>

static void w16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void w32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static uint16_t r16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t r32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

uint16_t tlm_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    while (len--) {
        crc ^= (uint16_t)(*data++) << 8;
        for (int i = 0; i < 8; ++i)
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
    }
    return crc;
}

size_t tlm_pack(uint8_t o[TLM_FRAME_SIZE], const tlm_flight_t *d)
{
    o[0] = TLM_SYNC0;
    o[1] = TLM_SYNC1;
    o[2] = (uint8_t)TLM_PAYLOAD_SIZE;
    o[3] = TLM_MSG_FLIGHT;
    uint8_t *p = o + TLM_HEADER_SIZE;
    w16(p + 0, d->seq);
    w32(p + 2, d->t_ms);
    w32(p + 6, (uint32_t)d->lat_e7);
    w32(p + 10, (uint32_t)d->lon_e7);
    w32(p + 14, (uint32_t)d->gps_alt_dm);
    w32(p + 18, (uint32_t)d->baro_alt_dm);
    w32(p + 22, d->pressure_pa);
    w16(p + 26, (uint16_t)d->temp_cdeg);
    w16(p + 28, (uint16_t)d->ax_mg);
    w16(p + 30, (uint16_t)d->ay_mg);
    w16(p + 32, (uint16_t)d->az_mg);
    w16(p + 34, (uint16_t)d->vz_dms);
    p[36] = d->state;
    p[37] = d->sats;
    p[38] = d->fix;
    p[39] = d->flags;
    p[40] = 0;
    p[41] = 0;
    /* CRC covers len, msg_id and payload (sync bytes excluded) */
    w16(o + TLM_HEADER_SIZE + TLM_PAYLOAD_SIZE, tlm_crc16(o + 2, 2u + TLM_PAYLOAD_SIZE));
    return TLM_FRAME_SIZE;
}

int tlm_unpack(const uint8_t in[TLM_FRAME_SIZE], tlm_flight_t *d)
{
    if (in[0] != TLM_SYNC0 || in[1] != TLM_SYNC1 || in[2] != TLM_PAYLOAD_SIZE || in[3] != TLM_MSG_FLIGHT)
        return -1;
    if (tlm_crc16(in + 2, 2u + TLM_PAYLOAD_SIZE) != r16(in + TLM_HEADER_SIZE + TLM_PAYLOAD_SIZE))
        return -2;
    const uint8_t *p = in + TLM_HEADER_SIZE;
    d->seq         = r16(p + 0);
    d->t_ms        = r32(p + 2);
    d->lat_e7      = (int32_t)r32(p + 6);
    d->lon_e7      = (int32_t)r32(p + 10);
    d->gps_alt_dm  = (int32_t)r32(p + 14);
    d->baro_alt_dm = (int32_t)r32(p + 18);
    d->pressure_pa = r32(p + 22);
    d->temp_cdeg   = (int16_t)r16(p + 26);
    d->ax_mg       = (int16_t)r16(p + 28);
    d->ay_mg       = (int16_t)r16(p + 30);
    d->az_mg       = (int16_t)r16(p + 32);
    d->vz_dms      = (int16_t)r16(p + 34);
    d->state       = p[36];
    d->sats        = p[37];
    d->fix         = p[38];
    d->flags       = p[39];
    return 0;
}

int16_t tlm_sat16(float v)
{
    if (v > 32767.0f) return 32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)lrintf(v);
}

int32_t tlm_round32(double v)
{
    if (v > 2147483647.0) return 2147483647;
    if (v < -2147483648.0) return (int32_t)(-2147483647 - 1);
    return (int32_t)lround(v);
}
