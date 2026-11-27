/**
 * @file telemetry.h
 * @brief Rocket telemetry packet (flight computer -> ground station).
 *
 * Frame layout (little-endian, 48 bytes total):
 *
 *  off size field         unit / scaling
 *   0   2   sync          0xAA 0x55
 *   2   1   len           payload length (=42)
 *   3   1   msg_id        0x01 = FLIGHT_DATA
 *   4   2   seq           packet counter (loss detection)
 *   6   4   t_ms          ms since boot
 *  10   4   lat_e7        deg * 1e7
 *  14   4   lon_e7        deg * 1e7
 *  18   4   gps_alt_dm    GPS altitude MSL, decimetres
 *  22   4   baro_alt_dm   barometric altitude AGL, decimetres
 *  26   4   pressure_pa   Pa
 *  30   2   temp_cdeg     0.01 degC
 *  32   2   ax_mg         acceleration X (body, along rocket axis), milli-g
 *  34   2   ay_mg
 *  36   2   az_mg
 *  38   2   vz_dms        vertical speed from baro, dm/s
 *  40   1   state         flight_state_t
 *  41   1   sats          GPS satellites used
 *  42   1   fix           0 none, 2 2D, 3 3D
 *  43   1   flags         bit0 baro ok, bit1 imu ok, bit2 gps ok, bit3 drogue, bit4 main
 *  44   2   reserved
 *  46   2   crc16         CRC-16/CCITT-FALSE over bytes [2 .. 45]
 *
 * At 10 Hz this is 480 B/s (3.84 kbps) before radio overhead.
 */
#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TLM_SYNC0          0xAAu
#define TLM_SYNC1          0x55u
#define TLM_MSG_FLIGHT     0x01u
#define TLM_HEADER_SIZE    4u     /* sync0 sync1 len msg_id                 */
#define TLM_PAYLOAD_SIZE   42u    /* seq .. reserved                        */
#define TLM_FRAME_SIZE     (TLM_HEADER_SIZE + TLM_PAYLOAD_SIZE + 2u) /* 48   */
#define TLM_RATE_HZ        10u

typedef enum {
    FS_PAD = 0,     /* on the launch pad, waiting for liftoff            */
    FS_BOOST,       /* motor burning                                     */
    FS_COAST,       /* burnout -> apogee                                 */
    FS_APOGEE,      /* apogee detected, drogue command                   */
    FS_DROGUE,      /* descent under drogue                              */
    FS_MAIN,        /* main parachute deployed                           */
    FS_LANDED
} flight_state_t;

enum {
    TLM_F_BARO_OK = 1u << 0,
    TLM_F_IMU_OK  = 1u << 1,
    TLM_F_GPS_OK  = 1u << 2,
    TLM_F_DROGUE  = 1u << 3,
    TLM_F_MAIN    = 1u << 4
};

/** Values in engineering-friendly integer units (no float on the wire). */
typedef struct {
    uint16_t seq;
    uint32_t t_ms;
    int32_t  lat_e7;
    int32_t  lon_e7;
    int32_t  gps_alt_dm;
    int32_t  baro_alt_dm;
    uint32_t pressure_pa;
    int16_t  temp_cdeg;
    int16_t  ax_mg, ay_mg, az_mg;
    int16_t  vz_dms;
    uint8_t  state;
    uint8_t  sats;
    uint8_t  fix;
    uint8_t  flags;
} tlm_flight_t;

uint16_t tlm_crc16(const uint8_t *data, size_t len);

/** Serialise @p d into @p out (must hold TLM_FRAME_SIZE bytes). */
size_t tlm_pack(uint8_t out[TLM_FRAME_SIZE], const tlm_flight_t *d);

/** Parse one complete frame. @return 0 ok, -1 sync/len, -2 crc. */
int tlm_unpack(const uint8_t in[TLM_FRAME_SIZE], tlm_flight_t *d);

/** Saturating helpers for float -> wire conversion on the flight computer. */
int16_t tlm_sat16(float v);
int32_t tlm_round32(double v);

#ifdef __cplusplus
}
#endif

#endif /* TELEMETRY_H */
