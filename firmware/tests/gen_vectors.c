/**
 * @file gen_vectors.c
 * @brief Writes test vectors (frame hex + field values) produced by the C
 *        packer. tests/test_cross_language.py decodes them with the Python
 *        ground-station parser to prove both sides agree bit for bit.
 *
 *   ./build/gen_vectors > build/vectors.txt
 */
#include <stdio.h>

#include "telemetry.h"

int main(void)
{
    for (int i = 0; i < 25; ++i) {
        tlm_flight_t d = { 0 };
        d.seq = (uint16_t)(65530 + i);                 /* crosses the 16-bit wrap */
        d.t_ms = 1000u * (uint32_t)i + 7u;
        d.lat_e7 = 397000000 + i * 1234;
        d.lon_e7 = -325000000 - i * 4321;              /* negative values */
        d.gps_alt_dm = 9000 + i * 450;
        d.baro_alt_dm = i * 1830;
        d.pressure_pa = 101325u - (uint32_t)i * 1800u;
        d.temp_cdeg = (int16_t)(2000 - i * 150);
        d.ax_mg = (int16_t)(-12000 + i * 900);
        d.ay_mg = (int16_t)(i % 3 - 1);
        d.az_mg = (int16_t)(i * 7);
        d.vz_dms = (int16_t)(3000 - i * 260);
        d.state = (uint8_t)(i / 4);
        d.sats = (uint8_t)(6 + i % 6);
        d.fix = 3;
        d.flags = (uint8_t)(i & 0x1F);

        uint8_t f[TLM_FRAME_SIZE];
        tlm_pack(f, &d);
        for (unsigned k = 0; k < TLM_FRAME_SIZE; ++k) printf("%02x", f[k]);
        printf(" %u %u %d %d %d %d %u %d %d %d %d %d %u %u %u %u\n", d.seq, d.t_ms, d.lat_e7,
               d.lon_e7, d.gps_alt_dm, d.baro_alt_dm, d.pressure_pa, d.temp_cdeg, d.ax_mg, d.ay_mg,
               d.az_mg, d.vz_dms, d.state, d.sats, d.fix, d.flags);
    }
    return 0;
}
