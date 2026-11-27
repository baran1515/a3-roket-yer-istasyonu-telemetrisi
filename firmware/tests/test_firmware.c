/**
 * @file test_firmware.c
 * @brief Host unit tests for the HAL-independent firmware modules.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "gps_nmea.h"
#include "telemetry.h"
#include "telemetry_task.h"

static int g_run = 0, g_fail = 0;
#define CHECK(c) do { g_run++; if (!(c)) { g_fail++; printf("  FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)

static tlm_flight_t sample(void)
{
    tlm_flight_t d = { 0 };
    d.seq = 513; d.t_ms = 123456;
    d.lat_e7 = 397654321; d.lon_e7 = 325432109;
    d.gps_alt_dm = 9876; d.baro_alt_dm = 45720;
    d.pressure_pa = 57182; d.temp_cdeg = -1234;
    d.ax_mg = -15000; d.ay_mg = 12; d.az_mg = 980; d.vz_dms = 2950;
    d.state = FS_COAST; d.sats = 11; d.fix = 3;
    d.flags = TLM_F_BARO_OK | TLM_F_IMU_OK | TLM_F_GPS_OK;
    return d;
}

static void test_pack_roundtrip(void)
{
    uint8_t f[TLM_FRAME_SIZE];
    tlm_flight_t a = sample(), b;
    CHECK(tlm_pack(f, &a) == 48);
    CHECK(f[0] == 0xAA && f[1] == 0x55 && f[2] == 42);
    CHECK(tlm_unpack(f, &b) == 0);
    CHECK(memcmp(&a, &b, sizeof(a)) == 0);
}

static void test_crc_detects_bitflip(void)
{
    uint8_t f[TLM_FRAME_SIZE];
    tlm_flight_t a = sample(), b;
    tlm_pack(f, &a);
    f[20] ^= 0x01;
    CHECK(tlm_unpack(f, &b) == -2);
    f[20] ^= 0x01;
    f[0] = 0x00;
    CHECK(tlm_unpack(f, &b) == -1);
    const uint8_t v[] = "123456789";
    CHECK(tlm_crc16(v, 9) == 0x29B1);
}

static void test_saturation(void)
{
    CHECK(tlm_sat16(40000.0f) == 32767);
    CHECK(tlm_sat16(-40000.0f) == -32768);
    CHECK(tlm_sat16(12.6f) == 13);
}

static void test_nmea(void)
{
    gps_fix_t g;
    const char *s = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47";
    CHECK(nmea_parse_gga(s, &g) == 0);
    CHECK(g.lat_e7 == 481173000);
    CHECK(g.lon_e7 == 115166666);
    CHECK(g.alt_dm == 5454);
    CHECK(g.sats == 8 && g.fix == 1 && g.hdop_x100 == 90);
    CHECK(g.utc_ms == 45319000u);

    CHECK(nmea_parse_gga("$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*48", &g) == -1);

    /* byte stream with garbage + other sentence + GGA */
    const char *stream = "xx\r\n$GPRMC,1*00\r\n$GPGGA,123519,4807.038,S,01131.000,W,1,08,0.9,545.4,M,46.9,M,,*48\r\n";
    nmea_parser_t p;
    nmea_init(&p);
    int got = 0;
    for (const char *c = stream; *c; ++c) got += nmea_feed(&p, *c, &g);
    CHECK(got == 1);
    CHECK(g.lat_e7 == -481173000 && g.lon_e7 == -115166666);   /* S / W */
    CHECK(p.checksum_errors == 2);                              /* "xx", bad RMC */
}

static void test_baro(void)
{
    CHECK(fabsf(tlm_baro_altitude_m(101325.0f, 101325.0f)) < 0.01f);
    /* ISA: 15,000 ft = 4572 m  -> ~57,200 Pa */
    const float h = tlm_baro_altitude_m(57182.0f, 101325.0f);
    CHECK(h > 4500.0f && h < 4650.0f);
}

/* ---- task with mock hooks ---- */
static uint32_t m_now;
static uint8_t  m_last[TLM_FRAME_SIZE];
static int      m_busy;
static uint32_t mock_millis(void) { return m_now; }
static int mock_imu(imu_sample_t *o) { o->ax_g = -1.0f; o->ay_g = 0; o->az_g = 0; o->ok = 1; return 0; }
static int mock_baro(baro_sample_t *o) { o->pressure_pa = 101325.0f - (float)m_now * 0.12f; o->temp_c = 20; o->ok = 1; return 0; }
static uint8_t mock_state(void) { return FS_BOOST; }
static int mock_send(const uint8_t *b, uint16_t n) { if (m_busy) return -1; memcpy(m_last, b, n); return 0; }

static void test_task(void)
{
    tlm_task_t t;
    const tlm_hooks_t h = { mock_millis, mock_imu, mock_baro, mock_state, NULL, mock_send };
    tlm_task_init(&t, &h, 101325.0f);
    gps_fix_t g = { 397000000, 325000000, 9000, 1, 9, 80, 0 };
    m_now = 1000;
    tlm_task_on_gps(&t, &g);
    for (int i = 0; i < 10; ++i) { m_now += 100; tlm_task_tick(&t); }

    tlm_flight_t d;
    CHECK(tlm_unpack(m_last, &d) == 0);
    CHECK(d.seq == 9);
    CHECK(d.state == FS_BOOST);
    CHECK(d.ax_mg == -1000);
    CHECK(d.lat_e7 == 397000000 && d.sats == 9);
    CHECK(d.flags & TLM_F_GPS_OK);
    CHECK(d.baro_alt_dm > 0 && d.vz_dms > 0);   /* pressure falling -> climbing */
    CHECK(t.sent == 10);

    m_now += 5000;                               /* GPS becomes stale */
    tlm_task_tick(&t);
    tlm_unpack(m_last, &d);
    CHECK(!(d.flags & TLM_F_GPS_OK) && d.lat_e7 == 0);

    m_busy = 1;                                  /* DMA busy -> frame dropped, no block */
    tlm_task_tick(&t);
    CHECK(t.send_busy == 1);
}

int main(void)
{
    test_pack_roundtrip();
    test_crc_detects_bitflip();
    test_saturation();
    test_nmea();
    test_baro();
    test_task();
    printf("%d checks, %d failed\n", g_run, g_fail);
    return g_fail ? 1 : 0;
}
