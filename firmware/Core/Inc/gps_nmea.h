/**
 * @file gps_nmea.h
 * @brief Minimal, allocation-free NMEA GGA parser fed byte by byte from the
 *        GPS UART RX interrupt / DMA ring buffer.
 */
#ifndef GPS_NMEA_H
#define GPS_NMEA_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NMEA_MAX_LINE 96

typedef struct {
    int32_t  lat_e7;
    int32_t  lon_e7;
    int32_t  alt_dm;     /* MSL */
    uint8_t  fix;        /* GGA quality: 0 invalid, 1 GPS, 2 DGPS ... */
    uint8_t  sats;
    uint16_t hdop_x100;
    uint32_t utc_ms;     /* time of day */
} gps_fix_t;

typedef struct {
    char     line[NMEA_MAX_LINE];
    uint8_t  n;
    uint32_t sentences_ok;
    uint32_t checksum_errors;
} nmea_parser_t;

void nmea_init(nmea_parser_t *p);

/** Feed one byte. @return 1 when a valid GGA sentence updated @p out. */
int nmea_feed(nmea_parser_t *p, char c, gps_fix_t *out);

/** Parse a full sentence (with or without trailing CR/LF). */
int nmea_parse_gga(const char *sentence, gps_fix_t *out);

#ifdef __cplusplus
}
#endif

#endif /* GPS_NMEA_H */
