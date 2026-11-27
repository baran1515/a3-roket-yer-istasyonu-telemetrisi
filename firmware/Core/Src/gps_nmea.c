/**
 * @file gps_nmea.c
 * @brief NMEA GGA parsing without sscanf/strtod (small code size, no heap).
 */
#include "gps_nmea.h"

#include <string.h>

void nmea_init(nmea_parser_t *p)
{
    memset(p, 0, sizeof(*p));
}

static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

/* Checksum = XOR of all chars between '$' and '*'. */
static int checksum_ok(const char *s)
{
    if (*s != '$') return 0;
    uint8_t x = 0;
    const char *q = s + 1;
    while (*q && *q != '*') x ^= (uint8_t)*q++;
    if (*q != '*') return 0;
    const int h = hexval(q[1]), l = hexval(q[2]);
    return h >= 0 && l >= 0 && x == (uint8_t)((h << 4) | l);
}

/* Parse a decimal "123.4567" into an integer scaled by 10^frac_digits. */
static int64_t parse_fixed(const char *s, const char *end, int frac_digits)
{
    int64_t v = 0;
    int neg = 0, frac = -1;
    if (s < end && *s == '-') { neg = 1; ++s; }
    for (; s < end; ++s) {
        if (*s == '.') { frac = 0; continue; }
        if (*s < '0' || *s > '9') break;
        if (frac >= 0) {
            if (frac >= frac_digits) continue; /* truncate extra digits */
            ++frac;
        }
        v = v * 10 + (*s - '0');
    }
    if (frac < 0) frac = 0;
    for (; frac < frac_digits; ++frac) v *= 10;
    return neg ? -v : v;
}

/* NMEA "ddmm.mmmm" (deg_digits = 2) / "dddmm.mmmm" (3) -> degrees * 1e7 */
static int32_t parse_coord(const char *s, const char *end, int deg_digits)
{
    if (end - s < deg_digits + 2) return 0;
    int32_t deg = 0;
    for (int i = 0; i < deg_digits; ++i) deg = deg * 10 + (s[i] - '0');
    const int64_t min_e7 = parse_fixed(s + deg_digits, end, 7);  /* minutes * 1e7 */
    return (int32_t)(deg * 10000000LL + min_e7 / 60);
}

int nmea_parse_gga(const char *s, gps_fix_t *out)
{
    if (!checksum_ok(s)) return -1;
    if (strncmp(s + 3, "GGA,", 4) != 0) return -2; /* $GPGGA, $GNGGA, ... */

    const char *f[15] = { 0 };
    const char *e[15] = { 0 };
    int k = 0;
    const char *q = s + 7;
    f[0] = q;
    while (*q && *q != '*' && k < 14) {
        if (*q == ',') { e[k] = q; f[++k] = q + 1; }
        ++q;
    }
    if (k < 9) return -3;
    e[k] = q;

    /* field index: 0 time, 1 lat, 2 N/S, 3 lon, 4 E/W, 5 quality, 6 sats, 7 hdop, 8 alt */
    gps_fix_t g;
    memset(&g, 0, sizeof(g));
    if (e[0] - f[0] >= 6) {
        const int64_t t = parse_fixed(f[0], e[0], 3);           /* hhmmss.sss * 1000 */
        const uint32_t hh = (uint32_t)(t / 10000000), mm = (uint32_t)(t / 100000 % 100);
        const uint32_t ss_ms = (uint32_t)(t % 100000);
        g.utc_ms = (hh * 3600u + mm * 60u) * 1000u + ss_ms;
    }
    g.fix  = (uint8_t)parse_fixed(f[5], e[5], 0);
    g.sats = (uint8_t)parse_fixed(f[6], e[6], 0);
    g.hdop_x100 = (uint16_t)parse_fixed(f[7], e[7], 2);
    if (g.fix > 0) {
        g.lat_e7 = parse_coord(f[1], e[1], 2);
        if (*f[2] == 'S') g.lat_e7 = -g.lat_e7;
        g.lon_e7 = parse_coord(f[3], e[3], 3);
        if (*f[4] == 'W') g.lon_e7 = -g.lon_e7;
        g.alt_dm = (int32_t)parse_fixed(f[8], e[8], 1);
    }
    *out = g;
    return 0;
}

int nmea_feed(nmea_parser_t *p, char c, gps_fix_t *out)
{
    if (c == '$') p->n = 0;                 /* start of sentence: resync */
    if (c == '\r' || c == '\n') {
        if (p->n == 0) return 0;
        p->line[p->n] = '\0';
        p->n = 0;
        const int r = nmea_parse_gga(p->line, out);
        if (r == 0) { p->sentences_ok++; return 1; }
        if (r == -1) p->checksum_errors++;
        return 0;
    }
    if (p->n < NMEA_MAX_LINE - 1) p->line[p->n++] = c;
    else p->n = 0;                          /* overlong garbage */
    return 0;
}
