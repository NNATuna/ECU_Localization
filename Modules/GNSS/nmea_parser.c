#include "nmea_parser.h"
#include "app_config.h"
#include <string.h>

static int hex_digit(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}
/* Decimal without signs/exponents/locale; rejects overflow and trailing junk. */
static bool decimal(const char *s, double max, double *out)
{
    double n = 0.0, scale = 0.1;
    bool dot = false, digit = false;
    for (; *s; ++s) {
        if (*s == '.' && !dot) { dot = true; continue; }
        if (*s < '0' || *s > '9') return false;
        digit = true;
        if (dot) { n += (*s - '0') * scale; scale *= 0.1; }
        else n = n * 10.0 + (*s - '0');
        if (n > max) return false;
    }
    *out = n;
    return digit;
}
static bool integer(const char *s, unsigned max, unsigned *out)
{
    unsigned n = 0;
    if (!*s) return false;
    for (; *s; ++s) {
        if (*s < '0' || *s > '9') return false;
        n = n * 10U + (unsigned)(*s - '0');
        if (n > max) return false;
    }
    *out = n;
    return true;
}
static bool utc(const char *s, uint32_t *out)
{
    double t;
    unsigned h, m;
    unsigned i;
    if (strlen(s) < 6U || (s[6] && s[6] != '.') || !decimal(s, 235959.999, &t)) return false;
    for (i = 0; i < 6U; ++i) if (s[i] < '0' || s[i] > '9') return false;
    h = (unsigned)t / 10000U;
    m = ((unsigned)t / 100U) % 100U;
    t -= h * 10000U + m * 100U;
    if (h > 23U || m > 59U || t >= 60.0) return false;
    *out = (h * 3600U + m * 60U) * 1000U + (uint32_t)(t * 1000.0 + 0.0001);
    return true;
}
static bool coordinate(const char *s, const char *hemisphere, bool lon, int32_t *out)
{
    double raw, minutes, degrees;
    unsigned d, width = lon ? 5U : 4U;
    size_t n = strlen(s);
    if (n < width || (n > width && s[width] != '.') || strlen(hemisphere) != 1U) return false;
    if (!decimal(s, lon ? 18000.0 : 9000.0, &raw)) return false;
    d = (unsigned)(raw / 100.0);
    minutes = raw - d * 100.0;
    if (minutes >= 60.0 || (d == (lon ? 180U : 90U) && minutes != 0.0)) return false;
    degrees = d + minutes / 60.0;
    *out = (int32_t)(degrees * 1e7 + 0.5);
    if ((!lon && *hemisphere == 'S') || (lon && *hemisphere == 'W')) *out = -*out;
    else if ((!lon && *hemisphere != 'N') || (lon && *hemisphere != 'E')) return false;
    return true;
}
nmea_result_t nmea_parse(const char *line, size_t length, uint32_t now, gnss_data_t *out)
{
    char buffer[APP_NMEA_LINE_SIZE], *f[24], *star;
    size_t i, count = 1;
    uint8_t checksum = 0;
    int hi, lo;
    unsigned q = 0, sats = 255, date;
    double hdop;
    bool gga, fix, same_epoch;
    gnss_data_t next;
    if (!line || !out || length < 10U || length >= sizeof(buffer)) return NMEA_INVALID;
    while (length && (line[length - 1U] == '\r' || line[length - 1U] == '\n')) --length;
    if (line[0] != '$' || length < 10U || line[length - 3U] != '*') return NMEA_INVALID;
    hi = hex_digit(line[length - 2U]); lo = hex_digit(line[length - 1U]);
    if (hi < 0 || lo < 0) return NMEA_INVALID;
    for (i = 1; i < length - 3U; ++i) {
        if ((unsigned char)line[i] < 32U || (unsigned char)line[i] > 126U) return NMEA_INVALID;
        checksum ^= (uint8_t)line[i];
    }
    if (checksum != (uint8_t)((hi << 4) | lo)) return NMEA_INVALID;
    memcpy(buffer, line + 1, length - 4U); buffer[length - 4U] = '\0';
    f[0] = buffer;
    for (star = buffer; *star; ++star) {
        if (*star == ',') {
            if (count == sizeof(f) / sizeof(f[0])) return NMEA_INVALID;
            *star = '\0'; f[count++] = star + 1;
        }
    }
    if (strlen(f[0]) != 5U) return NMEA_IGNORED;
    gga = strcmp(f[0] + 2, "GGA") == 0;
    if (!gga && strcmp(f[0] + 2, "RMC") != 0) return NMEA_IGNORED;
    if (count < 10U) return NMEA_INVALID;
    next = *out;
    next.utc_valid = utc(f[1], &next.utc_ms);
    if (!next.utc_valid) return NMEA_INVALID;
    same_epoch = out->utc_valid && out->utc_ms == next.utc_ms;
    if (out->utc_valid && !same_epoch &&
        (next.utc_ms + 86400000UL - out->utc_ms) % 86400000UL > 43200000UL)
        return NMEA_IGNORED; /* Out of order; tolerate midnight rollover. */
    if (gga) {
        if (!same_epoch) next.date_valid = false; /* GGA has no date. */
        if (!integer(f[6], 8U, &q)) return NMEA_INVALID;
        if (*f[7] && !integer(f[7], 99U, &sats)) return NMEA_INVALID;
        next.fix_quality = (uint8_t)q;
        next.satellites = (uint8_t)sats;
        next.hdop_centi = UINT16_MAX;
        if (*f[8]) {
            if (!decimal(f[8], 655.34, &hdop)) return NMEA_INVALID;
            next.hdop_centi = (uint16_t)(hdop * 100.0 + 0.5);
        }
        if (!out->quality_seen || out->quality_utc_ms != next.utc_ms) {
            next.quality_valid = true; next.quality_ms = now;
            next.quality_utc_ms = next.utc_ms; next.quality_seen = true;
        }
        /* Reject estimated/manual/simulation positions as satellite fixes. */
        fix = q >= 1U && q <= 5U;
    } else {
        if (strlen(f[2]) != 1U || (*f[2] != 'A' && *f[2] != 'V')) return NMEA_INVALID;
        fix = *f[2] == 'A';
        if (count > 12U && *f[12]) {
            if (strlen(f[12]) != 1U || !strchr("ADRFPEMNS", *f[12])) return NMEA_INVALID;
            if (strchr("NEMS", *f[12])) fix = false;
        }
        next.date_valid = false;
        if (*f[9]) {
            static const unsigned days[] = {31,28,31,30,31,30,31,31,30,31,30,31};
            unsigned day, month, year, max_day;
            if (strlen(f[9]) != 6U || !integer(f[9], 311299U, &date)) return NMEA_INVALID;
            day = date / 10000U; month = date / 100U % 100U;
            if (day < 1U || day > 31U || month < 1U || month > 12U) return NMEA_INVALID;
            year = date % 100U; max_day = days[month - 1U];
            if (month == 2U && year % 4U == 0U) max_day++;
            if (day > max_day) return NMEA_INVALID;
            next.date_ddmmyy = date; next.date_valid = true;
        }
    }
    if (fix) {
        if (!coordinate(f[gga ? 2 : 3], f[gga ? 3 : 4], false, &next.latitude_e7) ||
            !coordinate(f[gga ? 4 : 5], f[gga ? 5 : 6], true, &next.longitude_e7)) return NMEA_INVALID;
        if (!same_epoch) sample_accept(&next.info, now);
        else {
            /* RMC/GGA for one UTC epoch enrich quality but are one sample.
             * A repeated old fix cannot revive an expired/invalid position. */
            next.latitude_e7 = out->latitude_e7; next.longitude_e7 = out->longitude_e7;
            fix = out->fix && out->info.valid;
        }
    } else {
        next.info.valid = false; next.info.status = SENSOR_NO_FIX;
        /* A no-fix report never refreshes the last position timestamp. */
    }
    next.fix = fix;
    next.report_ms = now; next.report_valid = true;
    *out = next;
    return NMEA_UPDATED;
}
