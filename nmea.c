/*
 * NMEA 0183 parsing. See nmea.h. Pure C11: no Pico SDK, no heap.
 */
#include "nmea.h"

#include <stdlib.h>
#include <string.h>

#define MAX_FIELDS 20

bool nmea_line_push(nmea_line *line, char c)
{
    if (c == '$') {
        line->buf[0] = '$';
        line->len = 1;
        line->in_sentence = true;
        return false;
    }
    if (!line->in_sentence) {
        return false;
    }
    if (c == '\r' || c == '\n') {
        line->buf[line->len] = '\0';
        line->in_sentence = false;
        return line->len > 1;
    }
    if (line->len >= NMEA_MAX_LINE) {
        line->in_sentence = false; /* too long: drop it, wait for the next '$' */
        return false;
    }
    line->buf[line->len++] = c;
    return false;
}

static int hex_value(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    return -1;
}

bool nmea_checksum_ok(const char *s)
{
    if (s == NULL || s[0] != '$') {
        return false;
    }
    uint8_t sum = 0;
    const char *p = s + 1;
    while (*p != '\0' && *p != '*') {
        sum ^= (uint8_t)*p;
        p++;
    }
    if (*p != '*') {
        return false;
    }
    int hi = hex_value(p[1]);
    int lo = p[1] ? hex_value(p[2]) : -1;
    if (hi < 0 || lo < 0) {
        return false;
    }
    char after = p[3];
    if (after != '\0' && after != '\r' && after != '\n') {
        return false;
    }
    return sum == (uint8_t)(hi * 16 + lo);
}

bool nmea_is_type(const char *s, const char *type)
{
    if (s == NULL || s[0] != '$' || s[1] == '\0' || s[2] == '\0') {
        return false;
    }
    size_t n = strlen(type);
    return strncmp(s + 3, type, n) == 0 && s[3 + n] == ',';
}

/*
 * Copy the sentence body (between "$" and "*") and split it at commas. Fields are
 * pointers into buf. Returns the number of fields, the first being the "ttTYP" tag.
 */
static int split_fields(const char *s, char *buf, size_t buf_size, char **fields)
{
    size_t n = 0;
    const char *p = s + 1;
    while (*p != '\0' && *p != '*' && n + 1 < buf_size) {
        buf[n++] = *p++;
    }
    buf[n] = '\0';

    int count = 0;
    char *start = buf;
    for (char *q = buf;; q++) {
        if (*q == ',' || *q == '\0') {
            bool end = (*q == '\0');
            *q = '\0';
            if (count < MAX_FIELDS) {
                fields[count++] = start;
            }
            if (end) {
                break;
            }
            start = q + 1;
        }
    }
    return count;
}

static bool all_digits(const char *s, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        if (s[i] < '0' || s[i] > '9') {
            return false;
        }
    }
    return true;
}

bool nmea_coord_to_1e7(const char *field, int deg_digits, int64_t *out)
{
    size_t len = strlen(field);
    size_t dd = (size_t)deg_digits;
    /* Need degrees plus two minute digits, e.g. "4807" or "01131". */
    if (len < dd + 2 || !all_digits(field, dd + 2)) {
        return false;
    }
    int64_t degrees = 0;
    for (size_t i = 0; i < dd; i++) {
        degrees = degrees * 10 + (field[i] - '0');
    }
    /* Minutes as an integer count of 1e-7 minute. */
    int64_t minutes = (field[dd] - '0') * 10 + (field[dd + 1] - '0');
    int64_t scaled = minutes;
    const char *p = field + dd + 2;
    int decimals = 0;
    if (*p == '.') {
        p++;
        while (*p >= '0' && *p <= '9') {
            if (decimals < 7) {
                scaled = scaled * 10 + (*p - '0');
                decimals++;
            }
            p++;
        }
    }
    if (*p != '\0') {
        return false;
    }
    for (; decimals < 7; decimals++) {
        scaled *= 10;
    }
    if (minutes >= 60 || degrees > 180) {
        return false;
    }
    /* degrees x 1e7 + minutes x 1e7 / 60, with minutes = scaled / 1e7. */
    *out = degrees * 10000000LL + (scaled + 30) / 60;
    return true;
}

bool nmea_parse_gga(const char *s, nmea_gga *out)
{
    memset(out, 0, sizeof *out);
    if (!nmea_is_type(s, "GGA") || !nmea_checksum_ok(s)) {
        return false;
    }
    char buf[NMEA_MAX_LINE + 1];
    char *f[MAX_FIELDS];
    int n = split_fields(s, buf, sizeof buf, f);
    if (n < 10) {
        return false;
    }
    /* f[1] time, f[2] lat, f[3] N/S, f[4] lon, f[5] E/W, f[6] fix, f[7] sats,
       f[8] HDOP, f[9] altitude. */
    if (strlen(f[1]) >= 6 && all_digits(f[1], 6)) {
        out->hour = (uint8_t)((f[1][0] - '0') * 10 + (f[1][1] - '0'));
        out->minute = (uint8_t)((f[1][2] - '0') * 10 + (f[1][3] - '0'));
        out->second = (uint8_t)((f[1][4] - '0') * 10 + (f[1][5] - '0'));
        memcpy(out->hhmmss, f[1], 6);
        out->hhmmss[6] = '\0';
        out->has_time = out->hour < 24 && out->minute < 60 && out->second < 61;
    }
    if (f[6][0] >= '0' && f[6][0] <= '9') {
        out->fix_quality = (uint8_t)(f[6][0] - '0');
    }
    out->sat_count = (uint8_t)atoi(f[7]);

    int64_t lat, lon;
    if (out->fix_quality > 0 && nmea_coord_to_1e7(f[2], 2, &lat) &&
        nmea_coord_to_1e7(f[4], 3, &lon) && (f[3][0] == 'N' || f[3][0] == 'S') &&
        (f[5][0] == 'E' || f[5][0] == 'W') && lat <= 900000000LL && lon <= 1800000000LL) {
        out->lat_1e7 = f[3][0] == 'S' ? -lat : lat;
        out->lon_1e7 = f[5][0] == 'W' ? -lon : lon;
        out->has_position = true;
    }
    if (f[9][0] != '\0') {
        char *end;
        float alt = strtof(f[9], &end);
        if (end != f[9] && *end == '\0') {
            out->altitude_m = alt;
            out->has_altitude = true;
        }
    }
    return true;
}

bool nmea_parse_rmc_knots(const char *s, double *knots)
{
    if (!nmea_is_type(s, "RMC") || !nmea_checksum_ok(s)) {
        return false;
    }
    char buf[NMEA_MAX_LINE + 1];
    char *f[MAX_FIELDS];
    int n = split_fields(s, buf, sizeof buf, f);
    /* f[7] is speed over ground in knots. */
    if (n < 8 || f[7][0] == '\0') {
        return false;
    }
    char *end;
    double v = strtod(f[7], &end);
    if (end == f[7] || *end != '\0' || v < 0) {
        return false;
    }
    *knots = v;
    return true;
}
