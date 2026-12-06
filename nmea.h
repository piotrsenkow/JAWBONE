/*
 * NMEA 0183 parsing for the GPS receiver (ATGM336H), with no Pico SDK dependency so
 * it can be tested on a PC (tests/test_nmea.c).
 *
 * Every sentence must carry a valid checksum before any field is used. A sentence
 * damaged on the serial line is dropped instead of producing a wrong position or time.
 */
#ifndef JAWBONE_NMEA_H
#define JAWBONE_NMEA_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Longest sentence kept. NMEA allows 82 characters; some receivers send more. */
#define NMEA_MAX_LINE 127

/* Collects characters into whole sentences, from '$' to end of line. */
typedef struct {
    char buf[NMEA_MAX_LINE + 1];
    uint16_t len;
    bool in_sentence;
} nmea_line;

/*
 * Feed one character. Returns true when buf holds a complete sentence, NUL-terminated,
 * without the line ending. A '$' always starts a new sentence, so a lost line ending
 * costs one sentence. Overlong sentences are dropped.
 */
bool nmea_line_push(nmea_line *line, char c);

/* True if the sentence has the form $....*hh and the checksum matches. */
bool nmea_checksum_ok(const char *sentence);

/* True if the sentence is "$ttTYP," for any two-letter talker ID tt, e.g. TYP = "GGA". */
bool nmea_is_type(const char *sentence, const char *type);

/* Fields of a GGA sentence. A field that was empty or malformed has its has_ flag false. */
typedef struct {
    bool has_time;
    uint8_t hour;
    uint8_t minute;
    uint8_t second;
    char hhmmss[7];      /* "hhmmss", NUL-terminated */

    uint8_t fix_quality; /* 0 means no fix */
    uint8_t sat_count;

    bool has_position;   /* only set when fix_quality > 0 and both fields parse */
    int64_t lat_1e7;     /* degrees x 1e7, north positive */
    int64_t lon_1e7;     /* degrees x 1e7, east positive */

    bool has_altitude;
    float altitude_m;
} nmea_gga;

/* Parse a GGA sentence. Returns false if it is not GGA or its checksum fails. */
bool nmea_parse_gga(const char *sentence, nmea_gga *out);

/* Speed over ground in knots from an RMC sentence. Returns false if absent or invalid. */
bool nmea_parse_rmc_knots(const char *sentence, double *knots);

/*
 * "ddmm.mmmm" (deg_digits = 2) or "dddmm.mmmm" (deg_digits = 3) to degrees x 1e7, rounded
 * half up, unsigned. Up to 7 decimals of minutes are used. Returns false if malformed.
 */
bool nmea_coord_to_1e7(const char *field, int deg_digits, int64_t *out);

#ifdef __cplusplus
}
#endif

#endif /* JAWBONE_NMEA_H */
