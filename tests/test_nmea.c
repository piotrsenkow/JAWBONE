/* Host tests for nmea.c. */
#include <stdio.h>
#include <string.h>

#include "check.h"
#include "nmea.h"

/* Classic NMEA examples, checksums confirmed independently. */
static const char *GGA = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47";
static const char *RMC =
    "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A";
static const char *GGA_NO_FIX = "$GNGGA,,,,,,0,00,25.5,,,,,,*64";

/* Build "$body*hh" with a correct checksum. */
static const char *sentence(const char *body)
{
    static char out[160];
    unsigned sum = 0;
    for (const char *p = body; *p; p++) {
        sum ^= (unsigned char)*p;
    }
    snprintf(out, sizeof out, "$%s*%02X", body, sum);
    return out;
}

static void test_checksum(void)
{
    CHECK(nmea_checksum_ok(GGA));
    CHECK(nmea_checksum_ok(RMC));
    CHECK(nmea_checksum_ok(GGA_NO_FIX));

    char bad[100];
    strcpy(bad, GGA);
    bad[20] = '9'; /* one latitude digit changed on the wire */
    CHECK(!nmea_checksum_ok(bad));

    CHECK(!nmea_checksum_ok("$GPGGA,123519,4807.038,N"));   /* no checksum */
    CHECK(!nmea_checksum_ok("$GPGGA,123519*4"));             /* one hex digit */
    CHECK(!nmea_checksum_ok("$GPGGA,123519*ZZ"));
    CHECK(!nmea_checksum_ok("GPGGA,123519*47"));             /* no '$' */
    CHECK(!nmea_checksum_ok(NULL));

    char lower[100];
    strcpy(lower, RMC);
    lower[strlen(lower) - 1] = 'a'; /* lower-case hex is accepted */
    CHECK(nmea_checksum_ok(lower));

    char crlf[100];
    snprintf(crlf, sizeof crlf, "%s\r\n", GGA);
    CHECK(nmea_checksum_ok(crlf));
}

static void test_type(void)
{
    CHECK(nmea_is_type(GGA, "GGA"));
    CHECK(nmea_is_type(GGA_NO_FIX, "GGA"));
    CHECK(!nmea_is_type(GGA, "RMC"));
    CHECK(nmea_is_type(RMC, "RMC"));
    CHECK(!nmea_is_type("$GPGGAX,1*00", "GGA"));
    CHECK(!nmea_is_type("$PUBX,00*00", "GGA"));
    CHECK(!nmea_is_type("$G", "GGA"));
}

static int feed(nmea_line *l, const char *text, char found[][NMEA_MAX_LINE + 1], int max)
{
    int n = 0;
    for (const char *p = text; *p; p++) {
        if (nmea_line_push(l, *p) && n < max) {
            strcpy(found[n++], l->buf);
        }
    }
    return n;
}

static void test_line_assembly(void)
{
    nmea_line l = {0};
    char found[4][NMEA_MAX_LINE + 1];

    int n = feed(&l, "noise$GPGGA,1*00\r\n$GPRMC,2*00\r\n", found, 4);
    CHECK_EQ(n, 2);
    CHECK_STR(found[0], "$GPGGA,1*00");
    CHECK_STR(found[1], "$GPRMC,2*00");

    /* A lost line ending costs one sentence, not two. */
    n = feed(&l, "$GPGGA,trunc$GPRMC,3*00\n", found, 4);
    CHECK_EQ(n, 1);
    CHECK_STR(found[0], "$GPRMC,3*00");

    /* Too long: dropped, and the next sentence still arrives. */
    char longline[300] = "$GPXXX,";
    memset(longline + 7, 'A', 200);
    longline[207] = '\0';
    strcat(longline, "\n$GPGGA,4*00\n");
    n = feed(&l, longline, found, 4);
    CHECK_EQ(n, 1);
    CHECK_STR(found[0], "$GPGGA,4*00");

    /* Blank lines produce nothing. */
    CHECK_EQ(feed(&l, "\r\n\r\n", found, 4), 0);
}

static void test_coord(void)
{
    int64_t v;
    CHECK(nmea_coord_to_1e7("4807.038", 2, &v));
    CHECK_EQ(v, 481173000);
    CHECK(nmea_coord_to_1e7("01131.000", 3, &v));
    CHECK_EQ(v, 115166667);
    CHECK(nmea_coord_to_1e7("0000.00000", 2, &v));
    CHECK_EQ(v, 0);
    CHECK(nmea_coord_to_1e7("17959.99999", 3, &v));
    CHECK_EQ(v, 1799999998);
    CHECK(nmea_coord_to_1e7("4807", 2, &v)); /* no decimals */
    CHECK_EQ(v, 481166667);

    CHECK(!nmea_coord_to_1e7("", 2, &v));
    CHECK(!nmea_coord_to_1e7("48", 2, &v));
    CHECK(!nmea_coord_to_1e7("48a7.038", 2, &v));
    CHECK(!nmea_coord_to_1e7("4807.03x", 2, &v));
    CHECK(!nmea_coord_to_1e7("4867.000", 2, &v)); /* 67 minutes */

    /* Matches the stock firmware's double arithmetic to within 1e-7 degree. */
    int worst = 0;
    for (int deg = 0; deg < 90; deg += 7) {
        for (long m = 0; m < 6000000; m += 12347) { /* minutes x 1e5 */
            char field[24];
            snprintf(field, sizeof field, "%02d%02ld.%05ld", deg, m / 100000, m % 100000);
            int64_t ours;
            CHECK(nmea_coord_to_1e7(field, 2, &ours));
            double minutes = (double)m / 100000.0;
            int64_t stock = (int64_t)(.5f + 1e5 * ((100 * deg) + minutes / 0.6));
            int64_t diff = ours > stock ? ours - stock : stock - ours;
            if (diff > worst) {
                worst = (int)diff;
            }
        }
    }
    CHECK(worst <= 1);
}

static void test_gga(void)
{
    nmea_gga g;
    CHECK(nmea_parse_gga(GGA, &g));
    CHECK(g.has_time);
    CHECK_EQ(g.hour, 12);
    CHECK_EQ(g.minute, 35);
    CHECK_EQ(g.second, 19);
    CHECK_STR(g.hhmmss, "123519");
    CHECK_EQ(g.fix_quality, 1);
    CHECK_EQ(g.sat_count, 8);
    CHECK(g.has_position);
    CHECK_EQ(g.lat_1e7, 481173000);
    CHECK_EQ(g.lon_1e7, 115166667);
    CHECK(g.has_altitude);
    CHECK(g.altitude_m > 545.3f && g.altitude_m < 545.5f);

    /* Southern and western hemispheres; GN talker; fractional seconds. */
    CHECK(nmea_parse_gga(
        sentence("GNGGA,235959.00,3352.2000,S,15112.6000,W,1,12,0.8,12000.5,M,0.0,M,,"),
        &g));
    CHECK_EQ(g.second, 59);
    CHECK_EQ(g.lat_1e7, -338700000);
    CHECK_EQ(g.lon_1e7, -1512100000);
    CHECK(g.altitude_m > 12000.4f && g.altitude_m < 12000.6f);

    /* Cold start: no time, no fix, no position. */
    CHECK(nmea_parse_gga(GGA_NO_FIX, &g));
    CHECK(!g.has_time);
    CHECK_EQ(g.fix_quality, 0);
    CHECK(!g.has_position);
    CHECK(!g.has_altitude);

    /* Time but no fix yet: time is usable, position is not. */
    CHECK(nmea_parse_gga(sentence("GNGGA,080000.000,,,,,0,03,,,,,,,"), &g));
    CHECK(g.has_time);
    CHECK(!g.has_position);

    /* Fix flag set but a bad hemisphere: no position. */
    CHECK(nmea_parse_gga(sentence("GNGGA,080000,4807.038,X,01131.000,E,1,08,0.9,545.4,M,,M,,"),
                         &g));
    CHECK(!g.has_position);

    /* Damaged sentence: rejected outright. */
    char bad[100];
    strcpy(bad, GGA);
    bad[9] = '4';
    CHECK(!nmea_parse_gga(bad, &g));
    CHECK(!nmea_parse_gga(RMC, &g));
}

static void test_rmc(void)
{
    double knots = -1;
    CHECK(nmea_parse_rmc_knots(RMC, &knots));
    CHECK(knots > 22.39 && knots < 22.41);

    knots = -1;
    CHECK(!nmea_parse_rmc_knots(sentence("GNRMC,,V,,,,,,,,,,N"), &knots));
    CHECK(knots == -1); /* untouched when absent */
    CHECK(!nmea_parse_rmc_knots(GGA, &knots));
}

int main(void)
{
    test_checksum();
    test_type();
    test_line_assembly();
    test_coord();
    test_gga();
    test_rmc();
    return check_report("test_nmea");
}
