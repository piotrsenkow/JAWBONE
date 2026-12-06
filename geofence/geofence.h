/*
 * Geofence: per-fix decision to stay silent, and which 2 m APRS frequency to use.
 *
 * C port of src/picoballoon_telemetry/geofence (the Python reference). Same table, same
 * rules, checked against the reference point by point (firmware/tests/check_vectors.c).
 *
 * Not legal advice. The no-transmit list is hobby practice and derived data; a US
 * license does not authorize transmitting over any other country. See
 * docs/findings/03-photo-balloon-tech.md.
 *
 * Built for an RP2040 (Cortex-M0+, no FPU):
 *   - Integer only. Positions are int32 microdegrees (1e-6 degree).
 *   - No heap, no globals written, no libc beyond <stdint.h>, <stdbool.h>, <stddef.h>.
 *   - The region table is const data in flash (geofence_regions.c, generated).
 *   - int64 multiplies in the polygon test go through libgcc on the M0+. A full decision
 *     with today's table is well under a few thousand instructions (estimate, not
 *     measured on hardware).
 *
 * JAWBONE stores position as _i64_lat_100k and _i64_lon_100k. Despite the name the unit
 * is 1e-7 degree (GPStime.c line 167, and WSPRbeacon.c line 292 multiplies by 1e-7;
 * JAWBONE commit 7da7629136). Convert with gf_from_1e7().
 */
#ifndef PICOBALLOON_GEOFENCE_H
#define PICOBALLOON_GEOFENCE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GF_MICRO 1000000L

/* Region kinds. */
#define GF_NO_TX 0u /* stay silent inside */
#define GF_APRS 1u  /* use this region's 2 m APRS frequency inside */

/* Special values of gf_decision.aprs_region. */
#define GF_REGION_NONE (-1)    /* silent: no APRS frequency */
#define GF_REGION_DEFAULT (-2) /* no APRS region matched: the table default */

/* A table holds at most this many regions, one bit each in gf_decision.matched. */
#define GF_MAX_REGIONS 32

typedef struct {
    int32_t lat; /* microdegrees */
    int32_t lon; /* microdegrees; may run past +-180 degrees to cross the antimeridian */
} gf_point;

/* Closed ring: first point equals last, at least 4 points. */
typedef struct {
    const gf_point *points;
    uint16_t n_points;
} gf_ring;

typedef struct {
    const char *name;
    uint8_t kind;            /* GF_NO_TX or GF_APRS */
    uint32_t aprs_hz;        /* 0 for GF_NO_TX */
    const char (*grids)[5];  /* 4-character squares, upper case, NUL-terminated */
    uint16_t n_grids;
    const gf_ring *rings;
    uint16_t n_rings;
} gf_region;

typedef struct {
    const gf_region *regions;
    uint8_t n_regions;        /* at most GF_MAX_REGIONS */
    uint32_t aprs_default_hz; /* used when no APRS region matches; 0 for none */
} gf_table;

typedef struct {
    bool valid;            /* false when latitude is out of range; silent is then true */
    bool silent;           /* true: do not transmit on any band */
    uint32_t matched;      /* bit i set when region i contains the point */
    uint32_t aprs_hz;      /* 0 while silent */
    int8_t aprs_region;    /* region index, GF_REGION_DEFAULT, or GF_REGION_NONE */
    char locator[7];       /* 6-character locator such as "FN31pr"; "" when not valid */
} gf_decision;

/* The table generated from regions.toml. */
extern const gf_table gf_default_table;

/*
 * Decide for one GPS fix. lat in [-90, 90] degrees as microdegrees; lon any value, wrapped
 * into [-180, 180).
 *
 * Silent if any no-transmit region contains the point, or if the latitude is out of
 * range (fail safe). Otherwise the APRS frequency comes from the last matching APRS
 * region in table order (utrak's rule), else the table default.
 */
gf_decision gf_decide(const gf_table *table, int32_t lat_u, int32_t lon_u);

/*
 * Maidenhead locator of the square holding the point. precision is 4 or 6. Writes
 * precision characters plus NUL into out, which must hold 7 bytes. Returns false, and
 * writes "", for a latitude out of range or a bad precision.
 */
bool gf_locator(int32_t lat_u, int32_t lon_u, int precision, char out[7]);

/* True if the closed ring contains the point, testing lon, lon + 360 and lon - 360. */
bool gf_ring_contains(const gf_ring *ring, int32_t lat_u, int32_t lon_u);

/* Wrap a longitude in microdegrees into [-180, 180) degrees. */
int32_t gf_wrap_lon(int64_t lon_u);

/* 1e-7 degree (JAWBONE's _i64_lat_100k and _i64_lon_100k) to microdegrees, floored. */
int32_t gf_from_1e7(int64_t value);

#ifdef __cplusplus
}
#endif

#endif /* PICOBALLOON_GEOFENCE_H */
