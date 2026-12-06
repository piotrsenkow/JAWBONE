/*
 * Geofence decision, integer only. Mirrors src/picoballoon_telemetry/geofence/
 * (decide.py, geometry.py, maidenhead.py). Keep the two in step; the vector check in
 * firmware/tests catches drift.
 */
#include "geofence.h"

#define TURN (360L * GF_MICRO)
#define HALF_TURN (180L * GF_MICRO)
#define QUARTER_TURN (90L * GF_MICRO)

/* Maidenhead square sizes in microdegrees. */
#define FIELD_LON (20L * GF_MICRO)
#define FIELD_LAT (10L * GF_MICRO)
#define SQUARE_LON (2L * GF_MICRO)
#define SQUARE_LAT (1L * GF_MICRO)

int32_t gf_wrap_lon(int64_t lon_u)
{
    int64_t x = (lon_u + HALF_TURN) % TURN;
    if (x < 0) {
        x += TURN;
    }
    return (int32_t)(x - HALF_TURN);
}

int32_t gf_from_1e7(int64_t value)
{
    int64_t q = value / 10;
    if (value % 10 < 0) {
        q -= 1; /* floor, not truncation, so the point stays in its square */
    }
    return (int32_t)q;
}

bool gf_locator(int32_t lat_u, int32_t lon_u, int precision, char out[7])
{
    out[0] = '\0';
    if ((precision != 4 && precision != 6) || lat_u < -QUARTER_TURN || lat_u > QUARTER_TURN) {
        return false;
    }

    /* x in [0, 360) and y in [0, 180) degrees. Latitude 90 counts as just below 90. */
    int32_t x = gf_wrap_lon(lon_u) + (int32_t)HALF_TURN;
    int32_t y = lat_u + (int32_t)QUARTER_TURN;
    if (y > (int32_t)(2 * QUARTER_TURN) - 1) {
        y = (int32_t)(2 * QUARTER_TURN) - 1;
    }

    int32_t fx = x / (int32_t)FIELD_LON;
    int32_t fy = y / (int32_t)FIELD_LAT;
    x -= fx * (int32_t)FIELD_LON;
    y -= fy * (int32_t)FIELD_LAT;
    int32_t sx = x / (int32_t)SQUARE_LON;
    int32_t sy = y / (int32_t)SQUARE_LAT;

    out[0] = (char)('A' + fx);
    out[1] = (char)('A' + fy);
    out[2] = (char)('0' + sx);
    out[3] = (char)('0' + sy);
    out[4] = '\0';
    if (precision == 6) {
        x -= sx * (int32_t)SQUARE_LON;
        y -= sy * (int32_t)SQUARE_LAT;
        /* Subsquare: 2/24 degree of longitude, 1/24 degree of latitude. */
        int32_t ux = x * 12 / (int32_t)GF_MICRO;
        int32_t uy = y * 24 / (int32_t)GF_MICRO;
        out[4] = (char)('a' + (ux > 23 ? 23 : ux));
        out[5] = (char)('a' + (uy > 23 ? 23 : uy));
        out[6] = '\0';
    }
    return true;
}

static bool in_ring(const gf_ring *ring, int64_t lat, int64_t lon)
{
    bool inside = false;
    for (uint16_t i = 1; i < ring->n_points; i++) {
        int64_t y1 = ring->points[i - 1].lat;
        int64_t x1 = ring->points[i - 1].lon;
        int64_t y2 = ring->points[i].lat;
        int64_t x2 = ring->points[i].lon;
        if ((y1 > lat) != (y2 > lat)) {
            int64_t dy = y2 - y1; /* never 0 here */
            int64_t lhs = (lon - x1) * dy;
            int64_t rhs = (x2 - x1) * (lat - y1);
            if (dy > 0 ? lhs < rhs : lhs > rhs) {
                inside = !inside;
            }
        }
    }
    return inside;
}

bool gf_ring_contains(const gf_ring *ring, int32_t lat_u, int32_t lon_u)
{
    return in_ring(ring, lat_u, lon_u) || in_ring(ring, lat_u, (int64_t)lon_u + TURN) ||
           in_ring(ring, lat_u, (int64_t)lon_u - TURN);
}

static bool same_square(const char *a, const char *b)
{
    return a[0] == b[0] && a[1] == b[1] && a[2] == b[2] && a[3] == b[3];
}

static bool region_contains(const gf_region *r, const char square[5], int32_t lat_u,
                            int32_t lon_u)
{
    for (uint16_t i = 0; i < r->n_grids; i++) {
        if (same_square(r->grids[i], square)) {
            return true;
        }
    }
    for (uint16_t i = 0; i < r->n_rings; i++) {
        if (gf_ring_contains(&r->rings[i], lat_u, lon_u)) {
            return true;
        }
    }
    return false;
}

gf_decision gf_decide(const gf_table *table, int32_t lat_u, int32_t lon_u)
{
    gf_decision d = {
        .valid = false,
        .silent = true,
        .matched = 0,
        .aprs_hz = 0,
        .aprs_region = GF_REGION_NONE,
        .locator = "",
    };
    if (table == NULL || table->n_regions > GF_MAX_REGIONS) {
        return d;
    }
    int32_t lon = gf_wrap_lon(lon_u);
    if (!gf_locator(lat_u, lon, 6, d.locator)) {
        return d;
    }
    d.valid = true;

    char square[5] = {d.locator[0], d.locator[1], d.locator[2], d.locator[3], '\0'};
    bool no_tx = false;
    int last_aprs = GF_REGION_DEFAULT;
    for (uint8_t i = 0; i < table->n_regions; i++) {
        const gf_region *r = &table->regions[i];
        if (!region_contains(r, square, lat_u, lon)) {
            continue;
        }
        d.matched |= 1u << i;
        if (r->kind == GF_NO_TX) {
            no_tx = true;
        } else if (r->kind == GF_APRS) {
            last_aprs = i;
        }
    }
    if (no_tx) {
        return d;
    }

    d.silent = false;
    if (last_aprs >= 0) {
        d.aprs_hz = table->regions[last_aprs].aprs_hz;
        d.aprs_region = (int8_t)last_aprs;
    } else {
        d.aprs_hz = table->aprs_default_hz;
        d.aprs_region = GF_REGION_DEFAULT;
    }
    return d;
}
