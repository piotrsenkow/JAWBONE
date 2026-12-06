/*
 * Smoke test for the vendored geofence library. The full tests, including 56,000
 * reference points from the Python implementation, live with its source in the
 * picoballoon-telemetry repo (firmware/tests).
 */
#include "check.h"
#include "geofence.h"

int main(void)
{
    /* London, as JAWBONE stores it (1e-7 degree). */
    gf_decision d = gf_decide(&gf_default_table, gf_from_1e7(515070000LL), gf_from_1e7(-1280000LL));
    CHECK(d.valid);
    CHECK(d.silent);

    /* Chicago. */
    d = gf_decide(&gf_default_table, gf_from_1e7(418800000LL), gf_from_1e7(-876300000LL));
    CHECK(!d.silent);

    /* Pyongyang. */
    d = gf_decide(&gf_default_table, gf_from_1e7(390400000LL), gf_from_1e7(1257600000LL));
    CHECK(d.silent);

    /* Impossible latitude: silent. */
    d = gf_decide(&gf_default_table, gf_from_1e7(950000000LL), 0);
    CHECK(d.silent);
    return check_report("test_geofence_smoke");
}
