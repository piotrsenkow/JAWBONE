/* Host tests for slot_timing.c: every schedule with every start time, against a
   second-by-second simulation of the stock scheduler's test
   (schedule[minute] == 1 && second == 0). */
#include "check.h"
#include "slot_timing.h"

/* Step the clock one second at a time until the stock test passes. */
static int simulate(const int schedule[10], int minute, int second, int *digit)
{
    for (int waited = 0; waited <= 600; waited++) {
        if (schedule[minute] == 1 && second == 0) {
            *digit = minute;
            return waited;
        }
        if (++second == 60) {
            second = 0;
            minute = (minute + 1) % 10;
        }
    }
    return -1;
}

static void test_exhaustive(void)
{
    /* Values other than 1 (later packets, no packet) must never start a slot. */
    static const int other[] = {-1, 0, 2, 3, 4, 5};
    int mismatches = 0;
    for (int mask = 0; mask < 1024; mask++) {
        int schedule[10];
        for (int d = 0; d < 10; d++) {
            schedule[d] = (mask >> d) & 1 ? 1 : other[(d + mask) % 6];
        }
        for (int minute = 0; minute < 10; minute++) {
            for (int second = 0; second < 60; second++) {
                int want_digit = -1;
                int got_digit = -1;
                int want = simulate(schedule, minute, second, &want_digit);
                int got = slot_seconds_until(schedule, minute, second, &got_digit);
                if (got != want || (want >= 0 && got_digit != want_digit)) {
                    mismatches++;
                }
            }
        }
    }
    CHECK_EQ(mismatches, 0);
}

static void test_examples(void)
{
    int s[10] = {1, -1, 2, -1, -1, -1, -1, -1, -1, -1}; /* window at minute 0, 2 packets */
    int digit = -1;
    CHECK_EQ(slot_seconds_until(s, 0, 0, &digit), 0);
    CHECK_EQ(digit, 0);
    CHECK_EQ(slot_seconds_until(s, 0, 1, &digit), 599);
    CHECK_EQ(slot_seconds_until(s, 4, 30, &digit), 330); /* GPS fixed at 4:30, slot at 10:00 */
    CHECK_EQ(slot_seconds_until(s, 9, 59, NULL), 1);

    int none[10] = {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1};
    CHECK_EQ(slot_seconds_until(none, 3, 0, &digit), -1);

    CHECK_EQ(slot_seconds_until(s, 0, 60, &digit), -1); /* leap second: caller falls back */
    CHECK_EQ(slot_seconds_until(s, 10, 0, &digit), -1);
    CHECK_EQ(slot_seconds_until(s, -1, 0, &digit), -1);
    CHECK_EQ(slot_seconds_until(NULL, 0, 0, &digit), -1);
}

int main(void)
{
    test_examples();
    test_exhaustive();
    return check_report("test_slot_timing");
}
