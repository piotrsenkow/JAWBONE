#include "slot_timing.h"

#include <stddef.h>

int slot_seconds_until(const int schedule[10], int minute_digit, int second, int *slot_digit)
{
    if (schedule == NULL || minute_digit < 0 || minute_digit > 9 || second < 0 || second > 59) {
        return -1;
    }
    /* k = 10 is the same minute digit in the next 10-minute cycle. */
    for (int k = 0; k <= 10; k++) {
        int d = (minute_digit + k) % 10;
        if (schedule[d] != 1) {
            continue;
        }
        if (k == 0 && second != 0) {
            continue; /* this minute's slot has already started */
        }
        if (slot_digit != NULL) {
            *slot_digit = d;
        }
        return k * 60 - second;
    }
    return -1;
}
