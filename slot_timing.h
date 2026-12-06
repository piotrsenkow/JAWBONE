/*
 * When the next transmission slot starts, from GPS time. Pure C, no Pico SDK, host-tested
 * in tests/test_slot_timing.c.
 *
 * A slot starts at second 0 of a minute whose last digit d has schedule[d] == 1 (the first
 * packet of a window), as in the stock scheduler (WSPRbeacon.c, SEQ 35 and 50).
 */
#ifndef SLOT_TIMING_H
#define SLOT_TIMING_H

/* Seconds from (last digit of the minute, second) to the next slot start. 0 means a slot
   starts at exactly this second. -1 if the schedule has no slot or the input is out of
   range (second 60, a leap second, included). *slot_digit, if not NULL, gets the last digit
   of the slot's minute. */
int slot_seconds_until(const int schedule[10], int minute_digit, int second, int *slot_digit);

#endif
