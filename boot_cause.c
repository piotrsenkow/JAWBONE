/*
 * Why the tracker last rebooted. See boot_cause.h.
 *
 * Mark layout in SCRATCH[0..3]:
 *   [0] BOOT_MARK_CRASH or BOOT_MARK_PLANNED
 *   [1] crash: pc; planned: why
 *   [2] crash: lr; planned: 0
 *   [3] check word, ~([0] ^ [1] ^ [2]), so a stray value is never read as a mark
 */
#include "boot_cause.h"

#include <stdbool.h>
#include <stddef.h>

#define BOOT_MARK_CRASH 0x4A42C0DEu   /* "JB" + C0DE */
#define BOOT_MARK_PLANNED 0x4A42B007u /* "JB" + B007 */

static uint32_t check_word(uint32_t a, uint32_t b, uint32_t c) { return ~(a ^ b ^ c); }

static void put_mark(volatile uint32_t scratch[4], uint32_t mark, uint32_t a, uint32_t b)
{
    scratch[0] = mark;
    scratch[1] = a;
    scratch[2] = b;
    scratch[3] = check_word(mark, a, b);
}

void boot_cause_mark_crash(volatile uint32_t scratch[4], uint32_t pc, uint32_t lr)
{
    put_mark(scratch, BOOT_MARK_CRASH, pc, lr);
}

void boot_cause_mark_planned(volatile uint32_t scratch[4], uint32_t why)
{
    put_mark(scratch, BOOT_MARK_PLANNED, why, 0);
}

void boot_cause_clear(volatile uint32_t scratch[4])
{
    for (int i = 0; i < 4; i++) {
        scratch[i] = 0;
    }
}

boot_cause boot_cause_classify(uint32_t chip_reset, uint32_t watchdog_reason,
                               const volatile uint32_t scratch[8])
{
    boot_cause bc = {BOOT_UNKNOWN, 0, 0, 0};

    if (watchdog_reason & (BOOT_CAUSE_WD_REASON_TIMER | BOOT_CAUSE_WD_REASON_FORCE)) {
        uint32_t s0 = scratch[0], s1 = scratch[1], s2 = scratch[2], s3 = scratch[3];
        bool marked = s3 == check_word(s0, s1, s2);
        if (marked && s0 == BOOT_MARK_CRASH) {
            bc.kind = BOOT_CRASH;
            bc.pc = s1;
            bc.lr = s2;
        } else if (marked && s0 == BOOT_MARK_PLANNED) {
            bc.kind = BOOT_PLANNED;
            bc.planned_why = s1;
        } else if (scratch[4] == BOOT_CAUSE_SDK_WATCHDOG_ENABLE_MAGIC) {
            bc.kind = BOOT_WATCHDOG_HANG;
        } else {
            bc.kind = BOOT_EXTERNAL;
        }
        return bc;
    }
    /* A hardware reset. Only one HAD_ flag should be set; if more are, the most specific wins. */
    if (chip_reset & BOOT_CAUSE_CHIP_HAD_PSM_RESTART) {
        bc.kind = BOOT_DEBUGGER;
    } else if (chip_reset & BOOT_CAUSE_CHIP_HAD_RUN) {
        bc.kind = BOOT_SUPPLY_DIP;
    } else if (chip_reset & BOOT_CAUSE_CHIP_HAD_POR) {
        bc.kind = BOOT_POWER_ON;
    }
    return bc;
}

const char *boot_cause_name(boot_cause_kind kind)
{
    switch (kind) {
    case BOOT_POWER_ON:
        return "power-on";
    case BOOT_SUPPLY_DIP:
        return "reset chip (3.3 V supply dipped)";
    case BOOT_DEBUGGER:
        return "debugger";
    case BOOT_WATCHDOG_HANG:
        return "watchdog (firmware hung)";
    case BOOT_CRASH:
        return "crash";
    case BOOT_PLANNED:
        return "planned reboot";
    case BOOT_EXTERNAL:
        return "reboot by boot ROM or host tool (after flashing?)";
    case BOOT_UNKNOWN:
        break;
    }
    return "unknown";
}
