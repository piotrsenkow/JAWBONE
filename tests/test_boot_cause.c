/* Host tests for boot_cause.c: every register combination, and marks that must not be trusted. */
#include <string.h>

#include "boot_cause.h"
#include "check.h"

static const uint32_t POR = BOOT_CAUSE_CHIP_HAD_POR;
static const uint32_t RUN = BOOT_CAUSE_CHIP_HAD_RUN;
static const uint32_t PSM = BOOT_CAUSE_CHIP_HAD_PSM_RESTART;
static const uint32_t TIMER = BOOT_CAUSE_WD_REASON_TIMER;
static const uint32_t FORCE = BOOT_CAUSE_WD_REASON_FORCE;

/* SCRATCH as left by this firmware's watchdog_enable(). */
static void armed(uint32_t s[8])
{
    memset(s, 0, 8 * sizeof s[0]);
    s[4] = BOOT_CAUSE_SDK_WATCHDOG_ENABLE_MAGIC;
}

static void test_hardware_resets(void)
{
    uint32_t s[8] = {0};
    CHECK_EQ(boot_cause_classify(POR, 0, s).kind, BOOT_POWER_ON);
    CHECK_EQ(boot_cause_classify(RUN, 0, s).kind, BOOT_SUPPLY_DIP);
    CHECK_EQ(boot_cause_classify(PSM, 0, s).kind, BOOT_DEBUGGER);
    CHECK_EQ(boot_cause_classify(0, 0, s).kind, BOOT_UNKNOWN);
    /* Other bits in CHIP_RESET (PSM_RESTART_FLAG, reserved) do not matter. */
    CHECK_EQ(boot_cause_classify(RUN | 0x01000000u, 0, s).kind, BOOT_SUPPLY_DIP);
    /* More than one flag: the most specific wins. */
    CHECK_EQ(boot_cause_classify(POR | RUN, 0, s).kind, BOOT_SUPPLY_DIP);
    CHECK_EQ(boot_cause_classify(POR | RUN | PSM, 0, s).kind, BOOT_DEBUGGER);

    /* A hardware reset clears SCRATCH on the chip; even if a mark were left, REASON is 0,
       so it is not a watchdog reset and the mark is ignored. */
    armed(s);
    boot_cause_mark_crash(s, 0x10001234u, 0x10005678u);
    CHECK_EQ(boot_cause_classify(RUN, 0, s).kind, BOOT_SUPPLY_DIP);
}

static void test_watchdog_resets(void)
{
    uint32_t s[8];
    armed(s);
    /* CHIP_RESET still shows the power-on from before: REASON decides. */
    CHECK_EQ(boot_cause_classify(POR, TIMER, s).kind, BOOT_WATCHDOG_HANG);
    CHECK_EQ(boot_cause_classify(RUN, FORCE, s).kind, BOOT_WATCHDOG_HANG);

    boot_cause_mark_crash(s, 0x10001234u, 0x10005678u);
    boot_cause bc = boot_cause_classify(POR, TIMER, s);
    CHECK_EQ(bc.kind, BOOT_CRASH);
    CHECK_EQ(bc.pc, 0x10001234u);
    CHECK_EQ(bc.lr, 0x10005678u);

    boot_cause_mark_planned(s, BOOT_WHY_SLEEP_WAKE);
    bc = boot_cause_classify(POR, TIMER, s);
    CHECK_EQ(bc.kind, BOOT_PLANNED);
    CHECK_EQ(bc.planned_why, BOOT_WHY_SLEEP_WAKE);
    CHECK_EQ(boot_cause_classify(POR, FORCE, s).kind, BOOT_PLANNED);

    boot_cause_clear(s);
    CHECK_EQ(boot_cause_classify(POR, TIMER, s).kind, BOOT_WATCHDOG_HANG);
    /* The marks live in SCRATCH[0..3]; clearing them leaves the SDK's SCRATCH[4..7] alone. */
    CHECK_EQ(s[4], BOOT_CAUSE_SDK_WATCHDOG_ENABLE_MAGIC);
}

/* A watchdog reset not armed by watchdog_enable(): the boot ROM after a UF2 copy, or
   picotool, writes 0 or 0xb007c0d3 to SCRATCH[4] (SDK watchdog_reboot()). */
static void test_external_reboots(void)
{
    uint32_t s[8] = {0};
    CHECK_EQ(boot_cause_classify(POR, FORCE, s).kind, BOOT_EXTERNAL);
    CHECK_EQ(boot_cause_classify(POR, TIMER, s).kind, BOOT_EXTERNAL);
    s[4] = 0xb007c0d3u;
    CHECK_EQ(boot_cause_classify(POR, TIMER, s).kind, BOOT_EXTERNAL);
    s[4] = BOOT_CAUSE_SDK_WATCHDOG_ENABLE_MAGIC ^ 1u;
    CHECK_EQ(boot_cause_classify(POR, TIMER, s).kind, BOOT_EXTERNAL);
    /* Without a watchdog reset, SCRATCH[4] does not matter. */
    CHECK_EQ(boot_cause_classify(POR, 0, s).kind, BOOT_POWER_ON);
}

static void test_damaged_marks(void)
{
    uint32_t s[8];
    armed(s);
    /* Any single bit changed in a mark makes it a plain hang, never the wrong cause. */
    for (int word = 0; word < 4; word++) {
        for (int bit = 0; bit < 32; bit++) {
            boot_cause_mark_crash(s, 0x10001234u, 0x10005678u);
            s[word] ^= 1u << bit;
            CHECK_EQ(boot_cause_classify(POR, TIMER, s).kind, BOOT_WATCHDOG_HANG);
            boot_cause_mark_planned(s, BOOT_WHY_SLEEP_WAKE);
            s[word] ^= 1u << bit;
            CHECK_EQ(boot_cause_classify(POR, TIMER, s).kind, BOOT_WATCHDOG_HANG);
        }
    }
    /* Words 1 and 2 are covered by the check word too. */
    boot_cause_mark_crash(s, 1, 2);
    s[1] ^= 4;
    CHECK_EQ(boot_cause_classify(POR, TIMER, s).kind, BOOT_WATCHDOG_HANG);
    boot_cause_mark_planned(s, BOOT_WHY_MENU_EXIT);
    s[2] = 7;
    CHECK_EQ(boot_cause_classify(POR, TIMER, s).kind, BOOT_WATCHDOG_HANG);

    /* Random leftovers are not a mark. */
    uint32_t junk[8] = {0xDEADBEEFu, 1, 2, 3, BOOT_CAUSE_SDK_WATCHDOG_ENABLE_MAGIC, 0, 0, 0};
    CHECK_EQ(boot_cause_classify(POR, TIMER, junk).kind, BOOT_WATCHDOG_HANG);
    uint32_t ones[8] = {0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu,
                        BOOT_CAUSE_SDK_WATCHDOG_ENABLE_MAGIC, 0, 0, 0};
    CHECK_EQ(boot_cause_classify(POR, TIMER, ones).kind, BOOT_WATCHDOG_HANG);
}

static void test_names(void)
{
    CHECK_STR(boot_cause_name(BOOT_SUPPLY_DIP), "reset chip (3.3 V supply dipped)");
    CHECK_STR(boot_cause_name(BOOT_CRASH), "crash");
    CHECK_STR(boot_cause_name((boot_cause_kind)99), "unknown");
    for (int k = BOOT_UNKNOWN; k <= BOOT_EXTERNAL; k++) {
        CHECK(strlen(boot_cause_name((boot_cause_kind)k)) > 0);
        if (k != BOOT_UNKNOWN) {
            CHECK(strcmp(boot_cause_name((boot_cause_kind)k), "unknown") != 0);
        }
    }
}

int main(void)
{
    test_hardware_resets();
    test_watchdog_resets();
    test_external_reboots();
    test_damaged_marks();
    test_names();
    return check_report("boot_cause");
}
