/*
 * Why the tracker last rebooted, worked out at start-up from three RP2040 registers:
 *
 *   CHIP_RESET (VREG_AND_CHIP_RESET block): which hardware reset last happened. HAD_POR is
 *     power-on or the RP2040's own brown-out detector; HAD_RUN is the RUN pin, which on the
 *     JAWBONE v4 board is driven by the MAX809 reset supervisor (U10) watching 3V3 through a
 *     10 kOhm / 100 nF filter, so a sag of the 3.3 V supply; HAD_PSM_RESTART is a debugger.
 *   Watchdog REASON: non-zero if the watchdog caused the last reset. Zero after a hardware
 *     reset. CHIP_RESET keeps its old value across a watchdog reset, so REASON is read first.
 *   Watchdog SCRATCH[0..3]: kept across a watchdog reset, cleared by a hardware reset. The
 *     firmware leaves a mark here before a crash reset or a reboot it means to make, so those
 *     can be told apart from a hang. The Pico SDK uses SCRATCH[4..7] only.
 *   Watchdog SCRATCH[4]: the Pico SDK's watchdog_enable() writes 0x6ab73121 here, and its
 *     watchdog_reboot() writes 0 or 0xb007c0d3. So an unmarked watchdog reset with that value
 *     is this firmware's watchdog firing (a hang); any other value is a reboot by the boot ROM
 *     or a host tool, such as after loading a UF2 file. (SDK 2.3.1 hardware_watchdog/watchdog.c,
 *     the same test as its watchdog_enable_caused_reboot().)
 *
 * Pure C11, no Pico SDK, tested on a PC (tests/test_boot_cause.c). main.c reads the registers.
 */
#ifndef JAWBONE_BOOT_CAUSE_H
#define JAWBONE_BOOT_CAUSE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Register bits, as in the RP2040 datasheet and Pico SDK 2.3.1 hardware/regs headers. */
#define BOOT_CAUSE_CHIP_HAD_POR 0x00000100u
#define BOOT_CAUSE_CHIP_HAD_RUN 0x00010000u
#define BOOT_CAUSE_CHIP_HAD_PSM_RESTART 0x00100000u
#define BOOT_CAUSE_WD_REASON_TIMER 0x00000001u
#define BOOT_CAUSE_WD_REASON_FORCE 0x00000002u
#define BOOT_CAUSE_SDK_WATCHDOG_ENABLE_MAGIC 0x6ab73121u /* SCRATCH[4] after watchdog_enable() */

typedef enum {
    BOOT_UNKNOWN = 0,
    BOOT_POWER_ON = 1,      /* power applied, or the RP2040 brown-out detector */
    BOOT_SUPPLY_DIP = 2,    /* RUN pin: the reset supervisor saw 3V3 sag (or a reset button) */
    BOOT_DEBUGGER = 3,      /* PSM restart from a debugger */
    BOOT_WATCHDOG_HANG = 4, /* the main loop stopped feeding the watchdog */
    BOOT_CRASH = 5,         /* HardFault; pc and lr are where it happened */
    BOOT_PLANNED = 6,       /* the firmware rebooted on purpose; see planned_why */
    BOOT_EXTERNAL = 7,      /* watchdog reboot by the boot ROM or a host tool, e.g. after flashing */
} boot_cause_kind;

/* Why a planned reboot was made. */
enum {
    BOOT_WHY_SLEEP_WAKE = 1, /* woke from go_to_sleep() */
    BOOT_WHY_MENU_EXIT = 2,  /* setup menu: X, or no key for 60 s */
    BOOT_WHY_BAD_SETTINGS = 3,
    BOOT_WHY_REQUESTED = 4,  /* reboot_now() */
};

typedef struct {
    boot_cause_kind kind;
    uint32_t planned_why; /* BOOT_PLANNED only */
    uint32_t pc, lr;      /* BOOT_CRASH only */
} boot_cause;

/* Classify the last reset. scratch is all eight watchdog SCRATCH registers. */
boot_cause boot_cause_classify(uint32_t chip_reset, uint32_t watchdog_reason,
                               const volatile uint32_t scratch[8]);

/* Leave a mark in SCRATCH[0..3] just before the watchdog reset it describes. */
void boot_cause_mark_crash(volatile uint32_t scratch[4], uint32_t pc, uint32_t lr);
void boot_cause_mark_planned(volatile uint32_t scratch[4], uint32_t why);

/* Remove the mark once read, so a later hang is not taken for the same cause. */
void boot_cause_clear(volatile uint32_t scratch[4]);

/* Short English description, for the USB console and the data log dump. */
const char *boot_cause_name(boot_cause_kind kind);

#ifdef __cplusplus
}
#endif

#endif /* JAWBONE_BOOT_CAUSE_H */
