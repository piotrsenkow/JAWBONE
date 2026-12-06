/*
 * Crash-safe settings: two copies (slots A and B) in separate flash sectors, each sealed
 * with a magic number, a sequence number and a CRC-32. A write always goes to the slot
 * that does not hold the newest good copy, so losing power during the erase or the
 * program step leaves the other copy intact.
 *
 * Pure C11, no Pico SDK, so it is tested on a PC (tests/test_settings_store.c). The flash
 * erase and program calls stay in main.c.
 *
 * Page layout (256 bytes):
 *   0 .. 34     the settings, laid out exactly as stock JAWBONE writes them
 *   35 .. 37    data log interval in minutes, ASCII (this fork; stock firmware ignores it)
 *   38 .. 243   zero
 *   244 .. 247  magic "JBS2"
 *   248 .. 251  sequence number, little endian
 *   252 .. 255  CRC-32 of bytes 0 .. 251, little endian
 *
 * A page from stock firmware has no seal. When neither slot is sealed, the settings are
 * read from slot A as before, and the first write goes to slot B, so the stock copy stays
 * as a fallback until a sealed copy exists.
 */
#ifndef JAWBONE_SETTINGS_STORE_H
#define JAWBONE_SETTINGS_STORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SETTINGS_PAGE_SIZE 256u
#define SETTINGS_MAGIC_AT 244u
#define SETTINGS_SEQ_AT 248u
#define SETTINGS_CRC_AT 252u

enum { SETTINGS_SLOT_A = 0, SETTINGS_SLOT_B = 1 };

typedef struct {
    int read_slot;     /* slot holding the settings to load */
    bool read_sealed;  /* false: no sealed copy, read_slot holds stock-format data */
    int write_slot;    /* slot the next write must go to */
    uint32_t next_seq; /* sequence number for the next write */
} settings_plan;

/* CRC-32 (IEEE 802.3, reflected, init and final XOR 0xFFFFFFFF). */
uint32_t settings_crc32(const uint8_t *data, size_t len);

/* Write magic, seq and CRC into a page whose bytes 0 .. 243 are already filled. */
void settings_seal(uint8_t page[SETTINGS_PAGE_SIZE], uint32_t seq);

/* True if the page carries a valid seal; *seq receives its sequence number. */
bool settings_is_sealed(const uint8_t page[SETTINGS_PAGE_SIZE], uint32_t *seq);

/* Decide which slot to read and which to write next, from the two slot contents. */
settings_plan settings_choose(const uint8_t a[SETTINGS_PAGE_SIZE],
                              const uint8_t b[SETTINGS_PAGE_SIZE]);

/* The plan after a successful write of plan.next_seq to plan.write_slot. */
settings_plan settings_after_write(settings_plan plan);

#ifdef __cplusplus
}
#endif

#endif /* JAWBONE_SETTINGS_STORE_H */
