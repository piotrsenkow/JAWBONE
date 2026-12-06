/*
 * GPS data log in flash: fixed 32-byte records, written so that a power cut costs at most
 * the record being written. Idea from EngineerGuy314/JAWBONE pull request 17 (The-Bootloader):
 * binary records, a CSV dump over USB, circular or stop-when-full. Storage redone here.
 *
 * How it is stored:
 *   - The region is whole 4096-byte sectors, 128 record slots each. Records are written in
 *     slot order into erased flash (all 0xFF), by programming one 256-byte page that is 0xFF
 *     everywhere except the new record: NOR flash programming only clears bits, so the other
 *     records in the page are unchanged. No sector is erased to add a record.
 *   - A sector is erased only when writing moves into it and it is not blank: in circular
 *     mode that drops its 128 oldest records; in stop-when-full mode a sector holding a valid
 *     record means the log is full. One erase per 128 records.
 *   - Each record carries a sequence number and a CRC-16. There is no index: opening the log
 *     scans the slots, the valid record with the highest sequence number is the newest, and
 *     writing continues after it. A slot left half-written by a power cut fails its CRC and
 *     is skipped, by reads and by writes.
 *
 * Unverified: that the board's W25Q16JV flash accepts repeated programs of the same page
 * without an erase (here up to 8, one per record). Standard NOR practice; not yet checked
 * against the datasheet.
 *
 * Pure C11, no Pico SDK, tested on a PC with a simulated flash and power cuts
 * (tests/test_datalog_store.c). main.c supplies the erase and program calls.
 *
 * Record layout, little endian:
 *   0  u32 seq          4  u32 uptime_s     8  i32 lat_1e7     12 i32 lon_1e7
 *   16 u24 utc_s (seconds since 00:00 UTC, DLOG_NO_TIME if unknown)    19 u8 sats
 *   20 i16 alt_m        22 u16 ttff_s (DLOG_NO_FIX if none)       24 u16 supply_mv
 *   26 i8 temp_c        27 u8 flags         28 u8 boot_cause      29 u8 uart_errors
 *   30 u16 CRC-16/CCITT-FALSE of bytes 0 .. 29
 */
#ifndef JAWBONE_DATALOG_STORE_H
#define JAWBONE_DATALOG_STORE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DLOG_RECORD_SIZE 32u
#define DLOG_PAGE_SIZE 256u
#define DLOG_SECTOR_SIZE 4096u
#define DLOG_PER_PAGE (DLOG_PAGE_SIZE / DLOG_RECORD_SIZE)     /* 8 */
#define DLOG_PER_SECTOR (DLOG_SECTOR_SIZE / DLOG_RECORD_SIZE) /* 128 */

#define DLOG_NO_TIME 0xFFFFFFu
#define DLOG_NO_FIX 0xFFFFu
#define DLOG_FLAG_FIX 0x01u /* position, altitude and sats are from a fix */

typedef struct {
    uint32_t seq; /* set by dlog_append */
    uint32_t uptime_s;
    int32_t lat_1e7;
    int32_t lon_1e7;
    uint32_t utc_s;
    uint8_t sats;
    int16_t alt_m;
    uint16_t ttff_s;
    uint16_t supply_mv;
    int8_t temp_c;
    uint8_t flags;
    uint8_t boot_cause; /* boot_cause_kind */
    uint8_t uart_errors;
} dlog_record;

typedef enum { DLOG_CIRCULAR = 1, DLOG_STOP_WHEN_FULL = 2 } dlog_mode;
typedef enum { DLOG_OK = 0, DLOG_FULL = 1 } dlog_result;

typedef struct {
    const uint8_t *base; /* start of the region, readable (an XIP address on the RP2040) */
    uint32_t sectors;
    void (*erase_sector)(void *ctx, uint32_t sector);  /* index within the region */
    void (*program_page)(void *ctx, uint32_t page, const uint8_t data[DLOG_PAGE_SIZE]);
    void *ctx;
} dlog_flash;

typedef struct {
    const dlog_flash *flash;
    uint32_t slots;
    uint32_t next_slot;
    uint32_t next_seq;
    uint32_t count;   /* valid records */
    uint32_t damaged; /* slots that are neither blank nor valid */
    uint32_t erases;  /* sector erases since dlog_open */
} dlog;

/* Scan the region and find where the next record goes. */
void dlog_open(dlog *log, const dlog_flash *flash);

/* Write *rec as the newest record and set rec->seq. DLOG_FULL in stop-when-full mode when
   the next sector still holds records, or if no slot could be written. */
dlog_result dlog_append(dlog *log, dlog_record *rec, dlog_mode mode);

/* Call fn for every valid record, oldest first. */
void dlog_each(const dlog *log, void (*fn)(void *ctx, const dlog_record *r), void *ctx);

/* Erase the whole region, then reopen. */
void dlog_wipe(dlog *log);

void dlog_encode(const dlog_record *r, uint8_t raw[DLOG_RECORD_SIZE]);
/* False if the slot is blank or fails its CRC. */
bool dlog_decode(const uint8_t raw[DLOG_RECORD_SIZE], dlog_record *out);

uint16_t dlog_crc16(const uint8_t *data, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif /* JAWBONE_DATALOG_STORE_H */
