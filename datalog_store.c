/*
 * GPS data log in flash. See datalog_store.h.
 */
#include "datalog_store.h"

#include <stddef.h>
#include <string.h>

uint16_t dlog_crc16(const uint8_t *data, uint32_t len)
{
    /* CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection. Half-byte table. */
    static const uint16_t table[16] = {0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5,
                                       0x60C6, 0x70E7, 0x8108, 0x9129, 0xA14A, 0xB16B,
                                       0xC18C, 0xD1AD, 0xE1CE, 0xF1EF};
    uint16_t crc = 0xFFFFu;
    for (uint32_t i = 0; i < len; i++) {
        crc = (uint16_t)((crc << 4) ^ table[((crc >> 12) ^ (data[i] >> 4)) & 0x0Fu]);
        crc = (uint16_t)((crc << 4) ^ table[((crc >> 12) ^ data[i]) & 0x0Fu]);
    }
    return crc;
}

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void put24(uint8_t *p, uint32_t v)
{
    put16(p, (uint16_t)v);
    p[2] = (uint8_t)(v >> 16);
}

static void put32(uint8_t *p, uint32_t v)
{
    put16(p, (uint16_t)v);
    put16(p + 2, (uint16_t)(v >> 16));
}

static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get24(const uint8_t *p) { return get16(p) | ((uint32_t)p[2] << 16); }
static uint32_t get32(const uint8_t *p) { return get16(p) | ((uint32_t)get16(p + 2) << 16); }

void dlog_encode(const dlog_record *r, uint8_t raw[DLOG_RECORD_SIZE])
{
    put32(raw + 0, r->seq);
    put32(raw + 4, r->uptime_s);
    put32(raw + 8, (uint32_t)r->lat_1e7);
    put32(raw + 12, (uint32_t)r->lon_1e7);
    put24(raw + 16, r->utc_s > DLOG_NO_TIME ? DLOG_NO_TIME : r->utc_s);
    raw[19] = r->sats;
    put16(raw + 20, (uint16_t)r->alt_m);
    put16(raw + 22, r->ttff_s);
    put16(raw + 24, r->supply_mv);
    raw[26] = (uint8_t)r->temp_c;
    raw[27] = r->flags;
    raw[28] = r->boot_cause;
    raw[29] = r->uart_errors;
    put16(raw + 30, dlog_crc16(raw, 30));
}

static bool blank(const uint8_t *p, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++) {
        if (p[i] != 0xFFu) {
            return false;
        }
    }
    return true;
}

bool dlog_decode(const uint8_t raw[DLOG_RECORD_SIZE], dlog_record *out)
{
    if (blank(raw, DLOG_RECORD_SIZE) || get16(raw + 30) != dlog_crc16(raw, 30)) {
        return false;
    }
    out->seq = get32(raw + 0);
    out->uptime_s = get32(raw + 4);
    out->lat_1e7 = (int32_t)get32(raw + 8);
    out->lon_1e7 = (int32_t)get32(raw + 12);
    out->utc_s = get24(raw + 16);
    out->sats = raw[19];
    out->alt_m = (int16_t)get16(raw + 20);
    out->ttff_s = get16(raw + 22);
    out->supply_mv = get16(raw + 24);
    out->temp_c = (int8_t)raw[26];
    out->flags = raw[27];
    out->boot_cause = raw[28];
    out->uart_errors = raw[29];
    return true;
}

static const uint8_t *slot_ptr(const dlog *log, uint32_t slot)
{
    return log->flash->base + (size_t)slot * DLOG_RECORD_SIZE;
}

static uint32_t valid_in_sector(const dlog *log, uint32_t sector, uint32_t *damaged)
{
    uint32_t valid = 0, bad = 0;
    for (uint32_t i = 0; i < DLOG_PER_SECTOR; i++) {
        const uint8_t *p = slot_ptr(log, sector * DLOG_PER_SECTOR + i);
        dlog_record r;
        if (dlog_decode(p, &r)) {
            valid++;
        } else if (!blank(p, DLOG_RECORD_SIZE)) {
            bad++;
        }
    }
    if (damaged != NULL) {
        *damaged = bad;
    }
    return valid;
}

void dlog_open(dlog *log, const dlog_flash *flash)
{
    log->flash = flash;
    log->slots = flash->sectors * DLOG_PER_SECTOR;
    log->count = 0;
    log->damaged = 0;
    log->erases = 0;

    bool any = false;
    uint32_t newest_slot = 0, newest_seq = 0;
    for (uint32_t s = 0; s < log->slots; s++) {
        const uint8_t *p = slot_ptr(log, s);
        if (blank(p, DLOG_RECORD_SIZE)) {
            continue;
        }
        dlog_record r;
        if (!dlog_decode(p, &r)) {
            log->damaged++;
            continue;
        }
        log->count++;
        if (!any || r.seq > newest_seq) {
            any = true;
            newest_seq = r.seq;
            newest_slot = s;
        }
    }
    log->next_slot = any ? (newest_slot + 1) % log->slots : 0;
    log->next_seq = any ? newest_seq + 1 : 0;
}

dlog_result dlog_append(dlog *log, dlog_record *rec, dlog_mode mode)
{
    uint32_t p = log->next_slot;
    for (uint32_t tries = 0; tries <= log->slots; tries++) {
        if (p % DLOG_PER_SECTOR == 0) {
            /* Moving into a new sector: it must be erased first unless it is blank. */
            uint32_t sector = p / DLOG_PER_SECTOR;
            const uint8_t *start = slot_ptr(log, p);
            if (!blank(start, DLOG_SECTOR_SIZE)) {
                uint32_t bad = 0;
                uint32_t valid = valid_in_sector(log, sector, &bad);
                if (valid > 0 && mode == DLOG_STOP_WHEN_FULL) {
                    log->next_slot = p;
                    return DLOG_FULL;
                }
                log->flash->erase_sector(log->flash->ctx, sector);
                log->erases++;
                log->count -= valid;
                log->damaged -= bad <= log->damaged ? bad : log->damaged;
            }
        }
        const uint8_t *slot = slot_ptr(log, p);
        if (blank(slot, DLOG_RECORD_SIZE)) {
            rec->seq = log->next_seq;
            uint8_t page[DLOG_PAGE_SIZE];
            memset(page, 0xFF, sizeof page);
            dlog_encode(rec, page + (p % DLOG_PER_PAGE) * DLOG_RECORD_SIZE);
            log->flash->program_page(log->flash->ctx, p / DLOG_PER_PAGE, page);

            dlog_record check;
            if (dlog_decode(slot, &check) && check.seq == rec->seq) {
                log->next_slot = (p + 1) % log->slots;
                log->next_seq++;
                log->count++;
                return DLOG_OK;
            }
            log->damaged++; /* did not program correctly: leave it, try the next slot */
        }
        p = (p + 1) % log->slots; /* a slot half-written by a power cut, or bad flash */
    }
    return DLOG_FULL;
}

void dlog_each(const dlog *log, void (*fn)(void *ctx, const dlog_record *r), void *ctx)
{
    /* Slots after the next write position hold the oldest records. */
    for (uint32_t i = 0; i < log->slots; i++) {
        dlog_record r;
        if (dlog_decode(slot_ptr(log, (log->next_slot + i) % log->slots), &r)) {
            fn(ctx, &r);
        }
    }
}

void dlog_wipe(dlog *log)
{
    const dlog_flash *flash = log->flash;
    for (uint32_t s = 0; s < flash->sectors; s++) {
        flash->erase_sector(flash->ctx, s);
    }
    dlog_open(log, flash);
}
