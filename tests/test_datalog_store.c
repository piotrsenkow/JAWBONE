/*
 * Host tests for datalog_store.c on a simulated NOR flash: programming only clears bits,
 * erasing sets a whole sector to 0xFF. Power cuts are simulated part way through a program
 * or an erase (longjmp out of the flash call, then reopen the log as a reboot would).
 */
#include <setjmp.h>
#include <stdlib.h>
#include <string.h>

#include "check.h"
#include "datalog_store.h"

#define SECTORS 4u
#define CAPACITY (SECTORS * DLOG_PER_SECTOR)

static uint8_t mem[SECTORS * DLOG_SECTOR_SIZE];
static unsigned erases, programs, overwrites;

/* Power cut: < 0 none; otherwise the number of bytes that get done before power is lost. */
static int cut_program_after = -1;
static int cut_erase_after = -1;
static jmp_buf power_cut;
static unsigned erase_cuts_fired;

/* Bad flash: one byte that cannot be programmed. */
static long stuck_byte = -1;

static void fake_erase(void *ctx, uint32_t sector)
{
    (void)ctx;
    uint8_t *p = mem + (size_t)sector * DLOG_SECTOR_SIZE;
    if (cut_erase_after >= 0) {
        memset(p, 0xFF, (size_t)cut_erase_after);
        cut_erase_after = -1;
        erase_cuts_fired++;
        longjmp(power_cut, 1);
    }
    memset(p, 0xFF, DLOG_SECTOR_SIZE);
    erases++;
}

static void fake_program(void *ctx, uint32_t page, const uint8_t data[DLOG_PAGE_SIZE])
{
    (void)ctx;
    uint8_t *p = mem + (size_t)page * DLOG_PAGE_SIZE;
    int done = 0;
    for (unsigned i = 0; i < DLOG_PAGE_SIZE; i++) {
        if (data[i] == 0xFF) {
            continue; /* nothing to program in this byte */
        }
        if (p[i] != 0xFF) {
            overwrites++; /* the log must only write records into erased flash */
        }
        if (cut_program_after >= 0 && done == cut_program_after) {
            cut_program_after = -1;
            longjmp(power_cut, 1);
        }
        if ((long)(p - mem) + (long)i != stuck_byte) {
            p[i] &= data[i];
        }
        done++;
    }
    programs++;
}

static const dlog_flash flash = {mem, SECTORS, fake_erase, fake_program, NULL};

static void reset_flash(void)
{
    memset(mem, 0xFF, sizeof mem);
    erases = programs = overwrites = 0;
    cut_program_after = cut_erase_after = -1;
    stuck_byte = -1;
}

static dlog_record sample(uint32_t n)
{
    dlog_record r;
    memset(&r, 0, sizeof r);
    r.uptime_s = 100u + n;
    r.lat_1e7 = 481173000 + (int32_t)n;
    r.lon_1e7 = -1131000000 - (int32_t)n;
    r.utc_s = n % 86400u;
    r.sats = (uint8_t)(n % 13u);
    r.alt_m = (int16_t)(12000 - (int)(n % 100u));
    r.ttff_s = (uint16_t)(30u + n % 7u);
    r.supply_mv = (uint16_t)(3300u + n % 50u);
    r.temp_c = (int8_t)(-40 + (int)(n % 60u));
    r.flags = DLOG_FLAG_FIX;
    r.boot_cause = (uint8_t)(n % 7u);
    r.uart_errors = (uint8_t)(n % 3u);
    return r;
}

/* ---- collecting dlog_each output -------------------------------------------------------- */

#define MAX_SEEN (CAPACITY + 8)
typedef struct {
    uint32_t seq[MAX_SEEN];
    dlog_record rec[MAX_SEEN];
    unsigned n;
} seen_list;

static void collect(void *ctx, const dlog_record *r)
{
    seen_list *s = ctx;
    if (s->n < MAX_SEEN) {
        s->seq[s->n] = r->seq;
        s->rec[s->n] = *r;
    }
    s->n++;
}

static seen_list read_all(const dlog *log)
{
    seen_list s;
    memset(&s, 0, sizeof s);
    dlog_each(log, collect, &s);
    return s;
}

static bool strictly_increasing(const seen_list *s)
{
    for (unsigned i = 1; i < s->n && i < MAX_SEEN; i++) {
        if (s->seq[i] <= s->seq[i - 1]) {
            return false;
        }
    }
    return true;
}

/* ---- tests -------------------------------------------------------------------------------- */

static void test_crc_and_codec(void)
{
    CHECK_EQ(dlog_crc16((const uint8_t *)"123456789", 9), 0x29B1); /* standard check value */

    dlog_record a = sample(5), b;
    a.seq = 0x01020304u;
    a.lat_1e7 = -900000000;
    a.lon_1e7 = 1800000000;
    a.alt_m = -400;
    a.temp_c = -128;
    a.utc_s = DLOG_NO_TIME;
    a.ttff_s = DLOG_NO_FIX;
    uint8_t raw[DLOG_RECORD_SIZE];
    dlog_encode(&a, raw);
    CHECK(dlog_decode(raw, &b));
    CHECK(memcmp(&a, &b, sizeof a) == 0);

    /* Every single-bit error is caught. */
    int caught = 0;
    for (unsigned bit = 0; bit < DLOG_RECORD_SIZE * 8; bit++) {
        raw[bit / 8] ^= (uint8_t)(1u << (bit % 8));
        caught += !dlog_decode(raw, &b);
        raw[bit / 8] ^= (uint8_t)(1u << (bit % 8));
    }
    CHECK_EQ(caught, DLOG_RECORD_SIZE * 8);

    uint8_t blank[DLOG_RECORD_SIZE];
    memset(blank, 0xFF, sizeof blank);
    CHECK(!dlog_decode(blank, &b));

    a.utc_s = 0x12345678u; /* does not fit 24 bits: stored as "no time" */
    dlog_encode(&a, raw);
    CHECK(dlog_decode(raw, &b));
    CHECK_EQ(b.utc_s, DLOG_NO_TIME);
}

static void test_empty_and_reopen(void)
{
    reset_flash();
    dlog log;
    dlog_open(&log, &flash);
    CHECK_EQ(log.count, 0);
    CHECK_EQ(log.next_slot, 0);
    CHECK_EQ(log.next_seq, 0);
    CHECK_EQ(read_all(&log).n, 0);

    for (uint32_t i = 0; i < 10; i++) {
        dlog_record r = sample(i);
        CHECK_EQ(dlog_append(&log, &r, DLOG_CIRCULAR), DLOG_OK);
        CHECK_EQ(r.seq, i);
    }
    dlog again;
    dlog_open(&again, &flash);
    CHECK_EQ(again.count, 10);
    CHECK_EQ(again.next_slot, 10);
    CHECK_EQ(again.next_seq, 10);
    seen_list s = read_all(&again);
    CHECK_EQ(s.n, 10);
    for (uint32_t i = 0; i < 10 && i < s.n; i++) {
        dlog_record want = sample(i);
        want.seq = i;
        CHECK(memcmp(&s.rec[i], &want, sizeof want) == 0);
    }
    CHECK_EQ(erases, 0);         /* fresh flash: nothing to erase */
    CHECK_EQ(programs, 10);      /* one page program per record */
    CHECK_EQ(overwrites, 0);
}

static void test_stop_when_full(void)
{
    reset_flash();
    dlog log;
    dlog_open(&log, &flash);
    for (uint32_t i = 0; i < CAPACITY; i++) {
        dlog_record r = sample(i);
        CHECK_EQ(dlog_append(&log, &r, DLOG_STOP_WHEN_FULL), DLOG_OK);
    }
    dlog_record r = sample(999);
    CHECK_EQ(dlog_append(&log, &r, DLOG_STOP_WHEN_FULL), DLOG_FULL);
    CHECK_EQ(dlog_append(&log, &r, DLOG_STOP_WHEN_FULL), DLOG_FULL);
    CHECK_EQ(erases, 0);
    CHECK_EQ(log.count, CAPACITY);

    dlog again;
    dlog_open(&again, &flash);
    CHECK_EQ(again.count, CAPACITY);
    CHECK_EQ(dlog_append(&again, &r, DLOG_STOP_WHEN_FULL), DLOG_FULL);
    seen_list s = read_all(&again);
    CHECK_EQ(s.n, CAPACITY);
    CHECK_EQ(s.seq[0], 0);
    CHECK_EQ(s.seq[CAPACITY - 1], CAPACITY - 1);
    CHECK(strictly_increasing(&s));

    /* Switching to circular on a full log drops the oldest sector. */
    CHECK_EQ(dlog_append(&again, &r, DLOG_CIRCULAR), DLOG_OK);
    CHECK_EQ(erases, 1);
    CHECK_EQ(again.count, CAPACITY - DLOG_PER_SECTOR + 1);
    CHECK_EQ(overwrites, 0);
}

static void test_circular(void)
{
    reset_flash();
    dlog log;
    dlog_open(&log, &flash);
    const uint32_t total = CAPACITY + 300;
    for (uint32_t i = 0; i < total; i++) {
        dlog_record r = sample(i);
        CHECK_EQ(dlog_append(&log, &r, DLOG_CIRCULAR), DLOG_OK);
    }
    /* 300 past full = 3 sectors entered again: 3 erases, 3 x 128 oldest dropped. */
    CHECK_EQ(erases, 3);
    CHECK_EQ(log.count, total - 3 * DLOG_PER_SECTOR);
    seen_list s = read_all(&log);
    CHECK_EQ(s.n, total - 3 * DLOG_PER_SECTOR);
    CHECK_EQ(s.seq[0], 3 * DLOG_PER_SECTOR);
    CHECK_EQ(s.seq[s.n - 1], total - 1);
    CHECK(strictly_increasing(&s));
    for (unsigned i = 1; i < s.n; i++) {
        CHECK(s.seq[i] == s.seq[i - 1] + 1); /* no gaps */
    }

    dlog again;
    dlog_open(&again, &flash);
    CHECK_EQ(again.count, log.count);
    CHECK_EQ(again.next_slot, log.next_slot);
    CHECK_EQ(again.next_seq, total);
    CHECK_EQ(overwrites, 0);
}

/* A power cut while a record is being programmed, after every possible number of bytes. */
static void test_cut_during_program(void)
{
    /* The cut counts programmed bytes; bytes that are 0xFF in the record need no programming. */
    dlog_record probe = sample(20);
    probe.seq = 20;
    uint8_t raw[DLOG_RECORD_SIZE];
    dlog_encode(&probe, raw);
    int to_program = 0;
    for (unsigned i = 0; i < DLOG_RECORD_SIZE; i++) {
        to_program += raw[i] != 0xFF;
    }
    CHECK(to_program >= 28);
    for (int k = 0; k < to_program; k++) {
        reset_flash();
        dlog log;
        dlog_open(&log, &flash);
        for (uint32_t i = 0; i < 20; i++) {
            dlog_record r = sample(i);
            dlog_append(&log, &r, DLOG_CIRCULAR);
        }
        dlog_record r = sample(20);
        cut_program_after = k;
        if (setjmp(power_cut) == 0) {
            dlog_append(&log, &r, DLOG_CIRCULAR);
            CHECK(0); /* the cut must happen */
        }
        dlog after; /* reboot */
        dlog_open(&after, &flash);
        CHECK_EQ(after.count, 20);
        CHECK_EQ(after.damaged, k > 0 ? 1 : 0); /* k == 0: nothing was written */
        dlog_record next = sample(21);
        CHECK_EQ(dlog_append(&after, &next, DLOG_CIRCULAR), DLOG_OK);
        CHECK_EQ(next.seq, 20);
        CHECK_EQ(after.next_slot, k > 0 ? 22u : 21u); /* skipped the half-written slot */
        seen_list s = read_all(&after);
        CHECK_EQ(s.n, 21);
        CHECK(strictly_increasing(&s));
        CHECK_EQ(overwrites, 0);
    }
}

/* A power cut while erasing the sector that circular mode is about to reuse. */
static void test_cut_during_erase(void)
{
    const int cuts[] = {0, 1, 31, 32, 33, 1000, 4095};
    for (unsigned c = 0; c < sizeof cuts / sizeof cuts[0]; c++) {
        reset_flash();
        dlog log;
        dlog_open(&log, &flash);
        for (uint32_t i = 0; i < CAPACITY; i++) {
            dlog_record r = sample(i);
            dlog_append(&log, &r, DLOG_CIRCULAR);
        }
        dlog_record r = sample(CAPACITY);
        cut_erase_after = cuts[c];
        if (setjmp(power_cut) == 0) {
            dlog_append(&log, &r, DLOG_CIRCULAR);
            CHECK(0);
        }
        dlog after;
        dlog_open(&after, &flash);
        /* Every record outside the half-erased sector survives. */
        CHECK(after.count >= CAPACITY - DLOG_PER_SECTOR);
        CHECK_EQ(after.next_seq, CAPACITY);
        CHECK_EQ(dlog_append(&after, &r, DLOG_CIRCULAR), DLOG_OK);
        CHECK_EQ(r.seq, CAPACITY);
        CHECK_EQ(after.count, CAPACITY - DLOG_PER_SECTOR + 1);
        seen_list s = read_all(&after);
        CHECK(strictly_increasing(&s));
        CHECK_EQ(s.seq[s.n - 1], CAPACITY);
        CHECK_EQ(overwrites, 0);
    }
}

/* Old data from the stock text log: not a full log, even in stop-when-full mode. */
static void test_garbage_region(void)
{
    reset_flash();
    const char *text = "latitutde:,481173000,longitude:,-1131000000,altitude:,545.4\n";
    for (size_t i = 0; i + strlen(text) < 3000; i += strlen(text)) {
        memcpy(mem + i, text, strlen(text));
    }
    dlog log;
    dlog_open(&log, &flash);
    CHECK_EQ(log.count, 0);
    CHECK(log.damaged > 0);
    dlog_record r = sample(1);
    CHECK_EQ(dlog_append(&log, &r, DLOG_STOP_WHEN_FULL), DLOG_OK);
    CHECK_EQ(erases, 1);
    CHECK_EQ(log.damaged, 0);
    CHECK_EQ(read_all(&log).n, 1);
    CHECK_EQ(overwrites, 0);
}

/* A slot that will not program correctly is skipped. */
static void test_bad_flash(void)
{
    reset_flash();
    dlog log;
    dlog_open(&log, &flash);
    for (uint32_t i = 0; i < 5; i++) {
        dlog_record r = sample(i);
        dlog_append(&log, &r, DLOG_CIRCULAR);
    }
    stuck_byte = 5 * DLOG_RECORD_SIZE + 9; /* in slot 5 */
    dlog_record r = sample(5);
    CHECK_EQ(dlog_append(&log, &r, DLOG_CIRCULAR), DLOG_OK);
    CHECK_EQ(log.next_slot, 7); /* written to slot 6 */
    CHECK_EQ(log.count, 6);
    dlog again;
    dlog_open(&again, &flash);
    seen_list s = read_all(&again);
    CHECK_EQ(s.n, 6);
    CHECK_EQ(s.seq[5], 5);
}

/* Random appends, reboots and power cuts. The newest record whose append returned must
   always be there, records come back oldest first, and the log never writes over data. */
static void test_random(void)
{
    reset_flash();
    srand(12345);
    static dlog log; /* static: kept across longjmp */
    dlog_open(&log, &flash);
    static long last_ack = -1;
    static unsigned cuts = 0, appends = 0;
    erase_cuts_fired = 0;
    for (int step = 0; step < 6000; step++) {
        int roll = rand() % 100;
        dlog_record r = sample((uint32_t)step);
        dlog_mode mode = (step / 1500) % 2 == 0 ? DLOG_CIRCULAR : DLOG_STOP_WHEN_FULL;
        if (roll < 3) {
            cut_program_after = rand() % (int)DLOG_RECORD_SIZE;
        } else if (roll < 5 && cut_erase_after < 0) {
            cut_erase_after = rand() % (int)DLOG_SECTOR_SIZE; /* fires at the next erase */
        }
        if (setjmp(power_cut) == 0) {
            dlog_result res = dlog_append(&log, &r, mode);
            if (res == DLOG_OK) {
                last_ack = (long)r.seq;
                appends++;
            }
            cut_program_after = -1; /* no record was cut this time */
        } else {
            cuts++;
            dlog_open(&log, &flash);
        }
        if (roll >= 95) {
            dlog_open(&log, &flash); /* plain reboot */
        }
        if (step % 50 == 0 || roll < 5) {
            seen_list s = read_all(&log);
            CHECK(strictly_increasing(&s));
            if (last_ack >= 0) {
                CHECK(s.n > 0 && (long)s.seq[s.n - 1] >= last_ack);
            }
            CHECK(s.n <= CAPACITY);
        }
    }
    CHECK(cuts > 80);
    CHECK(erase_cuts_fired > 5);
    CHECK(appends > 2500);
    CHECK_EQ(overwrites, 0);
    /* At most one erase per sector's worth of records, plus erases redone after cuts. */
    CHECK(erases <= appends / DLOG_PER_SECTOR + cuts + SECTORS);
}

static void test_wipe(void)
{
    reset_flash();
    dlog log;
    dlog_open(&log, &flash);
    for (uint32_t i = 0; i < 200; i++) {
        dlog_record r = sample(i);
        dlog_append(&log, &r, DLOG_CIRCULAR);
    }
    dlog_wipe(&log);
    CHECK_EQ(log.count, 0);
    CHECK_EQ(log.next_slot, 0);
    for (size_t i = 0; i < sizeof mem; i++) {
        if (mem[i] != 0xFF) {
            CHECK(0);
            break;
        }
    }
}

int main(void)
{
    test_crc_and_codec();
    test_empty_and_reopen();
    test_stop_when_full();
    test_circular();
    test_cut_during_program();
    test_cut_during_erase();
    test_garbage_region();
    test_bad_flash();
    test_random();
    test_wipe();
    return check_report("datalog_store");
}
