/* Host tests for settings_store.c: every way a power cut can leave the two slots. */
#include <string.h>

#include "check.h"
#include "settings_store.h"

static void page_with(uint8_t page[SETTINGS_PAGE_SIZE], const char *callsign, uint32_t seq)
{
    memset(page, 0, SETTINGS_PAGE_SIZE);
    memcpy(page, callsign, strlen(callsign));
    settings_seal(page, seq);
}

static void test_crc(void)
{
    /* Standard CRC-32 check value. */
    CHECK_EQ(settings_crc32((const uint8_t *)"123456789", 9), 0xCBF43926u);
    CHECK_EQ(settings_crc32((const uint8_t *)"", 0), 0);
}

static void test_seal(void)
{
    uint8_t p[SETTINGS_PAGE_SIZE];
    uint32_t seq = 0;
    page_with(p, "KC3ABC", 7);
    CHECK(settings_is_sealed(p, &seq));
    CHECK_EQ(seq, 7);

    p[3] ^= 1; /* one bit flipped in the settings */
    CHECK(!settings_is_sealed(p, &seq));

    uint8_t erased[SETTINGS_PAGE_SIZE];
    memset(erased, 0xFF, sizeof erased);
    CHECK(!settings_is_sealed(erased, &seq));

    /* Power lost part way through programming: second half still erased. */
    page_with(p, "KC3ABC", 8);
    memset(p + 128, 0xFF, 128);
    CHECK(!settings_is_sealed(p, &seq));
}

static void test_choose(void)
{
    uint8_t a[SETTINGS_PAGE_SIZE], b[SETTINGS_PAGE_SIZE], blank[SETTINGS_PAGE_SIZE];
    memset(blank, 0xFF, sizeof blank);

    /* Stock firmware data in A, B never written: read A unsealed, write B first. */
    memset(a, 0, sizeof a);
    memcpy(a, "KC3ABC", 6);
    settings_plan p = settings_choose(a, blank);
    CHECK_EQ(p.read_slot, SETTINGS_SLOT_A);
    CHECK(!p.read_sealed);
    CHECK_EQ(p.write_slot, SETTINGS_SLOT_B);
    CHECK_EQ(p.next_seq, 1);

    /* Only B sealed (A erased mid-write, or stock A then first write). */
    page_with(b, "KC3ABC", 1);
    p = settings_choose(blank, b);
    CHECK_EQ(p.read_slot, SETTINGS_SLOT_B);
    CHECK(p.read_sealed);
    CHECK_EQ(p.write_slot, SETTINGS_SLOT_A);
    CHECK_EQ(p.next_seq, 2);
    p = settings_choose(a, b); /* stock data still in A: sealed B wins */
    CHECK_EQ(p.read_slot, SETTINGS_SLOT_B);

    /* Both sealed: newest wins, the other is overwritten next. */
    page_with(a, "KC3ABC", 2);
    p = settings_choose(a, b);
    CHECK_EQ(p.read_slot, SETTINGS_SLOT_A);
    CHECK_EQ(p.write_slot, SETTINGS_SLOT_B);
    CHECK_EQ(p.next_seq, 3);

    /* Newest copy torn: fall back to the older good one, and overwrite the torn one. */
    page_with(b, "KC3ABC", 3);
    memset(b + 100, 0xFF, 156);
    p = settings_choose(a, b);
    CHECK_EQ(p.read_slot, SETTINGS_SLOT_A);
    CHECK_EQ(p.write_slot, SETTINGS_SLOT_B);

    /* Sequence numbers wrap. */
    page_with(a, "KC3ABC", 0xFFFFFFFFu);
    page_with(b, "KC3ABC", 0u);
    p = settings_choose(a, b);
    CHECK_EQ(p.read_slot, SETTINGS_SLOT_B);
    CHECK_EQ(p.next_seq, 1);

    /* Equal numbers (should not happen): A, deterministically. */
    page_with(a, "KC3ABC", 5);
    page_with(b, "KC3ABC", 5);
    CHECK_EQ(settings_choose(a, b).read_slot, SETTINGS_SLOT_A);
}

static void test_after_write(void)
{
    settings_plan p = {SETTINGS_SLOT_A, false, SETTINGS_SLOT_B, 1};
    for (uint32_t i = 0; i < 5; i++) {
        int target = p.write_slot;
        p = settings_after_write(p);
        CHECK_EQ(p.read_slot, target);
        CHECK(p.read_sealed);
        CHECK(p.write_slot != target);
        CHECK_EQ(p.next_seq, i + 2);
    }
}

/* Simulate many writes with a power cut at every step, and check that a good copy
   always survives. */
static void test_power_cut_simulation(void)
{
    uint8_t slots[2][SETTINGS_PAGE_SIZE];
    memset(slots, 0xFF, sizeof slots);
    page_with(slots[SETTINGS_SLOT_A], "KC3ABC", 1);

    for (uint32_t round = 0; round < 50; round++) {
        settings_plan p = settings_choose(slots[0], slots[1]);
        CHECK(p.read_sealed);
        uint8_t *target = slots[p.write_slot];
        int cut = (int)(round % 3); /* 0: after erase, 1: half programmed, 2: complete */
        memset(target, 0xFF, SETTINGS_PAGE_SIZE);
        if (cut >= 1) {
            uint8_t page[SETTINGS_PAGE_SIZE];
            page_with(page, "KC3ABC", p.next_seq);
            memcpy(target, page, cut == 1 ? 128 : SETTINGS_PAGE_SIZE);
        }
        p = settings_choose(slots[0], slots[1]);
        CHECK(p.read_sealed);
        CHECK(memcmp(slots[p.read_slot], "KC3ABC", 6) == 0);
    }
}

int main(void)
{
    test_crc();
    test_seal();
    test_choose();
    test_after_write();
    test_power_cut_simulation();
    return check_report("test_settings_store");
}
