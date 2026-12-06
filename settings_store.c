/*
 * Crash-safe settings slots. See settings_store.h.
 */
#include "settings_store.h"

static const uint8_t MAGIC[4] = {'J', 'B', 'S', '2'};

uint32_t settings_crc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return crc ^ 0xFFFFFFFFu;
}

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

void settings_seal(uint8_t page[SETTINGS_PAGE_SIZE], uint32_t seq)
{
    for (unsigned i = 0; i < 4; i++) {
        page[SETTINGS_MAGIC_AT + i] = MAGIC[i];
    }
    put_u32(page + SETTINGS_SEQ_AT, seq);
    put_u32(page + SETTINGS_CRC_AT, settings_crc32(page, SETTINGS_CRC_AT));
}

bool settings_is_sealed(const uint8_t page[SETTINGS_PAGE_SIZE], uint32_t *seq)
{
    for (unsigned i = 0; i < 4; i++) {
        if (page[SETTINGS_MAGIC_AT + i] != MAGIC[i]) {
            return false;
        }
    }
    if (get_u32(page + SETTINGS_CRC_AT) != settings_crc32(page, SETTINGS_CRC_AT)) {
        return false;
    }
    *seq = get_u32(page + SETTINGS_SEQ_AT);
    return true;
}

/* True if sequence number x is newer than y, allowing for wrap-around. */
static bool newer(uint32_t x, uint32_t y)
{
    return (int32_t)(x - y) > 0;
}

settings_plan settings_choose(const uint8_t a[SETTINGS_PAGE_SIZE],
                              const uint8_t b[SETTINGS_PAGE_SIZE])
{
    uint32_t sa = 0, sb = 0;
    bool va = settings_is_sealed(a, &sa);
    bool vb = settings_is_sealed(b, &sb);
    settings_plan p;
    if (va && (!vb || !newer(sb, sa))) {
        p = (settings_plan){SETTINGS_SLOT_A, true, SETTINGS_SLOT_B, sa + 1u};
    } else if (vb) {
        p = (settings_plan){SETTINGS_SLOT_B, true, SETTINGS_SLOT_A, sb + 1u};
    } else {
        /* No sealed copy: stock-format data in A, first write to B. */
        p = (settings_plan){SETTINGS_SLOT_A, false, SETTINGS_SLOT_B, 1u};
    }
    return p;
}

settings_plan settings_after_write(settings_plan plan)
{
    settings_plan p = {
        .read_slot = plan.write_slot,
        .read_sealed = true,
        .write_slot = plan.write_slot == SETTINGS_SLOT_A ? SETTINGS_SLOT_B : SETTINGS_SLOT_A,
        .next_seq = plan.next_seq + 1u,
    };
    return p;
}
