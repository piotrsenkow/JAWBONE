#include "console_key.h"

enum { TEXT = 0, ESC_SEEN, CSI, SS3 };

#define ESC 0x1Bu
#define MAX_SEQUENCE 32u /* longer than any terminal reply; past this, stop skipping */

static bool feed_byte(console_key *k, uint8_t c)
{
    switch (k->state) {
    case ESC_SEEN:
        k->length++;
        if (c == '[') {
            k->state = CSI;
        } else if (c == 'O') {
            k->state = SS3;
        } else if (c != ESC) {
            k->state = TEXT; /* ESC and one byte: Alt+key, not a key press here */
        }
        return false;
    case CSI:
        if (c == ESC) {
            k->state = ESC_SEEN;
            k->length = 0;
        } else if (c < 0x20u || c > 0x3Fu || ++k->length > MAX_SEQUENCE) {
            /* A final byte (0x40 to 0x7E) ends the sequence. Any other byte outside the
               parameter and intermediate range 0x20 to 0x3F, or a sequence too long, ends it too. */
            k->state = TEXT;
        }
        return false;
    case SS3:
        k->state = TEXT; /* ESC O and one byte: a function or keypad key */
        return false;
    default:
        if (c == ESC) {
            k->state = ESC_SEEN;
            k->length = 0;
            return false;
        }
        return (c >= 0x20u && c <= 0x7Eu) || c == '\r';
    }
}

bool console_key_feed(console_key *k, const uint8_t *bytes, size_t n)
{
    bool key = false;
    for (size_t i = 0; i < n; i++) {
        key |= feed_byte(k, bytes[i]);
    }
    return key;
}

void console_key_idle(console_key *k)
{
    k->state = TEXT;
    k->length = 0;
}
