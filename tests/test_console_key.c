/* Host tests for console_key.c. */
#include <string.h>

#include "check.h"
#include "console_key.h"

/* One read, from a fresh state. */
#define KEY(s) key_once((const uint8_t *)(s), sizeof(s) - 1)

static bool key_once(const uint8_t *bytes, size_t n)
{
    console_key k = {0};
    return console_key_feed(&k, bytes, n);
}

static bool feed(console_key *k, const char *s)
{
    return console_key_feed(k, (const uint8_t *)s, strlen(s));
}

static void test_single_reads(void)
{
    CHECK(KEY("x"));
    CHECK(KEY("X"));
    CHECK(KEY(" "));
    CHECK(KEY("~"));
    CHECK(KEY("\r"));
    CHECK(KEY("\n\rq"));
    CHECK(!KEY(""));
    CHECK(!KEY("\n"));
    CHECK(!KEY("\0"));
    CHECK(!KEY("\x7f"));
    CHECK(!KEY("\x80\xff"));
    /* Terminal replies: an escape sequence does not count, even though '[' and letters are
       printable. */
    CHECK(!KEY("\x1b[?1;2c"));  /* device attributes */
    CHECK(!KEY("\x1b[24;80R")); /* cursor position */
    CHECK(!KEY("\x01\x02\x1b[0n"));
    CHECK(!KEY("\x1bOP"));      /* F1 */
    CHECK(!KEY("\x1b[A\x1b[B")); /* arrow keys */
    CHECK(!KEY("\x1bx"));       /* Alt+x */
    CHECK(!KEY("\x1b\x1b[A"));
    /* A real key before or after a terminal reply still counts. */
    CHECK(KEY("d\x1b[0n"));
    CHECK(KEY("\x1b[0nd"));
    CHECK(KEY("\x1bOPq"));
    /* Final bytes at both ends of their range, 0x40 '@' and 0x7E '~', end the sequence. */
    CHECK(KEY("\x1b[5@x"));
    CHECK(KEY("\x1b[2~x"));
    CHECK(!KEY("\x1b[5@"));
    console_key k = {0};
    CHECK(console_key_feed(&k, NULL, 0) == false);
    /* Every single byte, from the start state. */
    for (int c = 0; c < 256; c++) {
        uint8_t b = (uint8_t)c;
        bool want = (c >= 0x20 && c <= 0x7E) || c == '\r';
        CHECK(key_once(&b, 1) == want);
    }
}

/* A reply split across two reads: the second half is still skipped. */
static void test_split_reads(void)
{
    const char *replies[] = {"\x1b[?1;2c", "\x1b[24;80R", "\x1bOP", "\x1b[0n"};
    for (size_t r = 0; r < sizeof replies / sizeof replies[0]; r++) {
        size_t len = strlen(replies[r]);
        for (size_t cut = 1; cut < len; cut++) {
            console_key k = {0};
            char a[16], b[16];
            memcpy(a, replies[r], cut);
            a[cut] = '\0';
            strcpy(b, replies[r] + cut);
            CHECK(!feed(&k, a));
            CHECK(!feed(&k, b));
            CHECK(feed(&k, "x")); /* and the parser is back to normal */
        }
    }
}

/* A sequence cut short does not swallow keys for long. */
static void test_recovery(void)
{
    console_key k = {0};
    CHECK(!feed(&k, "\x1b["));
    console_key_idle(&k); /* a read with no bytes */
    CHECK(feed(&k, "x"));

    /* A runaway sequence: after 32 parameter bytes the parser gives up. */
    console_key_idle(&k);
    CHECK(!feed(&k, "\x1b[11111111111111111111111111111111")); /* ESC [ and 32 digits */
    CHECK(feed(&k, "1"));

    /* A control byte inside a sequence ends it, without counting as a key. */
    console_key_idle(&k);
    CHECK(!feed(&k, "\x1b[1\r"));
    CHECK(feed(&k, "\r"));
}

int main(void)
{
    test_single_reads();
    test_split_reads();
    test_recovery();
    return check_report("console_key");
}
