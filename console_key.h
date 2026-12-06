/*
 * Whether bytes read from the USB serial port are a key press that should open the setup
 * menu. Terminal programs can send control bytes or an escape sequence (ESC [ ...) when
 * they connect or answer a query, which in stock JAWBONE opened the menu by accident. Idea
 * from EngineerGuy314/JAWBONE pull request 17 (The-Bootloader), which accepts printable
 * characters only. This also skips whole escape sequences (CSI: ESC [ ... final byte; SS3:
 * ESC O x), even when one is split across two reads.
 *
 * Pure C11, tested in tests/test_console_key.c.
 */
#ifndef JAWBONE_CONSOLE_KEY_H
#define JAWBONE_CONSOLE_KEY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Parser state carried between reads. Zero it to start. */
typedef struct {
    uint8_t state;
    uint8_t length; /* bytes into the current escape sequence */
} console_key;

/* Feed every byte of a read. True if any of them is a key press: a printable character or
   Enter, outside an escape sequence. */
bool console_key_feed(console_key *k, const uint8_t *bytes, size_t n);

/* Call when a read finds no bytes: an escape sequence still open by then was cut short, so
   the next byte is read as a key again. */
void console_key_idle(console_key *k);

#endif
