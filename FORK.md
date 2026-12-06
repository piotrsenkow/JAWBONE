# About this fork

A fork of [JAWBONE](https://github.com/EngineerGuy314/JAWBONE) by EngineerGuy314 (MIT, see `LICENSE`). The changes are on the `hardening` branch.

**Not flight-tested, and not yet run on hardware.** It builds with Pico SDK 2.3.1, and the host tests and the scheduler simulation pass.

## Changes from upstream

- **GPS input.** NMEA checksums are verified. Sentences are parsed in the main loop instead of the UART interrupt, which only queues characters (`nmea.c`, `GPStime.c`).
- **Grid buffer overflow at SEQ 60** fixed: an 11-byte `snprintf` into a 10-byte buffer.
- **Watchdog, 8 s.** The GPS is power-cycled after 20 minutes without a fix.
- **Crash-safe settings.** Two flash slots with a CRC-32 and a sequence number, so a power cut during a save cannot leave the tracker boot-looping (`settings_store.c`).
- **No-transmit regions** checked before each window (`geofence/`). The table is generated from a separate project. Not legal advice.
- **GPS off while waiting** for the slot (`GPS_OFF_WHILE_WAITING`). LED dark above 3,000 m.
- **Sleep after a window only in battery night mode.** The night cutoff is off until a real value is chosen. Upstream's 666 F made every mode sleep and reboot after every window.
- **With 5 packets per window**, each window starts from a fresh GPS fix.
- **Small fixes:** `i2cSendRegister` return value, RMC speed, datalog latitude and longitude order, `snprintf`.

### Ideas borrowed from upstream pull request 17

[EngineerGuy314/JAWBONE pull request 17](https://github.com/EngineerGuy314/JAWBONE/pull/17) by The-Bootloader, not merged upstream as of Dec 6, 2026. These reuse its ideas with different code:

- **Last reset cause** (`boot_cause.c`), printed at boot, in the menu and in each data log record:
  - power-on
  - 3.3 V supply dip (the MAX809 reset chip pulled RUN)
  - debugger
  - watchdog (firmware hung)
  - crash (HardFault, with pc and lr)
  - planned reboot
  - reboot by the boot ROM or a host tool, such as after flashing a UF2
- **GPS data log** (`datalog_store.c`), menu `D`:
  - Mode 1 is circular; mode 2 stops when full. Interval 1 to 999 min.
  - Each sample is one boot: wait up to 300 s for a fix, 15 s settle, write one 32-byte record, then sleep.
  - The clock chip stays off, so nothing is transmitted.
  - Records carry a CRC-16 and a sequence number. A sector is erased only when the log enters it.
  - A power cut loses at most the record being written (tested at every byte).
  - Capacity is 32,768 records in flash sectors 65 to 320, the area the stock text log used. Dump as CSV with `D` then `D`.
  - Repeating a page program on the W25Q16JV, to fill a page one record at a time, is unverified on hardware.
- **GPS UART:**
  - The 32-character receive FIFO is on.
  - Framing and parity errors and lost characters are counted, and logged per record.
  - A break, the line held low while the GPS is off, is counted separately and not as noise.
- **Status line** every 5 s on USB, at verbosity 1 or more: GPS state, satellites, seconds to the slot, the transmit symbol, and whether the last window was skipped in a no-transmit region.
- **Boot key filter** (`console_key.c`): only a printable key or Enter opens the setup menu. Terminal escape sequences are skipped, even when one is split across two reads. This also fixes a NULL pointer dereference when a key was pressed during the boot countdown.

### Known limits

- With the GPS off while waiting, the position behind a geofence decision comes from the fix taken after the previous window. It is 5 to 10 minutes old (simulation scenario "leaves no-transmit region").
- At 18 MHz, the data log scan at boot takes seconds when the log is full (estimate, not measured). It runs once per boot, with the GPS off.

## Tests

```
cmake -S tests -B build-tests && cmake --build build-tests && ctest --test-dir build-tests
```

`tests/sim/` runs the real scheduler, GPS and transmit code against a simulated clock and GPS: about 2 hours of flight per scenario, in under a second. It also injects line noise and GPS power-off breaks. `main.c` itself (menu, data log mode, HardFault handler) is only compile-checked.

General fixes are offered upstream as pull requests.
