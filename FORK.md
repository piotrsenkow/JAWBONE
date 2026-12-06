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

## Tests

```
cmake -S tests -B build-tests && cmake --build build-tests && ctest --test-dir build-tests
```

`tests/sim/` runs the real scheduler, GPS and transmit code against a simulated clock and GPS: about 2 hours of flight per scenario, in under a second.

General fixes are offered upstream as pull requests.
