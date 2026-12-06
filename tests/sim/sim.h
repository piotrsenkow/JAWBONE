/*
 * Scheduler simulation: runs JAWBONE's real WSPRbeacon.c, GPStime.c, nmea.c, TxChannel.c and
 * utilities.c on a PC against a simulated clock, GPS receiver and transmitter.
 *
 * Two clocks: true time (UTC, what the GPS reports and what WSPR slots are aligned to) and
 * the RP2040 timer, which counts from each boot and can run fast or slow by timer_ppb.
 * Every boot runs in a fresh forked process, so a reboot really does reset the firmware's
 * static state. Results come back through a shared-memory log.
 */
#ifndef JAWBONE_SIM_H
#define JAWBONE_SIM_H

#include <stdbool.h>
#include <stdint.h>

#define SIM_S 1000000ull /* microseconds per second */

/* GPS receiver model. Times in seconds after the receiver is powered on. */
typedef struct {
    double boot_s;      /* first sentence */
    double time_s;      /* sentences carry UTC time from here */
    double fix_s;       /* position fix from here; negative: never */
    bool silent;        /* sends nothing at all */
    int64_t lat_1e7;    /* degrees x 1e7 */
    int64_t lon_1e7;
    uint64_t move_at_us; /* > 0: from this true time on, the position is lat2, lon2 */
    int64_t lat2_1e7, lon2_1e7;
    double alt_m;
    uint32_t latency_us; /* sentence for UTC second N is complete at the UART at N + latency */
    int noise_every;     /* > 0: each character has a 1 in N chance of arriving damaged, with a
                            framing error (fixed pseudo-random sequence) */
    struct {
        uint64_t from_us, to_us; /* true time, no fix inside this window */
    } dropout[4];
    int n_dropout;
} sim_gps_cfg;

typedef struct {
    const char *name;
    uint64_t t_start_us; /* true UTC, microseconds since 00:00 of the scenario day */
    uint64_t t_end_us;
    int64_t timer_ppb;   /* RP2040 timer rate error, parts per billion (+ = fast) */
    sim_gps_cfg gps;
    /* firmware settings, as main.c would pass them */
    char callsign[7];
    char id13[3];
    int start_minute;
    char suffix;    /* '-' for none */
    char dext[5];   /* "---" for no extended telemetry */
    bool battery_mode;
    float deg_f;    /* RP2040 temperature reading, Fahrenheit */
    double volts;
    int temp_c;
    double sleep_s; /* how long go_to_sleep() really sleeps (RTC on the ring oscillator) */
    double boot_s;  /* power-up to scheduler start (main.c start-up blink, about 8.5 s) */
} sim_scenario;

enum {
    EV_BOOT = 1,
    EV_GPS_ON,
    EV_GPS_OFF,
    EV_VFO_ON,
    EV_VFO_OFF,
    EV_SLEEP,
    EV_END,
    EV_PANIC,
};

typedef struct {
    uint64_t t; /* true time */
    int type;
} sim_event;

/* One transmission: a run of WSPR symbols with no gap over 1.5 s. */
typedef struct {
    uint64_t t_first, t_last;
    int symbols;
    int symbols_vfo_off; /* symbols sent while the clock chip was powered off */
    char packet[40];     /* what wspr_encode() was asked to encode: call grid dBm */
} sim_tx;

#define SIM_MAX_EVENTS 8192
#define SIM_MAX_TX 2048

typedef struct {
    int n_events;
    sim_event ev[SIM_MAX_EVENTS];
    int n_tx;
    sim_tx tx[SIM_MAX_TX];
    uint64_t max_loop_us;        /* longest main-loop pass */
    uint64_t max_watchdog_gap_us; /* longest time between watchdog feeds while enabled */
    uint64_t t_now;              /* true time when the last boot ended */
    int boots;
    int overflow;
    char pending_packet[40];
    uint32_t uart_noise_sent;  /* characters the simulated line damaged */
    uint32_t uart_line_errors; /* GPStimeUartErrors(), summed over boots */
    uint32_t uart_dropped;
    int n_status;              /* distinct WSPRbeaconGetTxStatus() lines, up to the first digit */
    char status[24][72];
    uint64_t status_last[24];  /* true time each kind was last shown */
} sim_log;

extern sim_log *sim_shm;

/* sim.c, used by the firmware glue */
void sim_boot(const sim_scenario *sc, uint64_t t_boot_us);
uint64_t sim_now(void);
void sim_note_packet(const char *text);
void sim_loop_pass(uint64_t us);
void sim_end_boot(int reason);

/* glue.c: main.c's start-up and main loop. Returns EV_SLEEP or EV_END. */
int sim_run_boot(const sim_scenario *sc, uint64_t t_boot_us);

/* sim.c: run a whole scenario, one forked process per boot. 0 if every boot ended cleanly. */
int sim_run(const sim_scenario *sc);

#endif
