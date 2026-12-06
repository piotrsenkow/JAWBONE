/*
 * Scheduler simulation tests (see sim.h). Each scenario runs the real scheduler for about two
 * hours of simulated time, then checks what went on air and when.
 *
 * Built twice: GPS_OFF_WHILE_WAITING=1 (this branch's default) and =0 (stock behaviour).
 * The scenario marked "report" documents upstream behaviour found by the simulation; it only
 * checks that nothing crashed or stalled.
 */
#include <stdlib.h>
#include <string.h>

#include "check.h"
#include "sim.h"

#ifndef GPS_OFF_WHILE_WAITING
#error "build with -DGPS_OFF_WHILE_WAITING=0 or 1"
#endif

#define HMS(h, m, s) (((uint64_t)(h) * 3600u + (uint64_t)(m) * 60u + (uint64_t)(s)) * SIM_S)
#define MIN_US (60u * SIM_S)

static sim_scenario base(const char *name)
{
    sim_scenario sc;
    memset(&sc, 0, sizeof sc);
    sc.name = name;
    sc.t_start_us = HMS(14, 1, 30);
    sc.t_end_us = HMS(16, 5, 0); /* windows at 14:10, 14:20, ... 16:00: 12 */
    sc.gps.boot_s = 1.0;
    sc.gps.time_s = 5.0;
    sc.gps.fix_s = 40.0;
    sc.gps.latency_us = 150000;
    sc.gps.lat_1e7 = 418800000; /* over Chicago: grid EN61, outside every no-transmit region */
    sc.gps.lon_1e7 = -876300000;
    sc.gps.alt_m = 12000.0;
    strcpy(sc.callsign, "K1ABC"); /* example call from the WSJT-X documentation; nothing transmits */
    strcpy(sc.id13, "Q1");
    sc.start_minute = 0;
    sc.suffix = '-';
    strcpy(sc.dext, "---");
    sc.deg_f = 700.0f; /* at or above LOW_CUTOFF_TEMP_FOR_SLEEP (666): no sleep after a window */
    sc.volts = 4.0;
    sc.temp_c = -40;
    sc.sleep_s = 120.0;
    sc.boot_s = 8.5;
    return sc;
}

typedef struct {
    int tx;            /* transmissions */
    int tx_whole;      /* 162 symbols, all with the clock chip powered */
    int first_packets; /* transmissions starting in the window's first minute */
    double off_min, off_max; /* their start, seconds after the minute */
    int windows;       /* 10-minute windows with at least one transmission */
    double gps_on_per_10min_s;
    int gps_ons;
    int boots;
    double max_loop_s;
    double max_wd_gap_s;
} summary;

static summary summarize(const sim_scenario *sc)
{
    const sim_log *L = sim_shm;
    summary s;
    memset(&s, 0, sizeof s);
    s.off_min = 1e9;
    s.off_max = -1e9;
    int64_t last_window = -1;
    for (int i = 0; i < L->n_tx; i++) {
        const sim_tx *x = &L->tx[i];
        s.tx++;
        if (x->symbols == 162 && x->symbols_vfo_off == 0) {
            s.tx_whole++;
        }
        int digit = (int)((x->t_first / MIN_US) % 10u);
        if (digit == sc->start_minute) {
            double off = (double)(x->t_first % MIN_US) / SIM_S;
            s.first_packets++;
            s.off_min = off < s.off_min ? off : s.off_min;
            s.off_max = off > s.off_max ? off : s.off_max;
        }
        int64_t window = (int64_t)((x->t_first - (uint64_t)sc->start_minute * MIN_US) / (10u * MIN_US));
        if (window != last_window) {
            s.windows++;
            last_window = window;
        }
    }
    uint64_t on_since = 0, total = 0;
    bool on = false;
    for (int i = 0; i < L->n_events; i++) {
        const sim_event *e = &L->ev[i];
        if (e->type == EV_GPS_ON && !on) {
            on = true;
            on_since = e->t;
            s.gps_ons++;
        } else if ((e->type == EV_GPS_OFF || e->type == EV_END) && on) {
            on = false;
            total += e->t - on_since;
        }
    }
    s.gps_on_per_10min_s = (double)total / SIM_S / ((double)(sc->t_end_us - sc->t_start_us) / (600.0 * SIM_S));
    s.boots = L->boots;
    s.max_loop_s = (double)L->max_loop_us / SIM_S;
    s.max_wd_gap_s = (double)L->max_watchdog_gap_us / SIM_S;
    return s;
}

static void print_summary(const sim_scenario *sc, const summary *s)
{
    printf("  %-24s boots %3d  tx %3d (%3d whole)  windows %3d", sc->name, s->boots, s->tx,
           s->tx_whole, s->windows);
    if (s->first_packets > 0) {
        printf("  slot start +%.2f..+%.2f s", s->off_min, s->off_max);
    }
    printf("  GPS on %5.1f s per 10 min (%d power-ons)  longest loop pass %.2f s\n",
           s->gps_on_per_10min_s, s->gps_ons, s->max_loop_s);
}

static int status_index(const char *kind)
{
    for (int i = 0; i < sim_shm->n_status; i++) {
        if (strcmp(sim_shm->status[i], kind) == 0) {
            return i;
        }
    }
    return -1;
}

static bool saw_status(const char *kind) { return status_index(kind) >= 0; }

static void print_statuses(void)
{
    for (int i = 0; i < sim_shm->n_status; i++) {
        printf("      status: %s\n", sim_shm->status[i]);
    }
}

static summary run(const sim_scenario *sc)
{
    CHECK_EQ(sim_run(sc), 0);
    summary s = summarize(sc);
    print_summary(sc, &s);
    /* Safety for every scenario: the watchdog (8 s) would never fire. */
    CHECK(s.max_loop_s < 8.0);
    CHECK(s.max_wd_gap_s < 8.0);
    return s;
}

/* Normal flight: fix 40 s after power-on, 2 packets per window. */
static void normal(void)
{
    sim_scenario sc = base("normal");
    summary s = run(&sc);
    CHECK_EQ(s.boots, 1);
    CHECK_EQ(s.windows, 12);
    CHECK_EQ(s.tx, 24);
    CHECK_EQ(s.tx_whole, 24);
    CHECK_EQ(s.first_packets, 12);
    CHECK(s.off_min >= 0.1);
    CHECK(s.off_max <= 1.0);
    /* First packet: callsign, 4-character grid, 13 dBm. Second: U4B telemetry callsign. */
    CHECK(sim_shm->n_tx >= 2 && strcmp(sim_shm->tx[0].packet, "K1ABC EN61 13") == 0);
    CHECK(sim_shm->n_tx >= 2 && sim_shm->tx[1].packet[0] == 'Q' && sim_shm->tx[1].packet[2] == '1');
    /* The second packet starts 120 s after the first. */
    if (sim_shm->n_tx >= 2) {
        int64_t gap = (int64_t)(sim_shm->tx[1].t_first - sim_shm->tx[0].t_first);
        CHECK(gap > 119 * (int64_t)SIM_S && gap < 121 * (int64_t)SIM_S);
    }
#if GPS_OFF_WHILE_WAITING
    CHECK(s.gps_on_per_10min_s < 75.0); /* fix (40 s) + settle (15 s), plus margin */
#else
    CHECK(s.gps_on_per_10min_s > 300.0); /* stock: on from the window's end to the next slot */
#endif
    /* The console status line went through every state. */
    print_statuses();
    CHECK(saw_status("GPS on # s, no data from it yet"));
    CHECK(saw_status("GPS searching # s, # sats"));
    CHECK(saw_status("GPS fix, # sats, slot in # s"));
    CHECK(saw_status("transmitting, symbol # of #, # s into the packet"));
    CHECK(saw_status("GPS off to save power, slot in # s") == (GPS_OFF_WHILE_WAITING == 1));
    CHECK(!saw_status("GPS fix, # sats, no slot in the schedule"));
    CHECK_EQ(sim_shm->uart_line_errors, 0);
    CHECK_EQ(sim_shm->uart_dropped, 0);
}

/* A noisy GPS line: 1 character in 300 damaged at random, flagged as a framing error. A
   sentence is about 70 characters, so about 1 in 4 fails its checksum. */
static void noisy_uart(void)
{
    sim_scenario sc = base("noisy GPS line");
    sc.gps.noise_every = 300;
    summary s = run(&sc);
    CHECK(sim_shm->uart_line_errors > 100);
    /* Each damaged character counted once: none missed, none counted twice. A few can still
       be queued when a boot ends. */
    CHECK(sim_shm->uart_line_errors <= sim_shm->uart_noise_sent);
    CHECK(sim_shm->uart_line_errors + 5u * (uint32_t)s.boots >= sim_shm->uart_noise_sent);
    CHECK_EQ(sim_shm->uart_dropped, 0);
    printf("      %lu damaged characters counted\n", (unsigned long)sim_shm->uart_line_errors);
#if GPS_OFF_WHILE_WAITING
    /* The slot is timed from the last good sentence, so a lost sentence at second 0 does not
       cost the window. */
    CHECK_EQ(s.windows, 12);
    CHECK_EQ(s.tx_whole, 24);
#else
    /* Stock watches for the sentence at second 0 of the slot minute; losing it loses the window. */
    CHECK(s.windows < 12);
    CHECK(s.windows > 0);
#endif
}

/* RP2040 timer 100 ppm fast or slow: more than three times the 12 MHz crystal's rating. */
static void drift(int64_t ppb, const char *name)
{
    sim_scenario sc = base(name);
    sc.timer_ppb = ppb;
    summary s = run(&sc);
    CHECK_EQ(s.windows, 12);
    CHECK_EQ(s.tx_whole, 24);
    CHECK_EQ(s.first_packets, 12);
    CHECK(s.off_min >= 0.0);
    CHECK(s.off_max <= 1.1);
}

/* Over London: inside a no-transmit region. Nothing may go out. */
static void geofence(void)
{
    sim_scenario sc = base("geofence London");
    sc.gps.lat_1e7 = 515070000;
    sc.gps.lon_1e7 = -1280000;
    summary s = run(&sc);
    CHECK_EQ(s.tx, 0);
    CHECK_EQ(s.boots, 1);
    CHECK(saw_status("GPS fix, # sats, slot in # s; last window skipped, no-transmit region"));
#if GPS_OFF_WHILE_WAITING
    CHECK(s.gps_ons >= 12); /* still fixing every window, ready for when it leaves the region */
#endif
}

/* Starts over London, leaves the region at 14:35. The console says a window was skipped until
   the next window goes out, then stops saying it.
   Stock keeps the GPS on, so the 14:40 window sees the new position: 9 windows. With the GPS
   off while waiting, the decision for 14:40 uses the fix taken just after the 14:30 window
   (about 14:31, still over London), so 14:40 is skipped too: 8 windows. The position behind a
   geofence decision is 5 to 10 minutes old in that build. */
static void leaves_geofence(void)
{
    sim_scenario sc = base("leaves no-transmit region");
    sc.gps.lat_1e7 = 515070000;
    sc.gps.lon_1e7 = -1280000;
    sc.gps.move_at_us = HMS(14, 35, 0);
    sc.gps.lat2_1e7 = 418800000;
    sc.gps.lon2_1e7 = -876300000;
    summary s = run(&sc);
#if GPS_OFF_WHILE_WAITING
    CHECK_EQ(s.windows, 8); /* 14:50 to 16:00 */
    CHECK_EQ(s.tx_whole, 16);
#else
    CHECK_EQ(s.windows, 9); /* 14:40 to 16:00 */
    CHECK_EQ(s.tx_whole, 18);
#endif
    int noted = status_index("GPS fix, # sats, slot in # s; last window skipped, no-transmit region");
    CHECK(noted >= 0);
    CHECK(sim_shm->n_tx > 0);
    if (noted >= 0 && sim_shm->n_tx > 0) {
        CHECK(sim_shm->status_last[noted] < sim_shm->tx[0].t_first);
    }
}

/* GPS talks but never gets a fix: power-cycled every 20 minutes, never transmits. */
static void never_fix(void)
{
    sim_scenario sc = base("GPS never fixes");
    sc.gps.fix_s = -1;
    summary s = run(&sc);
    CHECK_EQ(s.tx, 0);
    CHECK(s.gps_ons >= 6 && s.gps_ons <= 7); /* 123.5 minutes: on at 0, 20, ... 120 */
}

/* GPS sends nothing: same, from the "no serial data" state. */
static void silent(void)
{
    sim_scenario sc = base("GPS silent");
    sc.gps.silent = true;
    summary s = run(&sc);
    CHECK_EQ(s.tx, 0);
    CHECK(s.gps_ons >= 6 && s.gps_ons <= 7);
}

/* Fix after 19 minutes, then a 10 s dropout 21 minutes after power-on while waiting for the
   slot. The GPS must not be power-cycled: it is not stuck. (Before the fix in 014b6cc's
   follow-up, the 20-minute limit counted from power-on and would restart it here.) */
static void late_fix_then_dropout(void)
{
    sim_scenario sc = base("late fix, short dropout");
    sc.t_end_us = HMS(14, 35, 0);
    sc.gps.fix_s = 19 * 60;
    sc.gps.n_dropout = 1;
    sc.gps.dropout[0].from_us = HMS(14, 22, 0);
    sc.gps.dropout[0].to_us = HMS(14, 22, 10);
    summary s = run(&sc);
    CHECK_EQ(s.gps_ons, 2); /* boot, and again after the 14:30 window; no restart */
    CHECK_EQ(s.first_packets, 1);
    CHECK_EQ(s.tx_whole, 2);
}

/* Cold, solar only, 4 packets per window. Upstream (LOW_CUTOFF_TEMP_FOR_SLEEP 666, any
   mode) slept 2 minutes and rebooted after every window here, woke too late for the next
   slot, and sent only 6 windows of 12. Sleep is now battery mode only. */
static void cold_solar_4_packets(void)
{
    sim_scenario sc = base("cold, solar, 4 packets");
    sc.t_end_us = HMS(16, 9, 0); /* the 16:00 window's fourth packet ends at about 16:08 */
    sc.deg_f = 20.0f;
    strcpy(sc.dext, "11-");
    summary s = run(&sc);
    CHECK_EQ(s.boots, 1);
    CHECK_EQ(s.windows, 12);
    CHECK_EQ(s.tx_whole, 48);
}

/* Cold, battery mode (night, with the simulation's stand-in cutoff of 32 F): one window, about
   2 minutes of sleep, reboot. With 2 packets it still makes every window. */
static void cold_battery(void)
{
    sim_scenario sc = base("cold, battery mode");
    sc.deg_f = 20.0f;
    sc.battery_mode = true;
    summary s = run(&sc);
    CHECK(s.boots >= 12);
    CHECK_EQ(s.windows, 12);
    CHECK_EQ(s.tx_whole, 24);
}

/* All three extended-telemetry slots: 5 packets fill the whole window. Upstream never switched
   the GPS on again after the first fix, so every packet carried that position. Now each window
   starts from a fresh fix, which costs every other window. */
static void five_packets(void)
{
    sim_scenario sc = base("5 packets");
    strcpy(sc.dext, "111");
    summary s = run(&sc);
    CHECK_EQ(s.windows, 6);   /* 14:10, 14:30, ... 15:50 */
    CHECK_EQ(s.tx_whole, 30);
    CHECK(s.gps_ons >= 6);    /* a fresh fix before every window */
    CHECK(s.off_min >= 0.1);
    CHECK(s.off_max <= 1.0);
}

/* Report: standalone beacon mode (id13 "--", no suffix) schedules only packet type 3, but the
   slot test only starts on type 1. */
static void standalone(void)
{
    sim_scenario sc = base("report: standalone mode");
    strcpy(sc.id13, "--");
    run(&sc);
}

int main(void)
{
    printf("GPS_OFF_WHILE_WAITING=%d\n", GPS_OFF_WHILE_WAITING);
    normal();
    noisy_uart();
    drift(100000, "timer +100 ppm");
    drift(-100000, "timer -100 ppm");
    geofence();
    leaves_geofence();
    never_fix();
    silent();
    late_fix_then_dropout();
    cold_solar_4_packets();
    cold_battery();
    five_packets();
    standalone();
    return check_report(GPS_OFF_WHILE_WAITING ? "test_scheduler_sim" : "test_scheduler_sim_stock");
}
