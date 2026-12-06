/* Simulated clock, pins, UART, interrupts and GPS receiver for the scheduler simulation. */
#define _GNU_SOURCE
#include "sim.h"

#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

#include "sim_sdk.h"

/* Same pins as defines.h; glue.c checks they match. */
#define SIM_GPS_ENABLE_PIN 11
#define SIM_VFO_ENABLE_PIN 18

sim_log *sim_shm;

static const sim_scenario *S;
static uint64_t T;      /* true time, us */
static uint64_t T_boot; /* true time at this boot */

/* ---- the two clocks ---------------------------------------------------------------- */

static uint64_t timer_at(uint64_t t)
{
    uint64_t d = t - T_boot;
    int64_t adj = (int64_t)(((__int128)d * S->timer_ppb) / 1000000000);
    return (uint64_t)((int64_t)d + adj);
}

/* Earliest true time at which the RP2040 timer reads at least v. */
static uint64_t true_time_of_timer(uint64_t v)
{
    uint64_t d = (uint64_t)(((__int128)v * 1000000000) / (1000000000 + S->timer_ppb));
    while (d > 0 && timer_at(T_boot + d - 1) >= v) {
        d--;
    }
    while (timer_at(T_boot + d) < v) {
        d++;
    }
    return T_boot + d;
}

sim_timer_hw_t sim_timer_hw;

static void set_time(uint64_t t)
{
    T = t;
    uint64_t v = timer_at(T);
    sim_timer_hw.timerawl = sim_timer_hw.timelr = (uint32_t)v;
    sim_timer_hw.timerawh = sim_timer_hw.timehr = (uint32_t)(v >> 32);
}

uint64_t sim_now(void) { return T; }
absolute_time_t get_absolute_time(void) { return timer_at(T); }
uint64_t time_us_64(void) { return timer_at(T); }
uint32_t time_us_32(void) { return (uint32_t)timer_at(T); }

/* ---- event log ------------------------------------------------------------------------ */

static void log_event(int type)
{
    if (sim_shm->n_events >= SIM_MAX_EVENTS) {
        sim_shm->overflow = 1;
        return;
    }
    sim_shm->ev[sim_shm->n_events].t = T;
    sim_shm->ev[sim_shm->n_events].type = type;
    sim_shm->n_events++;
}

void sim_note_packet(const char *text)
{
    snprintf(sim_shm->pending_packet, sizeof sim_shm->pending_packet, "%s", text);
}

/* ---- GPIO ----------------------------------------------------------------------------- */

static void push_break(void);

static bool pin[32];
static bool gps_on, vfo_on;
static uint64_t gps_t_on;
static uint64_t gps_next_second; /* UTC second of the next sentence */

void gpio_put(uint gpio, bool value)
{
    if (gpio >= 32) {
        return;
    }
    pin[gpio] = value;
    if (gpio == SIM_GPS_ENABLE_PIN) { /* inverse logic: low = powered */
        bool on = !value;
        if (on != gps_on) {
            gps_on = on;
            log_event(on ? EV_GPS_ON : EV_GPS_OFF);
            if (on) {
                gps_t_on = T;
                uint64_t first = T + (uint64_t)(S->gps.boot_s * SIM_S);
                gps_next_second = (first + SIM_S - 1) / SIM_S;
            } else {
                push_break();
            }
        }
    } else if (gpio == SIM_VFO_ENABLE_PIN) {
        bool on = !value;
        if (on != vfo_on) {
            vfo_on = on;
            log_event(on ? EV_VFO_ON : EV_VFO_OFF);
        }
    }
}

bool gpio_get(uint gpio) { return gpio < 32 ? pin[gpio] : false; }

/* ---- UART and interrupts ---------------------------------------------------------------- */

struct sim_uart {
    int id;
};
static struct sim_uart u0 = {0}, u1 = {1};
uart_inst_t *const sim_uart0 = &u0;
uart_inst_t *const sim_uart1 = &u1;

static char rxq[8192];
static uint8_t rxq_err[8192]; /* RSR flags for each queued character */
static unsigned rx_head, rx_tail;
static bool uart1_rx_irq;
static uint32_t noise_state; /* xorshift32, for noise_every */
static uart_hw_t uart_regs[2];

uart_hw_t *uart_get_hw(uart_inst_t *u) { return &uart_regs[u == uart1 ? 1 : 0]; }

uint uart_init(uart_inst_t *u, uint baud)
{
    (void)u;
    return baud;
}
void uart_deinit(uart_inst_t *u) { (void)u; }
void uart_set_irq_enables(uart_inst_t *u, bool rx, bool tx)
{
    (void)tx;
    if (u == uart1) {
        uart1_rx_irq = rx;
    }
}
bool uart_is_readable(uart_inst_t *u) { return u == uart1 && rx_head != rx_tail; }
char uart_getc(uart_inst_t *u)
{
    if (u != uart1 || rx_head == rx_tail) {
        return 0;
    }
    char c = rxq[rx_tail];
    uart_regs[1].rsr |= rxq_err[rx_tail]; /* stays set until the firmware writes RSR */
    rx_tail = (rx_tail + 1) % sizeof rxq;
    return c;
}

static irq_handler_t handler[32];
static bool irq_on[32];
void irq_set_exclusive_handler(uint num, irq_handler_t h)
{
    if (num < 32) {
        handler[num] = h;
    }
}
void irq_set_enabled(uint num, bool en)
{
    if (num < 32) {
        irq_on[num] = en;
    }
}

/* ---- I2C: count writes, so a transmit-alarm interrupt that set a frequency is a symbol */

struct sim_i2c {
    int id;
};
static struct sim_i2c i2c_a = {0}, i2c_b = {1};
i2c_inst_t *const sim_i2c0 = &i2c_a;
i2c_inst_t *const sim_i2c1 = &i2c_b;
static unsigned long i2c_writes;

int i2c_write_blocking(i2c_inst_t *i2c, uint8_t addr, const uint8_t *src, size_t len, bool nostop)
{
    (void)i2c; (void)addr; (void)src; (void)nostop;
    i2c_writes++;
    return (int)len;
}
int i2c_read_blocking(i2c_inst_t *i2c, uint8_t addr, uint8_t *dst, size_t len, bool nostop)
{
    (void)i2c; (void)addr; (void)nostop;
    memset(dst, 0, len);
    return (int)len;
}

/* ---- watchdog ----------------------------------------------------------------------------- */

static bool wd_on;
static uint64_t wd_last;
void watchdog_enable(uint32_t delay_ms, bool pause_on_debug)
{
    (void)delay_ms; (void)pause_on_debug;
    wd_on = true;
    wd_last = T;
}
void watchdog_update(void)
{
    if (wd_on) {
        uint64_t gap = T - wd_last;
        if (gap > sim_shm->max_watchdog_gap_us) {
            sim_shm->max_watchdog_gap_us = gap;
        }
        wd_last = T;
    }
}
void watchdog_disable(void) { wd_on = false; }

void sim_panic(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    log_event(EV_PANIC);
    _exit(3);
}

/* ---- GPS receiver ------------------------------------------------------------------------- */

/* The GPS's TX line goes low when it loses power: the UART receives one 0 character flagged
   as a break (and a framing error). */
static void push_break(void)
{
    unsigned next = (rx_head + 1) % sizeof rxq;
    if (next != rx_tail) {
        rxq[rx_head] = '\0';
        rxq_err[rx_head] = 0x4u | 0x1u; /* BE | FE */
        rx_head = next; /* delivered by the interrupt pump, like any other character */
    }
}

static void push_sentence(const char *body)
{
    unsigned sum = 0;
    for (const char *p = body; *p; p++) {
        sum ^= (unsigned char)*p;
    }
    char line[160];
    int n = snprintf(line, sizeof line, "$%s*%02X\r\n", body, sum);
    for (int i = 0; i < n; i++) {
        unsigned next = (rx_head + 1) % sizeof rxq;
        if (next == rx_tail) {
            return; /* UART overrun: real hardware drops characters too */
        }
        char c = line[i];
        uint8_t err = 0;
        noise_state ^= noise_state << 13;
        noise_state ^= noise_state >> 17;
        noise_state ^= noise_state << 5;
        if (S->gps.noise_every > 0 && noise_state % (uint32_t)S->gps.noise_every == 0) {
            c ^= 0x20;   /* damaged on the wire */
            err = 0x1u;  /* framing error */
            sim_shm->uart_noise_sent++;
        }
        rxq[rx_head] = c;
        rxq_err[rx_head] = err;
        rx_head = next;
    }
}

static void coord(char *out, size_t size, int64_t v_1e7, int deg_digits, char pos, char neg)
{
    char hemi = v_1e7 < 0 ? neg : pos;
    uint64_t a = (uint64_t)(v_1e7 < 0 ? -v_1e7 : v_1e7);
    uint64_t deg = a / 10000000u;
    uint64_t min_1e5 = (a % 10000000u) * 6u / 10u; /* minutes x 1e5 */
    snprintf(out, size, "%0*llu%02llu.%05llu,%c", deg_digits, (unsigned long long)deg,
             (unsigned long long)(min_1e5 / 100000u), (unsigned long long)(min_1e5 % 100000u),
             hemi);
}

static void gps_deliver(uint64_t second)
{
    double since_on = ((double)second * SIM_S - (double)gps_t_on) / SIM_S;
    bool has_time = since_on >= S->gps.time_s;
    bool fix = S->gps.fix_s >= 0 && since_on >= S->gps.fix_s;
    for (int i = 0; i < S->gps.n_dropout; i++) {
        if (second * SIM_S >= S->gps.dropout[i].from_us && second * SIM_S < S->gps.dropout[i].to_us) {
            fix = false;
        }
    }
    unsigned s = (unsigned)(second % 86400u);
    char hms[16] = "";
    if (has_time) {
        snprintf(hms, sizeof hms, "%02u%02u%02u.00", s / 3600u, s / 60u % 60u, s % 60u);
    }
    char body[128];
    if (fix) {
        char lat[24], lon[24];
        bool moved = S->gps.move_at_us > 0 && second * SIM_S >= S->gps.move_at_us;
        coord(lat, sizeof lat, moved ? S->gps.lat2_1e7 : S->gps.lat_1e7, 2, 'N', 'S');
        coord(lon, sizeof lon, moved ? S->gps.lon2_1e7 : S->gps.lon_1e7, 3, 'E', 'W');
        snprintf(body, sizeof body, "GNGGA,%s,%s,%s,1,08,1.0,%.1f,M,0.0,M,,", hms, lat, lon,
                 S->gps.alt_m);
        push_sentence(body);
        snprintf(body, sizeof body, "GNRMC,%s,A,%s,%s,25.0,90.0,101226,,,A", hms, lat, lon);
        push_sentence(body);
    } else {
        snprintf(body, sizeof body, "GNGGA,%s,,,,,0,%02d,25.5,,,,,,", hms, has_time ? 3 : 0);
        push_sentence(body);
        snprintf(body, sizeof body, "GNRMC,%s,V,,,,,,,,,,N", hms);
        push_sentence(body);
    }
    if (handler[UART1_IRQ] && irq_on[UART1_IRQ] && uart1_rx_irq) {
        handler[UART1_IRQ]();
    }
}

static uint64_t gps_event_time(void)
{
    if (!gps_on || S->gps.silent) {
        return UINT64_MAX;
    }
    return gps_next_second * SIM_S + S->gps.latency_us;
}

/* ---- transmit alarm (TxChannel.c programs TIMER alarm 0) ----------------------------------- */

static bool alarm_valid;
static uint32_t alarm_shadow;
static uint64_t alarm_fire_timer;

static uint64_t alarm_event_time(void)
{
    if (!handler[TIMER_IRQ_0] || !irq_on[TIMER_IRQ_0] || !(sim_timer_hw.inte & 1u)) {
        return UINT64_MAX;
    }
    if (!alarm_valid || sim_timer_hw.alarm[0] != alarm_shadow) {
        /* The hardware compares the low 32 bits of the timer with the alarm register. */
        uint64_t cur = timer_at(T);
        uint32_t delta = sim_timer_hw.alarm[0] - (uint32_t)cur;
        alarm_fire_timer = cur + (delta != 0 ? delta : (1ull << 32)); /* equal: next wrap */
        alarm_shadow = sim_timer_hw.alarm[0];
        alarm_valid = true;
    }
    return true_time_of_timer(alarm_fire_timer);
}

static void symbol_sent(void)
{
    sim_log *L = sim_shm;
    sim_tx *last = L->n_tx > 0 ? &L->tx[L->n_tx - 1] : NULL;
    if (last == NULL || T - last->t_last > 1500000u) {
        if (L->n_tx >= SIM_MAX_TX) {
            L->overflow = 1;
            return;
        }
        last = &L->tx[L->n_tx++];
        memset(last, 0, sizeof *last);
        last->t_first = T;
        snprintf(last->packet, sizeof last->packet, "%s", L->pending_packet);
        L->pending_packet[0] = '\0';
    }
    last->t_last = T;
    last->symbols++;
    if (!vfo_on) {
        last->symbols_vfo_off++;
    }
}

static void advance_to(uint64_t target)
{
    for (;;) {
        uint64_t g = gps_event_time();
        uint64_t a = alarm_event_time();
        uint64_t next = target;
        int which = 0;
        if (a <= next) {
            next = a;
            which = 2;
        }
        if (g < next || (g == next && which == 0)) {
            next = g;
            which = 1;
        }
        set_time(next);
        if (which == 1) {
            gps_deliver(gps_next_second++);
        } else if (which == 2) {
            unsigned long before = i2c_writes;
            alarm_valid = false; /* fired; the handler re-arms */
            handler[TIMER_IRQ_0]();
            if (i2c_writes != before) {
                symbol_sent();
            }
        } else {
            return;
        }
    }
}

static void advance_timer_us(uint64_t us) { advance_to(true_time_of_timer(timer_at(T) + us)); }

void sleep_ms(uint32_t ms) { advance_timer_us((uint64_t)ms * 1000u); }
void sleep_us(uint64_t us) { advance_timer_us(us); }
void busy_wait_us(uint64_t us) { advance_timer_us(us); }
void busy_wait_ms(uint32_t ms) { advance_timer_us((uint64_t)ms * 1000u); }

/* ---- boots and the runner ------------------------------------------------------------------ */

void sim_boot(const sim_scenario *sc, uint64_t t_boot_us)
{
    S = sc;
    T_boot = t_boot_us;
    memset(&sim_timer_hw, 0, sizeof sim_timer_hw);
    set_time(t_boot_us);
    memset(pin, 0, sizeof pin);
    pin[SIM_GPS_ENABLE_PIN] = pin[SIM_VFO_ENABLE_PIN] = true; /* both off until the firmware says */
    gps_on = vfo_on = false;
    rx_head = rx_tail = 0;
    noise_state = 2463534242u ^ (uint32_t)(t_boot_us / SIM_S);
    memset(uart_regs, 0, sizeof uart_regs);
    memset(handler, 0, sizeof handler);
    memset(irq_on, 0, sizeof irq_on);
    alarm_valid = false;
    wd_on = false;
    log_event(EV_BOOT);
}

void sim_loop_pass(uint64_t us)
{
    if (us > sim_shm->max_loop_us) {
        sim_shm->max_loop_us = us;
    }
}

void sim_end_boot(int reason)
{
    log_event(reason);
    sim_shm->t_now = T;
}

int sim_run(const sim_scenario *sc)
{
    if (sim_shm == NULL) {
        sim_shm = mmap(NULL, sizeof *sim_shm, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS,
                       -1, 0);
        if (sim_shm == MAP_FAILED) {
            perror("mmap");
            exit(2);
        }
    }
    memset(sim_shm, 0, sizeof *sim_shm);
    uint64_t t = sc->t_start_us;
    for (int boot = 0; t < sc->t_end_us; boot++) {
        if (boot >= 500) {
            fprintf(stderr, "%s: more than 500 boots\n", sc->name);
            return 1;
        }
        fflush(stdout);
        fflush(stderr);
        pid_t pid = fork();
        if (pid < 0) {
            perror("fork");
            return 1;
        }
        if (pid == 0) {
            if (getenv("SIM_VERBOSE") == NULL && freopen("/dev/null", "w", stdout) == NULL) {
                _exit(4);
            }
            alarm(120); /* a firmware hang that stops simulated time would otherwise hang the test */
            int r = sim_run_boot(sc, t);
            fflush(stdout);
            _exit(r);
        }
        int status = 0;
        waitpid(pid, &status, 0);
        if (!WIFEXITED(status) ||
            (WEXITSTATUS(status) != EV_SLEEP && WEXITSTATUS(status) != EV_END)) {
            fprintf(stderr, "%s: boot %d at %.1f s did not end cleanly (status 0x%x)\n", sc->name,
                    boot, (double)t / SIM_S, (unsigned)status);
            return 1;
        }
        sim_shm->boots++;
        if (WEXITSTATUS(status) == EV_END) {
            break;
        }
        t = sim_shm->t_now + (uint64_t)(sc->sleep_s * SIM_S);
    }
    return sim_shm->overflow ? 1 : 0;
}
