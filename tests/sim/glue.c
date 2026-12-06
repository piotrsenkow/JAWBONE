/*
 * Stands in for main.c in the scheduler simulation: its globals, its start-up sequence and
 * its main loop, reduced to what the scheduler depends on. Keep in step with main.c.
 */
#include <string.h>

#include "defines.h"
#include "sim.h"

_Static_assert(GPS_ENABLE_PIN == 11 && VFO_ENABLE_PIN == 18, "sim.c pin numbers out of date");

/* main.c globals used by WSPRbeacon.c and utilities.c */
char _band_hop[2] = "0";
uint32_t XMIT_FREQUENCY;
uint32_t XMIT_FREQUENCY_10_METER;
int RFOUT_PIN;
int xmit_count;
int32_t seconds_for_lock_previous;
int gps_state;
uint16_t xmit_starts;
uint16_t xmit_ends;
int night_mode;
int trigger_a_save;
int trigger_sleep;
float deg_f;
RfGenStruct RfGen;

/* External definitions for the inline helpers in defines.h. */
extern inline uint64_t GetUptime64(void);
extern inline uint32_t GetTime32(void);
extern inline uint32_t PicoU64timeToSeconds(uint64_t u64tm);
extern inline uint32_t DecimalStr2ToNumber(const char *p);
extern inline void PRN32(uint32_t *val);

/* Record what each packet encodes, then encode it as the firmware would
   (linked with -Wl,--wrap=wspr_encode). */
void __real_wspr_encode(const char *call, const char *loc, const int8_t dbm, uint8_t *symbols,
                        uint8_t verbos);
void __wrap_wspr_encode(const char *call, const char *loc, const int8_t dbm, uint8_t *symbols,
                        uint8_t verbos);
void __wrap_wspr_encode(const char *call, const char *loc, const int8_t dbm, uint8_t *symbols,
                        uint8_t verbos)
{
    char text[40];
    snprintf(text, sizeof text, "%s %s %d", call, loc, dbm);
    sim_note_packet(text);
    __real_wspr_encode(call, loc, dbm, symbols, verbos);
}

int sim_run_boot(const sim_scenario *sc, uint64_t t_boot_us)
{
    sim_boot(sc, t_boot_us);
    sleep_ms((uint32_t)(sc->boot_s * 1000)); /* main.c start-up blink */

    deg_f = sc->deg_f;
    night_mode = (sc->battery_mode && deg_f < LOW_CUTOFF_TEMP_FOR_SLEEP) ? 1 : 0;
    trigger_sleep = 0;
    XMIT_FREQUENCY = 14097100u - 40u; /* 20 m, lane 2 */

    WSPRbeaconContext *pWB = WSPRbeaconInit(sc->callsign, CONFIG_LOCATOR4, 10, XMIT_FREQUENCY, 0,
                                            RFOUT_PIN, (uint8_t)sc->start_minute,
                                            (uint8_t)(sc->id13[0] - '0'),
                                            (uint8_t)(sc->suffix - '0'), sc->dext, &RfGen);
    pWB->_txSched.verbosity = 0;
    pWB->_txSched.suffix = (uint8_t)(sc->suffix - '0');
    pWB->_txSched.Optional_Debug = 0;
    RfGen._pGPStime = GPStimeInit(9600);
    RfGen._pGPStime->Optional_Debug = 0;
    pWB->_txSched.low_power_mode = sc->battery_mode ? 1 : 0;
    strcpy(pWB->_txSched.id13, sc->id13);
    RfGen._pGPStime->verbosity = 0;

    watchdog_enable(WATCHDOG_TIMEOUT_MS, true);
    for (;;) {
        uint64_t start = sim_now();
        watchdog_update();
        GPStimeProcess();
        WSPRbeaconTxScheduler(pWB, YES);
        pWB->_txSched.temp_in_Celsius = (int8_t)sc->temp_c;
        RfGen._pGPStime->temp_in_Celsius = (int8_t)sc->temp_c;
        pWB->_txSched.voltage = sc->volts;
        sleep_ms(50);
        sim_loop_pass(sim_now() - start);
        if (trigger_sleep == 1) { /* main.c: write_NVRAM(), then go_to_sleep() */
            gpio_put(GPS_ENABLE_PIN, 1);
            gpio_put(VFO_ENABLE_PIN, 1);
            watchdog_disable();
            sim_end_boot(EV_SLEEP);
            return EV_SLEEP;
        }
        if (sim_now() >= sc->t_end_us) {
            sim_end_boot(EV_END);
            return EV_END;
        }
    }
}
