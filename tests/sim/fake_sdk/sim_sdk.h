/*
 * Host stand-ins for the Pico SDK calls used by WSPRbeacon.c, GPStime.c, TxChannel.c and
 * utilities.c, so those files compile unchanged on a PC for the scheduler simulation.
 *
 * Time is simulated (sim.c). It only moves inside sleep_ms()/sleep_us()/busy_wait_us(),
 * and any interrupt that falls due on the way runs at its exact simulated time: GPS
 * characters arriving on uart1, and the TIMER_IRQ_0 alarm that sends WSPR symbols.
 */
#ifndef SIM_SDK_H
#define SIM_SDK_H

#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef unsigned int uint;

/* Time: microseconds since boot on the RP2040 timer (which may run fast or slow). */
typedef uint64_t absolute_time_t;
absolute_time_t get_absolute_time(void);
static inline int64_t absolute_time_diff_us(absolute_time_t from, absolute_time_t to)
{
    return (int64_t)(to - from);
}
static inline absolute_time_t delayed_by_us(absolute_time_t t, uint64_t us) { return t + us; }
static inline absolute_time_t delayed_by_ms(absolute_time_t t, uint32_t ms)
{
    return t + (uint64_t)ms * 1000u;
}
static inline uint32_t to_ms_since_boot(absolute_time_t t) { return (uint32_t)(t / 1000u); }
static inline uint64_t to_us_since_boot(absolute_time_t t) { return t; }
static inline absolute_time_t make_timeout_time_ms(uint32_t ms)
{
    return get_absolute_time() + (uint64_t)ms * 1000u;
}
uint64_t time_us_64(void);
uint32_t time_us_32(void);
void sleep_ms(uint32_t ms);
void sleep_us(uint64_t us);
void busy_wait_us(uint64_t us);
void busy_wait_ms(uint32_t ms);
static inline void tight_loop_contents(void) {}

/* GPIO */
#define GPIO_IN 0
#define GPIO_OUT 1
enum gpio_function {
    GPIO_FUNC_SPI = 1,
    GPIO_FUNC_UART = 2,
    GPIO_FUNC_I2C = 3,
    GPIO_FUNC_PWM = 4,
    GPIO_FUNC_SIO = 5,
    GPIO_FUNC_PIO0 = 6,
    GPIO_FUNC_PIO1 = 7,
    GPIO_FUNC_NULL = 0x1f,
};
void gpio_put(uint gpio, bool value);
bool gpio_get(uint gpio);
static inline void gpio_init(uint gpio) { (void)gpio; }
static inline void gpio_set_dir(uint gpio, bool out) { (void)gpio; (void)out; }
static inline void gpio_set_function(uint gpio, int fn) { (void)gpio; (void)fn; }
static inline void gpio_pull_up(uint gpio) { (void)gpio; }
static inline void gpio_pull_down(uint gpio) { (void)gpio; }
static inline void gpio_disable_pulls(uint gpio) { (void)gpio; }
static inline void gpio_set_drive_strength(uint gpio, int s) { (void)gpio; (void)s; }

/* UART */
typedef struct sim_uart uart_inst_t;
extern uart_inst_t *const sim_uart0;
extern uart_inst_t *const sim_uart1;
#define uart0 sim_uart0
#define uart1 sim_uart1
typedef enum { UART_PARITY_NONE, UART_PARITY_EVEN, UART_PARITY_ODD } uart_parity_t;
uint uart_init(uart_inst_t *u, uint baud);
void uart_deinit(uart_inst_t *u);
static inline void uart_set_hw_flow(uart_inst_t *u, bool cts, bool rts)
{
    (void)u; (void)cts; (void)rts;
}
static inline void uart_set_format(uart_inst_t *u, uint data, uint stop, uart_parity_t p)
{
    (void)u; (void)data; (void)stop; (void)p;
}
static inline void uart_set_fifo_enabled(uart_inst_t *u, bool en) { (void)u; (void)en; }
void uart_set_irq_enables(uart_inst_t *u, bool rx, bool tx);
bool uart_is_readable(uart_inst_t *u);
char uart_getc(uart_inst_t *u);
static inline void uart_puts(uart_inst_t *u, const char *s) { (void)u; (void)s; }
/* Registers: only RSR (receive status) is modelled; sim.c sets it for each character read. */
typedef struct {
    volatile uint32_t dr, rsr;
} uart_hw_t;
uart_hw_t *uart_get_hw(uart_inst_t *u);
#define UART_UARTRSR_OE_BITS 0x8u
#define UART_UARTRSR_BE_BITS 0x4u
#define UART_UARTRSR_PE_BITS 0x2u
#define UART_UARTRSR_FE_BITS 0x1u
static inline void uart_putc(uart_inst_t *u, char c) { (void)u; (void)c; }

/* Interrupts */
#define TIMER_IRQ_0 0
#define UART0_IRQ 20
#define UART1_IRQ 21
typedef void (*irq_handler_t)(void);
void irq_set_exclusive_handler(uint num, irq_handler_t handler);
void irq_set_enabled(uint num, bool enabled);
static inline void irq_set_priority(uint num, uint8_t p) { (void)num; (void)p; }
static inline uint32_t save_and_disable_interrupts(void) { return 0; }
static inline void restore_interrupts(uint32_t s) { (void)s; }

/* Timer registers, as TxChannel.c and defines.h use them. */
typedef struct {
    volatile uint32_t timehw, timelw, timehr, timelr;
    volatile uint32_t alarm[4];
    volatile uint32_t armed, timerawh, timerawl, dbgpause, pause;
    volatile uint32_t intr, inte, intf, ints;
} sim_timer_hw_t;
extern sim_timer_hw_t sim_timer_hw;
#define timer_hw (&sim_timer_hw)
static inline void hw_set_bits(volatile uint32_t *addr, uint32_t mask) { *addr |= mask; }
static inline void hw_clear_bits(volatile uint32_t *addr, uint32_t mask) { *addr &= ~mask; }

/* I2C: writes are counted; the transmit-symbol detector uses them. */
typedef struct sim_i2c i2c_inst_t;
extern i2c_inst_t *const sim_i2c0;
extern i2c_inst_t *const sim_i2c1;
#define i2c0 sim_i2c0
#define i2c1 sim_i2c1
int i2c_write_blocking(i2c_inst_t *i2c, uint8_t addr, const uint8_t *src, size_t len, bool nostop);
int i2c_read_blocking(i2c_inst_t *i2c, uint8_t addr, uint8_t *dst, size_t len, bool nostop);
static inline uint i2c_init(i2c_inst_t *i2c, uint baud) { (void)i2c; return baud; }

/* Watchdog */
void watchdog_enable(uint32_t delay_ms, bool pause_on_debug);
void watchdog_update(void);
void watchdog_disable(void);
static inline bool watchdog_caused_reboot(void) { return false; }

/* ADC and clocks: values are not used by the code under test. */
static inline void adc_init(void) {}
static inline void adc_gpio_init(uint gpio) { (void)gpio; }
static inline void adc_select_input(uint input) { (void)input; }
static inline uint16_t adc_read(void) { return 0; }
static inline void adc_set_temp_sensor_enabled(bool en) { (void)en; }
static inline bool set_sys_clock_khz(uint32_t khz, bool required)
{
    (void)khz; (void)required;
    return true;
}
static inline uint32_t clock_get_hz(int clk) { (void)clk; return 18000000u; }

/* stdio */
static inline bool stdio_init_all(void) { return true; }
static inline void stdio_flush(void) { fflush(stdout); }
#define PICO_ERROR_TIMEOUT (-1)
static inline int getchar_timeout_us(uint32_t us) { (void)us; return PICO_ERROR_TIMEOUT; }

/* Attributes and panics */
#define __not_in_flash_func(f) f
#define __not_in_flash(section)
#define __time_critical_func(f) f
void sim_panic(const char *fmt, ...);
#define panic sim_panic

#endif /* SIM_SDK_H */
