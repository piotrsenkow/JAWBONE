/////////////////////////////////////////////////////////////////////////////
//  Majority of code forked from work by
//  Roman Piksaykin [piksaykin@gmail.com], R2BDY
//  https://www.qrz.com/db/r2bdy
//  PROJECT PAGE
//  https://github.com/RPiks/pico-WSPR-tx
///////////////////////////////////////////////////////////////////////////////
//
// GPS input. The UART interrupt only queues characters. GPStimeProcess(), called from
// the main loop, assembles sentences, checks their NMEA checksums and parses them
// (nmea.c). Keeping the parse out of the interrupt means:
//   - the interrupt is a few microseconds, so no characters are lost while parsing;
//   - position and time are written and read by the same code path, so the main loop
//     never sees a half-updated 64-bit latitude or longitude.

#include "defines.h"
#include "nmea.h"

static GPStimeContext *spGPStimeContext = NULL;
static GPStimeData *spGPStimeData = NULL;

/* Characters from the GPS receiver. Single producer (interrupt), single consumer
   (GPStimeProcess). 1024 bytes hold about 1 s of data at 9600 baud. */
#define GPS_RX_RING_SIZE 1024u /* power of two */
static volatile uint8_t s_rx_ring[GPS_RX_RING_SIZE];
static volatile uint16_t s_rx_head; /* written only by the interrupt */
static volatile uint16_t s_rx_tail; /* written only by GPStimeProcess */
static volatile uint32_t s_rx_overruns;
static volatile uint32_t s_uart_line_errors;  /* framing, parity or break errors: noise on the wire */
static volatile uint32_t s_uart_hw_overruns;  /* the UART's receive FIFO was full: characters lost */
static volatile uint32_t s_uart_breaks;       /* line held low, as when the GPS is unpowered: not noise */
static nmea_line s_line;
static absolute_time_t s_time_stamp;  /* when the last sentence carrying the time was parsed */

absolute_time_t GPStimeLastTimeStamp(void)
{
    return s_time_stamp;
}

/// Characters from the GPS that arrived damaged (line_errors: framing or parity) or were lost
/// (dropped: the UART FIFO or the queue was full), since boot. Either can be NULL. Breaks (the
/// line held low while the GPS is off) are not counted here.
void GPStimeUartErrors(uint32_t *line_errors, uint32_t *dropped)
{
    if (line_errors)
        *line_errors = s_uart_line_errors;
    if (dropped)
        *dropped = s_uart_hw_overruns + s_rx_overruns;
}

GPStimeContext *GPStimeInit(int uart_baud)
{

    // Set up our UART with the required speed & assign pins.
    uart_init(uart1, uart_baud);
    gpio_set_function(8, GPIO_FUNC_UART);
    gpio_set_function(9, GPIO_FUNC_UART);

    GPStimeContext *pgt = calloc(1, sizeof(GPStimeContext));
	pgt->_uart_baudrate = uart_baud;

    spGPStimeContext = pgt;
    spGPStimeData = &pgt->_time_data;
    uart_set_hw_flow(uart1, false, false);
    uart_set_format(uart1, 8, 1, UART_PARITY_NONE);
    //32-character receive FIFO: while interrupts are off (a flash erase or program), it holds about
    //33 ms of GPS data at 9600 baud instead of 1 character, and the interrupt runs once per 4 or more
    //characters instead of once per character. (Idea from EngineerGuy314/JAWBONE pull request 17.)
    uart_set_fifo_enabled(uart1, true);
    irq_set_exclusive_handler(UART1_IRQ, GPStimeUartRxIsr);
    irq_set_enabled(UART1_IRQ, true);
    uart_set_irq_enables(uart1, true, false);

	return pgt;
}

void GPStimeDestroy(GPStimeContext **pp)
{
    spGPStimeContext = NULL;    /* Detach global context Ptr. */
    spGPStimeData = NULL;
    uart_deinit(uart1);
    free(*pp);
    *pp = NULL;
}

///  UART receive interrupt: queue every waiting character, nothing else.
void RAM (GPStimeUartRxIsr)()
{
    while (uart_is_readable(uart1))
    {
        uint8_t chr = (uint8_t)uart_getc(uart1);
        uint32_t err = uart_get_hw(uart1)->rsr;  //error flags of the character just read
        if (err)
        {
            uart_get_hw(uart1)->rsr = 0;            //any write clears them
            if (err & UART_UARTRSR_OE_BITS)
                s_uart_hw_overruns++;
            if (err & UART_UARTRSR_BE_BITS)
                s_uart_breaks++;                    //one per GPS power-off: its TX line goes low
            else if (err & (UART_UARTRSR_FE_BITS | UART_UARTRSR_PE_BITS))
                s_uart_line_errors++;               //the character is kept: its sentence fails the checksum
        }
        uint16_t next = (uint16_t)((s_rx_head + 1u) & (GPS_RX_RING_SIZE - 1u));
        if (next != s_rx_tail)
        {
            s_rx_ring[s_rx_head] = chr;
            s_rx_head = next;
        }
        else
            s_rx_overruns++;  //queue full: character dropped; the sentence fails its checksum
    }
}

/// Parse every complete sentence queued since the last call. Call from the main loop.
void GPStimeProcess(void)
{
    GPStimeContext *pg = spGPStimeContext;
    while (s_rx_tail != s_rx_head)
    {
        char c = (char)s_rx_ring[s_rx_tail];
        s_rx_tail = (uint16_t)((s_rx_tail + 1u) & (GPS_RX_RING_SIZE - 1u));
        if (pg == NULL || !nmea_line_push(&s_line, c))
            continue;

        size_t n = strlen(s_line.buf);  /* at most NMEA_MAX_LINE, below sizeof _pbytebuff */
        memcpy(pg->_pbytebuff, s_line.buf, n + 1);
														if ((pg->verbosity>=8)&&(pg->user_setup_menu_active==0 ))  printf("dump ALL RAW FIFO: %s\n",(char *)pg->_pbytebuff);
														if (pg->Optional_Debug&(1<<0)) printf("%s\n",(char *)pg->_pbytebuff);    //zeroeth bit in optional debug dumps all GPS
        pg->_i32_error_count -= parse_GPS_data(pg);
    }
}

//***************************************************************************
/// Parse the sentence in pg->_pbytebuff. GGA gives time, fix, satellites, position and
/// altitude; RMC gives speed. Returns 0, or -1 for a sentence that failed its checksum.
int parse_GPS_data(GPStimeContext *pg)
{
    const char *s = (const char *)pg->_pbytebuff;

    if (nmea_is_type(s, "RMC"))
    {
        double speed;
        if (nmea_parse_rmc_knots(s, &speed))
            pg->_time_data.knots = (uint32_t)(speed / 2);
        return 0;
    }
    if (!nmea_is_type(s, "GGA"))
        return 0;

    nmea_gga g;
    if (!nmea_parse_gga(s, &g))
        return -1;  //damaged sentence: nothing from it is used
																								if ((pg->verbosity>=7)&&(pg->user_setup_menu_active==0 )) 	printf("Found GxGGA: %s\n",s);
    pg->message_count++;      //valid mesg count

    if (g.has_time)
    {
        s_time_stamp = get_absolute_time();
        pg->_time_data._u8_last_digit_minutes = g.hhmmss[3];
        pg->_time_data._seconds = g.second;
        pg->_time_data._u8_last_digit_hour = g.hhmmss[1];
        pg->_time_data.minute = g.minute;
        pg->_time_data.hour = g.hour;
        memcpy(pg->_time_data._full_time_string, g.hhmmss, sizeof g.hhmmss);
    }

    /* A fix counts only with a usable position and time: the scheduler keys the
       transmitter from this time and reports this position. */
    pg->_time_data._u8_is_solution_active = (g.fix_quality > 0) && g.has_position && g.has_time;
    pg->_time_data.sat_count = g.sat_count;
															if ((pg->verbosity>=6)&&(pg->user_setup_menu_active==0 )) printf("sat count: %d\n",pg->_time_data.sat_count);

    if (g.has_position)
    {
        pg->_time_data._i64_lat_100k = g.lat_1e7;  /* despite the name, units of 1e-7 degree */
        pg->_time_data._i64_lon_100k = g.lon_1e7;
        if (g.has_altitude)
            pg->_altitude = g.altitude_m;
    }
    return 0;
}


/// @brief Dumps the GPS data struct to stdio.
/// @param pd Ptr to Context.
void GPStimeDump(const GPStimeData *pd)
{
    printf("\nGPS solution is active:%u\n", pd->_u8_is_solution_active);
    printf("GPS Latitude:%lld Longtitude:%lld\n", pd->_i64_lat_100k, pd->_i64_lon_100k);
    printf("GPS characters damaged:%lu lost in UART:%lu lost in queue:%lu  line breaks (GPS off):%lu\n",
           (unsigned long)s_uart_line_errors, (unsigned long)s_uart_hw_overruns, (unsigned long)s_rx_overruns,
           (unsigned long)s_uart_breaks);

}
