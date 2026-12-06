/////////////////////////////////////////////////////////////////////////////
//
//  PROJECT PAGE
//  https://github.com/EngineerGuy314/JAWBONE
//
//  Much of the code forked from work by
//  Roman Piksaykin [piksaykin@gmail.com], R2BDY
//  https://github.com/RPiks/pico-WSPR-tx
///////////////////////////////////////////////////////////////////////////////
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>
#include "pico/multicore.h"
#include "hardware/flash.h"
#include "defines.h"
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/watchdog.h"
#include "hardware/uart.h"
#include "pico/sleep.h"      
#include "hardware/rtc.h" 
#include "onewire/onewire_library.h"    // onewire library functions
#include "onewire/ow_rom.h"             // onewire ROM command codes
#include "onewire/ds18b20.h"            // ds18b20 function codes
#include "settings_store.h"              // crash-safe settings slots
#include "boot_cause.h"                  // why the last reset happened
#include "datalog_store.h"               // GPS data log in flash
#include "console_key.h"                 // which USB bytes count as a key press
#include "hardware/structs/vreg_and_chip_reset.h"
#include "hardware/structs/watchdog.h"
#include "hardware/sync.h"


WSPRbeaconContext *pWSPR;

char _callsign[7];        //these get set via terminal, and then from NVRAM on boot
char _id13[3];
char _start_minute[2];
char _lane[2];
char _suffix[2];
char _verbosity[2];
char _Optional_Debug[4];
char _custom_PCB[2];   
char _DEXT_config[5];     
char _battery_mode[2];
char _Klock_speed[4];         
char _Datalog_mode[2]; 
char _Datalog_minutes[4];   //data log: minutes asleep between samples, "1" to "999"
char _U4B_chan[4];
char _band_hop[2];
char _band[2];
uint16_t xmit_starts; //keeps track of starts/stops in battery mode
uint16_t xmit_ends;
int night_mode;
float deg_f;
int trigger_a_save=0;
int trigger_sleep=0;

static uint32_t telen_values[4];  //consolodate in an array to make coding easier
static absolute_time_t LED_sequence_start_time;
static int GPS_PPS_PIN;    
int RFOUT_PIN;            
int Main_System_Clock_Speed;
uint gpio_for_onewire;
int force_transmit = 0;
uint32_t fader; //for creating "breathing" effect on LED to indicate corruption of NVRAM
uint32_t fade_counter;
int maxdevs = 10;
uint64_t OW_romcodes[10];
float onewire_values[10];
int number_of_onewire_devs;
OW one_wire_interface;   //onewire interface
RfGenStruct RfGen = {0};
static float volts=0;
static float tempC=0;
uint32_t XMIT_FREQUENCY;
uint32_t XMIT_FREQUENCY_10_METER;  //deprecated
int xmit_count=0;
int gps_state;
int just_woke_up;
int32_t seconds_for_lock_previous=0;
double lat_delta;
double lon_delta;



const uint32_t freqs[14] =   							//A:LF,B:MF,C:160,D:80,E:60,F:40,G:30,H:20,I:17,J:15,K:12,L:10,M:6,N:2 
    {137500,475700,1838100,3570100,5288700,7040100,10140200,14097100,18106100,21096100,24926100,28126100,50294500,144490500}; 


static boot_cause last_boot;   //why this boot happened, read once at start-up

/* GPS data log (datalog_store.h) in flash sectors 65 to 320, the area the stock text log used:
   after settings slot A (sector 64) and before slot B (sector 321). */
#define DLOG_FIRST_SECTOR 65u
#define DLOG_SECTOR_COUNT 256u
_Static_assert(DLOG_FIRST_SECTOR * FLASH_SECTOR_SIZE > FLASH_TARGET_OFFSET, "data log overlaps settings slot A");
_Static_assert((DLOG_FIRST_SECTOR + DLOG_SECTOR_COUNT) * FLASH_SECTOR_SIZE <= SETTINGS_SLOT_B_OFFSET, "data log overlaps settings slot B");

static void dlog_flash_erase(void *ctx, uint32_t sector)
{
	(void)ctx;
	uint32_t ints = save_and_disable_interrupts();
	flash_range_erase((DLOG_FIRST_SECTOR + sector) * FLASH_SECTOR_SIZE, FLASH_SECTOR_SIZE);
	restore_interrupts(ints);
}

static void dlog_flash_program(void *ctx, uint32_t page, const uint8_t data[DLOG_PAGE_SIZE])
{
	(void)ctx;
	uint32_t ints = save_and_disable_interrupts();
	flash_range_program(DLOG_FIRST_SECTOR * FLASH_SECTOR_SIZE + page * DLOG_PAGE_SIZE, data, DLOG_PAGE_SIZE);
	restore_interrupts(ints);
}

static const dlog_flash dlog_region = {
	(const uint8_t *)(XIP_BASE + DLOG_FIRST_SECTOR * FLASH_SECTOR_SIZE), DLOG_SECTOR_COUNT,
	dlog_flash_erase, dlog_flash_program, NULL};

/* The data log, scanned once per boot. A full log is 32,768 records to check, which takes
   seconds at the 18 MHz system clock (estimate, not measured), so it is not rescanned on
   every menu redraw. dlog_append and dlog_wipe keep it up to date. */
static dlog *datalog_get(void)
{
	static dlog log;
	static bool opened;
	if (!opened)
	{
		dlog_open(&log, &dlog_region);
		opened = true;
	}
	return &log;
}

static uint32_t datalog_minutes(void)
{
	int m = atoi(_Datalog_minutes);
	return (m >= 1 && m <= 999) ? (uint32_t)m : DATALOG_DEFAULT_MINUTES;
}

static void datalog_dump(void);
static void datalog_wipe_confirmed(void);


/* HardFault: save where it happened in the watchdog scratch registers, which survive the
   watchdog reset, then reset. The next boot reports it (boot_cause.h). Idea from
   EngineerGuy314/JAWBONE pull request 17 (The-Bootloader). frame: the registers the core
   stacked on entry; [5] is lr, [6] is pc. */
void __attribute__((used)) hardfault_record(uint32_t *frame)
{
	boot_cause_mark_crash(watchdog_hw->scratch, frame[6], frame[5]);
	watchdog_enable(1, false);
	for (;;) {}
}

/* Replaces the Pico SDK's default HardFault handler (a breakpoint, then a hang). Finds the
   stacked registers and calls hardfault_record. ldr and bx rather than a direct branch: a
   Cortex-M0+ b reaches only 2 KB. */
void __attribute__((naked)) isr_hardfault(void)
{
	__asm volatile(
		"movs r0, #4                \n"
		"mov  r1, lr                \n"
		"tst  r0, r1                \n"
		"beq  1f                    \n"
		"mrs  r0, psp               \n"
		"b    2f                    \n"
		"1:                         \n"
		"mrs  r0, msp               \n"
		"2:                         \n"
		"ldr  r1, =hardfault_record \n"
		"bx   r1                    \n"
		".ltorg                     \n");
}

/* Reboot on purpose, leaving a mark so the next boot does not report a hang. */
static void __attribute__((noreturn)) reboot_planned(uint32_t why)
{
	boot_cause_mark_planned(watchdog_hw->scratch, why);
	watchdog_enable(100, 1);
	for (;;) {}
}

static void read_boot_cause(void)
{
	last_boot = boot_cause_classify(vreg_and_chip_reset_hw->chip_reset, watchdog_hw->reason, watchdog_hw->scratch);
	boot_cause_clear(watchdog_hw->scratch);
}

static void print_boot_cause(void)
{
	printf("\nLast reset: %s", boot_cause_name(last_boot.kind));
	if (last_boot.kind == BOOT_CRASH)
		printf(" at pc 0x%08lx, lr 0x%08lx", (unsigned long)last_boot.pc, (unsigned long)last_boot.lr);
	printf("\n");
}

/* A key pressed on the USB serial port (console_key.h): not a terminal's escape sequence. */
static bool user_pressed_key(void)
{
	static console_key parser;
	uint8_t burst[16];
	size_t n = 0;
	int c;
	while (n < sizeof burst && (c = getchar_timeout_us(0)) >= 0)
		burst[n++] = (uint8_t)c;
	if (n == 0)
	{
		console_key_idle(&parser);
		return false;
	}
	return console_key_feed(&parser, burst, n);
}

static void enter_setup_menu(void)
{
	if (RfGen._pGPStime)   //NULL until the GPS is set up, which is after the boot countdown
		RfGen._pGPStime->user_setup_menu_active=1;
	user_interface();
}

int main()
{
   stdio_init_all();
   read_boot_cause();
	
	StampPrintf("\n");DoLogPrint(); srand((unsigned int)time(NULL));// needed asap to wake up the USB stdio port (because StampPrintf includes stdio_init_all();). why though?
	just_woke_up=1;
	const float conversionFactor = 3.3f / (1 << 12);          //used for  temperature reading
	for (int i=0;i < 5;i++) {printf("*");sleep_ms(100);}			
 
	read_NVRAM();				//reads values of _callsign,  _verbosity etc from NVRAM. MUST READ THESE *BEFORE* InitPicoPins

	if (atoi(_Optional_Debug)&(1<<3))  //for debugging on GPIO12           
		{
			// Initialize UART0 at 9600 baud
			uart_init(uart0, 9600);
			// Configure GPIO12 as UART0 TX
			gpio_set_function(12, GPIO_FUNC_UART);
			// 8 data bits, no parity, 1 stop bit
			uart_set_format(uart0, 8, 1, UART_PARITY_NONE);
			uart_puts(uart0, "SERIAL out on GPIO12 is enabled\r\n");
			sleep_ms(100);
			//if (atoi(_Optional_Debug)&(1<<3))  uart_puts(uart0, "    \r\n");  //GPio12 debugging output
		}

	gpio_init(LED_PIN);	gpio_set_dir(LED_PIN, GPIO_OUT); //initialize LED output
	for (int i=0;i < 40;i++)     //do some blinky on startup, allows time for power supply to stabilize before GPS unit enabled, give user chance to interrupt boot
		{gpio_put(LED_PIN, 1); printf(" %d",(60-i));		
		 if (user_pressed_key())   //USB serial port only. Must do this check BEFORE setting Clock Speed in Case you bricked it
				enter_setup_menu();
					sleep_ms(100);gpio_put(LED_PIN, 0);sleep_ms(100);}

	read_NVRAM();  //redundant, but doing it here to display nvram on screen 
	if (check_data_validity()==-1)  //if data was bad, breathe LED for 15 seconds and reboot. or if user presses a key enter setup
		{
			printf("\nBAD values in NVRAM detected! will reboot in 10 seconds... press any key to enter user-setup menu..\n");
			fader=0;fade_counter=0;
					while (getchar_timeout_us(0)==PICO_ERROR_TIMEOUT) //looks for input on USB serial port only @#$%^&!! they changed this function in SDK 2.0!. used to use -1 for no input, now its -2 PICO_ERROR_TIMEOUT
						{
							 fader+=1;
							 if ((fader%5000)>(fader/100))
								 gpio_put(LED_PIN, 1); 
									else
								 gpio_put(LED_PIN, 0);	
							 if (fader>500000) {fader=0;fade_counter+=1;if (fade_counter>15) reboot_planned(BOOT_WHY_BAD_SETTINGS);}  //after ~10 secs force a reboot														
						}	
				enter_setup_menu();	//if we get here, they pressed a button (to interrupt the "breathing" that indicates bad nvram)
		}
	process_chan_num(); //sets minute/lane/id from chan number. usually redundant at this point, but can't hurt
	
	if (user_pressed_key())   //USB serial port only. Must do this check BEFORE setting Clock Speed in Case you bricked it
		enter_setup_menu();
		
	set_sys_clock_khz( Main_System_Clock_Speed* 1000, true);
	
	if (atoi(_Optional_Debug)&(1<<3)) uart_init(uart0, 9600);  //re-ecxecute baud rate setting
	
	InitPicoPins();			// Sets GPIO pins roles and directions and also ADC for voltage and temperature measurements (NVRAM must be read BEFORE this, otherwise dont know how to map IO)
	print_boot_cause();

	if ((_Datalog_mode[0]=='1')||(_Datalog_mode[0]=='2'))   //data log mode: GPS only, nothing is transmitted
	{
		gpio_put(VFO_ENABLE_PIN,1);   //clock chip off (inverse logic); it stays off in this mode
		gpio_put(GPS_ENABLE_PIN,0);   //GPS on
		RfGen._pGPStime = GPStimeInit(9600);
		RfGen._pGPStime->Optional_Debug=(uint8_t)atoi(_Optional_Debug);
		RfGen._pGPStime->verbosity=(uint8_t)_verbosity[0]-'0';
		RfGen._pGPStime->user_setup_menu_active=0;
		datalog_loop();   //logs one record, sleeps, reboots
	}

	night_mode=0;	  //by default
	if (_battery_mode[0]=='1')
		{
			adc_select_input(4);	
			float adc_X = (float)adc_read() * conversionFactor;
			float tempC_raw_X = 27.0f - (adc_X - 0.706f) / 0.001721f;	
			deg_f= (tempC_raw_X*1.8)+32;
			if (atoi(_Optional_Debug)&(1<<3))
				{char buffer[64];
				snprintf(buffer, sizeof buffer, "temp on start: %.1f xmit starts: %d xmit ENDS: %d\r\n", deg_f,xmit_starts,xmit_ends);
				uart_puts(uart0, buffer);
				}
		
		if((deg_f<LOW_CUTOFF_TEMP_FOR_SLEEP) )
		{
			if (atoi(_Optional_Debug)&(1<<3)) uart_puts(uart0, "started up but F <0 so will do once and sleep\r\n");
			night_mode=1;
			xmit_starts++;  //incrment number of nighttime cycle starts
			write_NVRAM();
			sleep_ms(100);
		}

		}
	
	
	I2C_init();
    printf("\nThe JAWBONE version: %s %s\nWSPR beacon init ..",__DATE__ ,__TIME__);	//messages are sent to USB serial port, 115200 baud
	int band_as_int=_band[0]-'A';   
	XMIT_FREQUENCY=freqs[band_as_int];
	switch(_lane[0])                             //following lines set lane frequencies for u4b operation. The center freuency for Zactkep (wspr 3) xmitions is hard set in WSPRBeacon.c to 14097100UL
		{
			case '1':XMIT_FREQUENCY-=80;break;
			case '2':XMIT_FREQUENCY-=40;break;
			case '3':XMIT_FREQUENCY+=40;break;
			case '4':XMIT_FREQUENCY+=80;break;
			 
		}	
	
   
	 WSPRbeaconContext *pWB = WSPRbeaconInit(
        _callsign,/** the Callsign. */
        CONFIG_LOCATOR4,/**< the default QTH locator if GPS isn't used. */
        10,             /**< Tx power, dbm. */
        XMIT_FREQUENCY,
        0,           /**< the carrier freq. shift relative to dial freq. */ //not used
        RFOUT_PIN,       /**< RF output GPIO pin. */
		(uint8_t)_start_minute[0]-'0',   /**< convert ASCI digits to ints  */
		(uint8_t)_id13[0]-'0',   
		(uint8_t)_suffix[0]-'0',
		_DEXT_config,
		&RfGen
        );
    pWSPR = pWB;  //this lets things outside this routine access the WB context
    pWB->_txSched.force_xmit_for_testing = force_transmit;
	pWB->_txSched.led_mode = 0;  //0 means no serial comms from  GPS (critical fault if it remains that way)
	pWB->_txSched.verbosity=(uint8_t)_verbosity[0]-'0';       /**< convert ASCI digit to int  */
	pWB->_txSched.suffix=(uint8_t)_suffix[0]-'0';    /**< convert ASCI digit to int (value 253 if dash was entered) */
	pWB->_txSched.Optional_Debug=(uint8_t)atoi(_Optional_Debug);
	RfGen._pGPStime = GPStimeInit(9600); 
	RfGen._pGPStime->Optional_Debug=(uint8_t)atoi(_Optional_Debug);
	pWB->_txSched.low_power_mode=(uint8_t)_battery_mode[0]-'0';
	strcpy(pWB->_txSched.id13,_id13);
	RfGen._pGPStime->user_setup_menu_active=0;
	RfGen._pGPStime->verbosity=(uint8_t)_verbosity[0]-'0';   
    int tick = 0;int tick2 = 0;int tickd = 0;  //used for timing various messages
	LED_sequence_start_time = get_absolute_time();
	
	if (atoi(_Optional_Debug)&(1<<3))  uart_puts(uart0, "LOOPing...\r\n");  //GPio12 debugging output

	watchdog_enable(WATCHDOG_TIMEOUT_MS, true);  //reboot if the loop below ever stops for 8 s (pauses while a debugger halts the chip)

    for(;;)   //loop every ~ half second
    {		
	watchdog_update();
	GPStimeProcess();   //parse GPS sentences queued by the UART interrupt
	
	
	
	onewire_read();
		I2C_read();
 
		WSPRbeaconTxScheduler(pWB, YES);   
                
															if (pWB->_txSched.verbosity>=5)
															{
																	if(0 == ++tick % 20)      //every ~20 secs dumps context.  
																	 WSPRbeaconDumpContext(pWB);
															}	

															if (pWSPR->_pTX->_p_oscillator->_pGPStime->Optional_Debug&(1<<2))
																	{
																	if(0 == ++tickd % 40)      //every ~5 secs dumps context.  
																	 misc_dump(pWB);

																	}	

		if (user_pressed_key())   //USB serial port only
			enter_setup_menu();

		
		adc_select_input(4);	
		float adc = (float)adc_read() * conversionFactor;
		float tempC_raw = 27.0f - (adc - 0.706f) / 0.001721f;		
		deg_f= (tempC_raw*1.8)+32;
		if (tempC==0) tempC=tempC_raw;  //if tempC still uninitialized, preload its value
		tempC= (0.99*tempC) + (0.01*tempC_raw);  // implements a 1st order IIR lowpass filter (aka "one-line DSP")
		pWB->_txSched.temp_in_Celsius=tempC;           
		RfGen._pGPStime->temp_in_Celsius=tempC;
		
		adc_select_input(3);  //if setup correctly, ADC3 reads Vsys   // read voltage
		float volts_raw = 3*(float)adc_read() * conversionFactor;         //times 3 because of onboard voltage divider
		if (volts==0) volts=volts_raw; //if volts still uninitialized, preload its value
		volts=	(0.99*volts)+(0.01*volts_raw);	// implements a 1st order IIR lowpass filter (aka "one-line DSP")
		pWB->_txSched.voltage=volts;

 		process_TELEN_data();                          //if needed, this puts data into DEXT variables. You can remove this and set the data yourself as shown in the next few lines
				if(0 == ++tick2 % 10)      //every ~5 sec
				{
				if (pWB->_txSched.verbosity>=1)
				{
					char status[96];
					WSPRbeaconGetTxStatus(pWB, status, sizeof status);
					StampPrintf("Temp: %0.1f  Volts: %0.2f  Alt: %0.0f m  %s\n", tempU, volts, RfGen._pGPStime->_altitude, status);
				}
				}
		
				handle_LED(pWB->_txSched.led_mode); 
				sleep_ms(50); 
		//if (atoi(_Optional_Debug)&(1<<3))  uart_puts(uart0, ".");  //GPio12 debugging output
		DoLogPrint(); 	
		if (trigger_sleep==1)
		{
			write_NVRAM();
			sleep_ms(100);	
			if (atoi(_Optional_Debug)&(1<<3)) uart_puts(uart0, "gonna sleep\r\n");
			sleep_ms(100);	
			gpio_set_dir(GPS_ENABLE_PIN, GPIO_IN);  //let the mosfet drive float
			go_to_sleep(2);
		}
}
}
///////////////////////////////////
static void sleep_callback(void) {
    printf("RTC woke us up\n");
}

/*****************************************************************************************************************/
/*****************************************************************************************************************/
/*****************************************************************************************************************/
/*****************************************************************************************************************/

void process_TELEN_data(void)
{
		const float conversionFactor = 33.0f / (1 << 12);   //. the 3.3 is from vref, the 10 is to convert to volt tenths the 12 bit shift is because thats resolution of ADC
		int randomm;

		for (int i=2;i < 5;i++) //i is slot # (2,3,4)
		{			
		   switch(_DEXT_config[i-2])   //see end for traquito site scaling  
			{
				case '-':  break; //do nothing, telen chan is disabled
				case '0': 			//Minutes Since Boot, Minutes since GPS fix, GPS Valid, Sat Count (max: 1000,1000,1,60)
							pWSPR->telem_vals_and_ranges[i][0]=(v_and_r){pWSPR->_txSched.minutes_since_boot,1001}; 
							pWSPR->telem_vals_and_ranges[i][1]=(v_and_r){pWSPR->_txSched.seconds_for_lock,1001}; 
							pWSPR->telem_vals_and_ranges[i][2]=(v_and_r){pWSPR->_pTX->_p_oscillator->_pGPStime->_time_data._u8_is_solution_active,2}; 
							pWSPR->telem_vals_and_ranges[i][3]=(v_and_r){pWSPR->_pTX->_p_oscillator->_pGPStime->_time_data.sat_count,61}; 
							break;
	
				case '1': 			//ADC 0, 1, 2 (in tenths) (max: 350, 350, 350)
							adc_select_input(0); pWSPR->telem_vals_and_ranges[i][0]=(v_and_r){round((float)adc_read() * conversionFactor),351};
							adc_select_input(1); pWSPR->telem_vals_and_ranges[i][1]=(v_and_r){round((float)adc_read() * conversionFactor),351};
							adc_select_input(2); pWSPR->telem_vals_and_ranges[i][2]=(v_and_r){round((float)adc_read() * conversionFactor),351};
							break;

				case '2': 			//bus volts ADC3 (in hundreth, scaled), Dallas 1 (and sign), sat count (max: 900,120,1,60)
							adc_select_input(3); 
							pWSPR->telem_vals_and_ranges[i][0]=(v_and_r){round((float)adc_read() * conversionFactor * 3.0f * 10),901};
							pWSPR->telem_vals_and_ranges[i][1]=(v_and_r){round(fabs(onewire_values[0])),121}; 					
							pWSPR->telem_vals_and_ranges[i][2]=(v_and_r){(onewire_values[0]<0),2}; 		//negative sign column					
							pWSPR->telem_vals_and_ranges[i][3]=(v_and_r){pWSPR->_pTX->_p_oscillator->_pGPStime->_time_data.sat_count,61};
							break;
							
				case '3': 			//Dallas OneWire temp 1, 2 (and signs) (max 120,1,120,1)

							pWSPR->telem_vals_and_ranges[i][0]=(v_and_r){round(fabs(onewire_values[1])),121}; 					
							pWSPR->telem_vals_and_ranges[i][1]=(v_and_r){(onewire_values[1]<0),2}; 		//negative sign column					
							pWSPR->telem_vals_and_ranges[i][2]=(v_and_r){round(fabs(onewire_values[2])),121}; 					
							pWSPR->telem_vals_and_ranges[i][3]=(v_and_r){(onewire_values[2]<0),2}; 		//negative sign column					
							break;
				case '4': 			// Dallas OneWire temp 3, 4 (and signs) (max 120,1,120,1)

							pWSPR->telem_vals_and_ranges[i][0]=(v_and_r){round(fabs(onewire_values[3])),121}; 					
							pWSPR->telem_vals_and_ranges[i][1]=(v_and_r){(onewire_values[3]<0),2}; 		//negative sign column					
							pWSPR->telem_vals_and_ranges[i][2]=(v_and_r){round(fabs(onewire_values[4])),121}; 					
							pWSPR->telem_vals_and_ranges[i][3]=(v_and_r){(onewire_values[4]<0),2}; 		//negative sign column					
							break;
				case '5': 			//(must be used in first DEXT slot) sends additional 4 chars of Maidenhead 
		
							//printf("chars 7-10 %d %d %d %d and as chars %c%c%c%c   \n",pWSPR->grid7,pWSPR->grid8,pWSPR->grid9,pWSPR->grid10,pWSPR->grid7,pWSPR->grid8,pWSPR->grid9,pWSPR->grid10);
							pWSPR->telem_vals_and_ranges[i][0 ]=(v_and_r){pWSPR->grid7-'0' ,10}; 
							pWSPR->telem_vals_and_ranges[i][1 ]=(v_and_r){pWSPR->grid8 -'0',10};
							pWSPR->telem_vals_and_ranges[i][2 ]=(v_and_r){pWSPR->grid9 -'A',24}; 
							pWSPR->telem_vals_and_ranges[i][3 ]=(v_and_r){pWSPR->grid10-'A',24}; 
							pWSPR->telem_vals_and_ranges[i][4]=(v_and_r){(int)round(pWSPR->_txSched.minutes_since_boot/10.0),101}; 
							pWSPR->telem_vals_and_ranges[i][5]=(v_and_r){(int)round(pWSPR->_txSched.seconds_for_lock/10.0),101}; 			
							break;
							
				case '6': 			//idle and xmit volts, some low res times            
		
							pWSPR->telem_vals_and_ranges[i][0 ]=(v_and_r){ (int)round(100*pWSPR->_txSched.voltage_at_idle) ,501}; 
							pWSPR->telem_vals_and_ranges[i][1 ]=(v_and_r){ (int)round(100*pWSPR->_txSched.voltage_at_xmit) ,501}; 
							pWSPR->telem_vals_and_ranges[i][2]=(v_and_r){(int)round(pWSPR->_txSched.minutes_since_boot/10.0),61}; 
							pWSPR->telem_vals_and_ranges[i][3]=(v_and_r){(int)round(pWSPR->_txSched.seconds_for_lock/40.0),61}; 			
							
							break;

				case '7':   // "NEWSTYLE" 7 for Generic ET
		
							pWSPR->telem_vals_and_ranges[i][1 ]=(v_and_r){pWSPR->grid7-'0' ,10}; 
							pWSPR->telem_vals_and_ranges[i][3 ]=(v_and_r){pWSPR->grid8 -'0',10};
							pWSPR->telem_vals_and_ranges[i][0 ]=(v_and_r){pWSPR->grid9 -'A',24}; 
							pWSPR->telem_vals_and_ranges[i][2 ]=(v_and_r){pWSPR->grid10-'A',24}; 
							pWSPR->telem_vals_and_ranges[i][4]=(v_and_r){(int)round(pWSPR->_txSched.minutes_since_boot),1440}; 
							pWSPR->telem_vals_and_ranges[i][5]=(v_and_r){xmit_count,420}; 			
							break;

				case '8': 			//"NEWSTYLE" 8 for Generic ET (see end for new format as of May 2026)
							pWSPR->telem_vals_and_ranges[i][0]=(v_and_r){round((float)adc_read() * conversionFactor * 3.0f * 10),600}; 									
							pWSPR->telem_vals_and_ranges[i][1]=(v_and_r){pWSPR->_txSched.seconds_for_lock,6000}; //10X increase
							pWSPR->telem_vals_and_ranges[i][2]=(v_and_r){(int)(seconds_for_lock_previous/10),60};  //10X DECREASE, because hardly needed anyway..
							pWSPR->telem_vals_and_ranges[i][3]=(v_and_r){pWSPR->_pTX->_p_oscillator->_pGPStime->_time_data.sat_count,59};
							pWSPR->telem_vals_and_ranges[i][4]=(v_and_r){(gps_state==2),2};  //if gps was flaky (in and out) sets the previously-known-as-deadReckoning bit to 1
							//pWSPR->telem_vals_and_ranges[i][4]=(v_and_r){dead_reckoning,2};


							break;

				case 'A': 			//GET testing
							/*pWSPR->telem_vals_and_ranges[i][0]=(v_and_r){0,13}; 
							pWSPR->telem_vals_and_ranges[i][1]=(v_and_r){0,200}; 
							pWSPR->telem_vals_and_ranges[i][2]=(v_and_r){0,3}; 
							pWSPR->telem_vals_and_ranges[i][3]=(v_and_r){0,1024}; 
							pWSPR->telem_vals_and_ranges[i][4]=(v_and_r){0,16}; 
							pWSPR->telem_vals_and_ranges[i][5]=(v_and_r){0,5}; 
							pWSPR->telem_vals_and_ranges[i][6]=(v_and_r){0,55}; */
							pWSPR->telem_vals_and_ranges[i][0]=(v_and_r){12,13}; 
							pWSPR->telem_vals_and_ranges[i][1]=(v_and_r){199,200}; 
							pWSPR->telem_vals_and_ranges[i][2]=(v_and_r){2,3}; 
							pWSPR->telem_vals_and_ranges[i][3]=(v_and_r){1023,1024}; 
							pWSPR->telem_vals_and_ranges[i][4]=(v_and_r){15,16}; 
							pWSPR->telem_vals_and_ranges[i][5]=(v_and_r){4,5}; 
							pWSPR->telem_vals_and_ranges[i][6]=(v_and_r){54,55}; 
							
							
								//printf("slot 2 values: ");
						/*		for (int ii=0;ii < 7;ii++)
								{
									randomm= rand() % pWSPR->telem_vals_and_ranges[i][ii].range;
									//printf("%d ,",randomm);
									pWSPR->telem_vals_and_ranges[i][ii].value=randomm;
									//stuff
								}
								//printf("\n");
							*/
							
							break;

				case 'B': 			//GET testing
							/*pWSPR->telem_vals_and_ranges[i][0]=(v_and_r){0,199}; 
							pWSPR->telem_vals_and_ranges[i][1]=(v_and_r){0,1000}; 
							pWSPR->telem_vals_and_ranges[i][2]=(v_and_r){0,501}; 
							pWSPR->telem_vals_and_ranges[i][3]=(v_and_r){0,18}; 
							pWSPR->telem_vals_and_ranges[i][4]=(v_and_r){0,21}; */
							pWSPR->telem_vals_and_ranges[i][0]=(v_and_r){198,199}; 
							pWSPR->telem_vals_and_ranges[i][1]=(v_and_r){999,1000}; 
							pWSPR->telem_vals_and_ranges[i][2]=(v_and_r){500,501}; 
							pWSPR->telem_vals_and_ranges[i][3]=(v_and_r){17,18}; 
							pWSPR->telem_vals_and_ranges[i][4]=(v_and_r){20,21}; 



								//printf("slot 3 values: ");
							/*	for (int ii=0;ii < 5;ii++)
								{
									randomm= rand() % pWSPR->telem_vals_and_ranges[i][ii].range;
									//printf("%d ,",randomm);
									pWSPR->telem_vals_and_ranges[i][ii].value=randomm;
									//stuff
								}
								//printf("\n");
*/

					
							break;

			}	
		}
}

//////////////////////////////////////////////////////////////////////////////////////////////////////
void handle_LED(int led_state)
/**
 * @brief Handles setting LED to display mode.
 * 
 * @param led_state 1,2 or 3to indicate the number of LED pulses. 0 is a special case indicating serial comm failure to GPS
 */
 			//////////////////////// LED HANDLING /////////////////////////////////////////////////////////
			
			/*
			LED MODE:
				0 - no serial comms to GPS module
				1 - No valid GPS, not transmitting
				2 - Valid GPS, waiting for time to transmitt
				3 - Transmitting (GPS disabled)

				x brief pulses to indicate mode, followed by pause. 0 is special case, continous rapid blink
				there is also "breathing" to indicate corrupted NVRAM
			*/

{
 static int tik;
 if (RfGen._pGPStime->_altitude > LED_DARK_ABOVE_M) { gpio_put(LED_PIN, 0); return; }  //in flight: save the LED current
 uint64_t t = absolute_time_diff_us(LED_sequence_start_time, get_absolute_time());
 int i = t / 400000ULL;     //400mS total period of a LED flash

  if (led_state==0) 						//special case indicating serial comm failure from GPS. blink as rapidly as possible 
		  {
			if(0 == ++tik % 2) gpio_put(LED_PIN, 1); else gpio_put(LED_PIN, 0);     //very rapid
		  }
  else
  {
		  if (i<(led_state+1))
				{
				 if(t -(i*400000ULL) < 50000ULL)           //400mS total period of a LED flash, 50mS on pulse duration
							gpio_put(LED_PIN, 1);
				 else 
							gpio_put(LED_PIN, 0);
				}
		  if (t > 2500000ULL) 	LED_sequence_start_time = get_absolute_time();     //resets every 2.5 secs (total repeat length of led sequence).
  }
}
/////////////////////////////////////////////////////////////////////////////////////////////////////
/**
 * @brief Prints out hex listing of the settings NVRAM to stdio
 * 
 * @param buf Address of NVRAM to list
 * @param len Length of storage to list
 */
void print_buf(const uint8_t *buf, size_t len) {	

	printf(CLEAR_SCREEN);printf(BRIGHT);
	printf(BOLD_ON);printf(UNDERLINE_ON);
	printf("\nNVRAM dump: \n");printf(BOLD_OFF); printf(UNDERLINE_OFF);
 for (size_t i = 0; i < len; ++i) {
        printf("%02x", buf[i]);
        if (i % 16 == 15)
            printf("\n");
        else
            printf(" ");
    }
	printf(NORMAL);
}
////////////////////////////////////////////////////////////////////////////////////////////////////
void display_intro(void)
{
printf(CLEAR_SCREEN);
printf(CURSOR_HOME);
printf(BRIGHT);
printf("\n\n\n\n\n\n\n\n\n\n\n\n");
printf("================================================================================\n\n");printf(UNDERLINE_ON);
printf("JAWBONE (Just Another Wspr Beacon Of Noisy Electronics) by EngineerGuy314,  version: %s %s\n\n",__DATE__ ,__TIME__);printf(UNDERLINE_OFF);printf(NORMAL); 
printf("Instructions and source: https://github.com/EngineerGuy314/JAWBONE\n");
printf("Consult https://traquito.github.io/channelmap/ to find and reserve an open channel \n\n");printf(BRIGHT);printf(UNDERLINE_ON);
printf("BAND ENUMERATION:\n");printf(UNDERLINE_OFF);
printf("(default is 'H' 20 Meter) F:40,G:30,H:20,I:17,J:15,K:12,L:10,M:6 \n\n");



printf("System clock: %.2f MHz (defaults to 125Mhz if interrrupted boot process) \n", clock_get_hz(clk_sys)/1000000.0);
printf("USB clock: %.2f MHz\n", clock_get_hz(clk_usb)/1000000.0);
printf("ADC clock: %.2f MHz\n", clock_get_hz(clk_adc)/1000000.0);
printf("rtc clock: %.4f MHz\n", clock_get_hz(clk_rtc)/1000000.0);
printf("ref clock: %.2f MHz\n", clock_get_hz(clk_ref)/1000000.0);
printf("Peri clock: %.2f MHz (UART,I2C, etc) GETS FORCED by the SDK TO 48MHZ whenever main sys is changed, because of reasons Grok cant explain\n", clock_get_hz(clk_peri)/1000000.0);

printf("\n================================================================================\n");

printf(RED);printf("press anykey to continue");printf(NORMAL); 
char c=getchar_timeout_us(60000000);	//wait 
printf(CLEAR_SCREEN);

}
/////////////////////////////////////////////////////////////////////////////////////////////////////////
void show_TELEN_msg()
{
printf(BRIGHT);
printf("\n\n\n\n");printf(UNDERLINE_ON);
printf("GET (Generic Extended Telemetry) CONFIG INSTRUCTIONS:\n\n");printf(UNDERLINE_OFF);
printf(NORMAL); 
printf("\n (Generic-ET has supersized DEXT, aka ET0, aka ET)\n\n");
printf("* There are 3 possible GET values, corresponding to slots 2,3 and 4,\n");
printf("  (Slots 0 and 1 are used by WSPR Type 1 and U4B Basic Telemetry)\n");
printf("  GET slot 2 type, GET slot 3 type and DEXT slot 4 type.\n");
printf("* Enter 3 characters in GET_config. use a '-' (minus) to disable one \n");
printf("  or more values.\n* example: '---' disables all GET \n");
printf("* example: '01-' sets GET 2  to type 0, \n  GET 3 to type 1,  disables GET slot 4 \n"); printf(BRIGHT);printf(UNDERLINE_ON);
printf("\nGET Types:\n\n");printf(UNDERLINE_OFF);printf(NORMAL); 
printf("-: disabled, 0: minutes since boot, minutes since GPS fix aquired, GPS valid bit and Sat count \n");
printf("... many more !... \n");
printf("See the Wiki for full list and range info.\n\n");
}
/////////////////////////////////////////////////////////////////////////////////////////////////////////
/**
 * @brief Function that implements simple user interface via UART
 * 
 * For every new config variable to be added to the interface:
	1: create a global character array at top of main.c 
	2: add entry in read_NVRAM()
	3: add entry in write_NVRAM()
	4: add limit checking in check_data_validity()
	5: add limit checking in check_data_validity_and_set_defaults()
	6: add TWO entries in show_values() (to display name and value, and also to display which key is used to change it)
	7: add CASE statement entry in user_interface()
	8: Either do something with the variable locally in Main.c, or if needed elsewhere:
		-- add a member to the GPStimeContext or WSPRbeaconContext structure
		-- add code in main.c to move the data from the local _tag to the context structure
		-- do something with the data elsewhere in the program
 */
void user_interface(void)                                //called if keystroke from terminal on USB detected during operation.
{
watchdog_disable();   //the menu waits up to 60 s for keys; every exit from it reboots
int c;
char str[10];
gpio_put(GPS_ENABLE_PIN,1);gpio_put(VFO_ENABLE_PIN,1);
sleep_ms(100);
gpio_put(LED_PIN, 1); //LED on.	

display_intro();
printf(CLEAR_SCREEN);
show_values();          /* shows current VALUES  AND list of Valid Commands */

    for(;;)
	{	
																 printf(UNDERLINE_ON);printf(BRIGHT);
		printf("\nEnter the command (X,C,S,U,B,V,P,T,A,F,O,D):");printf(UNDERLINE_OFF);printf(NORMAL);	
		c=getchar_timeout_us(60000000);		   //just in case user setup menu was enterred during flight, this will reboot after 60 secs
		printf("%c\n", c);
		if (c==PICO_ERROR_TIMEOUT) {printf(CLEAR_SCREEN);printf("\n\n TIMEOUT WAITING FOR INPUT, REBOOTING FOR YOUR OWN GOOD!\n");sleep_ms(100);reboot_planned(BOOT_WHY_MENU_EXIT);}
		if (c>90) c-=32; //make it capital either way
		switch(c)
		{
			case 'X':printf(CLEAR_SCREEN);printf("\n\nGOODBYE");reboot_planned(BOOT_WHY_MENU_EXIT);
			//case 'R':printf(CLEAR_SCREEN);printf("\n\nCorrupting data..");strncpy(_callsign,"!^&*(",6);write_NVRAM();watchdog_enable(100, 1);for(;;)	{}  //used for testing NVRAM check on boot feature
			case 'C':get_user_input("Enter callsign: ",_callsign,sizeof(_callsign)); convertToUpperCase(_callsign); write_NVRAM(); break;
			case 'S':get_user_input("Enter single digit numeric suffix: ", _suffix, sizeof(_suffix)); convertToUpperCase(_suffix); write_NVRAM(); break;
			case 'U':get_user_input("Enter U4B channel: ", _U4B_chan, sizeof(_U4B_chan)); process_chan_num(); write_NVRAM(); break;
			case 'B':get_user_input("Band (F-M): ", _band, sizeof(_band));   convertToUpperCase(_band); process_chan_num(); write_NVRAM(); break;
/*			case 'I':get_user_input("Enter id13: ", _id13,sizeof(_id13)); convertToUpperCase(_id13); write_NVRAM(); break; //still possible but not listed or recommended
			case 'M':get_user_input("Enter starting Minute: ", _start_minute, sizeof(_start_minute)); write_NVRAM(); break; //still possible but not listed or recommended. i suppose needed for when to start standalone beacon or Zachtek
			case 'L':get_user_input("Enter Lane (1,2,3,4): ", _lane, sizeof(_lane)); write_NVRAM(); break; //still possible but not listed or recommended 
*/
			case 'V':get_user_input("Verbosity level (0-9): ", _verbosity, sizeof(_verbosity)); write_NVRAM(); break;
			case 'O':get_user_input("Optional debug (0-255 bitmapped): ", _Optional_Debug, sizeof(_Optional_Debug)); write_NVRAM(); break;
//			case 'P':get_user_input("custom Pcb mode (0,1): ", _custom_PCB, sizeof(_custom_PCB)); write_NVRAM(); break;
			//case 'H':get_user_input("band Hop mode (0,1): ", _band_hop, sizeof(_band_hop)); write_NVRAM(); break;
			case 'T':show_TELEN_msg();get_user_input("Telemetry (GET) config: ", _DEXT_config, sizeof(_DEXT_config)-1); convertToUpperCase(_DEXT_config); write_NVRAM(); break;
			case 'A':get_user_input("bAttery mode (0,1): ", _battery_mode, sizeof(_battery_mode)); write_NVRAM(); break;
			case 'D':
			{
				char choice[2];
				get_user_input("Data log (0 off, 1 circular, 2 stop when full, D dump, W wipe): ", choice, sizeof(choice));
				convertToUpperCase(choice);
				if (choice[0]=='D') datalog_dump();
				else if (choice[0]=='W') datalog_wipe_confirmed();
				else if ((choice[0]>='0')&&(choice[0]<='2'))
				{
					_Datalog_mode[0]=choice[0];
					if (choice[0]!='0')
						get_user_input("Minutes asleep between samples (1-999): ", _Datalog_minutes, sizeof(_Datalog_minutes));
					write_NVRAM();
				}
				break;
			}

			//case 'K':get_user_input("Klock speed: ", _Klock_speed, sizeof(_Klock_speed)); write_NVRAM(); break;
			
			case 'F':
				printf("Fixed Frequency output (antenna tuning mode). Enter frequency (for example 14.097) or 0 for exit.\n\t");
				char _tuning_freq[12];
				float frequency;
				while(1)
				{
					get_user_input("Frequency to generate (MHz):  ", _tuning_freq, sizeof(_tuning_freq));  //blocking until next input
					frequency = 1000000*atof(_tuning_freq);
					if (!frequency) {break;}
					InitPicoPins();			// Sets GPIO pins roles and directions and also ADC for voltage and temperature measurements (NVRAM must be read BEFORE this, otherwise dont know how to map IO)
					gpio_put(VFO_ENABLE_PIN,0);  //turns on VFO
					I2C_init();sleep_ms(2);
					printf("Generating %f Hz.   Press any key to stop. \n", frequency);
					si5351aSetFrequency((uint64_t)(frequency*(uint64_t)100));
					c=getchar();c=getchar();
					si5351_stop();				
					gpio_put(VFO_ENABLE_PIN,1);  //turns off VFO										
					break;
				}
				break;

			/*case '<': {printf("< was pressed");InitPicoPins();gpio_put(VFO_ENABLE_PIN,0);I2C_init();sleep_ms(2);si5351aSetFrequency(1400000000);} break;
			case '>': {printf("> was pressed");InitPicoPins();gpio_put(GPS_ENABLE_PIN,0);} break;
			case '?': {printf("? was pressed");InitPicoPins();gpio_put(VFO_ENABLE_PIN,1);gpio_put(GPS_ENABLE_PIN,1);} break;
			case 'M': {	InitPicoPins();		gpio_put(GPS_ENABLE_PIN,0);		gpio_put(VFO_ENABLE_PIN,0);I2C_init();sleep_ms(2);si5351aSetFrequency(1400000000);} break;*/
			case 13:  break;
			case 10:  break;
			default: printf(CLEAR_SCREEN); printf("\nYou pressed: %c - (0x%02x), INVALID choice!! ",c,c);sleep_ms(1000);break;		
		}
		check_data_validity_and_set_defaults();
		show_values();
	}
}
/////////////////////////////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Reads part of the program memory where the user settings are saved
 * prints hexa listing of data and calls function which check data validity
 * 
 */
static settings_plan nvram_plan;      //which slot holds the settings and which one the next write goes to
static bool nvram_plan_ready = false;

static uint32_t settings_slot_offset(int slot)
{
	return slot == SETTINGS_SLOT_A ? FLASH_TARGET_OFFSET : SETTINGS_SLOT_B_OFFSET;
}

static const uint8_t *settings_slot_ptr(int slot)
{
	return (const uint8_t *)(XIP_BASE + settings_slot_offset(slot));
}

static void plan_settings_slots(void)
{
	nvram_plan = settings_choose(settings_slot_ptr(SETTINGS_SLOT_A), settings_slot_ptr(SETTINGS_SLOT_B));
	nvram_plan_ready = true;
}

void read_NVRAM(void)
{
plan_settings_slots();
const uint8_t *flash_target_contents = settings_slot_ptr(nvram_plan.read_slot); //newest good copy; slot A in the stock layout if no copy is sealed yet

print_buf(flash_target_contents, FLASH_PAGE_SIZE); //256

strncpy(_callsign, flash_target_contents, 6);
strncpy(_id13, flash_target_contents+6, 2);
strncpy(_start_minute, flash_target_contents+8, 1);
strncpy(_lane, flash_target_contents+9, 1);
strncpy(_suffix, flash_target_contents+10, 1);
strncpy(_verbosity, flash_target_contents+11, 1);
//strncpy(_Optional_Debug, flash_target_contents+12, 1); MOVED TO END BNECAUSE IT SBIGGER NOW
strncpy(_custom_PCB, flash_target_contents+13, 1);
strncpy(_DEXT_config, flash_target_contents+14, 4); //only needs 3, kept at 4 for historical ease
strncpy(_battery_mode, flash_target_contents+18, 1);
strncpy(_Klock_speed, flash_target_contents+19, 3); _Klock_speed[3]=0; //null terminate cause later will use atoi
Main_System_Clock_Speed = atoi(_Klock_speed);  // was hardcoded for Kazu PLL method at 48
strncpy(_Datalog_mode, flash_target_contents+22, 1);
strncpy(_U4B_chan, flash_target_contents+23, 3); _U4B_chan[3]=0; //null terminate cause later will use atoi
strncpy(_band_hop, flash_target_contents+26, 1);
strncpy(_band, flash_target_contents+27, 1);
strncpy(_Optional_Debug, flash_target_contents+28, 3);
//strncpy( xmit_starts, flash_target_contents+31, 2);
//strncpy( xmit_ends, flash_target_contents+33, 2);
memcpy(&xmit_starts, flash_target_contents + 31, 2);
memcpy(&xmit_ends, flash_target_contents + 33, 2);
strncpy(_Datalog_minutes, flash_target_contents+35, 3); _Datalog_minutes[3]=0;   //this fork: data log interval



}
/////////////////////////////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Writes the user entered data into NVRAM
 * 
 */
void write_NVRAM(void)
{
    uint8_t data_chunk[FLASH_PAGE_SIZE];  //256 bytes
	memset(data_chunk, 0, sizeof data_chunk);
	if (!nvram_plan_ready) plan_settings_slots();

	strncpy(data_chunk,_callsign, 6);
	strncpy(data_chunk+6,_id13,  2);
	strncpy(data_chunk+8,_start_minute, 1);
	strncpy(data_chunk+9,_lane, 1);
	strncpy(data_chunk+10,_suffix, 1);
	strncpy(data_chunk+11,_verbosity, 1);
	//strncpy(data_chunk+12,_Optional_Debug, 1);  MOVED TO END BECAUSE ITS BIGGER NOW
	strncpy(data_chunk+13,_custom_PCB, 1);
	strncpy(data_chunk+14,_DEXT_config, 4);  //only needs 3, kept at 4 for historical ease
	strncpy(data_chunk+18,_battery_mode, 1);
	strncpy(data_chunk+19,_Klock_speed, 3);
	strncpy(data_chunk+22,_Datalog_mode, 1);
	strncpy(data_chunk+23,_U4B_chan, 3);
	strncpy(data_chunk+26,_band_hop, 1);
	strncpy(data_chunk+27,_band, 1);
	strncpy(data_chunk+28,_Optional_Debug, 3);
	//strncpy(data_chunk+31,xmit_starts, 2);
	//strncpy(data_chunk+33,xmit_ends, 2);
	memcpy(data_chunk + 31, &xmit_starts, 2);
	memcpy(data_chunk + 33, &xmit_ends, 2);
	strncpy(data_chunk+35,_Datalog_minutes, 3);   //this fork: data log interval


	//seal with a sequence number and CRC, and write to the slot that does NOT hold the newest good copy,
	//so a power cut during the erase or program leaves that copy intact (settings_store.h)
	settings_seal(data_chunk, nvram_plan.next_seq);
	uint32_t offset = settings_slot_offset(nvram_plan.write_slot);

	uint32_t ints = save_and_disable_interrupts();
    flash_range_erase(offset, FLASH_SECTOR_SIZE);  //a "Sector" is 4096 bytes
	flash_range_program(offset, data_chunk, FLASH_PAGE_SIZE);  //writes 256 bytes (one "page") (16 pages per sector)
	restore_interrupts (ints);
	nvram_plan = settings_after_write(nvram_plan);

}
////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/**
 * @brief Checks validity of user settings and if something is wrong, it sets "factory defaults"
 * This is ONLY called when explicitly enterring the user-setup menu. It will NOT be called, and no values will be changed, on regular reboot
 * this is to give a bad EEPROM read in morning a chance to reboot and still work correctly
 */
void check_data_validity_and_set_defaults(void)
{
//do some basic plausibility checking on data, set reasonable defaults if memory was uninitialized							
	if ( ((_callsign[0]<'A') || (_callsign[0]>'Z')) && ((_callsign[0]<'0') || (_callsign[0]>'9'))    ) {   strncpy(_callsign,"AB1CDE",6);     ; write_NVRAM();} 
	if ( ((_suffix[0]<'0') || (_suffix[0]>'9')) && (_suffix[0]!='X') ) {_suffix[0]='-'; write_NVRAM();} //by default, disable zachtek suffix
	if ( (_id13[0]!='0') && (_id13[0]!='1') && (_id13[0]!='Q')&& (_id13[0]!='-')) {strncpy(_id13,"Q0",2); write_NVRAM();}
	if ( (_start_minute[0]!='0') && (_start_minute[0]!='2') && (_start_minute[0]!='4')&& (_start_minute[0]!='6')&& (_start_minute[0]!='8')) {_start_minute[0]='0'; write_NVRAM();}
	if ( (_lane[0]!='1') && (_lane[0]!='2') && (_lane[0]!='3')&& (_lane[0]!='4')) {_lane[0]='2'; write_NVRAM();}
	if ( (_verbosity[0]<'0') || (_verbosity[0]>'9')) {_verbosity[0]='1'; write_NVRAM();} //set default verbosity to 1
	if ( (atoi(_Optional_Debug)<0) || (atoi(_Optional_Debug)>255)) {strcpy(_Optional_Debug,"0"); _Optional_Debug[1]=0;write_NVRAM();} 
	if (atoi(_Optional_Debug)==0) {strcpy(_Optional_Debug,"0"); _Optional_Debug[1]=0;}  //this is an anti-stupid in case _Optional_Debug has alpha (non numeric) content. atoi still evalues any alpha as zero, this makes damn sure that if its zero, its really a zero character in the variable. Doesnt do write_NVRAM, because somethig else will prolly do it anyway.
	if ( (_custom_PCB[0]<'0') || (_custom_PCB[0]>'1')) {_custom_PCB[0]='0'; write_NVRAM();} //set default IO mapping to original Pi Pico configuration
	if (((_DEXT_config[0] < '0') || (_DEXT_config[0] > 'F')) && (_DEXT_config[0] != '-')) {strncpy(_DEXT_config,"78-",3); write_NVRAM();}
	if ( (_battery_mode[0]<'0') || (_battery_mode[0]>'1')) {_battery_mode[0]='0'; write_NVRAM();} //
	if ( (atoi(_Klock_speed)<5) || (atoi(_Klock_speed)>300)) {strcpy(_Klock_speed,"18"); write_NVRAM();} 
	if ( (atoi(_U4B_chan)<0) || (atoi(_U4B_chan)>599)) {strcpy(_U4B_chan,"599"); write_NVRAM();} 
	if ( (_Datalog_mode[0]!='0') && (_Datalog_mode[0]!='1') && (_Datalog_mode[0]!='2')) {_Datalog_mode[0]='0'; write_NVRAM();}
	if ( (atoi(_Datalog_minutes)<1) || (atoi(_Datalog_minutes)>999)) {snprintf(_Datalog_minutes, sizeof _Datalog_minutes, "%d", DATALOG_DEFAULT_MINUTES); write_NVRAM();}
	if ( (_band_hop[0]<'0') || (_band_hop[0]>'1')) {_band_hop[0]='0'; write_NVRAM();} //
	if ( (_band[0]<'F') || (_band[0]>'M')) {_band[0]='H'; write_NVRAM();} //

//certain modes have been hidden. following lines make sure they are not accidentally enabled from data corruption
strcpy(_Klock_speed,"18");
//_battery_mode[0]='0';
_band_hop[0]='0'; 
_suffix[0]='-';  //removed type-3 (zachtek mode) Dec 202
}
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Checks validity of user settings and returns -1 if something wrong. Does NOT set defaults or alter NVRAM.
 * 
 */
int check_data_validity(void)
{
int result=1;	
//do some basic plausibility checking on data				
	if ( ((_callsign[0]<'A') || (_callsign[0]>'Z')) && ((_callsign[0]<'0') || (_callsign[0]>'9'))    ) {result=-1;} 
	if ( ((_suffix[0]<'0') || (_suffix[0]>'9')) && (_suffix[0]!='-') && (_suffix[0]!='X') ) {result=-1;} 
	if ( (_id13[0]!='0') && (_id13[0]!='1') && (_id13[0]!='Q')&& (_id13[0]!='-')) {result=-1;}
	if ( (_start_minute[0]!='0') && (_start_minute[0]!='2') && (_start_minute[0]!='4')&& (_start_minute[0]!='6')&& (_start_minute[0]!='8')) {result=-1;}
	if ( (_lane[0]!='1') && (_lane[0]!='2') && (_lane[0]!='3')&& (_lane[0]!='4')) {result=-1;}
	if ( (_verbosity[0]<'0') || (_verbosity[0]>'9')) {result=-1;} 
	if ( (atoi(_Optional_Debug)<0) || (atoi(_Optional_Debug)>255)) {result=-1;} 
	if ( (_custom_PCB[0]<'0') || (_custom_PCB[0]>'1')) {result=-1;} 
	if ( ((_DEXT_config[0]<'0') || (_DEXT_config[0]>'F'))&& (_DEXT_config[0]!='-')) {result=-1;}
	if ( (_battery_mode[0]<'0') || (_battery_mode[0]>'1')) {result=-1;} 	
	if ( (atoi(_Klock_speed)<5) || (atoi(_Klock_speed)>300)) {result=-1;} 	
	if ( (_Datalog_mode[0]!='0') && (_Datalog_mode[0]!='1') && (_Datalog_mode[0]!='2')) {result=-1;}
	//_Datalog_minutes is not checked here: a bad value only falls back to the default (datalog_minutes())
	if ( (atoi(_U4B_chan)<0) || (atoi(_U4B_chan)>599)) {result=-1;} 
	if ( (_band_hop[0]<'0') || (_band_hop[0]>'1')) {result=-1;} 
	if ( (_band[0]<'F') || (_band[0]>'M')) {result=-1;} 


return result;
}
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/**
 * @brief Function that writes out the current set values of parameters
 * 
 */
void show_values(void) /* shows current VALUES  AND list of Valid Commands */
{
check_data_validity_and_set_defaults(); //added may 2025, will this cause problems? with fresh out of box pico?

int band_as_int=_band[0]-'A';       
printf(CLEAR_SCREEN);
printf("JAWBONE (Just Another Wspr Beacon Of Noisy Electronics) by KC3LBR,  version (new CT may 2026): %s %s\n\n",__DATE__ ,__TIME__);
printf(UNDERLINE_ON);printf(BRIGHT);
printf("\n\nCurrent values:\n");printf(UNDERLINE_OFF);printf(NORMAL);

printf("\n\tCallsign:%s\n\t",_callsign);
//printf("Suffix (zachtek):%s   (please set to '-' if unused)\n\t",_suffix);
printf("U4b channel:%s",_U4B_chan);
printf(" (Id13:%s",_id13);
printf(" Start Minute:%s",_start_minute);
printf(" Lane:%s)\n\t",_lane);
printf("Band:%s (%d Hz)\n\t",_band,freqs[band_as_int]);
printf("Verbosity:%s\n\t",_verbosity);
printf("Optional debug:%s\n\t",_Optional_Debug);
//printf("custom Pcb IO mappings:%s\n\t",_custom_PCB);
printf("Telemetry config:%s   (please set to '---' if unused)\n\t",_DEXT_config);
//printf("Klock speed (temp) :%sMhz  \n",_Klock_speed);
printf("bAttery (low power) mode:%s\n\t",_battery_mode);
printf("Data log mode:%s (0 off, 1 circular, 2 stop when full; 1 and 2 never transmit)  every %lu min  %lu records stored\n\t",
       _Datalog_mode, (unsigned long)datalog_minutes(), (unsigned long)datalog_get()->count);
printf("Last reset: %s\n\t", boot_cause_name(last_boot.kind));
if (last_boot.kind == BOOT_CRASH) printf("  crash at pc 0x%08lx, lr 0x%08lx\n\t", (unsigned long)last_boot.pc, (unsigned long)last_boot.lr);
/*printf("secret band Hopping mode:%s\n\n",_band_hop);*/

							printf(UNDERLINE_ON);printf(BRIGHT);
printf("VALID commands: ");printf(UNDERLINE_OFF);printf(NORMAL);

printf("\n\n\tX: eXit configuraiton and reboot\n\tC: change Callsign (6 char max)\n\t");
//printf("S: change Suffix ( for WSPR3/Zachtek) use '-' to disable WSPR3\n\t");
printf("U: change U4b channel # (0-599)\n\t");
printf("B: change Band F:40,G:30,H:20,I:17,J:15,K:12,L:10,M:6\n\t"); 
/*printf("I: change Id13 (two alpha numeric chars, ie Q8) use '--' to disable U4B\n\t");
printf("M: change starting Minute (0,2,4,6,8)\n\tL: Lane (1,2,3,4) corresponding to 4 frequencies in 20M band\n\t");*/ //it is still possible to directly change these, but its not shown
printf("V: Verbosity level (0 for no messages, 9 for too many) \n\t");
printf("O: Optional debug functions (bitmapped 0 - 255) \n\t");
//printf("P: custom Pcb mode IO mappings (0,1)\n\t");
printf("T: generic extended Telemetry config\n\t");
//printf("K: Klock speed  \n\t");
printf("D: Data log: mode, interval, (D)ump as CSV, (W)ipe\n\t");
printf("A: bAttery (low power) mode \n\t");
printf("F: Frequency output (antenna tuning mode)\n\t");
//printf("H: secret band Hopping mode \n\n");

}
/**
 * @brief Converts string to upper case
 * 
 * @param str string to convert
 * @return No return value, string is converted directly in the parameter *str  
 */
void convertToUpperCase(char *str) {
    while (*str) {
        *str = toupper((unsigned char)*str);
        str++;
    }
}
/**
 * @brief Initializes Pico pins
 * 
 */
void InitPicoPins(void)
{
/*  gpio_init(18); 
	gpio_set_dir(18, GPIO_OUT); //GPIO 18 used for fan control when testing TCXO stability */

			gpio_for_onewire=ONEWIRE_bus_pin_pcb;			
			gpio_init(GPS_ENABLE_PIN); gpio_set_dir(GPS_ENABLE_PIN, GPIO_OUT); //initialize GPS enable output (INVERSE LOGIC on custom PCB, so just initialize it, leave it at zero state)	
			gpio_init(VFO_ENABLE_PIN); gpio_set_dir(VFO_ENABLE_PIN, GPIO_OUT); //initialize VFO synth enable output (INVERSE LOGIC on custom PCB)
			gpio_put(GPS_ENABLE_PIN,1);
			gpio_put(VFO_ENABLE_PIN,1);
			//this turn them BOTH off, must turn on later as needed
	
	dallas_setup();  //configures one-wire interface. Enabled pullup on one-wire gpio. must do this here, in case they want to use analog instead, because then pullup needs to be disabled below.
	for (int i=0;i < 3;i++)   //init ADC(s) as needed for TELEN
		{			
/* 		removed (temporarily) Jane 2025 because 0 1 and 2 are used for custome DEXT messages, NOT actual ADC channel reads. ADC chan initiation needs to be done if/when you use a DEXt that includes analog. I dont think thats implemented yet

		 switch(_DEXT_config[i])
			{
				case '-':  break; //do nothing, telen chan is disabled
				case '0': gpio_init(26);gpio_set_dir(26, GPIO_IN);gpio_set_pulls(26,0,0);break;
				case '1': gpio_init(27);gpio_set_dir(27, GPIO_IN);gpio_set_pulls(27,0,0);break;
				case '2': gpio_init(28);gpio_set_dir(28, GPIO_IN);gpio_set_pulls(28,0,0);break; 
			}
			*/
		}
	
	gpio_init(PICO_VSYS_PIN);  		//Prepare ADC 3 to read Vsys
	gpio_set_dir(PICO_VSYS_PIN, GPIO_IN);
	gpio_set_pulls(PICO_VSYS_PIN,0,0);
    adc_init();
    adc_set_temp_sensor_enabled(true); 	//Enable the onboard temperature sensor

}


void I2C_init(void)   
{
	
	sleep_ms(5);
	

	i2c_init(i2c0, 100 * 1000); 			 //init at 100kHz
    gpio_set_function(0, GPIO_FUNC_I2C);     //i2c1 on gpio 2 and 3
    gpio_set_function(1, GPIO_FUNC_I2C);
    gpio_pull_up(0);
    gpio_pull_up(1);
	
/*   //scanning bus example
  printf("Scanning I2C bus...\n");
	uint8_t dummy = 0;
	for (uint8_t addr = 1; addr < 127; addr++) {
		int ret = i2c_write_blocking(i2c0, addr, &dummy, 1, false);
		if (ret >= 0) {
			printf("Found device at 0x%02X\n", addr);
		}
	}
    printf("Scan complete.\n"); */

//writing a register example
/*
	uint8_t i2c_buf[6];
    uint8_t config_buf[2];
	uint8_t write_config_buf[2];
    uint8_t reg; 
	config_buf[0]=26;  
	config_buf[1]=3;  
	i2c_write_blocking(i2c0, SI5351_ADDR, config_buf, 2, false);  
*/

/*   //Reading a bunch of regs example
for (uint8_t gar = 1; gar < 50; gar++) {

    // Write the register address we want to read
	config_buf[0]=gar;  
	i2c_write_blocking(i2c0, SI5351_ADDR, config_buf, 1, true);  // fails
    // Read 1 byte from the register
    i2c_read_blocking(i2c0, SI5351_ADDR, i2c_buf, 1, false);
	printf("register %d:  %d\n",	config_buf[0],i2c_buf[0]);
} */
	
		//this was used for testing HMC5883L compass module. keeping it here as a template for future I2C use
   /* i2c_init(i2c_default, 100 * 1000);
    gpio_set_function(20, GPIO_FUNC_I2C);    //pins 20 and 21 for original Pi PIco  (20 Data, 21 Clk) , Custom PCB will use gpio 0,1 instead
    gpio_set_function(21, GPIO_FUNC_I2C);
    gpio_pull_up(20);
    gpio_pull_up(21);

	uint8_t i2c_buf[6];
    uint8_t config_buf[2];
	uint8_t write_config_buf[2];
	uint8_t reg;
	#define ADDR _u(0x1E)   //address of compass module

    config_buf[0] = 0x00; //config register A	
    config_buf[1] =0b00100;  //1.5Hz max update rate
    i2c_write_blocking(i2c_default, ADDR, config_buf, 2, false);
    config_buf[0] = 0x01; //config register B	
    config_buf[1] =0b00000000;  //max gain
    i2c_write_blocking(i2c_default, ADDR, config_buf, 2, false);
    config_buf[0] = 0x02; //Mode register
    config_buf[1] =0x00;  //normal mode
    i2c_write_blocking(i2c_default, ADDR, config_buf, 2, false);
    printf("Done I2C config \n");
*/
}
void I2C_read(void)  //this was used for testing HMC5883L compass module. keeping it here as a template for future I2C use
{
	/*
	write_config_buf[0]=0x3;  											//reg number to start reading at
	i2c_write_blocking(i2c_default, ADDR, write_config_buf , 1, true);  // send 3 to tell it we about to READ from register 3, and keep Bus control true
    i2c_read_blocking(i2c_default, ADDR, i2c_buf, 6, false);            //reads six bytes of registers, starting at address you used above
	int16_t x_result = (int16_t)((i2c_buf[0]<<8)|i2c_buf[1]);           //not bothering with Z axis, because assume sensor board is horizontal
	int16_t y_result = (int16_t)((i2c_buf[4]<<8)|i2c_buf[5]);
	printf("X: %d\n Y: %d\n",x_result,y_result);    //to make a useful "compass", you would need to keep track of max/min X,y values, scale them against those limits, take ratio of the two scaled values, and that corresponds to heading. direction (to direction)
	*/
}

void onewire_read()
{
                if ((ow_read(&one_wire_interface) != 0)&&(number_of_onewire_devs>0))   //if conversions ready, read it
				{
                // read the result from each device                   
                for (int i = 0; i < number_of_onewire_devs; i += 1) 
					{				
						ow_reset (&one_wire_interface);
						ow_send (&one_wire_interface, OW_MATCH_ROM);
							for (int b = 0; b < 64; b += 8) {
								ow_send (&one_wire_interface, OW_romcodes[i] >> b);
							   }
						ow_send (&one_wire_interface, DS18B20_READ_SCRATCHPAD);
						int16_t temp = 0;
						temp = ow_read (&one_wire_interface) | (ow_read (&one_wire_interface) << 8);
						if (temp!=-1)
						onewire_values[i]= 32.0 + ((temp / 16.0)*1.8);
						else printf("\nOneWire device read failure!! re-using previous value\n");
						//printf ("\t%d: %f", i,onewire_values[i]);
					}
					  // start temperature conversion in parallel on all devices so they will be ready for the next time i try to read them
					  // (see ds18b20 datasheet)
					  ow_reset (&one_wire_interface);
					  ow_send (&one_wire_interface, OW_SKIP_ROM);
					  ow_send (&one_wire_interface, DS18B20_CONVERT_T);
				}

}
//sets up OneWire interface
void dallas_setup() {  

    PIO pio = pio0;
    uint offset;
	gpio_init(gpio_for_onewire);
	gpio_pull_up(gpio_for_onewire);  //with this you dont need external pull up resistor on data line (phantom power still won't work though)

    // add the program to the PIO shared address space
    if (pio_can_add_program (pio, &onewire_program)) {
        offset = pio_add_program (pio, &onewire_program);
		
		if (ow_init (&one_wire_interface, pio, offset, gpio_for_onewire))  // claim a state machine and initialise a driver instance
		 {
            // find and display 64-bit device addresses

            number_of_onewire_devs = ow_romsearch (&one_wire_interface, OW_romcodes, maxdevs, OW_SEARCH_ROM);

            printf("Found %d one-wire (dallas) temp sensors\n", number_of_onewire_devs);      
            for (int i = 0; i < number_of_onewire_devs; i += 1) {
                printf("\t%d: 0x%llx\n", i, OW_romcodes[i]);
            }
            putchar ('\n');
         
		  // start temperature conversion in parallel on all devices right now so the values will be ready to read as soon as i try to
          // (see ds18b20 datasheet)
          ow_reset (&one_wire_interface);
          ow_send (&one_wire_interface, OW_SKIP_ROM);
          ow_send (&one_wire_interface, DS18B20_CONVERT_T);

		} else	puts ("could not initialise the onewire driver");
     }
}
/////////////////////////////////////////////////////////////////////////////////////////////////
static void dlog_print_record(void *ctx, const dlog_record *r)
{
	(void)ctx;
	char utc[12] = "";
	char ttff[8] = "";
	if (r->utc_s != DLOG_NO_TIME)
		snprintf(utc, sizeof utc, "%02lu:%02lu:%02lu", (unsigned long)(r->utc_s / 3600), (unsigned long)(r->utc_s / 60 % 60), (unsigned long)(r->utc_s % 60));
	if (r->ttff_s != DLOG_NO_FIX)
		snprintf(ttff, sizeof ttff, "%u", (unsigned)r->ttff_s);
	char where[48] = ",,";   //lat,lon,alt_m: empty without a fix
	if (r->flags & DLOG_FLAG_FIX)
		snprintf(where, sizeof where, "%.7f,%.7f,%d", 1e-7 * r->lat_1e7, 1e-7 * r->lon_1e7, (int)r->alt_m);
	printf("%lu,%lu,%s,%d,%s,%u,%s,%.3f,%d,%s,%u\n",
	       (unsigned long)r->seq, (unsigned long)r->uptime_s, utc, (r->flags & DLOG_FLAG_FIX) ? 1 : 0,
	       where, (unsigned)r->sats, ttff, r->supply_mv / 1000.0, (int)r->temp_c,
	       boot_cause_name((boot_cause_kind)r->boot_cause), (unsigned)r->uart_errors);
}

static void datalog_dump(void)   //menu: D, then D
{
	dlog *log = datalog_get();
	printf("\n%lu records, %lu damaged slots skipped. CSV:\n", (unsigned long)log->count, (unsigned long)log->damaged);
	printf("seq,awake_s,utc,fix,lat,lon,alt_m,sats,ttff_s,supply_v,temp_c,last_reset,gps_char_errors\n");
	dlog_each(log, dlog_print_record, NULL);
	printf("end of log\n");
}

static void datalog_wipe_confirmed(void)   //menu: D, then W
{
	printf("\nErasing the whole data log in 5 seconds. Press a key to cancel...\n");
	if (getchar_timeout_us(5000000) != PICO_ERROR_TIMEOUT)
	{
		printf("Cancelled.\n");
		return;
	}
	printf("Erasing %u sectors, this can take a minute...\n", DLOG_SECTOR_COUNT);
	dlog_wipe(datalog_get());
	printf("Data log erased.\n");
}

/* Data log mode, once per boot: wait for a GPS fix (or give up), let it settle, write one
   record, switch the GPS off, sleep, reboot. The clock chip is never switched on, so nothing
   is transmitted: usable for bench, freezer and sunlight tests without a licence. */
void datalog_loop(void)
{
	const float conversionFactor = 3.3f / (1 << 12);
	dlog_mode mode = (_Datalog_mode[0]=='2') ? DLOG_STOP_WHEN_FULL : DLOG_CIRCULAR;
	GPStimeData *t = &RfGen._pGPStime->_time_data;

	watchdog_enable(WATCHDOG_TIMEOUT_MS, true);
	printf("\nDATA LOG mode %c: nothing is transmitted. Waiting up to %d s for a GPS fix.\n",
	       _Datalog_mode[0], DATALOG_FIX_WAIT_S);

	absolute_time_t gps_on = get_absolute_time();   //the GPS was switched on just before this call
	absolute_time_t fix_at = gps_on;
	bool had_fix = false;
	uint16_t ttff_s = DLOG_NO_FIX;
	for (;;)
	{
		watchdog_update();
		GPStimeProcess();
		if (user_pressed_key())
			enter_setup_menu();
		absolute_time_t now = get_absolute_time();
		if (!had_fix && t->_u8_is_solution_active)
		{
			had_fix = true;
			fix_at = now;
			ttff_s = (uint16_t)(absolute_time_diff_us(gps_on, now) / 1000000);
			printf("GPS fix after %u s, %d sats; waiting %d s for it to settle\n", (unsigned)ttff_s, t->sat_count, GPS_SETTLE_S);
		}
		if (had_fix && absolute_time_diff_us(fix_at, now) >= (int64_t)GPS_SETTLE_S * 1000000)
			break;
		if (!had_fix && absolute_time_diff_us(gps_on, now) >= (int64_t)DATALOG_FIX_WAIT_S * 1000000)
			break;
		sleep_ms(50);
	}

	dlog_record rec;
	memset(&rec, 0, sizeof rec);
	rec.uptime_s = to_ms_since_boot(get_absolute_time()) / 1000;   //seconds awake this boot (each sample is a new boot)
	rec.sats = (uint8_t)t->sat_count;
	if (t->_u8_is_solution_active)
	{
		float alt = RfGen._pGPStime->_altitude;
		rec.flags = DLOG_FLAG_FIX;
		rec.lat_1e7 = (int32_t)t->_i64_lat_100k;   //units of 1e-7 degree, despite the name
		rec.lon_1e7 = (int32_t)t->_i64_lon_100k;
		rec.alt_m = (int16_t)(alt < -32768.0f ? -32768 : alt > 32767.0f ? 32767 : alt);
	}
	rec.utc_s = to_us_since_boot(GPStimeLastTimeStamp()) != 0 ? (uint32_t)(t->hour * 3600 + t->minute * 60 + t->_seconds) : DLOG_NO_TIME;
	rec.ttff_s = ttff_s;
	adc_select_input(3);   //supply, as the firmware's volts reading: ADC3 x 3
	rec.supply_mv = (uint16_t)(3000.0f * (float)adc_read() * conversionFactor);
	adc_select_input(4);   //RP2040 temperature sensor
	float temp_c = 27.0f - ((float)adc_read() * conversionFactor - 0.706f) / 0.001721f;
	rec.temp_c = (int8_t)(temp_c < -128.0f ? -128 : temp_c > 127.0f ? 127 : temp_c);
	rec.boot_cause = (uint8_t)last_boot.kind;
	uint32_t line_errors = 0, dropped = 0;
	GPStimeUartErrors(&line_errors, &dropped);
	rec.uart_errors = (uint8_t)(line_errors + dropped > 255 ? 255 : line_errors + dropped);

	gpio_put(GPS_ENABLE_PIN,1);   //GPS off (inverse logic) before the log scan, the flash write and the sleep
	dlog *log = datalog_get();
	if (dlog_append(log, &rec, mode) == DLOG_OK)
		printf("Logged record %lu (%s). %lu records stored.\n", (unsigned long)rec.seq, had_fix ? "fix" : "no fix", (unsigned long)log->count);
	else
		printf("Data log full (mode 2, stop when full): record not stored.\n");

	uint32_t minutes = datalog_minutes();
	printf("Sleeping %lu min.\n", (unsigned long)minutes);
	gpio_set_dir(GPS_ENABLE_PIN, GPIO_IN);  //let the mosfet drive float
	go_to_sleep(minutes);
}
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void reboot_now()
{
printf("\n\nrebooting...");reboot_planned(BOOT_WHY_REQUESTED);
}
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void go_to_sleep(uint32_t minutes)   //sleep on the RTC (ring oscillator clock: approximate), then reboot
{
    if (minutes < 1) minutes = 1;
    if (minutes > 999) minutes = 999;
    struct tm current_time = {
        .tm_year = 120,   // 2020 (years since 1900)
        .tm_mon  = 0,     // January (0-11)
        .tm_mday = 1,
        .tm_wday = 3,     // Wednesday (0=Sunday)
        .tm_hour = 1,
        .tm_min  = 1,
        .tm_sec  = 0
    };

    struct tm alarm_time = current_time;
			gpio_put(GPS_ENABLE_PIN,1);
			gpio_put(VFO_ENABLE_PIN,1);
			//this turn them BOTH off, must turn on later as needed




    // Wake up `minutes` after 01:01:00. Hour and minute set directly: the RTC alarm does not
    // carry an overflowing minute into the hour, so 01:61 would never match.
    alarm_time.tm_hour = (int)((61u + minutes) / 60u);
    alarm_time.tm_min = (int)((61u + minutes) % 60u);

    // Initialize AON timer / RP2040 RTC
    if (!aon_timer_start_calendar(&current_time))
    {
        panic("AON timer initialization failed");
    }

    // Switch system clocks to ROSC
    // This does NOT enter DORMANT mode.
    sleep_run_from_dormant_source(DORMANT_SOURCE_ROSC);

    // Keep only the RTC clock running during SLEEP
    clocks_hw->sleep_en0 = CLOCKS_SLEEP_EN0_CLK_RTC_RTC_BITS;
    clocks_hw->sleep_en1 = 0;

    // Configure RTC alarm
    aon_timer_enable_alarm_calendar(
        &alarm_time,
        sleep_callback,
        false
    );

    // Flush pending serial output
    stdio_flush();

    // No watchdog during sleep: waking up forces a reboot below anyway
    watchdog_disable();

    // Enable processor deep sleep
    scb_hw->scr |= ARM_CPU_PREFIXED(SCR_SLEEPDEEP_BITS);

    // Enter SLEEP until RTC interrupt
    __wfi();

    // Woke up. Force watchdog reset.
    reboot_planned(BOOT_WHY_SLEEP_WAKE);
}
////////////////////////////////////
void process_chan_num()   
{
	if ( (atoi(_U4B_chan)>=0) && (atoi(_U4B_chan)<600)) 
	{
		
		_id13[0]='1';
		if  (atoi(_U4B_chan)<200) _id13[0]='0';
		if  (atoi(_U4B_chan)>399) _id13[0]='Q';

		int id3 = (atoi(_U4B_chan) % 200) / 20;
		_id13[1]=id3+'0';
		
		int lane = (atoi(_U4B_chan) % 20) / 5;
		_lane[0]=lane+'1';

		int txSlot = atoi(_U4B_chan) % 5;
		

		_start_minute[0] = '0' + (2*((txSlot+4)%5)); //default starting minute for 20M

		if (_band[0]=='L')  //10 Meter
		_start_minute[0] = '0' + (2*((txSlot+2)%5)); 


		if (_band[0]=='F')  // 40 Meter
		_start_minute[0] = '0' + (2*((txSlot+0)%5)); 

		if (_band[0]=='G')  // 30 Meter
		_start_minute[0] = '0' + (2*((txSlot+2)%5)); 

		if (_band[0]=='I')  // 17 Meter
		_start_minute[0] = '0' + (2*((txSlot+1)%5)); 

		if (_band[0]=='J')  // 15 Meter
		_start_minute[0] = '0' + (2*((txSlot+3)%5)); 

		if (_band[0]=='K')  // 12 Meter
		_start_minute[0] = '0' + (2*((txSlot+0)%5)); 

		if (_band[0]=='M')  // 6 Meter
		_start_minute[0] = '0' + (2*((txSlot+4)%5)); 


	}
}
/**
* @note:
* Verbosity notes:
* 0: none
* 1: temp/volts every second, message if no gps
* 2: GPS status every second
* 3:          messages when a xmition started
* 4: x-tended messages when a xmition started 
* 5: dump context every 20 secs
* 6: show PPB every second
* 7: Display GxRMC and GxGGA messages
* 8: display ALL serial input from GPS module
*/

//DEXT definitions:
/*
0:
{ "name": "MinSinceBoot",      "unit": "Count",  "lowValue":   0, "highValue": 1000,    "stepSize": 1 },
{ "name": "MinSinceGPSValid",    "unit": "Count",  "lowValue":   0, "highValue": 1000,    "stepSize": 1 },
{ "name": "GPS_Valid",   "unit": "Count",  "lowValue":   0, "highValue": 1,    "stepSize": 1 },
{ "name": "SatCount",       "unit": "Count",  "lowValue":   0, "highValue": 60,    "stepSize": 1 },

1:
{ "name": "ADC0",      "unit": "Count",  "lowValue":   0, "highValue": 350,    "stepSize": 1 },
{ "name": "ADC1",      "unit": "Count",  "lowValue":   0, "highValue": 350,    "stepSize": 1 },
{ "name": "ADC2",      "unit": "Count",  "lowValue":   0, "highValue": 350,    "stepSize": 1 },

2:
{ "name": "BusVolts",      "unit": "Count",  "lowValue":   0, "highValue": 900,    "stepSize": 1 },
{ "name": "DALLAS1",      "unit": "Count",  "lowValue":   0, "highValue": 120,    "stepSize": 1 },
{ "name": "Dallas1_sign",      "unit": "Count",  "lowValue":   0, "highValue": 1,    "stepSize": 1 },
{ "name": "SatCount",       "unit": "Count",  "lowValue":   0, "highValue": 60,    "stepSize": 1 },


3:
{ "name": "DALLAS1",      "unit": "Count",  "lowValue":   0, "highValue": 120,    "stepSize": 1 },
{ "name": "Dallas1_sign",      "unit": "Count",  "lowValue":   0, "highValue": 1,    "stepSize": 1 },
{ "name": "DALLAS2",      "unit": "Count",  "lowValue":   0, "highValue": 120,    "stepSize": 1 },
{ "name": "Dallas2_sign",      "unit": "Count",  "lowValue":   0, "highValue": 1,    "stepSize": 1 },

4:
{ "name": "DALLAS3",      "unit": "Count",  "lowValue":   0, "highValue": 120,    "stepSize": 1 },
{ "name": "Dallas3_sign",      "unit": "Count",  "lowValue":   0, "highValue": 1,    "stepSize": 1 },
{ "name": "DALLAS4",      "unit": "Count",  "lowValue":   0, "highValue": 120,    "stepSize": 1 },
{ "name": "Dallas4_sign",      "unit": "Count",  "lowValue":   0, "highValue": 1,    "stepSize": 1 },

5:
{ "name": "grid_char7",   "unit": "digit",   "lowValue":   0,    "highValue": 9,    "stepSize": 1   },
{ "name": "grid_char8",   "unit": "digit",    "lowValue":   0,    "highValue":    9,    "stepSize":  1 },
{ "name": "grid_char9",   "unit": "alpha",      "lowValue":   0,    "highValue":   23,    "stepSize":  1 },
{ "name": "grid_char10",  "unit": "alpha",      "lowValue":   0,  "highValue":     23,  "stepSize":  1 },
{ "name": "since_boot",   "unit": "minutes10",    "lowValue":   0,  "highValue":     100,  "stepSize":  1 },
{ "name": "gps_aquisition",  "unit": "seconds10",  "lowValue":   0,  "highValue":     100,  "stepSize":  1 },
:5 (TWITS)
#slot 3 (DExt type 5)
grid7,Count,0,9,1,3
grid8,Count,0,9,1,3
grid8,Count,0,23,1,3
grid10,Count,0,23,1,3
sinceBoot10,Count,0,100,1,3
GPS_aqui_10,Count,0,100,1,3


7:
{ "name": "since_lock",     "unit": "secs",   "lowValue":   0,    "highValue": 3600,    "stepSize": 1   },
{ "name": "since_loss",      "unit": "secs",    "lowValue":   0,    "highValue":    3600,    "stepSize":  1   },
{ "name": "since_boot_tens",      "unit": "mins",    "lowValue":   0,    "highValue":    36,    "stepSize":  1   },


8:
{ "name": "since_boot",      "unit": "mins",  "lowValue":   0, "highValue": 6000,    "stepSize": 1 },
{ "name": "GPS_aquisition","unit": "secs","lowValue":   0, "highValue": 200,    "stepSize": 1 },
{ "name": "Vbus",   "unit": "V_hundreths",  "lowValue":   0, "highValue": 500,    "stepSize": 1 },
8: (TWITS)
#slot 4 (DExt type 0)
mins_since_boot,Count,0,6000,1,4
GPS_aqu_secs,Count,0,200,1,4
vbus,Count,0,500,1,4


 */
 
 /* as of may 2026, wsprtv format for default telen of 78- :
   https://wsprtv.com?cs=AB1ABC&ch=XXX&band=20m&start_date=2026-05-16&ct_dec=ct,s:2_240:t100,240:t101,1440:0:1,420:0:1~ct,s:3_600:0:1,6000:0:1,60:0:1,59:0:1,2:0:1&ct_labels=min_since_boot,xmit_count,solar_hv,GPS_aqui,GPS_aqui_prev,sat_cnt,flaky_gps&show_unattached
 */
 //previous to  may 2026, but still NEWSTYL CT:
 //https://wsprtv.com/?cs=AB1ABC&ch=XXX&band=20m&start_date=2026-05-16&ct_dec=ct,s:2_240:t100,240:t101,1440:0:1,420:0:1~ct,s:3_600:0:1,600:0:1,600:0:1,59:0:1,2:0:1&ct_labels=min_since_boot,xmit_count,solar_hv,GPS_aqui,GPS_aqui_prev,sat_cnt,dead_reckon&show_unattached
