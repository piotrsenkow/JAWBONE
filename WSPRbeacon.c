/////////////////////////////////////////////////////////////////////////////
//  Much of the code forked from work by
//  Roman Piksaykin [piksaykin@gmail.com], R2BDY
//  https://www.qrz.com/db/r2bdy
//  PROJECT PAGE
//  https://github.com/RPiks/pico-WSPR-tx
///////////////////////////////////////////////////////////////////////////////
#include "defines.h"
#include <math.h>
#include "pico/sleep.h"      
#include "hardware/rtc.h" 
#include "hardware/watchdog.h"
#include "pico/multicore.h"
#include "geofence.h"
#include "slot_timing.h"



static char grid5;
static char grid6;
static char grid7;
static char grid8;
static char grid9;
static char grid10;
static float altitude_snapshot;
static int rf_pin;
static int U4B_second_packet_has_started = 0;
static int U4B_second_packet_has_started_at_minute;
static int itx_trigger = 0;
static int itx_trigger2 = 0;		
static int forced_xmit_in_process = 0;
static absolute_time_t start_time;
static absolute_time_t start_time_of_GPS_search;
static absolute_time_t time_of_last_serial_packet;
static int current_minute;
static int current_second;
static int first_broadcast_of_the_day;
static int oneshots[10];
static int schedule[10];  //array index is minute, (odd minutes are unused) value is -1 for NONE or 1-4 for U4B 1st msg,U4B 2nd msg,Zachtek 1st, Zachtek 2nd, and #5 for extended TELEN
static int schedule_band[10];  //holds the band number (10, 20, 17, etc...) that will be used for that timeslot
static uint8_t _callsign_for_TYPE1[12];
static 	uint8_t  altitude_as_power_fine;
static uint32_t previous_msg_count;
static absolute_time_t GPS_aquisiion_time;
static uint32_t minute_OF_GPS_aquisition;
static int SEQ;
static int stale_gps_position;
static int tikk;
static int old_min;
static char _4_char_version_of_locator[5];
static int tester;
static uint32_t OLD_GPS_active_status;
const int8_t valid_dbm[19] =
    {0, 3, 7, 10, 13, 17, 20, 23, 27, 30, 33, 37, 40,
     43, 47, 50, 53, 57, 60};  
extern char _band_hop[2];         //"extern" is a sneaky and lazy way to get access to global variables in main.c.  shhhh.. don't tell the "professional"  programmers i used it...
extern uint32_t XMIT_FREQUENCY;
extern uint32_t XMIT_FREQUENCY_10_METER;
extern int RFOUT_PIN;
extern int xmit_count;
extern int32_t seconds_for_lock_previous;
extern int gps_state;
extern uint16_t xmit_starts; //keeps track of starts/stops in battery mode
extern uint16_t xmit_ends;
extern int night_mode;
extern int trigger_a_save;
extern int trigger_sleep;
extern float deg_f;

static uint32_t geofence_skips;  //windows skipped because the position was in a no-transmit region
static uint32_t gps_restarts;    //times the GPS was power-cycled after going too long without a fix
static absolute_time_t last_fix_seen;  //last time the scheduler saw a valid fix
static absolute_time_t first_fix_this_cycle;  //first fix since the GPS was last switched on
static bool have_fix_this_cycle;
static absolute_time_t slot_due;       //SEQ 55: when the slot starts, by the RP2040 timer
static int slot_minute;                //SEQ 55: last digit of the slot's minute
static uint32_t gps_early_offs;        //windows where the GPS was switched off before the slot
static bool last_window_fenced;        //the last window was skipped: position in a no-transmit region

/// Locked and waiting for the slot. Returns the next SEQ: 60 if the slot starts now; 55 with the
/// GPS switched off if the fix has settled and the slot is far enough away (the RP2040 timer then
/// counts to the slot, as it already does for the second and later packets of a window); or
/// stay_seq to keep watching the GPS, as the stock firmware does.
static int wait_for_slot(WSPRbeaconContext *pctx, int stay_seq)
{
	GPStimeData *t = &pctx->_pTX->_p_oscillator->_pGPStime->_time_data;
	int digit = -1;
	int wait_s = slot_seconds_until(schedule, t->_u8_last_digit_minutes - '0', t->_seconds, &digit);
	if (wait_s == 0)
		return 60;
#if GPS_OFF_WHILE_WAITING
	if (wait_s >= GPS_OFF_MIN_WAIT_S && have_fix_this_cycle &&
		absolute_time_diff_us(first_fix_this_cycle, get_absolute_time()) >= (int64_t)GPS_SETTLE_S * 1000000)
	{
		//time the slot from the moment the sentence carrying this second was parsed
		slot_due = delayed_by_us(GPStimeLastTimeStamp(), (uint64_t)wait_s * 1000000u);
		slot_minute = digit;
		gpio_put(GPS_ENABLE_PIN,1);   //GPS off (inverse logic). Position and altitude keep their last values
		gps_early_offs++;
																		if (pctx->_pTX->_p_oscillator->_pGPStime->Optional_Debug&(1<<2)) printf("GPS off until the slot, %d s away (early off #%lu)\n", wait_s, (unsigned long)gps_early_offs);
		return 55;
	}
#endif
	return stay_seq;
}

/// If the GPS has had no fix for GPS_NO_FIX_RESTART_MINUTES, counted from when it was switched
/// on or from its last fix, whichever is later, switch it off for a second and start the search
/// again (SEQ 10). A short dropout after a long wait for the slot does not count as stuck.
static void restart_gps_if_stuck(WSPRbeaconContext *pctx, int *seq)
{
	absolute_time_t since = start_time_of_GPS_search;
	if (absolute_time_diff_us(since, last_fix_seen) > 0)
		since = last_fix_seen;
	if (absolute_time_diff_us(since, get_absolute_time()) > (int64_t)GPS_NO_FIX_RESTART_MINUTES * 60 * 1000000)
	{
		gpio_put(GPS_ENABLE_PIN,1);  //GPS off (inverse logic)
		sleep_ms(1000);
		gps_restarts++;
		*seq = 10;                   //SEQ 10 switches it back on and restarts the timer
																		if (pctx->_pTX->_p_oscillator->_pGPStime->Optional_Debug&(1<<2))	printf("no GPS fix for %d minutes, power-cycling GPS (restart #%lu)\n", GPS_NO_FIX_RESTART_MINUTES, (unsigned long)gps_restarts);
	}
}



static void sleep_callback(void) {
    printf("RTC woke us up\n");
}
//****************************************************************************************************************************************************************
void telem_add_values_to_Big64(int slot, WSPRbeaconContext *c) //for Generic-ET, cycles through value/range array and for non-zero ranges packs  'em into Big64. inserts slot into correct place and sets the ExtendedTelemetry bit
{							
uint64_t val=0;
uint32_t the_lowest_six_bits;

int max_len = sizeof(c->telem_vals_and_ranges[0]) / sizeof(c->telem_vals_and_ranges[0][0]);  

for (int i = max_len-1; i >= 0; i--) 
	if (c->telem_vals_and_ranges[slot][i].range>0)
	{
		c->telem_vals_and_ranges[slot][i].value = c->telem_vals_and_ranges[slot][i].value % c->telem_vals_and_ranges[slot][i].range; //anti-stupid to fix potential overflow of bad values
		val *= c->telem_vals_and_ranges[slot][i].range;   // shift Big64 by the max range of the value
		val += c->telem_vals_and_ranges[slot][i].value;	// add the value to Big64		
	}
	
	the_lowest_six_bits= val & 0x3F;    //extract the lowest 6 bits
	val /= 0x40; 					    //shift right 6 bits    
	val *=5; 							//make room for the slot (shift left ~2.3 bits)
	val += slot;						//insert slot value
	val *= 0x40; 						//shift left 6 bits
	val += the_lowest_six_bits;			//insert the lowest 6 bits of user data
			
	val *=2; 	val+=0;     			//specify extended telemetry   2 values (1 bit)   


c->Big64=val;
}

/////****************************************************************************************
/* legacy from before Generic Extended Telemetry pre Feb '26
void telem_add_header( int slot, WSPRbeaconContext *c)
{
uint64_t val=c->Big64;

val *=5; 	val+=slot;	 //slot                         5 values: 0-4
val *=16; 	val+=0;      //type 0=custom                16 values
val *=4; 	val+=0;      //reserved bits				4 values (2 bits)
val *=2; 	val+=0;      //specify extended telemetry   2 values (1 bit)   

c->Big64=val;
}
*/
/////****************************************************************************************
void telem_convert_Big64_to_GridLocPower(WSPRbeaconContext *c)
{  		//does the unpacking of Big64 into grid callsign and power based on the radix's of char destinations

		uint64_t val  = c->Big64;
        c->telem_power         =valid_dbm[val % 19];val = val / 19;     //valid_dbm() converts from discrete to feasible power levels
        c->telem_4_char_loc[3] = '0' +  val % 10; 	val = val / 10;
        c->telem_4_char_loc[2] = '0' +  val % 10; 	val = val / 10;
        c->telem_4_char_loc[1] = 'A' +  val % 18; 	val = val / 18;
		c->telem_4_char_loc[0] = 'A' +  val % 18; 	val = val / 18;
		c->telem_4_char_loc[4] = 0;
		c->telem_callsign[6]   = 0;
        c->telem_callsign[5]   = 'A' + val % 26; val = val / 26;
        c->telem_callsign[4]   = 'A' + val % 26; val = val / 26;
        c->telem_callsign[3]   = 'A' + val % 26; val = val / 26;
		c->telem_callsign[2]   = c->_txSched.id13[1];     //fixed, based on reserved callsign
        c->telem_callsign[1]   = EncodeBase36(val % 36); val = val / 36;
        c->telem_callsign[0]   = c->_txSched.id13[0];     //fixed, based on reserved callsign        
}

//******************************************************************************************************************************

WSPRbeaconContext *WSPRbeaconInit(const char *pcallsign, const char *pgridsquare, int txpow_dbm, uint32_t dial_freq_hz, uint32_t shift_freq_hz,
                                  int gpio,  uint8_t start_minute, uint8_t id13, uint8_t suffix, const char *DEXT_config,RfGenStruct *RfGen)
{
    WSPRbeaconContext *p = calloc(1, sizeof(WSPRbeaconContext));
    strncpy(p->_pu8_callsign, pcallsign, sizeof(p->_pu8_callsign));
    strncpy(p->_pu8_locator, pgridsquare, sizeof(p->_pu8_locator));
    p->_u8_txpower = txpow_dbm;
    p->_pTX = TxChannelInit(682667, 0, RfGen);  			  //bit_period_us Period of data bits, sets up ISR for bit banging WSPR
	OLD_GPS_active_status=0;
	gpio_put(VFO_ENABLE_PIN,1); sleep_ms(1);gpio_put(GPS_ENABLE_PIN,0);      // power on GPS, power off VFO

	for (int i=0;i < 10;i++) schedule[i]=-1;
	p->_txSched.minutes_since_boot=0;
	p->_txSched.max_sats_seen_today=0;
	first_broadcast_of_the_day=1;
	
	/* Following code sets packet types for each timeslot. 1:U4B 1st msg, 2: U4B 2nd msg, 3: WSPR1 or Zachtek 1st, 4:Zachtek 2nd,  5:extended TELEN #1 6:extended TELEN #2  */	
	if (id13==253)   //if U4B protocol disabled ('--' enterred for Id13),  we will ONLY do Type 1 [and Type3 (zachtek)] at the specified minute
	{		
		if (suffix != 253)
		{
			schedule[start_minute]=3;         //we get here if suffix is not '-', meaning that Zachtek (wspr type 3) message is desired  
			schedule[(start_minute+2)%10]=4;  
		}
		else
		{
			schedule[start_minute]=3;         //we get here only is both U4B and ZAchtek(suffix) are disabled. this is for standalone (WSPR Type-1) only beacon mode
		}
	}
else                                       //if we get here, U4B is enabled
	{
		schedule[start_minute]=1;          //do 1st U4b packet at selected minute 
		schedule[(start_minute+2)%10]=2;   //do second U4B packet 2 minutes later
		if (DEXT_config[0]!='-') schedule[(start_minute+4)%10]=5;   //enable DEXT slot 2
		if (DEXT_config[1]!='-') schedule[(start_minute+6)%10]=6;   //enable DEXT slot 3    
		if (DEXT_config[2]!='-') schedule[(start_minute+8)%10]=7;   //enable DEXT slot 4 


		for (int i=0;i < 10;i++) 


		if (suffix != 253)    // if Suffix enabled, Do zachtek messages 4 mins BEFORE (ie 6 minutes in future) of u4b (because minus (-) after char to decimal conversion is 253)
			{
				schedule[(start_minute+6)%10]=3;     //if we get here, both U4B and Zachtek (suffix) enabled. hopefully telen not also enabled!
				schedule[(start_minute+8)%10]=4;
			}
	}
		SEQ=10; //initialize WSPR schedule state machine
		p->_txSched.led_mode = 0;  //waiting for GPS
 return p;
}
//*****************************************************************************************************************************

int WSPRbeaconTxScheduler(WSPRbeaconContext *pctx, int verbose)   // called every half second from Main.c
{
              	
    const uint32_t is_GPS_active = pctx->_pTX->_p_oscillator->_pGPStime->_time_data._u8_is_solution_active;  //on if valid 3d fix
	if ((is_GPS_active==1) && (SEQ>=30) && (SEQ<=50))   //GPS on and talking: not a value left over from before it was switched off
	{
		last_fix_seen = get_absolute_time();
		if (!have_fix_this_cycle)
		{
			first_fix_this_cycle = last_fix_seen;
			have_fix_this_cycle = true;
		}
	}
	pctx->_txSched.minutes_since_boot=floor((to_ms_since_boot(get_absolute_time()) / (uint32_t)60000) );     //used for DEXT
	
	if (SEQ==10)
	{
		gpio_put(VFO_ENABLE_PIN,1);sleep_ms(2);gpio_put(GPS_ENABLE_PIN,0); //VFO off, GPS ON										
		pctx->_pTX->_p_oscillator->_pGPStime->message_count=0;
		start_time_of_GPS_search=get_absolute_time();		
		have_fix_this_cycle = false;
		SEQ=20;
																		if (pctx->_pTX->_p_oscillator->_pGPStime->Optional_Debug&(1<<2))	printf("enabling GPS\n");
	}

	if (SEQ==20)  //check for GPS comms
	{
		pctx->_txSched.led_mode = 0;  //no GPS serial Comms
		gps_state=0;    //indicates no GPS lock received yet
			if(pctx->_pTX->_p_oscillator->_pGPStime->message_count>1)
			{
				SEQ=30;
																		if (pctx->_pTX->_p_oscillator->_pGPStime->Optional_Debug&(1<<2))	 printf("GPS serial comms est\n");
			}
			else
				restart_gps_if_stuck(pctx, &SEQ);  //no valid sentences at all for 20 minutes
	}


	if (SEQ==30)    //if 1st xmit of day, wait here for GPS lock
	{
		pctx->_txSched.led_mode = 1;
		if (first_broadcast_of_the_day==0)
			SEQ=40;
		if (is_GPS_active==1)
			SEQ = 35;
		else
		{
			if (gps_state==1) gps_state=2;  //if GPS lock had been received, but lost before time to xmit, sets "gps flakey" flag (gps_state=2)
			restart_gps_if_stuck(pctx, &SEQ);
		}
	}


	if (SEQ==35)   //got GPS lock (1st xmit of day only), check if time for slot xmit
	{
		pctx->_txSched.led_mode = 2;

		if (gps_state==0)  //a "onsehot" when gps lock first received
		{
			gps_state=1;
			seconds_for_lock_previous=0; //since this is first lock of the day, no previous exists
			pctx->_txSched.seconds_for_lock=absolute_time_diff_us(start_time_of_GPS_search, get_absolute_time())/1000000.0;		
		}
		
		current_minute = pctx->_pTX->_p_oscillator->_pGPStime->_time_data._u8_last_digit_minutes - '0';  //convert from char to int
		current_second = pctx->_pTX->_p_oscillator->_pGPStime->_time_data._seconds;

		int next = wait_for_slot(pctx, 30);   //60: slot now (stock test: schedule[minute]==1 and second 0)
		if (next==60)
			{
				pctx->_txSched.led_mode = 3;
				first_broadcast_of_the_day=0;
				altitude_snapshot=pctx->_pTX->_p_oscillator->_pGPStime->_altitude;     //save the value for later when used in 2nd packet
				SEQ=60;
			}
			else SEQ=next;  //30: keep watching the GPS; 55: GPS off, timer counts to the slot
	}


	if (SEQ==40)    //check for GPS valid
	{
		if (is_GPS_active==1)
		{
					pctx->_txSched.led_mode = 2;

					if (gps_state==0)  //set if gps first seen (oneshot)
					{
						gps_state=1; 
						seconds_for_lock_previous=pctx->_txSched.seconds_for_lock;
						pctx->_txSched.seconds_for_lock=absolute_time_diff_us(start_time_of_GPS_search, get_absolute_time())/1000000.0;
					}
					SEQ = 50;
		}
		else
		{
			pctx->_txSched.led_mode = 1;
			if (gps_state==1) gps_state=2; //if GPS lock had been received, but lost before time to xmit, sets "gps flakey" flag (gps_state=2)
			SEQ = 40;  //redundnat, just means stay in this state
			restart_gps_if_stuck(pctx, &SEQ);
		}
	}

	if (SEQ==50)  //if we here, gps is locked. If time for slot go to 60, otherwise jump back to 40 to keep checking for gps loss
	{
		current_minute = pctx->_pTX->_p_oscillator->_pGPStime->_time_data._u8_last_digit_minutes - '0';  //convert from char to int
		current_second = pctx->_pTX->_p_oscillator->_pGPStime->_time_data._seconds;
		//if((schedule[current_minute]>0)&&(current_second==0))
		  //only at the beginning of slot 1 (in case it took more than 120 secs for lock); 40 jumps back to check if GPS got lost; 55: GPS off, timer counts to the slot
		SEQ = wait_for_slot(pctx, 40);
	}

	if (SEQ==55)  //GPS off, fix and time saved: wait for the slot on the RP2040 timer
	{
		pctx->_txSched.led_mode = 2;
		if (absolute_time_diff_us(get_absolute_time(), slot_due) <= 0)
		{
			current_minute = slot_minute;   //SEQ 70 picks the packet type from schedule[current_minute]
			first_broadcast_of_the_day=0;
			altitude_snapshot=pctx->_pTX->_p_oscillator->_pGPStime->_altitude;
			pctx->_txSched.led_mode = 3;
			SEQ=60;
		}
	}

	if (SEQ==60) //GPS Off, VFO ON. also convert last known good positions to characters
	{
	//one snapshot of the fix, used for both the geofence and the grid (units of 1e-7 degree)
	const int64_t lat_1e7 = pctx->_pTX->_p_oscillator->_pGPStime->_time_data._i64_lat_100k;
	const int64_t lon_1e7 = pctx->_pTX->_p_oscillator->_pGPStime->_time_data._i64_lon_100k;

	gf_decision fence = gf_decide(&gf_default_table, gf_from_1e7(lat_1e7), gf_from_1e7(lon_1e7));
	if (fence.silent)
	{
		//inside a no-transmit region (or an impossible position): skip this whole window,
		//keep the clock chip off, and keep the GPS on to try again at the next window
		geofence_skips++;
		last_window_fenced = true;
																		if ((pctx->_txSched.verbosity>=1)||(pctx->_pTX->_p_oscillator->_pGPStime->Optional_Debug&(1<<2))) printf("geofence: silent at %s, window skipped (%lu so far)\n", fence.locator, (unsigned long)geofence_skips);
		pctx->_txSched.led_mode = 2;
		if (night_mode==1)       //battery night mode: nothing to send, so go back to sleep as after a transmission
		{
			trigger_a_save=1;
			trigger_sleep=1;
		}
		SEQ=10;
	}
	else
	{
    char ten_char_grid[11];   //10 characters plus the terminator

		//the next line extracts 10 grid chars from actuall gps positions
	snprintf(ten_char_grid,sizeof ten_char_grid,"%s",get_mh(1e-7 * (double)lat_1e7, 1e-7 * (double)lon_1e7, 10));

	snprintf((char *)pctx->_pu8_locator,sizeof pctx->_pu8_locator,"%.6s",ten_char_grid);
	strncpy(_4_char_version_of_locator, pctx->_pu8_locator, 4);     //only take first 4 chars of locator
	_4_char_version_of_locator[4]=0;  //add null terminator
	grid5 = pctx->_pu8_locator[4];  //record the values of grid chars 5 and 6 now, but they won't be used until packet type 2 is created
	grid6 = pctx->_pu8_locator[5];	

	grid7=ten_char_grid[6];
	grid8=ten_char_grid[7];
	grid9=ten_char_grid[8];
	grid10=ten_char_grid[9];
	
	pctx->grid7=grid7;
	pctx->grid8=grid8;
	pctx->grid9=grid9;
	pctx->grid10=grid10;

		altitude_snapshot=pctx->_pTX->_p_oscillator->_pGPStime->_altitude;     //save the value for later when used in 2nd packet
		pctx->_txSched.voltage_at_idle=pctx->_txSched.voltage; //save idle voltage
		start_time= get_absolute_time();  //record start time since GPS will now be off and no more time information
		last_window_fenced = false;
		gpio_put(GPS_ENABLE_PIN,1); sleep_ms(2);gpio_put(VFO_ENABLE_PIN,0);sleep_ms(2); //VFO ON, GPS off
		pctx->_txSched.led_mode = 3; //TRansmittion in progress
		SEQ=70;
		xmit_count++;
	}  //end of: not inside a no-transmit region
	}

	if (SEQ==70) //create and send packet
	{
																		if (((pctx->_txSched.verbosity>=3)||(pctx->_pTX->_p_oscillator->_pGPStime->Optional_Debug&(1<<2)))) printf("\nStarting TX. current minute: %i Schedule Value (packet type): %i\n",current_minute,schedule[current_minute]);
	
			pctx->_pTX->_u32_dialfreqhz = XMIT_FREQUENCY;
			WSPRbeaconCreatePacket(pctx, schedule[current_minute] ); //the schedule determines packet type (1-4 for U4B 1st msg,U4B 2nd msg,Zachtek 1st, Zachtek 2nd)
			WSPRbeaconSendPacket(pctx); 
			current_minute=(current_minute+2)%10;   //increment in case we come back around here without re-enabling gps
			SEQ=80;		
																		if (pctx->_pTX->_p_oscillator->_pGPStime->Optional_Debug&(1<<2))	printf("stating pak, current minute (after increment) is %d ",current_minute);
	}

	if (SEQ==80)       //wait for end of this packet being transmitted
	{

		if ((pctx->_pTX->_ix_output==162)&&(absolute_time_diff_us(start_time, get_absolute_time()) > 120000000ULL))  //wait for last bit to be sent, and 120 secs since start
		{
			SEQ=90;
																			if (pctx->_pTX->_p_oscillator->_pGPStime->Optional_Debug&(1<<2)) printf("end of pak detected time since initial GPS lock: %.1f secs\n",absolute_time_diff_us(start_time_of_GPS_search, get_absolute_time())/1000000.0);			
		}
	}


	if (SEQ==90)   //check if this next slot has a packet
	{
		
		//if has a packet, do another packet immediately without re-enabling GPS. Except the first packet
		//of the next window (type 1): with all five slots in use there is never a gap, and the GPS would
		//never be switched on again, so every later packet would carry the first fix of the day.
		//Going back to SEQ 10 gets a fresh fix and time; that window is skipped while it does.
		if((schedule[current_minute]>0)&&(schedule[current_minute]!=1))
			{
				//start_time = get_absolute_time();     //reset "start_time" so we know when this packet ends
				start_time = delayed_by_us(start_time, 120000000LL); //reset "start_time" so we know when this packet ends
				SEQ=70;
				

				if (night_mode==1)                  //if night mode dont bother with xteneded telen
					if(schedule[current_minute]>2)
					{
						if (pctx->_pTX->_p_oscillator->_pGPStime->Optional_Debug&(1<<3)) uart_puts(uart0, "night mode so gonna skip this TELEN\r\n");
						xmit_ends++;
						trigger_a_save=1;
						trigger_sleep=1;
					}

								if (pctx->_pTX->_p_oscillator->_pGPStime->Optional_Debug&(1<<2))printf("going to do aother pak immediately\n");
			}	
		else
		{
				pctx->_txSched.voltage_at_xmit=pctx->_txSched.voltage; //done xmitting so save voltage during xmit
				SEQ=10;   //turn GPS back on

																				if (pctx->_pTX->_p_oscillator->_pGPStime->Optional_Debug&(1<<2))printf("no pak next, turning GPS back on. time since initial GPS lock: %.1f secs\n",absolute_time_diff_us(start_time_of_GPS_search, get_absolute_time())/1000000.0);			
				if (night_mode==1)
				{
					if (pctx->_pTX->_p_oscillator->_pGPStime->Optional_Debug&(1<<3))
						{char buffer[64];
							sprintf(buffer, "finned a nigyht XMIT, boutt sleep xmit starts: %d xmit ENDS: %d\r\n",xmit_starts,xmit_ends);
							uart_puts(uart0, buffer);
						}
					xmit_ends++;
					trigger_a_save=1;
					trigger_sleep=1;
					
				}
				else
				{
					if ((pctx->_txSched.low_power_mode==1)&&(deg_f<LOW_CUTOFF_TEMP_FOR_SLEEP)) //battery mode only: we are transition from day mode to night mode
					{
					if (pctx->_pTX->_p_oscillator->_pGPStime->Optional_Debug&(1<<3))
						{char buffer[64];
							sprintf(buffer, "finned a DAYTIME xmit, but its gotten cold, gonna sleep %d xmit ENDS: %d\r\n",xmit_starts,xmit_ends);
							uart_puts(uart0, buffer);
						}
					xmit_starts=0;
					xmit_ends=0;
					trigger_a_save=1;
					trigger_sleep=1;
					
					}
				
				}
		}

	}
		
   return 0;
}
//******************************************************************************************************************************
int WSPRbeaconCreatePacket(WSPRbeaconContext *pctx,int packet_type)  //1-6.  1: U4B 1st msg,U4B 2: 2nd msg, 3: Zachtek 1st, 4: Zachtek 2nd 5:U4B telen 1, 6:U4B telen 2
{

   if (packet_type==1)   //U4B first msg
   {
	first_broadcast_of_the_day=0;

	pctx->_u8_txpower =13;     					          //hardcoded at 13dbM when doing u4b MSG 1
	if (gps_state==2) pctx->_u8_txpower =10;              //send a different power level if gps flaked in and out

				             if (pctx->_txSched.verbosity>=3){ printf("creating U4B packet 1\n");printf("location for Xmit: %s%c%c%c%c%c%c lat/lon: %lld %lld\n", _4_char_version_of_locator,grid5,grid6,grid7,grid8,grid9,grid10,pctx->_pTX->_p_oscillator->_pGPStime->_time_data._i64_lat_100k,pctx->_pTX->_p_oscillator->_pGPStime->_time_data._i64_lon_100k);}				
	wspr_encode(pctx->_pu8_callsign, _4_char_version_of_locator, pctx->_u8_txpower, pctx->_pu8_outbuf, pctx->_txSched.verbosity);   // look in utility.c for wspr_encode
   }
 if (packet_type==2)   // special encoding for 2nd packet of U4B protocol aka "standard" telemetry
   {
	if (pctx->_txSched.verbosity>=3) printf("creating U4B packet 2 \n");
	char CallsignU4B[7]; 
	char Grid_U4B[7]; 
	uint8_t  power_U4B;



/* inputs:  pctx->_pu8_locator (6 char grid)
			pctx->_txSched->temp_in_Celsius
			pctx->_txSched->id13
			pctx->_txSched->voltage
*/	
  	  // pick apart inputs
      // char grid5 = pctx->_pu8_locator[4];  values of grid 5 and 6 were already set previously when packet 1 was created
      //char grid6 = pctx->_pu8_locator[5];
      // convert inputs into components of a big number
        uint8_t grid5Val = grid5 - 'A';
        uint8_t grid6Val = grid6 - 'A';
		uint16_t altFracM =  round((double)altitude_snapshot/ 20);     

	 // convert inputs into a big number
        uint32_t val = 0;
        val *=   24; val += grid5Val;
        val *=   24; val += grid6Val;
        val *= 1068; val += altFracM;
		        // extract into altered dynamic base
        uint8_t id6Val = val % 26; val = val / 26;
        uint8_t id5Val = val % 26; val = val / 26;
        uint8_t id4Val = val % 26; val = val / 26;
        uint8_t id2Val = val % 36; val = val / 36;
        // convert to encoded CallsignU4B
        char id2 = EncodeBase36(id2Val);
        char id4 = 'A' + id4Val;
        char id5 = 'A' + id5Val;
        char id6 = 'A' + id6Val;
        CallsignU4B[0] =  pctx->_txSched.id13[0];   //string{ id13[0], id2, id13[1], id4, id5, id6 };
		CallsignU4B[1] =  id2;
		CallsignU4B[2] =  pctx->_txSched.id13[1];
		CallsignU4B[3] =  id4;
		CallsignU4B[4] =  id5;
		CallsignU4B[5] =  id6;
		CallsignU4B[6] =  0;

/* inputs:  pctx->_pu8_locator (6 char grid)
			pctx->_txSched->temp_in_Celsius
			pctx->_txSched->id13
			pctx->_txSched->voltage
*/	
/* outputs :	char CallsignU4B[6];     (callsign contains fixed id13, and encodes gridchars56 and altitude 
 				char Grid_U4B[7];        (grid and power contain voltage, knots  and temperature (and some bits)
				uint8_t  power_U4B;
				*/
        // parse input presentations
        double tempC   = pctx->_txSched.temp_in_Celsius;
        double voltage = pctx->_txSched.voltage;
       // map input presentations onto input radix (numbers within their stated range of possibilities)
        uint8_t tempCNum      = (uint8_t)(tempC - -50) % 90;
        uint8_t voltageNum    = ((int16_t)round(((voltage * 100) - 300) / 5) + 20) % 40;
 
		//uint8_t speedKnotsNum = pctx->_pTX->_p_oscillator->_pGPStime->_time_data.sat_count;   //encoding # of sattelites into knots
        uint8_t speedKnotsNum = pctx->_pTX->_p_oscillator->_pGPStime->_time_data.knots;   //Feb 2026 - going to use knots as intended
		uint8_t gpsValidNum=1; //may 2026 removed dead-reckoning, so GPS always valid when xmitting  OLD: //gpsValidNum=1; //removed may 2026 //changed sept 27 2024. because the traquito site won't show the 6 char grid if this bit is even momentarily off. Anyway, redundant cause sat count is sent as knots

		// shift inputs into a big number
        val = 0;
        val *= 90; val += tempCNum;
        val *= 40; val += voltageNum;
        val *= 42; val += speedKnotsNum;
        val *=  2; val += gpsValidNum;
        val *=  2; val += 1;          // standard telemetry (1 for the 2nd U4B packet, 0 for "Extended TELEN") - Thanks Kevin!
        // unshift big number into output radix values
        uint8_t powerVal = val % 19; val = val / 19;
        uint8_t g4Val    = val % 10; val = val / 10;
        uint8_t g3Val    = val % 10; val = val / 10;
        uint8_t g2Val    = val % 18; val = val / 18;
        uint8_t g1Val    = val % 18; val = val / 18;
        // map output radix to presentation
        char g1 = 'A' + g1Val;
        char g2 = 'A' + g2Val;
        char g3 = '0' + g3Val;
        char g4 = '0' + g4Val;
 	
		Grid_U4B[0] = g1; // = string{ g1, g2, g3, g4 };
		Grid_U4B[1] = g2;
		Grid_U4B[2] = g3;
		Grid_U4B[3] = g4;
		Grid_U4B[4] = 0;

	power_U4B=valid_dbm[powerVal];

	wspr_encode(CallsignU4B, Grid_U4B, power_U4B, pctx->_pu8_outbuf,pctx->_txSched.verbosity); 
   }
	
if (packet_type==3)   // WSPR type 1 message (for standalone beacon mode, or 1st part of Zachtek protocol)
   {
	uint8_t suffix_as_string[2];
	uint8_t  power_value=10;  //if just using standalone beacon,  power is reported as 10. If doing Zachtek, this gets overwritten below with rough altitude value

	if (pctx->_txSched.verbosity>=3) printf("creating WSPR type 1 [Zachtek packet 1]\n");
	
		if (pctx->_txSched.suffix==253)  //if standalone beacon mode (suffix was enterred as '-' (253)
		{
				strcpy(_callsign_for_TYPE1,pctx->_pu8_callsign);  
				strcat(_callsign_for_TYPE1,0); //add null terminate
	    }
		else //if doing Zachtek (as opposed to just standalone beacon) do all the stuff below to append suffix and encode power. my software does not allow Zachtek without suffix for now.
		{
			 power_value=10; //unless overwritten below when using a suffix and zachtek, hardcodes power at 10 for Bruce		 
			 strcpy(_callsign_for_TYPE1,pctx->_pu8_callsign);   //this gets called with or without suffix
				if (pctx->_txSched.suffix!=40)    //dont append suffix if its an 'X' (thats option to disable suffix). X=88. 88-48('0') = 40
				{
					strcat(_callsign_for_TYPE1,"/"); 
					suffix_as_string[0]=pctx->_txSched.suffix+48;
					suffix_as_string[1]=0;
					strcat(_callsign_for_TYPE1,suffix_as_string);  
				
			power_value=0;
			if (pctx->_pTX->_p_oscillator->_pGPStime->_altitude>900) power_value=3;
			if (pctx->_pTX->_p_oscillator->_pGPStime->_altitude>2100) power_value=7;
			if (pctx->_pTX->_p_oscillator->_pGPStime->_altitude>3000) power_value=10;
			if (pctx->_pTX->_p_oscillator->_pGPStime->_altitude>3900) power_value=13;
			if (pctx->_pTX->_p_oscillator->_pGPStime->_altitude>5100) power_value=17;
			if (pctx->_pTX->_p_oscillator->_pGPStime->_altitude>6000) power_value=20;
			if (pctx->_pTX->_p_oscillator->_pGPStime->_altitude>6900) power_value=23;
			if (pctx->_pTX->_p_oscillator->_pGPStime->_altitude>8100) power_value=27;
			if (pctx->_pTX->_p_oscillator->_pGPStime->_altitude>9000) power_value=30;
			if (pctx->_pTX->_p_oscillator->_pGPStime->_altitude>9900) power_value=33;
			if (pctx->_pTX->_p_oscillator->_pGPStime->_altitude>11100) power_value=37;
			if (pctx->_pTX->_p_oscillator->_pGPStime->_altitude>12000) power_value=40;
			if (pctx->_pTX->_p_oscillator->_pGPStime->_altitude>12900) power_value=43;
			if (pctx->_pTX->_p_oscillator->_pGPStime->_altitude>14100) power_value=47;
			if (pctx->_pTX->_p_oscillator->_pGPStime->_altitude>15000) power_value=50;
			if (pctx->_pTX->_p_oscillator->_pGPStime->_altitude>15900) power_value=53;
			if (pctx->_pTX->_p_oscillator->_pGPStime->_altitude>17100) power_value=57;
			if (pctx->_pTX->_p_oscillator->_pGPStime->_altitude>18000) power_value=60;
			float fine_altitude = pctx->_pTX->_p_oscillator->_pGPStime->_altitude - (power_value*300.0f);
			altitude_as_power_fine=0;
			if (fine_altitude>60) altitude_as_power_fine=3;
			if (fine_altitude>140) altitude_as_power_fine=7;
			if (fine_altitude>200) altitude_as_power_fine=10;
			if (fine_altitude>260) altitude_as_power_fine=13;
			if (fine_altitude>340) altitude_as_power_fine=17;
			if (fine_altitude>400) altitude_as_power_fine=20;
			if (fine_altitude>460) altitude_as_power_fine=23;
			if (fine_altitude>540) altitude_as_power_fine=27;
			if (fine_altitude>600) altitude_as_power_fine=30;
			if (fine_altitude>660) altitude_as_power_fine=33;
			if (fine_altitude>740) altitude_as_power_fine=37;
			if (fine_altitude>800) altitude_as_power_fine=40;
			if (fine_altitude>860) altitude_as_power_fine=43;
			if (fine_altitude>940) altitude_as_power_fine=47;
			if (fine_altitude>1000) altitude_as_power_fine=50;
			if (fine_altitude>1060) altitude_as_power_fine=53;
			if (fine_altitude>1140) altitude_as_power_fine=57;
			if (fine_altitude>1200) altitude_as_power_fine=60;
			if (pctx->_txSched.verbosity>=3) printf("Raw altitude: %0.3f rough: %d fine: %d\n",pctx->_pTX->_p_oscillator->_pGPStime->_altitude,power_value,altitude_as_power_fine);
				}
		}

	wspr_encode(_callsign_for_TYPE1, pctx->_pu8_locator, power_value, pctx->_pu8_outbuf,pctx->_txSched.verbosity);  
   }

if (packet_type==4)   //2nd Zachtek (WSPR type 3 message)
   {
	if (pctx->_txSched.verbosity>=3) printf("creating Zachtek packet 2 (WSPR type 3)\n");
	wspr_encode(add_brackets(_callsign_for_TYPE1), pctx->_pu8_locator, altitude_as_power_fine, pctx->_pu8_outbuf,pctx->_txSched.verbosity);  			
   }

if ((packet_type==5)||(packet_type==6)||(packet_type==7)) 	 //packet type 5,6,7 corresponds to DEXT slot 2,3,4
   {	
	int DEXT_slot=packet_type-3;							 //packet type 5,6,7 corresponds to DEXT slot 2,3,4
	if (pctx->_txSched.verbosity>=3) printf("creating DEXT packet 1\n");
	
	telem_add_values_to_Big64(DEXT_slot,pctx);   //cycles through value array and for non-zero ranges and packs  'em into Big64, addss slot number and special bit
	//telem_add_header( DEXT_slot, pctx);   //slot #  MERGED INTO PREVIOUS INSTRUCTION Feb '26 for Greneric ET
	telem_convert_Big64_to_GridLocPower(pctx); //does the unpacking of Big64 based on radix's of char destinations
	wspr_encode(pctx->telem_callsign, pctx->telem_4_char_loc, pctx->telem_power, pctx->_pu8_outbuf, pctx->_txSched.verbosity);   // look in WSPRutility.c for wspr_encode
   }
	return 0;
}
////////////////////////////////////////////////////////////////////
//******************************************************************************************************************************
/// @brief Sends a prepared WSPR packet using TxChannel.
/// @param pctx Context.
/// @return 0, if OK.
//******************************************************************************************************************************
int WSPRbeaconSendPacket(const WSPRbeaconContext *pctx)
{
    TxChannelClear(pctx->_pTX); 
    memcpy(pctx->_pTX->_pbyte_buffer, pctx->_pu8_outbuf, WSPR_SYMBOL_COUNT);  //162
    pctx->_pTX->_ix_input = WSPR_SYMBOL_COUNT;  //set count of bytes to send
    return 0;
}

///////////////////////////////////////////////////////////
/// @brief Dumps the beacon context to stdio.
/// @param pctx Ptr to Context.
void misc_dump(const WSPRbeaconContext *pctx)  //called ~ every 5 secs from main.c if option set to 4  
{
    //const uint64_t u64tmnow = GetUptime64();
    //StampPrintf("__________________");
   // GPStimeContext *pGPS = pctx->_pTX->_p_oscillator->_pGPStime;
	printf("LED Mode: %d\n",pctx->_txSched.led_mode);
	
	//printf("\n%s\n",global_msg);//
	//StampPrintf("Grid: %s",(char *)WSPRbeaconGetLastQTHLocator(pctx));
	printf("lat: %lli\n",pctx->_pTX->_p_oscillator->_pGPStime->_time_data._i64_lat_100k);
	printf("lon: %lli\n",pctx->_pTX->_p_oscillator->_pGPStime->_time_data._i64_lon_100k);
	
	printf("knots: %d \n",pctx->_pTX->_p_oscillator->_pGPStime->_time_data.knots);
	
	//StampPrintf("altitude: %f",pctx->_pTX->_p_oscillator->_pGPStime->_altitude);	   
	//StampPrintf("current minute: %i",current_minute);	   
}

void WSPRbeaconDumpContext(const WSPRbeaconContext *pctx)  //called ~ every 20 secs from main.c
{
    const uint64_t u64tmnow = GetUptime64();
    StampPrintf("__________________");
    GPStimeContext *pGPS = pctx->_pTX->_p_oscillator->_pGPStime;
	StampPrintf("LED Mode: %d",pctx->_txSched.led_mode);
	//StampPrintf("Grid: %s",(char *)WSPRbeaconGetLastQTHLocator(pctx));
	StampPrintf("lat: %lli",pctx->_pTX->_p_oscillator->_pGPStime->_time_data._i64_lat_100k);
	StampPrintf("lon: %lli",pctx->_pTX->_p_oscillator->_pGPStime->_time_data._i64_lon_100k);
	StampPrintf("altitude: %f",pctx->_pTX->_p_oscillator->_pGPStime->_altitude);	   
	StampPrintf("current minute: %i",current_minute);	   
}
///////////////////////////////////////////////////////////
/// @brief Extracts maidenhead type QTH locator (such as KO85) using GPS coords.
/// @param pctx Ptr to WSPR beacon context.
/// @return ptr to string of QTH locator (static duration object inside get_mh).
/// @remark It uses third-party project https://github.com/sp6q/maidenhead .
char *WSPRbeaconGetLastQTHLocator(WSPRbeaconContext *pctx)                   //called every second or so
{
    char ten_char_grid[11];   //10 characters plus the terminator
    double lat = 1e-7 * (double)pctx->_pTX->_p_oscillator->_pGPStime->_time_data._i64_lat_100k;  //Roman's original code used 1e-5 instead (bug)
    double lon = 1e-7 * (double)pctx->_pTX->_p_oscillator->_pGPStime->_time_data._i64_lon_100k;  //Roman's original code used 1e-5 instead (bug)
/*    lon+=(double)0.3 + (0.03*(double)pctx->_txSched.minutes_since_boot);
	lon+=(double)1.2;
	lon+=(double)0.01*(double)pctx->_txSched.minutes_since_boot;  //DEBUGGING to simulate motion     */

	snprintf(ten_char_grid,sizeof ten_char_grid,"%s",get_mh(lat, lon, 10));
	grid7=ten_char_grid[6];
	grid8=ten_char_grid[7];
	grid9=ten_char_grid[8];
	grid10=ten_char_grid[9];
//	printf("chars 6 through 10: %d %d %d %d\n",pctx->grid7,pctx->grid8,pctx->grid9,pctx->grid10);
	return get_mh(lat, lon, 6);
}

/// One line on what the scheduler is doing, for the USB console. Idea from
/// EngineerGuy314/JAWBONE pull request 17 (The-Bootloader), extended to this fork's states.
void WSPRbeaconGetTxStatus(const WSPRbeaconContext *pctx, char *buf, size_t size)
{
	const GPStimeData *t = &pctx->_pTX->_p_oscillator->_pGPStime->_time_data;
	absolute_time_t now = get_absolute_time();
	int searching_s = (int)(absolute_time_diff_us(start_time_of_GPS_search, now) / 1000000);
	const char *note = last_window_fenced ? "; last window skipped, no-transmit region" : "";
	int digit = -1;
	int wait_s;

	switch (SEQ)
	{
	case 10:
	case 20:
		snprintf(buf, size, "GPS on %d s, no data from it yet%s", searching_s, note);
		return;
	case 30:
	case 35:
	case 40:
	case 50:
		if (!t->_u8_is_solution_active)
		{
			snprintf(buf, size, "GPS searching %d s, %d sats%s", searching_s, t->sat_count, note);
			return;
		}
		wait_s = slot_seconds_until(schedule, t->_u8_last_digit_minutes - '0', t->_seconds, &digit);
		if (wait_s < 0)
			snprintf(buf, size, "GPS fix, %d sats, no slot in the schedule", t->sat_count);
		else
			snprintf(buf, size, "GPS fix, %d sats, slot in %d s%s", t->sat_count, wait_s, note);
		return;
	case 55:
	{
		int64_t us = absolute_time_diff_us(now, slot_due);
		snprintf(buf, size, "GPS off to save power, slot in %d s", (int)((us > 0 ? us : 0) / 1000000));
		return;
	}
	default:   //60 to 90: sending a window's packets
		snprintf(buf, size, "transmitting, symbol %d of 162, %d s into the packet", (int)pctx->_pTX->_ix_output,
				 (int)(absolute_time_diff_us(start_time, now) / 1000000));
		return;
	}
}

uint8_t WSPRbeaconIsGPSsolutionActive(const WSPRbeaconContext *pctx)
{

    return YES == pctx->_pTX->_p_oscillator->_pGPStime->_time_data._u8_is_solution_active;
}
///////////////////////////////////////////////////////////
          // used for Zachtek style
char* add_brackets(const char * call)   //adds <> around the callsign. this is what triggers a type 3 message. 
{
	static char temp_holder[20];
	temp_holder[0]=0;
	char first_brack[2]= "<";
	char second_brack[2]= ">";
    strcat(temp_holder, first_brack);  
    strcat(temp_holder, call);         
    strcat(temp_holder, second_brack);
	return temp_holder;
}	
char EncodeBase36(uint8_t val)
    {
        char retVal;

        if (val < 10)
        {
            retVal = '0' + val;
        }
        else
        {
            retVal = 'A' + (val - 10);
        }

        return retVal;
    }


