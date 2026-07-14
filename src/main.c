//Driver for HP 63/302/123/803 black printer cartridges, controlled over BLE.
//Based on https://spritesmods.com/?art=magicbrush (printercart_simple by Jeroen Domburg).
//
//Only the black cartridge is supported and only one of its two nozzle rows is used.
//The nozzle pattern is not taken from an image anymore; instead a BLE central writes
//a bitmask (one bit per nozzle, 21 bytes) into the nozzle characteristic. While
//printing is active, that pattern is fired continuously, row after row.
//
//A built-in demo mode is available (see DEMO_MODE_DEFAULT below). When enabled,
//the BLE nozzle pattern is ignored and a fixed, regular test pattern is fired
//instead: only every DEMO_NOZZLE_SPACING'th nozzle is active (e.g. nozzles
//1, 15, 29, ... when counting from 1). The pattern offset slowly shifts so that
//every nozzle of the row gets exercised over time.
//
//Controls:
// - Button on GPIO34 (active low, external pull-up needed): start printing
// - Button on GPIO35 (active low, external pull-up needed): stop printing
//Status LEDs (active high):
// - GPIO23: print status (on while printing)
// - GPIO25: BLE status (blinking=advertising, on=central connected)
// - GPIO26: error

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include <driver/gpio.h>
#include <string.h>
#include <stdio.h>
#include "printcart_buffer_filler.h"
#include "printcart_genwaveform.h"
#include "printcart_i2s.h"
#include "ble_print.h"

//GPIO numbers for the lines that are connected (via level converters) to the printer cartridge.
#define PIN_NUM_CART_D2 12
#define PIN_NUM_CART_D1 27
#define PIN_NUM_CART_D3 13
#define PIN_NUM_CART_CSYNC 14
#define PIN_NUM_CART_S2 32
#define PIN_NUM_CART_S4 2
#define PIN_NUM_CART_S1 4
#define PIN_NUM_CART_S5 5
#define PIN_NUM_CART_DCLK 18
#define PIN_NUM_CART_S3 19
#define PIN_NUM_CART_F3 15
#define PIN_NUM_CART_F5 21

//Buttons. Note: GPIO34/35 are input-only and have no internal pull-ups, so external
//pull-up resistors are required. The buttons pull the GPIO low when pressed.
#define PIN_NUM_BTN_START 34
#define PIN_NUM_BTN_STOP 35

//Status LEDs, active high.
#define PIN_NUM_LED_PRINT 23
#define PIN_NUM_LED_BLE 25
#define PIN_NUM_LED_ERROR 26

#define WAVEFORM_DMALEN 1500

//Demo mode configuration.
// - DEMO_MODE_DEFAULT: initial value of the demo_mode flag. Set to true to fire
//   the built-in demo pattern instead of the BLE-provided nozzle data, false to
//   use the normal BLE-controlled printing.
// - DEMO_NOZZLE_SPACING: only every N'th nozzle is fired at once (14 -> 1, 15, 29, ...).
// - DEMO_ROWS_PER_STEP: after this many rows the pattern offset advances by one,
//   so that over time every nozzle of the row gets fired. Larger = slower shift.
#define DEMO_MODE_DEFAULT   true
#define DEMO_NOZZLE_SPACING 14
#define DEMO_ROWS_PER_STEP  50

//Queue for nozzle data
static QueueHandle_t nozdata_queue;

//Set by the control task, read by the print task.
static volatile bool print_active = false;
static volatile bool init_error = false;

//When true, the print task fires the built-in demo pattern instead of the BLE
//nozzle data. Can be toggled at runtime to activate/deactivate the demo code.
static volatile bool demo_mode = DEMO_MODE_DEFAULT;

static void printcart_init(void) {
	//Create nozzle data queue
	nozdata_queue=xQueueCreate(1, PRINTCART_NOZDATA_SZ);
	//Initialize I2S parallel device. Use the function to generate waveform data from nozzle data as the callback
	//function.
	i2s_parallel_config_t i2scfg={
		.gpio_bus={
			PIN_NUM_CART_D1, //0
			PIN_NUM_CART_D2, //1
			PIN_NUM_CART_D3, //2
			PIN_NUM_CART_CSYNC, //3
			PIN_NUM_CART_S2, //4
			PIN_NUM_CART_S4, //5
			PIN_NUM_CART_S1, //6
			PIN_NUM_CART_S5, //7
			PIN_NUM_CART_DCLK, //8
			PIN_NUM_CART_S3, //9
			PIN_NUM_CART_F3, //10
			PIN_NUM_CART_F5, //11
			-1, -1, -1, -1 //12-15 - unused
		},
		.bits=I2S_PARALLEL_BITS_16,
		.clkspeed_hz=3333333, //3.3MHz
		.bufsz=WAVEFORM_DMALEN*sizeof(uint16_t),
		.refill_cb=printcart_buffer_filler_fn,
		.refill_cb_arg=nozdata_queue
	};
	i2s_parallel_setup(&I2S1, &i2scfg);
	i2s_parallel_start(&I2S1);
	printcart_select_waveform(PRINTCART_WAVEFORM_BLACK_B);
	printf("Printcart driver inited\n");
}

//Build one row of nozzle data from the bitmask last written over BLE and queue it
//for the I2S interrupt. Blocks until the interrupt has consumed the previous row,
//so this paces the print task to the actual row rate.
static void send_ble_row(void) {
	uint8_t mask[BLE_PRINT_NOZZLE_DATA_LEN];
	uint8_t nozdata[PRINTCART_NOZDATA_SZ];
	ble_print_get_nozzle_data(mask);
	memset(nozdata, 0, PRINTCART_NOZDATA_SZ);
	for (int y=0; y<PRINTCART_BLACK_ROW_NOZZLES; y++) {
		if (mask[y/8]&(1<<(y%8))) {
			printcart_fire_nozzle_black(nozdata, y);
		}
	}
	xQueueSend(nozdata_queue, nozdata, portMAX_DELAY);
}

//Build one row of the built-in demo pattern and queue it for the I2S interrupt.
//Fires only every DEMO_NOZZLE_SPACING'th nozzle (e.g. 1, 15, 29, ... counting
//from 1). The starting offset advances by one every DEMO_ROWS_PER_STEP rows so
//that, over time, every nozzle of the row is exercised. Like send_ble_row(),
//this blocks on the queue and so paces the print task to the row rate.
static void send_demo_row(void) {
	static int offset=0;   //current start nozzle of the pattern (0..DEMO_NOZZLE_SPACING-1)
	static int row_ct=0;   //rows fired since the last offset step
	uint8_t nozdata[PRINTCART_NOZDATA_SZ];
	memset(nozdata, 0, PRINTCART_NOZDATA_SZ);
	for (int y=offset; y<PRINTCART_BLACK_ROW_NOZZLES; y+=DEMO_NOZZLE_SPACING) {
		printcart_fire_nozzle_black(nozdata, y);
	}
	//Advance the pattern so all nozzles get fired over time.
	row_ct++;
	if (row_ct>=DEMO_ROWS_PER_STEP) {
		row_ct=0;
		offset=(offset+1)%DEMO_NOZZLE_SPACING;
	}
	xQueueSend(nozdata_queue, nozdata, portMAX_DELAY);
}

static void gpio_init(void) {
	gpio_config_t btn_conf={
		.mode=GPIO_MODE_INPUT,
		.pin_bit_mask=(1ULL<<PIN_NUM_BTN_START)|(1ULL<<PIN_NUM_BTN_STOP),
		//GPIO34/35 have no internal pull-ups; external ones are required.
	};
	gpio_config(&btn_conf);

	gpio_config_t led_conf={
		.mode=GPIO_MODE_OUTPUT,
		.pin_bit_mask=(1ULL<<PIN_NUM_LED_PRINT)|(1ULL<<PIN_NUM_LED_BLE)|(1ULL<<PIN_NUM_LED_ERROR),
	};
	gpio_config(&led_conf);
	gpio_set_level(PIN_NUM_LED_PRINT, 0);
	gpio_set_level(PIN_NUM_LED_BLE, 0);
	gpio_set_level(PIN_NUM_LED_ERROR, 0);
}

//Buttons are active low.
static bool button_pressed(int pin) {
	return !gpio_get_level(pin);
}

//The print task feeds nozzle rows to the I2S driver whenever printing is active.
//Runs on core 1; the printcart interrupt runs on core 0.
static void print_task(void *arg) {
	while(1) {
		if (print_active) {
			if (demo_mode) {
				send_demo_row();
			} else {
				send_ble_row();
			}
		} else {
			vTaskDelay(pdMS_TO_TICKS(10));
		}
	}
}

//Polls the buttons (with a small debounce), controls printing and drives the
//status LEDs. Button states are also published over BLE.
static void ctrl_task(void *arg) {
	const int debounce_polls=3; //3 polls x 10ms
	int stable_ct[2]={0,0};
	bool debounced[2]={false,false};
	int blink_ct=0;
	bool blink_on=false;

	while(1) {
		bool raw[2]={button_pressed(PIN_NUM_BTN_START), button_pressed(PIN_NUM_BTN_STOP)};
		for (int i=0; i<2; i++) {
			if (raw[i]!=debounced[i]) {
				stable_ct[i]++;
				if (stable_ct[i]>=debounce_polls) {
					debounced[i]=raw[i];
					stable_ct[i]=0;
					ble_print_set_button_state(i, debounced[i]);
					if (i==0 && debounced[0]) {
						print_active=true;
						printf("Print started\n");
					}
					if (i==1 && debounced[1]) {
						print_active=false;
						printf("Print stopped\n");
					}
				}
			} else {
				stable_ct[i]=0;
			}
		}

		//Safety: stop printing when the central disconnects.
		if (print_active && !ble_print_is_connected()) {
			print_active=false;
			printf("Central disconnected, print stopped\n");
		}

		//Print status LED
		gpio_set_level(PIN_NUM_LED_PRINT, print_active);

		//BLE status LED: solid when connected, ~1Hz blink while advertising.
		if (ble_print_is_connected()) {
			gpio_set_level(PIN_NUM_LED_BLE, 1);
		} else {
			blink_ct++;
			if (blink_ct>=50) { //50 x 10ms = 500ms
				blink_ct=0;
				blink_on=!blink_on;
			}
			gpio_set_level(PIN_NUM_LED_BLE, blink_on);
		}

		//Error LED
		gpio_set_level(PIN_NUM_LED_ERROR, init_error || ble_print_has_error());

		vTaskDelay(pdMS_TO_TICKS(10));
	}
}

void app_main(void) {
	//Initialize buttons and LEDs
	gpio_init();
	//Initialize printer cartridge driver and install the interrupt for it.
	printcart_init();
	//Initialize the BLE server.
	if (ble_print_init()!=ESP_OK) {
		printf("BLE init failed!\n");
		init_error=true;
	}
	//As the printcart interrupt is on core 0, better use core 1 for the print task.
	xTaskCreatePinnedToCore(print_task, "print", 1024*4, NULL, 7, NULL, 1);
	xTaskCreate(ctrl_task, "ctrl", 1024*4, NULL, 5, NULL);
}
