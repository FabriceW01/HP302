/*
BLE GATT server for the printer.

Exposes one service with three characteristics:
 - Button 1 (start) state: read + notify, 1 byte (0=released, 1=pressed)
 - Button 2 (stop) state:  read + notify, 1 byte (0=released, 1=pressed)
 - Nozzle data: read + write, BLE_PRINT_NOZZLE_DATA_LEN bytes. One bit per nozzle
   of the single black-cartridge nozzle row: byte i, bit j (LSB first) = nozzle i*8+j,
   counted from the top of the row. A set bit means "fire this nozzle".
*/

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"
#include "printcart_genwaveform.h"

//One row of nozzles, one bit per nozzle (168/8 = 21 bytes)
#define BLE_PRINT_NOZZLE_DATA_LEN (PRINTCART_BLACK_ROW_NOZZLES/8)

//Initialize NVS, the BT controller and the NimBLE host, register the GATT
//service and start advertising.
esp_err_t ble_print_init(void);

//True while a central is connected.
bool ble_print_is_connected(void);

//True if the BLE stack hit an error (host reset, advertising failure...).
bool ble_print_has_error(void);

//Update the state of button `btn` (0 or 1). Sends a notification to a
//subscribed central if the state changed.
void ble_print_set_button_state(int btn, bool pressed);

//Copy the most recently written nozzle data into buf (BLE_PRINT_NOZZLE_DATA_LEN bytes).
void ble_print_get_nozzle_data(uint8_t *buf);
