# HP302

Firmware for an ESP32 (esp-wrover-kit) that drives a HP 63/302/123/803 black
inkjet printer cartridge directly, controlled over Bluetooth Low Energy (BLE).

Based on [printercart_simple by Jeroen Domburg](https://spritesmods.com/?art=magicbrush).

## Overview

The firmware talks to the printer cartridge over a parallel I2S interface and
fires ink drops according to a nozzle bitmask. Only the black cartridge is
supported, and only one of its two nozzle rows (168 nozzles) is used.

Instead of generating patterns from an image on the device, a BLE central
(e.g. a phone or PC app) connects to the ESP32 and writes a 21-byte bitmask
(one bit per nozzle) into a BLE characteristic. While printing is active,
that pattern is fired continuously, row after row, as the cartridge is moved
across the page.

A built-in **demo mode** is also available: instead of using the BLE-provided
pattern, it fires a fixed, regular test pattern (every 14th nozzle, e.g.
1, 15, 29, ...) that slowly shifts over time so every nozzle gets exercised.
This is controlled by the `demo_mode` variable in `src/main.c` (default
on/off is set via `DEMO_MODE_DEFAULT`), useful for testing the cartridge and
wiring without a BLE central.

### BLE service

- **Button 1 state** (start button): read + notify, 1 byte
- **Button 2 state** (stop button): read + notify, 1 byte
- **Nozzle data**: read + write, 21 bytes — one bit per nozzle (LSB first),
  byte `i` bit `j` = nozzle `i*8+j` counted from the top of the row. A set
  bit fires that nozzle.

## Hardware controls

### Buttons

| Button | GPIO | Function |
|---|---|---|
| Start | GPIO34 | Starts printing (active low; needs an external pull-up, as GPIO34 has none internally) |
| Stop | GPIO35 | Stops printing (active low; needs an external pull-up, as GPIO35 has none internally) |

Button presses are debounced in software and their state is also published
over BLE (button characteristics). As a safety measure, printing is
automatically stopped if the BLE central disconnects while printing is
active.

### Status LEDs (active high)

| LED | GPIO | Function |
|---|---|---|
| Print status | GPIO23 | On while printing is active |
| BLE status | GPIO25 | Blinking (~1 Hz) while advertising, solid on while a central is connected |
| Error | GPIO26 | On if BLE initialization failed or the BLE stack reports an error |

## Building

This is a [PlatformIO](https://platformio.org/) project targeting the
`esp-wrover-kit` board with the ESP-IDF framework (see `platformio.ini`).

```
pio run
pio run -t upload
```

## Source layout

- `src/main.c` — application entry point, GPIO/button/LED handling, print task
- `src/ble_print.c` / `.h` — NimBLE GATT server exposing buttons and nozzle data
- `src/printcart_genwaveform.c` / `.h` — builds the nozzle firing waveform
- `src/printcart_buffer_filler.c` / `.h` — feeds waveform data to the I2S DMA buffer
- `src/printcart_i2s.c` / `.h` — parallel I2S driver for the cartridge interface
