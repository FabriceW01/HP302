/*
These are routines that manage the waveforms for firing all the nozzles of the cartridge once,
to essentially fire a 'row' of ink drops. You use this by allocating an uint8_t-sized buffer of
PRINTCART_NOZDATA_SZ to contain the nozzle data. Clear it by setting all elements to 0, then
use printcart_fire_nozzle_black to enable firing a nozzle.
Finally, feed the nozzle data to printcart_generate_waveform to generate the actual waveform that
needs to be sent to the cartridge.

This version only supports the black (HP63/302/123/803) cartridge and only uses one of its
two nozzle rows.
*/

#pragma once

#include <stdint.h>

//Size of the nozzle data, in bytes
#define PRINTCART_NOZDATA_SZ (14*3)

//Amount of nozzle positions in the single row we use. Note that the 2 first and 2 last
//nozzles of the row are not physically connected.
#define PRINTCART_BLACK_ROW_NOZZLES 168

/*
In the nozzle data array `l`, this function sets the enable bit for the `p`'th nozzle
(0..PRINTCART_BLACK_ROW_NOZZLES-1) from the top of the single row of inkjet nozzles we use.
*/
void printcart_fire_nozzle_black(uint8_t *l, int p);


/*
Use the nozzle data in `nozdata` combined with the waveform template `tp` which has a length of `l` 16-bit
elements, generate the waveform to send to the printer cartridge and put it in the buffer `w`. Returns the
amount of elements used in buffer `w`. This return value will always be the same given a certain template;
make sure `w` is sized accordingly.

Note that in the ESP32 implementation, this writes w in a fashion usable for sending through the parallel
I2S peripheral; if you use this on another controller, you may need to change the C code (specifically
the write_signals function).
*/
int printcart_generate_waveform(uint16_t *w, const uint16_t *tp, const uint8_t *nozdata, int l);
