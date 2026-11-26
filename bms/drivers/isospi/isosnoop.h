#pragma once

#include <stddef.h>
#include <stdint.h>

void isosnoop_flush();
void isosnoop_setup(unsigned int rx_pin_base, unsigned int sampling_pin, unsigned int timer_disable_pin);
void isosnoop_print_buffer();
// Copy out what has been received since the last read or flush (two symbols
// per byte, first in the high nibble); returns the number of bytes
size_t isosnoop_read(uint8_t *out, size_t max_len);
