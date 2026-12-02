#pragma once

#include <stddef.h>
#include <stdint.h>

void isosnoop_flush();
void isosnoop_setup(unsigned int rx_pin_base, unsigned int sampling_pin, unsigned int timer_disable_pin);
void isosnoop_print_buffer();
// Copy out what has been received since the last read or flush (two symbols
// per byte, first in the high nibble); returns the number of bytes
size_t isosnoop_read(uint8_t *out, size_t max_len);
// Whether the snooper has stalled on a full RX FIFO since the last call (the
// DMA fell behind, so pulses on the line went unseen). Clears the flag.
#include <stdbool.h>
bool isosnoop_rx_stalled(void);
// Stop the sampler so another program can use its state machine, and put it
// back (see isosnoop.c)
void isosnoop_pause(void);
void isosnoop_resume(void);
// Copy out what has been received since the last flush, without consuming it
// (for a diagnostic dump); returns the number of bytes
size_t isosnoop_copy_since_flush(uint8_t *out, size_t max_len);
// Keep a couple of bytes behind the DMA's head while it is moving (see
// isosnoop_read); on by default, `bq cfg lag 0` to compare
extern bool isosnoop_lag;
// Bytes that changed after they were read (read before the DMA wrote them)
uint32_t isosnoop_stale_reads(void);
