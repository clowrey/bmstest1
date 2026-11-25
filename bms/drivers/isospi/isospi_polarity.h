#pragma once

#include <stdint.h>

// ISOSPI_INVERT=1 (CMake option ISOSPI_INVERT) is for a pack whose isoSPI pair
// reaches the board the other way round, where the wires can't be swapped (a
// keyed harness connector). The BMS and the supervisor must be built alike: a
// supervisor that disagrees never sees a valid scan, and keeps blocking.
//
// Sending: the driver's data input is inverted (isospi_master.pio), which
// flips every pulse.
// Receiving: see below.
#ifndef ISOSPI_INVERT
#define ISOSPI_INVERT 0
#endif

// Each received sample is two bits, one per comparator (high and low pulse).
// On an inverted pair they arrive swapped; put them back, so the decoders see
// the usual symbols. Works on any even number of bits.
static inline uint32_t isospi_rx_polarity(uint32_t samples) {
#if ISOSPI_INVERT
    return ((samples & 0xAAAAAAAAu) >> 1) | ((samples & 0x55555555u) << 1);
#else
    return samples;
#endif
}
