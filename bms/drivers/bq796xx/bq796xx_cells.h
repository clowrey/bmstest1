#pragma once

// How a BQ796xx chain's readings map onto the BMS's channels, cells and
// thermistors. No hardware in here.
//
// The cell map (shared/cell_map.h) has 15 channels per module slot, which is
// what the Tesla BMBs have. A BQ79616 has 16 inputs. The packs seen so far
// never use the sixteenth, so input n (1-15) of the device at chain position m
// is channel m * 15 + (n - 1), and input 16 has no channel: the driver only
// checks that it reads as empty. A pack that uses all sixteen needs the map
// widened (and with it the supervisor protocol and the HMI arrays).
//
// Chain position 0 is the device the board talks to first: the one that gets
// BQ796XX_FIRST_ADDRESS.

#include "bq796xx_regs.h"
#include "shared/cell_map.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#define BQ796XX_MAPPED_INPUTS CELL_MAP_CELLS_PER_MODULE
_Static_assert(BQ796XX_MAPPED_INPUTS == BQ796XX_CELLS_PER_DEVICE - 1, "one input per device is left unmapped");

// An input without a cell doesn't read as a clean zero on these chips: unused
// inputs float to anything from a few mV negative to about half a volt either
// way. A real cell is far above this, a dead one still has to be in the map.
#define BQ796XX_ABSENT_INPUT_MAX_mV 1000

// Whether an input reads like a cell (or anything else that shouldn't be on an
// empty one), either way round; an input the ADC hasn't read counts as nothing
static inline bool bq796xx_input_has_voltage(int16_t mV) {
    return mV != CELL_MV_NOT_READ && (mV > BQ796XX_ABSENT_INPUT_MAX_mV || mV < -BQ796XX_ABSENT_INPUT_MAX_mV);
}

// Channel of a device input (1-16), or -1 for the unmapped sixteenth
static inline int bq796xx_physical_index(int position, int input) {
    if(input < 1 || input > BQ796XX_MAPPED_INPUTS) {
        return -1;
    }
    return position * CELL_MAP_CELLS_PER_MODULE + (input - 1);
}

// A cell voltage register (190.73uV per count, two's complement) in mV.
// CELL_MV_NOT_READ if the ADC hasn't produced a value.
static inline int16_t bq796xx_vcell_to_mV(int16_t raw) {
    if(raw == BQ796XX_ADC_NOT_READ) {
        return CELL_MV_NOT_READ;
    }
    int32_t uV = (int32_t)raw * 19073 / 100;
    int32_t mV = (uV + (uV >= 0 ? 500 : -500)) / 1000;
    return (int16_t)mV;
}

// Die temperature register (0.025C per count) in tenths of a degree
static inline int16_t bq796xx_dietemp_to_dC(int16_t raw) {
    return (int16_t)(raw / 4);
}

// Thermistors: an NTC from the GPIO to ground with a pull-up to TSREF, so
// GPIO / TSREF = R / (R + pull-up) whatever TSREF is. The part on the Tesla
// boards hasn't been identified; these describe a common 10k one and match
// what a pack at room temperature reads.
#ifndef BQ796XX_NTC_R25_OHM
#define BQ796XX_NTC_R25_OHM 10000.0f
#endif
#ifndef BQ796XX_NTC_BETA
#define BQ796XX_NTC_BETA 3435.0f
#endif
#ifndef BQ796XX_NTC_PULLUP_OHM
#define BQ796XX_NTC_PULLUP_OHM 10000.0f
#endif

// A divider this close to either rail is an open or shorted thermistor (with
// these values, beyond about -40C and 125C)
#define BQ796XX_NTC_RATIO_MIN 0.03f
#define BQ796XX_NTC_RATIO_MAX 0.97f

// The raw GPIO and TSREF registers (they use different scales) as the
// divider ratio; negative if either hasn't been read
static inline float bq796xx_ntc_ratio(int16_t gpio_raw, int16_t tsref_raw) {
    if(gpio_raw == BQ796XX_ADC_NOT_READ || tsref_raw == BQ796XX_ADC_NOT_READ || tsref_raw <= 0) {
        return -1.0f;
    }
    return ((float)gpio_raw * BQ796XX_GPIO_UV_PER_LSB) / ((float)tsref_raw * BQ796XX_TSREF_UV_PER_LSB);
}

static inline bool bq796xx_ntc_ratio_valid(float ratio) {
    return ratio >= BQ796XX_NTC_RATIO_MIN && ratio <= BQ796XX_NTC_RATIO_MAX;
}

// Temperature in tenths of a degree for a valid ratio
static inline int16_t bq796xx_ntc_ratio_to_dC(float ratio) {
    float ohms = BQ796XX_NTC_PULLUP_OHM * ratio / (1.0f - ratio);
    float kelvin = 1.0f / (1.0f / 298.15f + logf(ohms / BQ796XX_NTC_R25_OHM) / BQ796XX_NTC_BETA);
    return (int16_t)lroundf((kelvin - 273.15f) * 10.0f);
}

// Index of the thermistor on GPIO gpio (1-8) of the device at position, among
// the ones the profile lists (bit n-1 of presence[position] is GPIO n), in
// chain order; -1 if the profile doesn't list it
static inline int bq796xx_thermistor_index(const uint8_t *presence, int position, int gpio) {
    if(((presence[position] >> (gpio - 1)) & 1) == 0) {
        return -1;
    }
    int index = __builtin_popcount(presence[position] & ((1u << (gpio - 1)) - 1));
    for(int p = 0; p < position; p++) {
        index += __builtin_popcount(presence[p]);
    }
    return index;
}
