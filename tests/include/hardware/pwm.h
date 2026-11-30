#pragma once

// Host stand-in for the Pico SDK's PWM functions used by the contactor driver.
// The slice of a GPIO is (gpio / 2) % 12 on the RP2350, as on the chip.

#include <stdint.h>

static inline unsigned int pwm_gpio_to_slice_num(unsigned int gpio) {
    return (gpio >> 1u) % 12u;
}

static inline void pwm_advance_count(unsigned int slice_num) {
    (void)slice_num;
}
