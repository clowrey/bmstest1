#include "pcs.h"

#include "config/pins.h"

#include "hardware/structs/sio.h"
#include "pico/platform.h"

// The IPC CAN is logic level: the PCS's CAN controller sends on J6 pin 6 and
// listens on pin 5, and it must hear the whole bus there, its own bits
// included (without that it goes bus-off every 2.9 ms). The stock HV
// controller closes that loop; the rev1 board doesn't, so core 1 does: pin 5
// = pin 6 AND can2040's TX (on GPIO32, test point TP23), over and over. can2040
// reads pin 5 as its RX, so it hears the bus as the PCS does.
//
// Everything here runs from RAM and touches nothing but SIO, so flash writes
// on core 0 don't need core 1 stopped (PICO_FLASH_ASSUME_CORE1_SAFE with
// BMS_PCS): the loop keeps going through them. About 50 ns a pass against
// 2 us bits.

volatile bool pcs_merge_on;

void __not_in_flash_func(pcs_merge_core1)(void) {
    const uint32_t from_pcs = 1u << (PIN_PCS_IPC_FROM_PCS - 32);
    const uint32_t ours = 1u << (PIN_PCS_CAN_TX_INTERNAL - 32);
    const uint32_t to_pcs = 1u << (PIN_PCS_IPC_TO_PCS - 32);
    bool driving = false;
    while(true) {
        if(pcs_merge_on) {
            uint32_t in = sio_hw->gpio_hi_in;
            if((in & from_pcs) && (in & ours)) {
                sio_hw->gpio_hi_set = to_pcs;
            } else {
                sio_hw->gpio_hi_clr = to_pcs;
            }
            if(!driving) {
                sio_hw->gpio_hi_oe_set = to_pcs;
                driving = true;
            }
        } else if(driving) {
            sio_hw->gpio_hi_oe_clr = to_pcs;
            driving = false;
        }
    }
}
