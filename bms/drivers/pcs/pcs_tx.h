#pragma once

// What we send the Tesla PCS on its IPC CAN, in place of the HV controller:
// its control frame (0x22A) and the contactor, BMS and vehicle
// frames it expects alongside, on a 10 ms schedule. No hardware here, so the
// host tests can check every byte.

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    PCS_MODE_OFF,       // nothing sent
    PCS_MODE_STANDBY,   // the frames, contactors open, the PCS told to shut down
    PCS_MODE_PRECHARGE, // contactors closing, the PCS told to raise the HV bus to the target
    PCS_MODE_SUPPORT,   // contactors closed, the DC-DC supplying the 12 V side
} pcs_mode_t;

typedef struct {
    uint16_t id;
    uint8_t len;
    uint8_t data[8];
} pcs_frame_t;

// The PCS's 0x22A requests
#define PCS_REQUEST_SHUTDOWN 0
#define PCS_REQUEST_SUPPORT 1
#define PCS_REQUEST_PRECHARGE 2
#define PCS_REQUEST_DISCHARGE 3

// The most frames one 10 ms slot sends: the CAN's transmit queue holds four,
// and four take about 1 ms of the slot
#define PCS_TX_MAX_PER_SLOT 4

// The frames due in 10 ms slot `slot` (counting from 0, one per 10 ms):
// 0x22A and 0x3B2 every slot, 0x545 every fifth, and each 100 ms frame in a
// slot of its own. `target_V` is the HV bus voltage asked for (the pack's);
// `measured_V` the PCS's own HV reading, which it expects echoed. Returns the
// number of frames written to `out`.
int pcs_tx_slot(uint32_t slot, pcs_mode_t mode, float target_V, float measured_V,
                pcs_frame_t out[PCS_TX_MAX_PER_SLOT]);

// Ask the PCS to clear its faults (in 0x2B2) while set
void pcs_tx_set_clear_faults(bool clear);

// Single frames, for the tests
void pcs_tx_control(pcs_mode_t mode, float target_V, float measured_V, pcs_frame_t *f);
void pcs_tx_contactors(pcs_mode_t mode, pcs_frame_t *f);
void pcs_tx_bms_status(pcs_mode_t mode, pcs_frame_t *f);
void pcs_tx_vcfront(uint32_t count, pcs_frame_t *f);
void pcs_tx_charger_request(pcs_frame_t *f);
