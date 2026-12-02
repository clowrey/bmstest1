#pragma once

// The Tesla Model 3/Y PCS (power conversion system: the on-board AC charger
// and the HV to 12 V DC-DC) on its own private CAN, the IPC CAN, from the
// penthouse connector (BMS_PCS, rev1 boards, jumpers JP30-JP35 fitted).
//
// It listens, acknowledges and decodes what the PCS sends; in the mode the
// console sets (standby, precharge, support) it sends the PCS its control
// frames (pcs_tx.c) and drives the enable lines to match.

#include <stdbool.h>
#include <stdint.h>

#include "app/model.h"

void pcs_init(void);
// Main loop: decode the frames the CAN interrupt queued, keep the lines safe
void pcs_tick(bms_model_t *model);
const char *pcs_cli(char *args);

// Core 1's job with BMS_PCS: closes the IPC CAN loop (pcs_merge.c)
extern volatile bool pcs_merge_on;
void pcs_merge_core1(void);
