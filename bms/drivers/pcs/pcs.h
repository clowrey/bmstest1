#pragma once

// The Tesla Model 3/Y PCS (power conversion system: the on-board AC charger
// and the HV to 12 V DC-DC) on its own private CAN, the IPC CAN, as the stock
// HV controller drives it from the penthouse connector (BMS_PCS, rev1 boards,
// jumpers JP30-JP35 fitted).
//
// For now this listens, acknowledges and decodes, and the console can drive the
// three enable lines. It sends no frames of its own on the IPC CAN: what the
// stock controller sends to wake the DC-DC, precharge the HV bus or charge is
// still to be captured from a stock controller.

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
