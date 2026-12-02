#pragma once

// Driver for packs whose BMBs are TI BQ796xx chips on a daisy chain (some
// Tesla LFP packs), in place of bmb3y. Selected with -DBMS_BMB_DRIVER=bq796xx.
//
// bq796xx_tick() wakes and addresses the chain, then every cycle reads the
// cell voltages, thermistors and die temperatures and has the chips balance
// the cells the balancing state machine asks for.
//
// Pack profile settings (defaults in bq796xx.c):
//   BQ796XX_REVERSE        1 if the board is on the far end of the chain
//   BQ796XX_FIRST_ADDRESS  address of the device nearest the board (1)
//   THERMISTOR_PRESENCE    per device, bit n-1 set if GPIO n has a thermistor
//   BQ796XX_NTC_*          the thermistor (bq796xx_cells.h)

#include "bq796xx_frame.h"
#include "bq796xx_regs.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct bms_model bms_model_t;

#define BQ796XX_MAX_DEVICES 16

typedef struct {
    uint8_t dev;
    uint16_t reg;
    uint8_t len;
    uint8_t data[BQ796XX_MAX_RESPONSE_DATA];
} bq796xx_reply_t;

// What the last transaction saw besides the replies
typedef struct {
    bool echo;            // our own command came back through the receiver
    uint8_t other_frames; // good frames that were neither the echo nor a reply
} bq796xx_transaction_t;

extern bq796xx_transaction_t bq796xx_last;

// Send a write. Returns false if the arguments are invalid. Waits long enough
// for the frame to pass up a chain of BQ796XX_MAX_DEVICES.
bool bq796xx_write(bq796xx_req_t type, uint8_t dev, uint16_t reg, const uint8_t *data, size_t len);
bool bq796xx_write_byte(bq796xx_req_t type, uint8_t dev, uint16_t reg, uint8_t value);

// Send a read of count bytes and collect up to max_replies response frames.
// Returns as soon as that many have arrived, or after the time a full chain
// would need. Returns the number of replies (top of the stack first).
int bq796xx_read(bq796xx_req_t type, uint8_t dev, uint16_t reg, size_t count,
                 bq796xx_reply_t *replies, int max_replies);

// Send the wake tone. Every device needs up to 10ms to pass it on, and it
// resets them: the chain has to be addressed afterwards.
void bq796xx_send_wake(void);
// Give every device of a woken chain its address (first_address upwards), as
// the stock BMS does. reverse is for a board on the far end of the chain (next
// to the device that is top of the stack in the normal direction). Returns
// the number of devices that answer afterwards.
int bq796xx_address_chain(int num_devices, int first_address, bool reverse);
// Both, with the wait in between (blocks for about 10ms per device)
int bq796xx_start_chain(int num_devices, int first_address, bool reverse);

// The automatic cycle. Clear bq796xx_auto to keep it off the link (console
// experiments); bq796xx_link_reset() makes it wake the chain afresh.
extern bool bq796xx_auto;
void bq796xx_link_reset(void);

// The cell filter (53 Hz low-pass in each chip), on unless switched off from
// the console to compare; used from the next ADC start
extern bool bq796xx_cell_filter;
// Start (or restart) the cell ADC of every chip in the stack, continuously
void bq796xx_start_adc(void);
const char *bq796xx_link_state_name(void);

// Balancing. The cycle does it by itself; these are for the console.
// Switching it off stops the chips at once and keeps the state machine idle
// until it is switched on again (not kept over a restart).
void bq796xx_balancing_enable(bms_model_t *model, bool enable);
bool bq796xx_balancing_enabled(void);
// Stop whatever is balancing now, without switching it off (before the cycle
// is stopped, which would otherwise leave it to the chips' timers)
void bq796xx_balancing_halt(bms_model_t *model);
// The inputs last armed on the chip at a chain position: bit n-1 is input n
uint16_t bq796xx_balancing_inputs(int position);
void bq796xx_print_balancing(const bms_model_t *model);

// Print the last reading of every input, and every GPIO and die temperature
void bq796xx_print_physical_cells(void);
void bq796xx_print_temperatures(const bms_model_t *model);

void bq796xx_tick(bms_model_t *model);

// The `bq` console command; returns NULL or an error text
const char *bq796xx_cli(char *args);
