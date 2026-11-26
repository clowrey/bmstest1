#pragma once

// Driver for packs whose BMBs are TI BQ796xx chips on a daisy chain (some
// Tesla LFP packs), in place of bmb3y. Selected with -DBMS_BMB_DRIVER=bq796xx.
//
// Bring-up state: the transactions and the console commands (`bq ...`) are
// here; reading the pack every cycle from bq796xx_tick() is still to come, so
// a build with this driver has no cell data and stays out of operating mode.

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

// Wake the chain and give every device its address (first_address upwards),
// as the stock BMS does. reverse is for a board on the far end of the chain
// (next to the device that is top of the stack in the normal direction).
// Returns the number of devices that answer afterwards.
int bq796xx_start_chain(int num_devices, int first_address, bool reverse);

void bq796xx_tick(bms_model_t *model);

// The `bq` console command; returns NULL or an error text
const char *bq796xx_cli(char *args);
