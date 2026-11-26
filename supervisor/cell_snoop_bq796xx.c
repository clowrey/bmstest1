// The cell voltage scans of a pack with TI BQ796xx BMBs, decoded from the
// snooper's symbol stream (the same cell_snoop interface as cell_snoop.c,
// which is for the Tesla BMBs; the build picks one).
//
// The BMS reads every device's 16 cell voltage registers with one stack read
// of VCELL16_HI, and the devices answer one frame each, top of the chain
// first. A scan is those answers: it starts with the BMS's read command and
// is complete when the BMS sends its next command, or the line goes quiet.
// A device's readings count only if its frame arrived whole (the frame CRC)
// and its sixteenth input, which has no channel in the cell map, reads empty.

#include "cell_snoop.h"

#include "drivers/bq796xx/bq796xx_cells.h"
#include "drivers/bq796xx/bq796xx_regs.h"

#include <string.h>

// Address of the device nearest the BMS, which is module 0 of the cell map
#ifndef BQ796XX_FIRST_ADDRESS
#define BQ796XX_FIRST_ADDRESS 1
#endif

#define VCELL_BYTES (2 * BQ796XX_CELLS_PER_DEVICE)

static void clear_cells(int16_t *mV) {
    for(int i=0; i<CELL_MAP_CHANNELS; i++) {
        mV[i] = CELL_MV_NOT_READ;
    }
}

void cell_snoop_init(cell_snoop_t *snoop) {
    memset(snoop, 0, sizeof(*snoop));
    bq796xx_line_init(&snoop->line);
    clear_cells(snoop->pending_mV);
    clear_cells(snoop->scan_mV);
}

static void finish_scan(cell_snoop_t *snoop) {
    if(!snoop->collecting) {
        return;
    }
    snoop->collecting = false;
    if(snoop->pending_seen == 0) {
        // Nobody answered: the BMS counts that as a failed read, not a scan
        snoop->incomplete_scans++;
        return;
    }
    for(int i=0; i<CELL_MAP_CHANNELS; i++) {
        int module = i / CELL_MAP_CELLS_PER_MODULE;
        snoop->scan_mV[i] = (snoop->pending_module_ok & (1U << module)) ? snoop->pending_mV[i] : CELL_MV_NOT_READ;
    }
    snoop->scan_module_ok = snoop->pending_module_ok;
    snoop->scans++;
    snoop->scan_ready = true;
}

static void start_scan(cell_snoop_t *snoop) {
    finish_scan(snoop);
    snoop->collecting = true;
    snoop->pending_module_ok = 0;
    snoop->pending_seen = 0;
    clear_cells(snoop->pending_mV);
}

static int16_t be16(const uint8_t *data) {
    return (int16_t)((data[0] << 8) | data[1]);
}

static void take_reply(cell_snoop_t *snoop, const bq796xx_response_t *reply) {
    int module = (int)reply->dev - BQ796XX_FIRST_ADDRESS;
    if(module < 0 || module >= CELL_MAP_MODULES) {
        return;
    }
    snoop->bank_reads++;
    if(snoop->pending_seen & (1U << module)) {
        // Twice in one scan: don't trust either
        snoop->pending_module_ok &= (uint16_t)~(1U << module);
        return;
    }
    snoop->pending_seen |= (uint16_t)(1U << module);

    bool ok = true;
    // The registers start with input 16 and end with input 1
    for(int input=1; input<=BQ796XX_CELLS_PER_DEVICE; input++) {
        int16_t mV = bq796xx_vcell_to_mV(be16(&reply->data[2 * (BQ796XX_CELLS_PER_DEVICE - input)]));
        int physical_index = bq796xx_physical_index(module, input);
        if(physical_index >= 0) {
            // Never zero or one: those mean "no cell" in the checks (a
            // reading below 2mV is no cell either way)
            snoop->pending_mV[physical_index] = (mV == 0 || mV == 1) ? -1 : mV;
        } else if(mV == CELL_MV_NOT_READ || mV > BQ796XX_ABSENT_INPUT_MAX_mV) {
            // A cell (or nothing known) on the input the map can't describe
            ok = false;
        }
    }
    if(ok) {
        snoop->pending_module_ok |= (uint16_t)(1U << module);
    } else if(snoop->module_crc_errors[module] < UINT32_MAX) {
        snoop->module_crc_errors[module]++;
    }
}

static void take_frame(cell_snoop_t *snoop) {
    const uint8_t *frame = snoop->line.frame;
    size_t len = snoop->line.frame_ready_len;

    bq796xx_command_t command;
    if(bq796xx_parse_command(frame, len, &command) == len) {
        bool is_read = command.type == BQ796XX_REQ_STACK_READ || command.type == BQ796XX_REQ_BROADCAST_READ;
        if(is_read && command.reg == BQ796XX_REG_VCELL16_HI && command.data[0] == VCELL_BYTES - 1) {
            start_scan(snoop);
        } else {
            // The BMS has moved on: whatever answered, answered
            finish_scan(snoop);
        }
        return;
    }

    bq796xx_response_t reply;
    if(snoop->collecting && bq796xx_parse_response(frame, len, &reply) == len &&
            reply.reg == BQ796XX_REG_VCELL16_HI && reply.len == VCELL_BYTES) {
        take_reply(snoop, &reply);
    }
}

void cell_snoop_feed(cell_snoop_t *snoop, uint8_t byte) {
    if(bq796xx_line_feed(&snoop->line, byte >> 4) == BQ796XX_LINE_FRAME) {
        take_frame(snoop);
    }
    if(bq796xx_line_feed(&snoop->line, byte & 0x0F) == BQ796XX_LINE_FRAME) {
        take_frame(snoop);
    }
}

void cell_snoop_idle(cell_snoop_t *snoop) {
    uint32_t bad_before = snoop->line.frames_bad;
    bq796xx_line_idle(&snoop->line);
    if(snoop->collecting && snoop->line.frames_bad != bad_before) {
        // A reply was cut off
        snoop->incomplete_scans++;
    }
    finish_scan(snoop);
}

bool cell_snoop_take_scan(cell_snoop_t *snoop) {
    if(!snoop->scan_ready) {
        return false;
    }
    snoop->scan_ready = false;
    return true;
}
