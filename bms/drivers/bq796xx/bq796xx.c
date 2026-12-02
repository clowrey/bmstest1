#include "bq796xx.h"
#include "bq796xx_cells.h"
#include "bq796xx_phy.h"

#include "app/battery/balancing.h"
#include "app/model.h"
#include "app/state_machines/base.h"
#include "config/limits.h"
#include "drivers/bmb3y/bmb3y_cells.h"
#include "drivers/bmb3y/bmb3y_power.h"
#include "sys/events/events.h"
#include "sys/logging/logging.h"
#include "sys/time/time.h"

#include "pico/stdlib.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Pack profile settings
#ifndef BQ796XX_REVERSE
#define BQ796XX_REVERSE 0
#endif
#ifndef BQ796XX_FIRST_ADDRESS
#define BQ796XX_FIRST_ADDRESS 1
#endif

// Time for one byte to pass up the whole chain: each device re-clocks it
// (5us at most)
#define CHAIN_DELAY_US (5 * BQ796XX_MAX_DEVICES)
// Time on the wire per byte of a response, with margin (nominal 10.875us)
#define RESPONSE_BYTE_US 14

bq796xx_transaction_t bq796xx_last;

bool bq796xx_write(bq796xx_req_t type, uint8_t dev, uint16_t reg, const uint8_t *data, size_t len) {
    uint8_t frame[BQ796XX_MAX_COMMAND_LEN];
    size_t n = bq796xx_build_write(frame, type, dev, reg, data, len);
    if(n == 0) {
        return false;
    }
    bq796xx_phy_send_frame(frame, n);
    sleep_us(CHAIN_DELAY_US + 50);
    return true;
}

bool bq796xx_write_byte(bq796xx_req_t type, uint8_t dev, uint16_t reg, uint8_t value) {
    return bq796xx_write(type, dev, reg, &value, 1);
}

int bq796xx_read(bq796xx_req_t type, uint8_t dev, uint16_t reg, size_t count,
                 bq796xx_reply_t *replies, int max_replies) {
    uint8_t command[BQ796XX_MAX_COMMAND_LEN];
    size_t command_len = bq796xx_build_read(command, type, dev, reg, count);
    bq796xx_last.echo = false;
    bq796xx_last.other_frames = 0;
    if(command_len == 0 || max_replies < 1) {
        return 0;
    }

    bq796xx_phy_rx_reset();
    bq796xx_phy_send_frame(command, command_len);

    // The command climbs the chain, the top device answers first and each
    // device below appends its own frame
    uint32_t wait_us = 2 * CHAIN_DELAY_US + (uint32_t)max_replies * (uint32_t)(count + 6) * RESPONSE_BYTE_US + 300;
    uint32_t start_us = bq796xx_phy_now_us();

    int num_replies = 0;
    while(num_replies < max_replies) {
        const uint8_t *frame;
        size_t len;
        if(!bq796xx_phy_rx_poll(&frame, &len)) {
            if(bq796xx_phy_now_us() - start_us >= wait_us) {
                break;
            }
            continue;
        }
        bq796xx_response_t response;
        if(len == command_len && memcmp(frame, command, len) == 0) {
            bq796xx_last.echo = true;
        } else if(bq796xx_parse_response(frame, len, &response) == len) {
            bq796xx_reply_t *reply = &replies[num_replies++];
            reply->dev = response.dev;
            reply->reg = response.reg;
            reply->len = response.len;
            memcpy(reply->data, response.data, response.len);
        } else if(bq796xx_last.other_frames < UINT8_MAX) {
            bq796xx_last.other_frames++;
        }
    }
    return num_replies;
}

void bq796xx_send_wake(void) {
    bq796xx_phy_send_tone(true, BQ796XX_TONE_WAKE);
}

int bq796xx_address_chain(int num_devices, int first_address, bool reverse) {
    static bq796xx_reply_t replies[BQ796XX_MAX_DEVICES];
    const uint8_t zeros[8] = {0};

    if(num_devices < 1 || num_devices > BQ796XX_MAX_DEVICES || first_address < 0 ||
            first_address + num_devices > 64) {
        return 0;
    }

    uint8_t direction = 0;
    uint16_t address_reg = BQ796XX_REG_DIR0_ADDR;
    if(reverse) {
        // We are on the far end of the chain: a reset leaves every device
        // expecting commands from the other side, and only this request type
        // is accepted from ours. It turns them all round.
        direction = BQ796XX_CONTROL1_DIR_SEL;
        address_reg = BQ796XX_REG_DIR1_ADDR;
        bq796xx_write_byte(BQ796XX_REQ_BROADCAST_WRITE_REVERSE, 0, BQ796XX_REG_COMM_CTRL, BQ796XX_COMM_CTRL_STACK_DEV);
        bq796xx_write_byte(BQ796XX_REQ_BROADCAST_WRITE_REVERSE, 0, BQ796XX_REG_CONTROL1, direction);
    }

    // A reset leaves the link's clock recovery unsynchronised: a dummy write first
    bq796xx_write(BQ796XX_REQ_BROADCAST_WRITE, 0, BQ796XX_REG_OTP_ECC_DATAIN1, zeros, 8);

    // In address-write mode each device keeps the next address frame for
    // itself and only then passes later frames on
    bq796xx_write_byte(BQ796XX_REQ_BROADCAST_WRITE, 0, BQ796XX_REG_CONTROL1, direction | BQ796XX_CONTROL1_ADDR_WR);
    for(int i=0; i<num_devices; i++) {
        bq796xx_write_byte(BQ796XX_REQ_BROADCAST_WRITE, 0, address_reg, (uint8_t)(first_address + i));
    }

    bq796xx_write_byte(BQ796XX_REQ_BROADCAST_WRITE, 0, BQ796XX_REG_COMM_CTRL, BQ796XX_COMM_CTRL_STACK_DEV);
    bq796xx_write_byte(BQ796XX_REQ_SINGLE_WRITE, (uint8_t)(first_address + num_devices - 1),
        BQ796XX_REG_COMM_CTRL, BQ796XX_COMM_CTRL_STACK_DEV | BQ796XX_COMM_CTRL_TOP_STACK);

    // And a dummy read to synchronise the other direction; its replies may be damaged
    bq796xx_read(BQ796XX_REQ_STACK_READ, 0, BQ796XX_REG_OTP_ECC_DATAIN1, 8, replies, num_devices);

    return bq796xx_read(BQ796XX_REQ_STACK_READ, 0, address_reg, 1, replies, num_devices);
}

int bq796xx_start_chain(int num_devices, int first_address, bool reverse) {
    // Each device takes up to 10ms to wake and pass the tone on
    bq796xx_send_wake();
    sleep_ms((uint32_t)(10 * num_devices + 10));
    return bq796xx_address_chain(num_devices, first_address, reverse);
}


// --- The automatic cycle ---
//
// Every 1.28s (64 time steps), as for the other BMBs:
//   step 0  wake or re-start the chain if needed
//   step 1  read every cell voltage
//   step 2  read the thermistor inputs
//   step 3  read the die temperatures, and take stock of the cycle
//   step 4  run the balancing state machine and tell the chips what to balance
//   step 5  while they may be balancing, read their balancing status
//   step 6  in slow mode, put the chips to sleep until the next cycle
// A chain that has just been woken is addressed and configured once its
// devices have had time to pass the wake tone along.
//
// In slow mode the cycle is 41s, and the chips sleep in between: awake, each
// draws about 10mA from its own cells.
//
// Balancing (see "Balancing" below and bq796xx_regs.h): the cells are read
// before the chips are told what to balance, so a cycle's readings were taken
// with whatever the cycle before asked for, and they are only stored if that
// was nothing. Every few cycles the state machine asks for nothing, to get
// readings that can be stored; that cycle is cut short at STEP_PAUSE_END, which
// leaves the cells 180ms between the stop and the next read.

#define STEP_START 0
#define STEP_CELLS 1
#define STEP_THERMISTORS 2
#define STEP_DIE_TEMPS 3
#define STEP_BALANCE 4
#define STEP_BALANCE_CHECK 5
#define STEP_SLEEP 6
#define STEP_PAUSE_END 12

// Time steps to wait after a wake tone: up to 10ms per device
#define WAKE_WAIT_STEPS ((10 * NUM_MODULES + 10 + TIMESTEP_PERIOD_MS - 1) / TIMESTEP_PERIOD_MS)
// Failed cycles in a row before the chain is woken and addressed afresh
#define MAX_FAILED_CYCLES 2

_Static_assert(NUM_MODULES <= BQ796XX_MAX_DEVICES, "too many devices for the reply buffers");
_Static_assert(NUM_MODULES * CELL_MAP_CELLS_PER_MODULE <= 32 * BMB3Y_PRESENCE_MASK_WORDS, "presence mask too small");

typedef enum {
    LINK_DOWN,     // nothing known about the chain: wake it at the next cycle start
    LINK_WAKING,   // wake tone sent, waiting for it to reach the last device
    LINK_UP,       // addressed, configured and converting
    LINK_ASLEEP,   // put to sleep by us (slow mode); configuration kept
    LINK_SHUTDOWN, // told to shut down because the cells are too low to keep reading
} link_state_t;

static struct {
    link_state_t state;
    uint32_t wake_timestep;
    uint8_t failed_cycles;
    bool cycle_failed;
    int timestep_offset;
    int period_mask;
} link = { .period_mask = 0x3f };

bool bq796xx_auto = true;

static bq796xx_reply_t replies[NUM_MODULES];

// What the chips have been told to balance, and what they say about it
static struct {
    bool enabled;                 // the console's switch (bq bal on|off)
    uint16_t inputs[NUM_MODULES]; // armed inputs per chip: bit n-1 is input n
    bool armed;                   // any input at all
    bool may_run;                 // armed at some point, and not yet seen or known to have stopped
    millis_t armed_millis;        // when the chips' timers were last started
    bool settling;                // stopped so recently that the cells still read skewed
    millis_t stop_millis;         // when they were last told to stop
    uint8_t status[NUM_MODULES];  // BAL_STAT as last read
    bool status_valid;
    millis_t status_millis;
    bool warned_refused, warned_still_running;
    uint32_t starts, stops, repeated_stops, refused, dropped_requests;
} balance = { .enabled = true };

// Every input's last reading, cell or not (the cells_raw console command)
static int16_t input_mV[NUM_MODULES][BQ796XX_CELLS_PER_DEVICE] = {
    [0 ... NUM_MODULES - 1] = { [0 ... BQ796XX_CELLS_PER_DEVICE - 1] = CELL_MV_NOT_READ }
};
// And every GPIO's divider ratio, in 1/10000
static int16_t gpio_ratio_e4[NUM_MODULES][BQ796XX_GPIOS_PER_DEVICE];

static int16_t be16(const uint8_t *data) {
    return (int16_t)((data[0] << 8) | data[1]);
}

static uint8_t direction_bits(void) {
    return BQ796XX_REVERSE ? BQ796XX_CONTROL1_DIR_SEL : 0;
}

// A stack read that every device must answer, each once, with the right
// length. Leaves the replies in chain position order in `replies`.
static bool read_all(uint16_t reg, size_t count, uint64_t event_tag) {
    static bq796xx_reply_t raw[NUM_MODULES];
    static int short_reads_logged;
    bq796xx_phy_stats_t before, after;
    bq796xx_phy_get_stats(&before);
    uint32_t start_us = bq796xx_phy_now_us();
    int n = bq796xx_read(BQ796XX_REQ_STACK_READ, 0, reg, count, raw, NUM_MODULES);
    uint32_t took_us = bq796xx_phy_now_us() - start_us;

    uint32_t seen = 0;
    for(int i=0; i<n; i++) {
        int position = (int)raw[i].dev - BQ796XX_FIRST_ADDRESS;
        if(position < 0 || position >= NUM_MODULES || raw[i].len != count || raw[i].reg != reg) {
            continue;
        }
        seen |= 1u << position;
        replies[position] = raw[i];
    }
    if(seen != (1u << NUM_MODULES) - 1) {
        count_bms_event(ERR_BMB_READ_ERROR, event_tag | ((uint64_t)reg << 16) | seen);
        // What the receiver made of it, for finding where replies go missing
        if(short_reads_logged < 40) {
            short_reads_logged++;
            bq796xx_phy_get_stats(&after);
            warning_printf("BQ796xx short read: reg 0x%04x, %d replies (chips seen 0x%02lx), echo %s, %u other frames, "
                "%lu bad frames, %lu byte errors, %lu odd groups, %lu receiver stalls, %lu us\n",
                reg, n, (unsigned long)seen, bq796xx_last.echo ? "heard" : "NOT heard",
                (unsigned)bq796xx_last.other_frames,
                (unsigned long)(after.frames_bad - before.frames_bad),
                (unsigned long)(after.byte_errors - before.byte_errors),
                (unsigned long)(after.bad_groups - before.bad_groups),
                (unsigned long)(after.rx_stalls - before.rx_stalls), (unsigned long)took_us);
        }
        // And the first few in full: every snooper byte of the transaction (two
        // symbols each, as `bq raw` shows them), for replaying offline
        static int short_reads_dumped;
        if(short_reads_dumped < 4) {
            short_reads_dumped++;
            static uint8_t dump[4096];
            size_t len = bq796xx_phy_rx_since_reset(dump, sizeof(dump));
            for(size_t i=0; i<len; i+=64) {
                char hex[129];
                size_t pos = 0;
                for(size_t j=i; j<len && j<i+64; j++) {
                    pos += (size_t)snprintf(&hex[pos], sizeof(hex) - pos, "%02x", dump[j]);
                }
                warning_printf("BQ796xx dump %d %04u: %s\n", short_reads_dumped, (unsigned)i, hex);
            }
            warning_printf("BQ796xx dump %d: %u bytes\n", short_reads_dumped, (unsigned)len);
        }
        return false;
    }
    return true;
}

// --- Fault flags ---
//
// With fault reporting on (DEV_CONF[FCOMM_EN], the reset default), a chip
// with any fault flag set marks the address bytes of every response passing
// through it, and the chips below it then flag FAULT_COMM3[FCOMM_DET]. The
// frame layer copes with those marks, but now and then one costs a response:
// on a pack in fast mode, 1.4 % of frames were damaged while the flags were
// set, none with them cleared.
//
// The flag that was always set is our own doing: bring_up writes GPIO_CONF,
// which is in the CRC-covered customer OTP space, and a chip flags
// FAULT_OTP[CUST_CRC] until CUST_CRC_HI/LO matches the CRC it computes
// (SLUSF21A 6.3.6.4.4.1: "the host must update a new CRC value"). So, once
// after each bring_up, a chip showing CUST_CRC is given the CRC it computed.
// Only then: a CRC that changes at any other time is a real fault, and is left
// to show. The wakes also leave comm flags; they and anything else are logged
// when new and cleared, every cycle and right after each wake from sleep.

static void clear_faults(void) {
    const uint8_t all[2] = {0xFF, 0xFF};
    bq796xx_write(BQ796XX_REQ_STACK_WRITE, 0, BQ796XX_REG_FAULT_RST1, all, sizeof(all));
}

// The summaries last logged, so a flag that comes back every wake is only
// logged once
static uint8_t logged_fault_summary[NUM_MODULES];
// Cycles left in which a CUST_CRC flag is taken to be bring_up's writes
static int crc_adopt_cycles;
#define CRC_ADOPT_CYCLES 4

// Gives each chip whose CUST_CRC is flagged the CRC it computed. False if a
// read failed.
static bool adopt_customer_crc(const uint8_t *summary) {
    uint8_t otp[NUM_MODULES];
    if(!read_all(BQ796XX_REG_FAULT_OTP, 1, 0x0B00000000000000)) {
        return false;
    }
    for(int position=0; position<NUM_MODULES; position++) {
        otp[position] = (summary[position] & BQ796XX_FAULT_SUMMARY_OTP) ? replies[position].data[0] : 0;
    }
    if(!read_all(BQ796XX_REG_CUST_CRC_RSLT_HI, 2, 0x0C00000000000000)) {
        return false;
    }
    char text[NUM_MODULES * 10 + 1];
    size_t pos = 0;
    text[0] = 0;
    for(int position=0; position<NUM_MODULES; position++) {
        if(!(otp[position] & BQ796XX_FAULT_OTP_CUST_CRC)) {
            continue;
        }
        bq796xx_write(BQ796XX_REQ_SINGLE_WRITE, (uint8_t)(BQ796XX_FIRST_ADDRESS + position),
            BQ796XX_REG_CUST_CRC_HI, replies[position].data, 2);
        pos += (size_t)snprintf(&text[pos], sizeof(text) - pos, " %d:%02X%02X", position + 1,
            replies[position].data[0], replies[position].data[1]);
    }
    if(pos) {
        info_printf("BQ796xx customer CRC updated after configuration (chip:CRC):%s\n", text);
    }
    return true;
}

// Not part of the cycle's verdict: a failed read here is counted and left to
// the next cycle
static void check_faults(void) {
    if(!read_all(BQ796XX_REG_FAULT_SUMMARY, 1, 0x0A00000000000000)) {
        return;
    }
    uint8_t summary[NUM_MODULES];
    bool any = false, new_flags = false, otp = false;
    for(int position=0; position<NUM_MODULES; position++) {
        summary[position] = replies[position].data[0];
        any = any || summary[position] != 0;
        otp = otp || (summary[position] & BQ796XX_FAULT_SUMMARY_OTP);
        new_flags = new_flags || (summary[position] & ~logged_fault_summary[position]) != 0;
    }
    if(crc_adopt_cycles > 0) {
        crc_adopt_cycles--;
        if(otp && adopt_customer_crc(summary)) {
            crc_adopt_cycles = 0;
        }
    }
    if(!any) {
        return;
    }
    if(new_flags) {
        char text[NUM_MODULES * 3 + 1];
        size_t pos = 0;
        for(int position=0; position<NUM_MODULES; position++) {
            logged_fault_summary[position] |= summary[position];
            pos += (size_t)snprintf(&text[pos], sizeof(text) - pos, " %02X", summary[position]);
        }
        info_printf("BQ796xx fault flags (FAULT_SUMMARY per chip, cleared):%s\n", text);
    }
    clear_faults();
}

// --- Cell filter ---
//
// Unfiltered, each cell reading is one conversion: on a pack, six quick reads
// spread by 2 mV per cell (median), 4 mV at worst. With the filter on, a
// reading is the average of about the last 19 ms. A start reaches the cells
// one time step before they are read (after a wake from sleep too), and the
// filter starts from its first conversion rather than from zero, so it has
// settled by then.
//
// The datasheet (SLUSF21A 6.3.2.1.3.1) asks for LPF_VCELL_EN and MAIN_GO to be
// written 0 before the ADC is started again with the filter on, or its filter
// diagnostic can flag LPF_FAIL; so every start is a stop and a start.

bool bq796xx_cell_filter = true;

void bq796xx_start_adc(void) {
    uint8_t go = BQ796XX_ADC_CTRL1_MAIN_CONTINUOUS;
    if(bq796xx_cell_filter) {
        go |= BQ796XX_ADC_CTRL1_LPF_VCELL_EN;
    }
    bq796xx_write_byte(BQ796XX_REQ_STACK_WRITE, 0, BQ796XX_REG_ADC_CTRL1, 0);
    bq796xx_write_byte(BQ796XX_REQ_STACK_WRITE, 0, BQ796XX_REG_ADC_CTRL1, go);
}

// Address the chain and set it converting. True if every device answers.
static bool bring_up(void) {
    int n = bq796xx_address_chain(NUM_MODULES, BQ796XX_FIRST_ADDRESS, BQ796XX_REVERSE);
    if(n != NUM_MODULES) {
        error_printf("BQ796xx: %d of %d devices answer after addressing\n", n, NUM_MODULES);
        count_bms_event(ERR_BMB_READ_ERROR, 0x0500000000000000 | (uint64_t)n);
        return false;
    }

    // The thermistor reference, every GPIO as an ADC input, the cell filter's
    // cut-off, and the cell ADC running continuously. The reset flag every
    // wake sets is cleared so that a later reset shows.
    const uint8_t gpio_adc[4] = {0x12, 0x12, 0x12, 0x12};
    bq796xx_write_byte(BQ796XX_REQ_STACK_WRITE, 0, BQ796XX_REG_CONTROL2, BQ796XX_CONTROL2_TSREF_EN);
    bq796xx_write(BQ796XX_REQ_STACK_WRITE, 0, BQ796XX_REG_GPIO_CONF1, gpio_adc, sizeof(gpio_adc));
    bq796xx_write_byte(BQ796XX_REQ_STACK_WRITE, 0, BQ796XX_REG_ADC_CONF1, BQ796XX_ADC_CONF1_LPF_VCELL_53HZ);
    bq796xx_start_adc();
    clear_faults();
    // GPIO_CONF and ADC_CONF1 changed the customer CRC: see "Fault flags"
    crc_adopt_cycles = CRC_ADOPT_CYCLES;
    return true;
}

// Check and store one cycle's cell voltages. False if a device didn't answer.
static bool read_cells(bms_model_t *model) {
    if(!read_all(BQ796XX_REG_VCELL16_HI, 2 * BQ796XX_CELLS_PER_DEVICE, 0x0100000000000000)) {
        return false;
    }

    uint32_t cell_presence_mask[] = CELL_PRESENCE_MASK;
    bmb3y_diagnostics_t *diag = &model->bmb_diag;
    uint64_t absent_data = 0;
    bool absent_ok = true;

    // A cell the ADC hasn't delivered (just started, or stopped) fails the
    // whole read, before anything is stored or any check is cleared
    for(int position=0; position<NUM_MODULES; position++) {
        for(int input=1; input<=BQ796XX_MAPPED_INPUTS; input++) {
            int physical_index = bq796xx_physical_index(position, input);
            if(bmb3y_logical_index(cell_presence_mask, physical_index) >= 0 &&
                    be16(&replies[position].data[2 * (BQ796XX_CELLS_PER_DEVICE - input)]) == BQ796XX_ADC_NOT_READ) {
                count_bms_event(ERR_BMB_READ_ERROR, 0x0600000000000000 | ((uint64_t)position << 8) | (uint64_t)input);
                return false;
            }
        }
    }

    for(int position=0; position<NUM_MODULES; position++) {
        const uint8_t *data = replies[position].data;
        // The register block starts with input 16 and ends with input 1
        for(int input=1; input<=BQ796XX_CELLS_PER_DEVICE; input++) {
            int16_t mV = bq796xx_vcell_to_mV(be16(&data[2 * (BQ796XX_CELLS_PER_DEVICE - input)]));
            input_mV[position][input - 1] = mV;

            int physical_index = bq796xx_physical_index(position, input);
            int logical_index = physical_index < 0 ? -1 : bmb3y_logical_index(cell_presence_mask, physical_index);

            if(physical_index >= 0) {
                uint32_t bit = bmb3y_presence_bit(physical_index);
                if(bq796xx_input_has_voltage(mV)) {
                    diag->observed_presence_mask[bmb3y_presence_word(physical_index)] |= bit;
                } else {
                    diag->observed_presence_mask[bmb3y_presence_word(physical_index)] &= ~bit;
                }
            }

            if(logical_index < 0) {
                // No cell here according to the profile: it must read as empty
                if(bq796xx_input_has_voltage(mV)) {
                    absent_ok = false;
                    absent_data = ((uint64_t)position << 24) | ((uint64_t)input << 16) | (uint16_t)mV;
                }
                continue;
            }

            model->raw_cell_voltages_mV[logical_index] = mV;
            // Voltages are unstable while balancing
            if(!model->balancing_active) {
                store_cell_voltage(model, (uint8_t)logical_index, mV);
            }
        }
    }
    confirm(absent_ok, ERR_ABSENT_CHANNEL_VOLTAGE, absent_data);

    // Compare what has a cell with what the profile says
    diag->presence_millis = millis();
    uint32_t differing = 0;
    for(int word=0; word<BMB3Y_PRESENCE_MASK_WORDS; word++) {
        differing += (uint32_t)__builtin_popcount(diag->observed_presence_mask[word] ^ cell_presence_mask[word]);
    }
    if(diag->presence_complete_millis == 0) {
        diag->presence_complete_millis = diag->presence_millis;
        info_printf("BQ796xx observed presence mask: %08X %08X %08X %08X\n",
            (unsigned)diag->observed_presence_mask[0], (unsigned)diag->observed_presence_mask[1],
            (unsigned)diag->observed_presence_mask[2], (unsigned)diag->observed_presence_mask[3]);
    }
    if(differing && !diag->presence_mismatch) {
        diag->presence_mismatch_count++;
        count_bms_event(ERR_BMB_PACK_MISMATCH, differing);
        warning_printf("BQ796xx pack presence mismatch (%u channels differ): observed %08X %08X %08X %08X\n",
            (unsigned)differing,
            (unsigned)diag->observed_presence_mask[0], (unsigned)diag->observed_presence_mask[1],
            (unsigned)diag->observed_presence_mask[2], (unsigned)diag->observed_presence_mask[3]);
    }
    diag->presence_mismatch = differing != 0;

    if(!model->balancing_active) {
        model->cell_voltages_millis = millis();
    }
    return true;
}

static bool read_thermistors(bms_model_t *model) {
    // TSREF, then GPIO1 to GPIO8
    if(!read_all(BQ796XX_REG_TSREF_HI, 2 + 2 * BQ796XX_GPIOS_PER_DEVICE, 0x0200000000000000)) {
        return false;
    }
    // Inputs the ADC hasn't delivered fail the read: that is no news about
    // the thermistors
    for(int position=0; position<NUM_MODULES; position++) {
        const uint8_t *data = replies[position].data;
        for(int gpio=0; gpio<=BQ796XX_GPIOS_PER_DEVICE; gpio++) {
            bool listed = gpio == 0 || bq796xx_thermistor_index(THERMISTOR_PRESENCE_BY_MODULE, position, gpio) >= 0;
            if(listed && be16(&data[2 * gpio]) == BQ796XX_ADC_NOT_READ) {
                count_bms_event(ERR_BMB_READ_ERROR, 0x0400000000000000 | ((uint64_t)position << 8) | (uint64_t)gpio);
                return false;
            }
        }
    }

    for(int position=0; position<NUM_MODULES; position++) {
        const uint8_t *data = replies[position].data;
        int16_t tsref = be16(&data[0]);
        // A reference that is off or broken makes every thermistor on the
        // chip a fault, whatever its divider happens to read
        bool tsref_ok = tsref >= BQ796XX_TSREF_MIN_RAW && tsref <= BQ796XX_TSREF_MAX_RAW;
        for(int gpio=1; gpio<=BQ796XX_GPIOS_PER_DEVICE; gpio++) {
            float ratio = bq796xx_ntc_ratio(be16(&data[2 * gpio]), tsref);
            float ratio_e4 = ratio * 10000.0f;
            gpio_ratio_e4[position][gpio - 1] = (int16_t)(ratio_e4 > 30000.0f ? 30000.0f : ratio_e4 < -30000.0f ? -30000.0f : ratio_e4);

            int index = bq796xx_thermistor_index(THERMISTOR_PRESENCE_BY_MODULE, position, gpio);
            if(index < 0) {
                continue;
            }
            bool valid = tsref_ok && bq796xx_ntc_ratio_valid(ratio);
            store_thermistor_temperature(model, (uint8_t)index, valid ? bq796xx_ntc_ratio_to_dC(ratio) : 0, valid);
        }
    }
    model->thermistor_temperatures_millis = millis();
    return true;
}

static bool read_die_temperatures(bms_model_t *model) {
    if(!read_all(BQ796XX_REG_DIETEMP1_HI, 2, 0x0300000000000000)) {
        return false;
    }
    for(int position=0; position<NUM_MODULES; position++) {
        if(be16(replies[position].data) == BQ796XX_ADC_NOT_READ) {
            count_bms_event(ERR_BMB_READ_ERROR, 0x0300000000000000 | ((uint64_t)position << 8));
            return false;
        }
    }
    for(int position=0; position<NUM_MODULES; position++) {
        store_bmb_die_temperature(model, (uint8_t)position, bq796xx_dietemp_to_dC(be16(replies[position].data)));
    }
    model->bmb_die_temperatures_millis = millis();
    return true;
}

// --- Balancing ---
//
// The shared state machine (app/battery/balancing.c) decides each cycle which
// cells to bleed. Here its requests become the chips' per-input timers:
// - only inputs that have a cell in the profile, and on each chip never two
//   neighbours nor more than eight at once (the chip would refuse the lot);
// - every armed input gets the shortest timer the chip has, 10s, and the
//   timers are started again every cycle. If this controller stops talking,
//   for whatever reason, the chips stop by themselves within those 10s;
// - nothing stays armed when the chips are put to sleep or shut down
//   (balancing carries on in SLEEP), nor in a cycle whose reads failed.

#define BALANCE_TIMER BQ796XX_CB_TIME_10S
#define BALANCE_TIMER_MS 10000
// Readings taken sooner than this after a stop are not stored. (The stop in
// a pause cycle is 180ms before the next read; one sent again by
// balance_check 160ms.)
#define BALANCE_SETTLE_MS 150
// Manual control (we pick the inputs), no action when the timers end, no stop
// on a fault (the chips flag their configuration CRC as one after bring_up's
// writes, so that would stop everything), no thermistor pause (it needs the OT
// protector set up; the chip's own die temperature pause is always on)
#define BALANCE_START BQ796XX_BAL_CTRL2_BAL_GO

_Static_assert(BQ796XX_MAPPED_INPUTS <= 16, "armed inputs are kept as 16-bit masks");

// The inputs to arm on each chip for the state machine's requests (a mask of
// cell numbers). Returns true if there are any.
static bool balance_plan(const uint32_t *request_mask, uint16_t inputs[NUM_MODULES]) {
    uint32_t cell_presence_mask[] = CELL_PRESENCE_MASK;
    bool any = false;
    int cell = 0;

    for(int position=0; position<NUM_MODULES; position++) {
        inputs[position] = 0;
        int armed = 0;
        int last_armed_input = -1;
        for(int input=1; input<=BQ796XX_MAPPED_INPUTS; input++) {
            int physical_index = bq796xx_physical_index(position, input);
            if((cell_presence_mask[bmb3y_presence_word(physical_index)] & bmb3y_presence_bit(physical_index)) == 0) {
                // No cell on this input: it has no cell number, and is never armed
                continue;
            }
            int this_cell = cell++;
            if(this_cell >= 32 * BMB3Y_PRESENCE_MASK_WORDS ||
                    (request_mask[this_cell / 32] & (1u << (this_cell % 32))) == 0) {
                continue;
            }
            if(input == last_armed_input + 1 || armed >= BQ796XX_CB_MAX_INPUTS) {
                // The state machine already keeps neighbours apart; this is
                // the chip's rule, kept here whatever it does
                balance.dropped_requests++;
                continue;
            }
            inputs[position] |= (uint16_t)(1u << (input - 1));
            last_armed_input = input;
            armed++;
            any = true;
        }
    }
    return any;
}

// Arm the given inputs and start (or restart) their timers
static void balance_send(const uint16_t inputs[NUM_MODULES]) {
    for(int position=0; position<NUM_MODULES; position++) {
        // The register block starts with input 16 and ends with input 1
        uint8_t timers[BQ796XX_CELLS_PER_DEVICE];
        for(int input=1; input<=BQ796XX_CELLS_PER_DEVICE; input++) {
            bool arm = (inputs[position] >> (input - 1)) & 1;
            timers[BQ796XX_CELLS_PER_DEVICE - input] = arm ? BALANCE_TIMER : BQ796XX_CB_TIME_STOP;
        }
        uint8_t dev = (uint8_t)(BQ796XX_FIRST_ADDRESS + position);
        bq796xx_write(BQ796XX_REQ_SINGLE_WRITE, dev, BQ796XX_REG_CB_CELL16_CTRL, &timers[0], 8);
        bq796xx_write(BQ796XX_REQ_SINGLE_WRITE, dev, BQ796XX_REG_CB_CELL8_CTRL, &timers[8], 8);
        balance.inputs[position] = inputs[position];
    }
    // Nothing above takes effect until this
    bq796xx_write_byte(BQ796XX_REQ_STACK_WRITE, 0, BQ796XX_REG_BAL_CTRL2, BALANCE_START);
    balance.armed = true;
    balance.may_run = true;
    balance.armed_millis = millis();
    balance.starts++;
}

// Disarm every input of every chip (broadcast, so it also reaches a chip that
// has lost its place in the stack)
static void balance_send_stop(void) {
    const uint8_t zeros[8] = {0};
    bq796xx_write(BQ796XX_REQ_BROADCAST_WRITE, 0, BQ796XX_REG_CB_CELL16_CTRL, zeros, 8);
    bq796xx_write(BQ796XX_REQ_BROADCAST_WRITE, 0, BQ796XX_REG_CB_CELL8_CTRL, zeros, 8);
    bq796xx_write_byte(BQ796XX_REQ_BROADCAST_WRITE, 0, BQ796XX_REG_BAL_CTRL2, BALANCE_START);
    if(balance.armed || balance.may_run) {
        balance.settling = true;
        balance.stop_millis = millis();
    }
    memset(balance.inputs, 0, sizeof(balance.inputs));
    balance.armed = false;
    balance.stops++;
}

// Whether readings taken now are skewed by balancing: while anything is armed,
// until the chips have confirmed a stop (BAL_STAT, read the step after it),
// and for BALANCE_SETTLE_MS after the last stop
static bool balance_skews_readings(void) {
    if(balance.settling && millis() - balance.stop_millis >= BALANCE_SETTLE_MS) {
        balance.settling = false;
    }
    return balance.armed || balance.may_run || balance.settling;
}

// The chips have been reset or shut down, which leaves nothing armed
static void balance_forget(bms_model_t *model) {
    memset(balance.inputs, 0, sizeof(balance.inputs));
    balance.armed = false;
    balance.may_run = false;
    balance.settling = false;
    balance.status_valid = false;
    if(model) {
        model->balancing_active = false;
    }
}

// Have the state machine ask for nothing; end_session also drops what it
// still meant to balance
static void balance_hold(bms_model_t *model, bool end_session) {
    balancing_sm_t *balancing_sm = &model->balancing_sm;
    pause_balancing(balancing_sm);
    balancing_sm->is_pause_cycle = false;
    if(end_session) {
        memset(balancing_sm->balance_time_remaining, 0, sizeof(balancing_sm->balance_time_remaining));
        if(balancing_sm->state != BALANCING_STATE_IDLE) {
            state_transition((sm_t*)balancing_sm, BALANCING_STATE_IDLE);
        }
    }
}

// Once a cycle, after its reads
static void balance_step(bms_model_t *model) {
    uint16_t inputs[NUM_MODULES];
    bool any = false;

    if(!balance.enabled) {
        balance_hold(model, true);
    } else if(link.cycle_failed || model->bmb_diag.presence_mismatch) {
        // Not on a cycle that couldn't read the pack, nor on a pack that
        // isn't the one the cell map describes
        balance_hold(model, false);
    } else {
        // (it also counts down the cycles each cell still has to go)
        balancing_sm_tick(model);
        // Whatever it asks, nothing is armed in slow mode: the chips are
        // about to be put to sleep
        any = !model->cell_voltage_slow_mode &&
            balance_plan(model->balancing_sm.balance_request_mask, inputs);
    }

    if(any) {
        balance_send(inputs);
    } else if(balance.may_run) {
        balance_send_stop();
    }
}

// The chips' own account, while it matters: makes sure a stop arrived
static void balance_check(void) {
    if(!balance.may_run) {
        return;
    }
    bool timers_over = !balance.armed && millis() - balance.armed_millis > BALANCE_TIMER_MS * 3 / 2;

    if(!read_all(BQ796XX_REG_BAL_STAT, 1, 0x0700000000000000)) {
        balance.status_valid = false;
        if(timers_over) {
            balance.may_run = false;
        }
        return;
    }

    bool running = false;
    bool paused = false;
    bool refused = false;
    for(int position=0; position<NUM_MODULES; position++) {
        uint8_t status = replies[position].data[0];
        balance.status[position] = status;
        running = running || (status & BQ796XX_BAL_STAT_CB_RUN);
        paused = paused || ((status & BQ796XX_BAL_STAT_CB_RUN) &&
            (status & (BQ796XX_BAL_STAT_CB_INPAUSE | BQ796XX_BAL_STAT_OT_PAUSE_DET)));
        refused = refused || (balance.inputs[position] && (status & BQ796XX_BAL_STAT_INVALID_CBCONF));
    }
    balance.status_valid = true;
    balance.status_millis = millis();

    if(refused) {
        balance.refused++;
        if(!balance.warned_refused) {
            warning_printf("BQ796xx: a chip refuses its balancing inputs (bq bal shows which)\n");
        }
    }
    balance.warned_refused = refused;

    if(balance.armed) {
        return;
    }
    if(!running) {
        balance.may_run = false;
        balance.warned_still_running = false;
    } else if(timers_over && !paused) {
        // The timers ended long ago, so the flag doesn't mean what we take it
        // to. (Not so for a chip paused for heat: its timers stand still, and
        // it would start again once it cools.)
        if(!balance.warned_still_running) {
            warning_printf("BQ796xx: a chip still reports balancing %ds after it was stopped\n",
                (int)((millis() - balance.armed_millis) / 1000));
            balance.warned_still_running = true;
        }
        balance.may_run = false;
    } else {
        // The stop didn't arrive everywhere
        balance.repeated_stops++;
        balance_send_stop();
    }
}

// Wake the chips we put to sleep. A SLEEP to ACTIVE tone keeps their
// addresses and settings, but the link needs its dummy frames again. The ADC
// was frozen in SLEEP and carries on by itself, reading wrong until the level
// shifters have settled; it is started afresh once they have.
//
// True if every chip then says its ADC runs. Its result registers kept their
// values through SLEEP, so a chip whose ADC didn't restart would go on
// answering with old readings, with nothing in them to show it.
static bool wake_from_sleep(void) {
    static bq796xx_reply_t dummy[NUM_MODULES];
    const uint8_t zeros[8] = {0};
    uint32_t tone_us = bq796xx_phy_now_us();
    bq796xx_phy_send_tone(true, BQ796XX_TONE_SLEEP_TO_ACTIVE);
    // Up to 230us per device to pass the tone on
    sleep_us(250 * NUM_MODULES);
    bq796xx_write(BQ796XX_REQ_STACK_WRITE, 0, BQ796XX_REG_OTP_ECC_DATAIN1, zeros, 8);
    bq796xx_read(BQ796XX_REQ_STACK_READ, 0, BQ796XX_REG_OTP_ECC_DATAIN1, 8, dummy, NUM_MODULES);
    // The top chip entered ACTIVE last
    uint32_t settle_us = 250 * NUM_MODULES + BQ796XX_AFE_SETTLE_US + 500;
    uint32_t since_us = bq796xx_phy_now_us() - tone_us;
    if(since_us < settle_us) {
        sleep_us(settle_us - since_us);
    }
    bq796xx_start_adc();
    // The flags the wake sets would mark this cycle's responses (see "Fault
    // flags"): clear them before the reads
    clear_faults();

    if(!read_all(BQ796XX_REG_DEV_STAT, 1, 0x0800000000000000)) {
        return false;
    }
    uint32_t stopped = 0;
    for(int position=0; position<NUM_MODULES; position++) {
        if(!(replies[position].data[0] & BQ796XX_DEV_STAT_MAIN_RUN)) {
            stopped |= 1u << position;
        }
    }
    if(stopped) {
        count_bms_event(ERR_BMB_READ_ERROR, 0x0900000000000000 | stopped);
        return false;
    }
    return true;
}

void bq796xx_tick(bms_model_t *model) {
    if(!bq796xx_auto) {
        return;
    }

    if(bmb3y_should_stop(model)) {
        // Cells too low to keep feeding the chips: shut them down and stay
        // quiet (the stale cell voltages raise their own fault)
        if(link.state == LINK_WAKING && timestep() - link.wake_timestep < WAKE_WAIT_STEPS) {
            // Woken a moment ago: they can't hear us until the tone has
            // passed up the chain
            return;
        }
        if(link.state != LINK_SHUTDOWN) {
            if(link.state == LINK_ASLEEP) {
                wake_from_sleep();
            }
            // Nothing balances in SHUTDOWN, but don't rely on the mode change
            balance_send_stop();
            bq796xx_write_byte(BQ796XX_REQ_BROADCAST_WRITE, 0, BQ796XX_REG_CONTROL1,
                direction_bits() | BQ796XX_CONTROL1_GOTO_SHUTDOWN);
            if(BQ796XX_REVERSE && link.state != LINK_UP && link.state != LINK_ASLEEP) {
                // Chips that were reset (woken, or lost) still face the other
                // way, and only take this request type from our end
                bq796xx_write_byte(BQ796XX_REQ_BROADCAST_WRITE_REVERSE, 0, BQ796XX_REG_CONTROL1,
                    BQ796XX_CONTROL1_DIR_SEL | BQ796XX_CONTROL1_GOTO_SHUTDOWN);
            }
            balance_hold(model, false);
            balance_forget(model);
        }
        link.state = LINK_SHUTDOWN;
        return;
    }

    const int slow_period_mask = BMB3Y_SLOW_MODE_PERIOD_MS / TIMESTEP_PERIOD_MS - 1;
    bool want_slow = bmb3y_should_use_slow_mode(model);
    if(want_slow && !model->cell_voltage_slow_mode) {
        info_printf("BQ796xx entering slow mode\n");
        model->cell_voltage_slow_mode = true;
    }
    // The chips sleep between slow cycles only while slow mode is still
    // wanted and the chain is well. Wanted no more, the next cycle starts at
    // once (slow mode itself ends on its fresh readings); a cycle that failed,
    // or a chain that is down, is dealt with at the fast rate, long before
    // the slow-mode readings go stale.
    bool slow_cycles = want_slow && model->cell_voltage_slow_mode && link.failed_cycles == 0 &&
        (link.state == LINK_UP || link.state == LINK_ASLEEP);
    int period_mask = slow_cycles ? slow_period_mask : 0x3f;

    int step = (int)((timestep() + (uint32_t)link.timestep_offset) & (uint32_t)period_mask);
    if(period_mask != link.period_mask) {
        // Entering or leaving slow mode: start a fresh cycle now
        link.timestep_offset = (link.timestep_offset - step) & period_mask;
        step = 0;
        link.period_mask = period_mask;
    } else if(step == STEP_PAUSE_END && link.state == LINK_UP && model->balancing_sm.is_pause_cycle) {
        // The state machine stopped balancing in this cycle to get readings
        // it can use: take them now instead of waiting the cycle out
        link.timestep_offset = (link.timestep_offset - step) & period_mask;
        step = 0;
    }

    if(link.state == LINK_WAKING) {
        if(timestep() - link.wake_timestep < WAKE_WAIT_STEPS) {
            return;
        }
        if(bring_up()) {
            info_printf("BQ796xx: chain of %d up\n", NUM_MODULES);
            link.state = LINK_UP;
            link.failed_cycles = 0;
            // Line the cycle up so the first read comes a step from now, once
            // the ADCs have settled and converted
            link.timestep_offset = (link.timestep_offset - step) & period_mask;
            link.cycle_failed = false;
        } else {
            link.state = LINK_DOWN;
        }
        return;
    }

    if(step == STEP_START) {
        link.cycle_failed = false;
        if(link.state == LINK_DOWN || link.state == LINK_SHUTDOWN) {
            // (the tone resets the chips, their balancing registers included)
            bq796xx_send_wake();
            balance_hold(model, false);
            balance_forget(model);
            link.wake_timestep = timestep();
            link.state = LINK_WAKING;
        } else if(link.state == LINK_ASLEEP) {
            if(wake_from_sleep()) {
                link.state = LINK_UP;
            } else {
                // Start them afresh: a wake tone resets the chips, ADC and all
                error_printf("BQ796xx: the chain didn't come back from sleep, starting it again\n");
                link.state = LINK_DOWN;
            }
        }
        return;
    }
    if(link.state != LINK_UP) {
        return;
    }

    if(step == STEP_CELLS) {
        // These readings were taken with whatever the chips were last told
        // to balance
        model->balancing_active = balance_skews_readings();
        if(!read_cells(model)) {
            link.cycle_failed = true;
        }
    } else if(step == STEP_THERMISTORS) {
        if(!read_thermistors(model)) {
            link.cycle_failed = true;
        }
    } else if(step == STEP_DIE_TEMPS) {
        if(!read_die_temperatures(model)) {
            link.cycle_failed = true;
        }
        if(!link.cycle_failed) {
            check_faults();
        }

        if(link.cycle_failed) {
            if(++link.failed_cycles > MAX_FAILED_CYCLES) {
                error_printf("BQ796xx: chain lost, starting it again\n");
                link.state = LINK_DOWN;
            }
        } else {
            link.failed_cycles = 0;
            if(model->cell_voltage_slow_mode && !want_slow && !model->balancing_active) {
                // Leave slow mode on fresh readings only (stored this cycle)
                model->cell_voltage_slow_mode = false;
                info_printf("BQ796xx exiting slow mode\n");
            }
        }
    } else if(step == STEP_BALANCE) {
        balance_step(model);
    } else if(step == STEP_BALANCE_CHECK) {
        balance_check();
    } else if(step == STEP_SLEEP && slow_cycles) {
        if(balance.may_run) {
            // Balancing carries on in SLEEP. The state machine asks for
            // nothing in slow mode, so this is only for a stop that couldn't
            // be confirmed.
            balance_send_stop();
        }
        bq796xx_write_byte(BQ796XX_REQ_BROADCAST_WRITE, 0, BQ796XX_REG_CONTROL1,
            direction_bits() | BQ796XX_CONTROL1_GOTO_SLEEP);
        link.state = LINK_ASLEEP;
    }
}

void bq796xx_link_reset(void) {
    link.state = LINK_DOWN;
    link.failed_cycles = 0;
    balance_forget(NULL);
}

// Whether the chips may hear a stop: anything but asleep or shut down by us.
// (With the cycle off, the console may have started them by hand.)
static bool chain_may_hear(void) {
    return link.state != LINK_ASLEEP && link.state != LINK_SHUTDOWN;
}

void bq796xx_balancing_halt(bms_model_t *model) {
    balance_hold(model, false);
    if(chain_may_hear()) {
        // Whether we think anything is armed or not: `bq w` may have armed it
        balance_send_stop();
    }
    model->balancing_active = false;
}

void bq796xx_balancing_enable(bms_model_t *model, bool enable) {
    balance.enabled = enable;
    if(!enable) {
        balance_hold(model, true);
        if(chain_may_hear()) {
            balance_send_stop();
        }
    }
}

bool bq796xx_balancing_enabled(void) {
    return balance.enabled;
}

uint16_t bq796xx_balancing_inputs(int position) {
    return position >= 0 && position < NUM_MODULES ? balance.inputs[position] : 0;
}

void bq796xx_print_balancing(const bms_model_t *model) {
    const balancing_sm_t *balancing_sm = &model->balancing_sm;
    uint32_t cell_presence_mask[] = CELL_PRESENCE_MASK;

    int cells_waiting = 0;
    for(int cell=0; cell<NUM_CELLS; cell++) {
        cells_waiting += balancing_sm->balance_time_remaining[cell] > 0;
    }
    info_printf("bq bal: %s, state machine %s (%d cells with time left%s), link %s\n",
        balance.enabled ? "on" : "OFF (bq bal on allows it again)",
        balancing_sm->state == BALANCING_STATE_ACTIVE ? "active" : "idle", cells_waiting,
        balancing_sm->is_pause_cycle ? ", pausing for a reading" : "", bq796xx_link_state_name());

    if(!balance.armed) {
        info_printf("bq bal: nothing armed%s\n",
            balance.may_run ? ", stop sent but not yet confirmed by the chips" : "");
    }
    for(int position=0; position<NUM_MODULES; position++) {
        uint8_t status = balance.status_valid ? balance.status[position] : 0;
        if(balance.inputs[position] == 0 && status == 0) {
            continue;
        }
        char inputs[BQ796XX_CELLS_PER_DEVICE * 3 + 8] = "";
        char cells[BQ796XX_CELLS_PER_DEVICE * 4 + 8] = "";
        size_t inputs_len = 0, cells_len = 0;
        for(int input=1; input<=BQ796XX_MAPPED_INPUTS; input++) {
            if(((balance.inputs[position] >> (input - 1)) & 1) == 0) {
                continue;
            }
            int cell = bmb3y_logical_index(cell_presence_mask, bq796xx_physical_index(position, input));
            inputs_len += (size_t)snprintf(&inputs[inputs_len], sizeof(inputs) - inputs_len, " %d", input & 0x1f);
            cells_len += (size_t)snprintf(&cells[cells_len], sizeof(cells) - cells_len, " %d", cell & 0x7f);
        }
        char flags[80] = "";
        if(balance.status_valid) {
            snprintf(flags, sizeof(flags), ", status 0x%02x%s%s%s%s%s%s", status,
                (status & BQ796XX_BAL_STAT_CB_RUN) ? " running" : "",
                (status & BQ796XX_BAL_STAT_CB_INPAUSE) ? " paused" : "",
                (status & BQ796XX_BAL_STAT_OT_PAUSE_DET) ? " hot" : "",
                (status & BQ796XX_BAL_STAT_INVALID_CBCONF) ? " REFUSED" : "",
                (status & BQ796XX_BAL_STAT_CB_DONE) ? " done" : "",
                (status & BQ796XX_BAL_STAT_ABORTFLT) ? " aborted" : "");
        }
        info_printf("BQ %d: inputs%s (cells%s)%s\n", position,
            inputs_len ? inputs : " none", cells_len ? cells : " none", flags);
    }
    if(balance.status_valid) {
        info_printf("bq bal: status read %lu ms ago\n", (unsigned long)(millis() - balance.status_millis));
    }
    info_printf("bq bal: %lu starts, %lu stops (%lu sent again), %lu refusals, %lu requests dropped\n",
        (unsigned long)balance.starts, (unsigned long)balance.stops, (unsigned long)balance.repeated_stops,
        (unsigned long)balance.refused, (unsigned long)balance.dropped_requests);
}

const char *bq796xx_link_state_name(void) {
    static const char *const names[] = {"down", "waking", "up", "asleep", "shut down"};
    return names[link.state];
}

void bq796xx_print_physical_cells(void) {
    // Inputs with a cell in the profile are marked with *, ---- is no reading
    uint32_t cell_presence_mask[] = CELL_PRESENCE_MASK;
    for(int position=0; position<NUM_MODULES; position++) {
        char line[24 + BQ796XX_CELLS_PER_DEVICE * 7];
        int len = snprintf(line, sizeof(line), "BQ %d:", position);
        for(int input=1; input<=BQ796XX_CELLS_PER_DEVICE; input++) {
            int physical_index = bq796xx_physical_index(position, input);
            bool mapped = physical_index >= 0 && bmb3y_logical_index(cell_presence_mask, physical_index) >= 0;
            int16_t mV = input_mV[position][input - 1];
            if(mV == CELL_MV_NOT_READ) {
                len += snprintf(&line[len], sizeof(line) - (size_t)len, " %c-----", mapped ? '*' : ' ');
            } else {
                len += snprintf(&line[len], sizeof(line) - (size_t)len, " %c%5d", mapped ? '*' : ' ', mV);
            }
        }
        info_printf("%s\n", line);
    }
}

void bq796xx_print_temperatures(const bms_model_t *model) {
    // Every GPIO as its divider ratio in percent, and as a temperature where
    // the profile lists a thermistor (#n) or the ratio could be one
    info_printf("Thermistors (profile lists %d), die temperatures, link %s:\n", NUM_THERMISTORS, bq796xx_link_state_name());
    for(int position=0; position<NUM_MODULES; position++) {
        char line[200];
        int len = snprintf(line, sizeof(line), "BQ %d:", position);
        for(int gpio=1; gpio<=BQ796XX_GPIOS_PER_DEVICE; gpio++) {
            float ratio = (float)gpio_ratio_e4[position][gpio - 1] / 10000.0f;
            int index = bq796xx_thermistor_index(THERMISTOR_PRESENCE_BY_MODULE, position, gpio);
            char listed[8] = "";
            if(index >= 0) {
                snprintf(listed, sizeof(listed), "#%d", index);
            }
            if(bq796xx_ntc_ratio_valid(ratio)) {
                int dC = bq796xx_ntc_ratio_to_dC(ratio);
                len += snprintf(&line[len], sizeof(line) - (size_t)len, " %d=%s%d.%dC(%d%%%s)", gpio,
                    dC < 0 ? "-" : "", abs(dC) / 10, abs(dC) % 10, (int)(ratio * 100.0f), listed);
            } else {
                len += snprintf(&line[len], sizeof(line) - (size_t)len, " %d=--(%d%%%s)", gpio, (int)(ratio * 100.0f), listed);
            }
        }
        int die = model->bmb_die_temperatures_raw_dC[position];
        snprintf(&line[len], sizeof(line) - (size_t)len, " die=%s%d.%dC", die < 0 ? "-" : "", abs(die) / 10, abs(die) % 10);
        info_printf("%s\n", line);
    }
}
