// The BQ796xx automatic cycle (bq796xx_tick), against a simulated daisy chain:
// chips that need a wake tone and time to pass it on, take their addresses
// one frame each, answer stack reads from the top down, balance on their own
// timers, and can be put to sleep, shut down, or made to misbehave.
//
// Built twice per chain direction: with a stand-in for the balancing state
// machine that asks for exactly what a test tells it to, and (with
// BQ796XX_TEST_REAL_BALANCING) with the real one.

#include <stddef.h>
#include <setjmp.h>
#include <stdarg.h>
#include <cmocka.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "drivers/bq796xx/bq796xx.h"
#include "drivers/bq796xx/bq796xx_cells.h"
#include "drivers/bq796xx/bq796xx_phy.h"
#include "drivers/bmb3y/bmb3y_cells.h"
#include "app/model.h"
#include "sys/events/events.h"
#include "sys/logging/logging.h"
#include "config/limits.h"

// The direction this build of the driver uses (set by the test build), and
// its default first address
#ifndef BQ796XX_REVERSE
#define BQ796XX_REVERSE 0
#endif
#define BQ796XX_REVERSE_FOR_TEST BQ796XX_REVERSE
#define BQ796XX_FIRST_ADDRESS_FOR_TEST 1

void logging_printf(log_level_t level, const char *format, ...) {
    (void)level;
    (void)format;
}

millis_t stored_millis = 0;
millis64_t stored_millis64 = 0;
uint32_t stored_timestep = 0;

// Simulated time, moved on by the driver's sleeps and its waiting for replies
static uint32_t now_us;

void sleep_us(uint64_t us) { now_us += (uint32_t)us; }
void sleep_ms(uint32_t ms) { now_us += ms * 1000; }
uint32_t bq796xx_phy_now_us(void) { return now_us; }
void bq796xx_phy_get_stats(bq796xx_phy_stats_t *stats) { memset(stats, 0, sizeof(*stats)); }
size_t bq796xx_phy_rx_since_reset(uint8_t *out, size_t max_len) { (void)out; (void)max_len; return 0; }
uint32_t time_us_32(void) { return now_us; }

bq796xx_phy_config_t bq796xx_phy_config;

bms_model_t model;

#ifndef BQ796XX_TEST_REAL_BALANCING
// The balancing state machine's stand-in: asks for the cells in sm_request,
// and for nothing in every cycle after sm_pause_after of them (0: never)
static uint32_t sm_request[4];
static int sm_pause_after;
static int sm_cycles_since_pause;
static int sm_ticks;

void balancing_sm_tick(bms_model_t *model) {
    balancing_sm_t *balancing_sm = &model->balancing_sm;
    sm_ticks++;
    balancing_sm->is_pause_cycle = sm_pause_after > 0 && sm_cycles_since_pause++ == sm_pause_after;
    if(balancing_sm->is_pause_cycle) {
        sm_cycles_since_pause = 0;
        memset(balancing_sm->balance_request_mask, 0, sizeof(balancing_sm->balance_request_mask));
    } else {
        memcpy(balancing_sm->balance_request_mask, sm_request, sizeof(sm_request));
    }
}

void pause_balancing(balancing_sm_t *balancing_sm) {
    memset(balancing_sm->balance_request_mask, 0, sizeof(balancing_sm->balance_request_mask));
}

static void request_cell(int cell) {
    sm_request[cell / 32] |= 1u << (cell % 32);
}
#endif

static bool any_fet_on(void);
static uint32_t us_since_a_fet_was_on(void);

// What the driver stores in the model
static int16_t stored_cell_mV[120];
static int cells_stored;
static int16_t stored_thermistor_dC[THERMISTOR_ARRAY_LEN];
static bool stored_thermistor_valid[THERMISTOR_ARRAY_LEN];
static int thermistors_stored;
static int16_t stored_die_dC[NUM_MODULES];
static int dies_stored;

void store_cell_voltage(bms_model_t *model, uint8_t logical_index, int16_t voltage_mV) {
    // Whatever a test is about: a reading is never stored that was taken
    // while a cell was being bled, or before the cells had settled after it
    assert_false(any_fet_on());
    assert_true(us_since_a_fet_was_on() >= 150000);

    model->cell_voltages_mV[logical_index] = voltage_mV;
    stored_cell_mV[logical_index] = voltage_mV;
    cells_stored++;
}
void store_thermistor_temperature(bms_model_t *model, uint8_t thermistor_index, int16_t temp_dC, bool valid) {
    (void)model;
    stored_thermistor_dC[thermistor_index] = temp_dC;
    stored_thermistor_valid[thermistor_index] = valid;
    thermistors_stored++;
}
void store_bmb_die_temperature(bms_model_t *model, uint8_t module_index, int16_t temp_dC) {
    (void)model;
    stored_die_dC[module_index] = temp_dC;
    dies_stored++;
}

// --- The simulated chain ---

#define QUEUE_FRAMES (NUM_MODULES + 1)
#define TSREF_RAW 0x7311 // 5.0V

static struct {
    // State of the chips (they all share it, bar the addresses)
    bool awake;            // false: shut down, needs a wake tone
    bool asleep;
    uint32_t ready_us;     // the wake tone has reached the last chip
    bool reverse;          // DIR_SEL
    int next_to_address;   // chip that takes the next address frame, or -1
    uint8_t address[NUM_MODULES];
    bool addressed[NUM_MODULES];
    int top_position;      // chip told it is top of the stack, or -1
    bool adc_running;
    bool adc_has_results;  // the result registers hold readings (cleared by a reset)
    bool adc_frozen;       // stopped by SLEEP: SLEEP to ACTIVE sets it going again
    int cell_offset_mV;    // what the cells have drifted by
    int frozen_offset_mV;  // and had, when the ADC last stopped
    int16_t tsref_raw;
    uint16_t address_reg;  // register the addresses were written to

    // Balancing, per chip and input (index input - 1): the timer registers,
    // and what the last BAL_GO made of them
    uint8_t cb_timer[NUM_MODULES][BQ796XX_CELLS_PER_DEVICE];
    bool fet_armed[NUM_MODULES][BQ796XX_CELLS_PER_DEVICE];
    uint32_t fet_off_us[NUM_MODULES][BQ796XX_CELLS_PER_DEVICE];
    bool cb_refused[NUM_MODULES]; // INVALID_CBCONF
    bool cb_started[NUM_MODULES];
    bool fet_seen_on;
    uint32_t fet_last_seen_on_us;

    // Misbehaviour
    int silent_position;   // this chip (and so every chip below it) doesn't answer
    int16_t unmapped_input_mV; // what input 16 reads
    int16_t empty_input_mV;    // what an input without a cell reads
    bool deaf;             // nothing we send arrives, tones included
    int lose_bal_go;       // this many BAL_GO writes don't arrive
    bool no_balance_status; // reads of BAL_STAT go unanswered
    int lose_adc_go;       // this many ADC_CTRL1 writes don't arrive
    bool adc_stays_frozen; // the ADC doesn't carry on after SLEEP to ACTIVE
    bool miss_sleep_to_active; // the chips don't hear SLEEP to ACTIVE tones
    bool hot;              // every chip's die is above 105C: balancing paused, timers stopped
    // Fault flags (FAULT_SUMMARY), and the flags every chip sets on each SLEEP
    // to ACTIVE (as the pack's do: a corrected OTP bit and comm bits, 0x30)
    uint8_t fault_summary[NUM_MODULES];
    uint8_t flags_on_wake;
    // The customer CRC: what the chip computes (GPIO_CONF changes it) and what
    // it expects (CUST_CRC_HI/LO). While they differ FAULT_OTP[CUST_CRC] is set.
    uint16_t crc_rslt[NUM_MODULES], cust_crc[NUM_MODULES];
    uint8_t fault_otp[NUM_MODULES];
    // The other fault registers read here: FAULT_SYS, FAULT_COMP_MISC,
    // FAULT_PWR1-3. Flags in persistent_* come back after every clear (a
    // broken chip; a reset doesn't help either). What a wake sets besides
    // flags_on_wake (the pack's chips: SEC_DET, AVDD_OSC).
    uint8_t fault_sys[NUM_MODULES], fault_misc[NUM_MODULES], fault_pwr[NUM_MODULES][3];
    uint8_t persistent_otp[NUM_MODULES], persistent_misc[NUM_MODULES], persistent_pwr1[NUM_MODULES];
    uint8_t otp_on_wake, pwr1_on_wake;
    // The configuration bring_up writes, as each chip holds it, and a chip
    // that misses the next ADC_CONF1 write (-1: none)
    uint8_t gpio_conf[NUM_MODULES][4];
    uint8_t adc_conf1_chip[NUM_MODULES];
    int miss_adc_conf1_on;
    // The cell filter: its cut-off (ADC_CONF1, customer OTP space, as last
    // written to all), whether the running ADC filters and since when, and
    // whether its buffer needs the stop (a GO with LPF_VCELL_EN 0) before the
    // next filtered start; without it the chip flags LPF_FAIL
    uint8_t adc_conf1;
    bool lpf_on;
    bool lpf_needs_stop;
    uint32_t adc_started_us;
    int lpf_restarts_without_stop; // a filtered start without the stop first
    int reads_before_lpf_settled;  // cell reads within 5 ms of a filtered start
    // SLEEP to ACTIVE: when the last tone went out, and the shortest time from
    // a tone to the ADC start that followed it
    uint32_t sleep_to_active_us;
    bool start_after_wake_pending;
    uint32_t shortest_wake_to_adc_us;

    // What the driver did
    int fault_resets, crc_writes;
    int cell_reads_with_flags; // cell reads answered while a chip had a flag set (marked responses)
    int wake_tones, sleep_to_active_tones, sleeps, shutdowns, commands;
    int commands_while_not_ready;
    int bal_go, bal_go_lost, refusals;
    int most_fets_on_a_chip;
    bool empty_input_armed;   // a timer set on an input without a cell
    int fets_on_at_sleep, fets_on_at_shutdown;

    // Frames waiting to be received: the echo, then the replies
    uint8_t queue[QUEUE_FRAMES][BQ796XX_MAX_RESPONSE_LEN];
    size_t queue_len[QUEUE_FRAMES];
    int queued, taken;
} chain;

static void chain_reset_chips(void) {
    chain.reverse = false;
    chain.next_to_address = -1;
    memset(chain.addressed, 0, sizeof(chain.addressed));
    chain.top_position = -1;
    chain.adc_running = false;
    chain.adc_has_results = false;
    chain.adc_frozen = false;
    chain.asleep = false;
    memset(chain.cb_timer, 0, sizeof(chain.cb_timer));
    memset(chain.fet_armed, 0, sizeof(chain.fet_armed));
    memset(chain.cb_refused, 0, sizeof(chain.cb_refused));
    memset(chain.cb_started, 0, sizeof(chain.cb_started));
    // A reset reloads OTP: computed and expected CRC agree
    for(int p=0; p<NUM_MODULES; p++) {
        chain.crc_rslt[p] = chain.cust_crc[p] = 0x31F3;
    }
    memset(chain.fault_otp, 0, sizeof(chain.fault_otp));
    memset(chain.fault_sys, 0, sizeof(chain.fault_sys));
    memset(chain.fault_misc, 0, sizeof(chain.fault_misc));
    memset(chain.fault_pwr, 0, sizeof(chain.fault_pwr));
    memset(chain.gpio_conf, 0, sizeof(chain.gpio_conf));
    memset(chain.adc_conf1_chip, 0, sizeof(chain.adc_conf1_chip));
    chain.adc_conf1 = 0;
    chain.lpf_on = false;
    chain.lpf_needs_stop = false;
}

// The chips' background checks: a CRC mismatch, or a persistent fault, sets
// its flag again at once
static void chain_check_crc(void) {
    for(int p=0; p<NUM_MODULES; p++) {
        chain.fault_otp[p] |= chain.persistent_otp[p];
        chain.fault_misc[p] |= chain.persistent_misc[p];
        chain.fault_pwr[p][0] |= chain.persistent_pwr1[p];
        if(chain.fault_otp[p]) {
            chain.fault_summary[p] |= BQ796XX_FAULT_SUMMARY_OTP;
        }
        if(chain.fault_misc[p]) {
            chain.fault_summary[p] |= BQ796XX_FAULT_SUMMARY_COMP_ADC;
        }
        if(chain.fault_pwr[p][0] || chain.fault_pwr[p][1] || chain.fault_pwr[p][2]) {
            chain.fault_summary[p] |= BQ796XX_FAULT_SUMMARY_PWR;
        }
        if(chain.fault_sys[p]) {
            chain.fault_summary[p] |= BQ796XX_FAULT_SUMMARY_SYS;
        }
        if(chain.crc_rslt[p] != chain.cust_crc[p]) {
            chain.fault_otp[p] |= BQ796XX_FAULT_OTP_CUST_CRC;
            chain.fault_summary[p] |= BQ796XX_FAULT_SUMMARY_OTP;
        }
    }
}

// Whether the profile has a cell on a chip's input
static bool input_has_cell(int position, int input) {
    uint32_t presence[] = CELL_PRESENCE_MASK;
    int physical_index = bq796xx_physical_index(position, input);
    return physical_index >= 0 && bmb3y_logical_index(presence, physical_index) >= 0;
}

// An input is balancing from the BAL_GO that armed it until its timer runs
// out, asleep or not, as long as the chip is powered. Its FET is on unless the
// chip is paused for heat (which also stops the timer: see tick()).
static bool input_balancing(int position, int input) {
    return chain.awake && input >= 1 && input <= BQ796XX_CELLS_PER_DEVICE &&
        chain.fet_armed[position][input - 1] &&
        (int32_t)(chain.fet_off_us[position][input - 1] - now_us) > 0;
}

static bool fet_on(int position, int input) {
    return !chain.hot && input_balancing(position, input);
}

static int fets_on_chip(int position) {
    int count = 0;
    for(int input=1; input<=BQ796XX_CELLS_PER_DEVICE; input++) {
        count += fet_on(position, input);
    }
    return count;
}

static int fets_on(void) {
    int count = 0;
    for(int p=0; p<NUM_MODULES; p++) {
        count += fets_on_chip(p);
    }
    return count;
}

static bool any_fet_on(void) {
    return fets_on() > 0;
}

// Called whenever something happens, to keep track of when FETs were on
static void chain_watch(void) {
    if(any_fet_on()) {
        chain.fet_seen_on = true;
        chain.fet_last_seen_on_us = now_us;
    }
}

static uint32_t us_since_a_fet_was_on(void) {
    return chain.fet_seen_on ? now_us - chain.fet_last_seen_on_us : UINT32_MAX;
}

static uint32_t cb_timer_us(uint8_t code) {
    switch(code) {
        case BQ796XX_CB_TIME_10S: return 10000000;
        case BQ796XX_CB_TIME_30S: return 30000000;
        case BQ796XX_CB_TIME_60S: return 60000000;
        case BQ796XX_CB_TIME_300S: return 300000000;
        default:
            fail_msg("balance timer code 0x%02x: longer than this driver should use", code);
            return 0;
    }
}

// BAL_GO: the chip takes its timer registers as they are now. In manual
// control (and with NO_ADJ_CB set, as these chips have it) it refuses more
// than eight armed inputs, and two next to each other.
static void chip_balance_go(int position, uint8_t control) {
    assert_int_equal(control, BQ796XX_BAL_CTRL2_BAL_GO);
    chain_watch();

    int armed = 0;
    bool neighbours = false;
    for(int input=1; input<=BQ796XX_CELLS_PER_DEVICE; input++) {
        if(chain.cb_timer[position][input - 1] == 0) {
            continue;
        }
        armed++;
        neighbours = neighbours || (input > 1 && chain.cb_timer[position][input - 2] != 0);
        if(!input_has_cell(position, input)) {
            chain.empty_input_armed = true;
        }
    }
    chain.cb_refused[position] = armed > BQ796XX_CB_MAX_INPUTS || neighbours;
    if(chain.cb_refused[position]) {
        chain.refusals++;
        armed = 0;
    }
    chain.cb_started[position] = armed > 0;
    for(int input=1; input<=BQ796XX_CELLS_PER_DEVICE; input++) {
        uint8_t code = chain.cb_timer[position][input - 1];
        chain.fet_armed[position][input - 1] = armed > 0 && code != 0;
        if(chain.fet_armed[position][input - 1]) {
            chain.fet_off_us[position][input - 1] = now_us + cb_timer_us(code);
        }
    }
    if(armed > chain.most_fets_on_a_chip) {
        chain.most_fets_on_a_chip = armed;
    }
    chain_watch();
}

static uint8_t chip_balance_status(int position) {
    uint8_t status = 0;
    if(chain.cb_refused[position]) {
        status |= BQ796XX_BAL_STAT_INVALID_CBCONF;
    }
    bool balancing = false;
    for(int input=1; input<=BQ796XX_CELLS_PER_DEVICE; input++) {
        balancing = balancing || input_balancing(position, input);
    }
    if(balancing) {
        status |= BQ796XX_BAL_STAT_CB_RUN;
        if(chain.hot) {
            status |= BQ796XX_BAL_STAT_CB_INPAUSE | BQ796XX_BAL_STAT_OT_PAUSE_DET;
        }
    } else if(chain.cb_started[position]) {
        status |= BQ796XX_BAL_STAT_CB_DONE;
    }
    return status;
}

static void chain_power_on(void) {
    memset(&chain, 0, sizeof(chain));
    chain_reset_chips();
    chain.silent_position = -1;
    chain.unmapped_input_mV = -14;
    chain.empty_input_mV = 450;
    chain.tsref_raw = TSREF_RAW;
    chain.miss_adc_conf1_on = -1;
    chain.shortest_wake_to_adc_us = UINT32_MAX;
}

// The ADC stops: the result registers keep what it last read
static void chain_adc_stop(void) {
    if(chain.adc_running) {
        chain.frozen_offset_mV = chain.cell_offset_mV;
    }
    chain.adc_running = false;
}

static void chain_adc_start(void) {
    chain.adc_running = true;
    chain.adc_has_results = true;
}

static void queue_frame(const uint8_t *frame, size_t len) {
    assert_true(chain.queued < QUEUE_FRAMES);
    memcpy(chain.queue[chain.queued], frame, len);
    chain.queue_len[chain.queued] = len;
    chain.queued++;
}

static void put16(uint8_t *data, int16_t value) {
    data[0] = (uint8_t)((uint16_t)value >> 8);
    data[1] = (uint8_t)value;
}

static int16_t mV_to_vcell(int mV) {
    return (int16_t)((mV * 100000 + (mV >= 0 ? 9536 : -9536)) / 19073);
}

// The cell a chip's input has, in mV, as the simulated pack has it
static int cell_mV(int position, int input) {
    return 3300 + 10 * position + input + chain.cell_offset_mV;
}

// And as the chip measures it: a cell being bled reads low, through the
// resistance of its sense wires, and its neighbours high
#define BLEED_SAG_mV 40
static int measured_cell_mV(int position, int input) {
    int mV = cell_mV(position, input);
    if(fet_on(position, input)) {
        mV -= BLEED_SAG_mV;
    }
    if(fet_on(position, input - 1) || fet_on(position, input + 1)) {
        mV += BLEED_SAG_mV / 2;
    }
    return mV;
}

#define DIE_RAW 1260 // 31.5C

// One register byte of the chip at `position`
static uint8_t chip_register(int position, uint16_t reg) {
    uint32_t presence[] = CELL_PRESENCE_MASK;
    uint8_t pair[2];

    if(reg >= BQ796XX_REG_VCELL16_HI && reg < BQ796XX_REG_VCELL16_HI + 2 * BQ796XX_CELLS_PER_DEVICE) {
        int input = BQ796XX_CELLS_PER_DEVICE - (reg - BQ796XX_REG_VCELL16_HI) / 2;
        int physical_index = bq796xx_physical_index(position, input);
        int16_t raw;
        if(!chain.adc_has_results) {
            raw = BQ796XX_ADC_NOT_READ;
        } else if(!chain.adc_running) {
            // What it read before it stopped
            raw = physical_index < 0 || bmb3y_logical_index(presence, physical_index) < 0 ? mV_to_vcell(chain.empty_input_mV) :
                mV_to_vcell(cell_mV(position, input) - chain.cell_offset_mV + chain.frozen_offset_mV);
        } else if(physical_index < 0) {
            raw = mV_to_vcell(chain.unmapped_input_mV);
        } else if(bmb3y_logical_index(presence, physical_index) >= 0) {
            raw = mV_to_vcell(measured_cell_mV(position, input));
        } else {
            raw = mV_to_vcell(chain.empty_input_mV);
        }
        put16(pair, raw);
        return pair[(reg - BQ796XX_REG_VCELL16_HI) % 2];
    }
    if(reg >= BQ796XX_REG_TSREF_HI && reg < BQ796XX_REG_TSREF_HI + 2) {
        put16(pair, chain.adc_has_results ? chain.tsref_raw : BQ796XX_ADC_NOT_READ);
        return pair[reg - BQ796XX_REG_TSREF_HI];
    }
    if(reg >= BQ796XX_REG_GPIO1_HI && reg < BQ796XX_REG_GPIO1_HI + 2 * BQ796XX_GPIOS_PER_DEVICE) {
        int gpio = 1 + (reg - BQ796XX_REG_GPIO1_HI) / 2;
        // A thermistor at 25C sits at half of TSREF; an unused GPIO near ground
        bool listed = bq796xx_thermistor_index(THERMISTOR_PRESENCE_BY_MODULE, position, gpio) >= 0;
        int16_t raw = listed ? (int16_t)(0.5f * chain.tsref_raw * BQ796XX_TSREF_UV_PER_LSB / BQ796XX_GPIO_UV_PER_LSB) : 0x0130;
        put16(pair, chain.adc_has_results ? raw : BQ796XX_ADC_NOT_READ);
        return pair[(reg - BQ796XX_REG_GPIO1_HI) % 2];
    }
    if(reg >= BQ796XX_REG_DIETEMP1_HI && reg < BQ796XX_REG_DIETEMP1_HI + 2) {
        put16(pair, chain.adc_has_results ? DIE_RAW : BQ796XX_ADC_NOT_READ);
        return pair[reg - BQ796XX_REG_DIETEMP1_HI];
    }
    if(reg == BQ796XX_REG_DEV_STAT) {
        return chain.adc_running ? BQ796XX_DEV_STAT_MAIN_RUN : 0;
    }
    if(reg == BQ796XX_REG_FAULT_SUMMARY) {
        return chain.fault_summary[position];
    }
    if(reg == BQ796XX_REG_FAULT_OTP) {
        return chain.fault_otp[position];
    }
    if(reg == BQ796XX_REG_FAULT_SYS) {
        return chain.fault_sys[position];
    }
    if(reg == BQ796XX_REG_FAULT_COMP_MISC) {
        return chain.fault_misc[position];
    }
    if(reg >= BQ796XX_REG_FAULT_PWR1 && reg < BQ796XX_REG_FAULT_PWR1 + 3) {
        return chain.fault_pwr[position][reg - BQ796XX_REG_FAULT_PWR1];
    }
    if(reg == BQ796XX_REG_ADC_CONF1) {
        return chain.adc_conf1_chip[position];
    }
    if(reg >= BQ796XX_REG_GPIO_CONF1 && reg < BQ796XX_REG_GPIO_CONF1 + 4) {
        return chain.gpio_conf[position][reg - BQ796XX_REG_GPIO_CONF1];
    }
    if(reg == BQ796XX_REG_CUST_CRC_RSLT_HI || reg == BQ796XX_REG_CUST_CRC_RSLT_HI + 1) {
        put16(pair, (int16_t)chain.crc_rslt[position]);
        return pair[reg - BQ796XX_REG_CUST_CRC_RSLT_HI];
    }
    if(reg == BQ796XX_REG_DIR0_ADDR || reg == BQ796XX_REG_DIR1_ADDR) {
        return chain.address[position];
    }
    if(reg == BQ796XX_REG_BAL_STAT) {
        return chip_balance_status(position);
    }
    if(reg >= BQ796XX_REG_CB_CELL16_CTRL && reg <= BQ796XX_REG_CB_CELL1_CTRL) {
        return chain.cb_timer[position][BQ796XX_REG_CB_CELL1_CTRL - reg];
    }
    return 0;
}

static bool chain_listening(void) {
    return chain.awake && !chain.asleep && now_us >= chain.ready_us;
}

static void chain_command(const uint8_t *frame, size_t len) {
    bq796xx_command_t cmd;
    assert_int_equal(bq796xx_parse_command(frame, len, &cmd), len);
    chain.commands++;
    chain_watch();
    if(chain.deaf) {
        return;
    }
    if(!chain_listening()) {
        chain.commands_while_not_ready++;
        return;
    }

    bool is_write = cmd.type == BQ796XX_REQ_SINGLE_WRITE || cmd.type == BQ796XX_REQ_STACK_WRITE ||
        cmd.type == BQ796XX_REQ_BROADCAST_WRITE || cmd.type == BQ796XX_REQ_BROADCAST_WRITE_REVERSE;

    // Ordinary frames only get in from the side the chips face
    if(cmd.type == BQ796XX_REQ_BROADCAST_WRITE_REVERSE) {
        if(cmd.reg == BQ796XX_REG_CONTROL1) {
            chain.reverse = cmd.data[0] & BQ796XX_CONTROL1_DIR_SEL;
            if(cmd.data[0] & BQ796XX_CONTROL1_GOTO_SHUTDOWN) {
                chain.fets_on_at_shutdown += fets_on();
                chain.awake = false;
                chain.shutdowns++;
            }
        } else if(cmd.reg == BQ796XX_REG_COMM_CTRL) {
            chain.top_position = -1;
        }
        return;
    }
    if(chain.reverse != (BQ796XX_REVERSE_FOR_TEST != 0)) {
        return;
    }

    if(is_write) {
        // The balancing registers: a write to one chip, or the same to all
        bool lost_bal_go = false;
        for(int i=0; i<cmd.len; i++) {
            uint16_t reg = (uint16_t)(cmd.reg + i);
            bool is_timer = reg >= BQ796XX_REG_CB_CELL16_CTRL && reg <= BQ796XX_REG_CB_CELL1_CTRL;
            bool is_go = reg == BQ796XX_REG_BAL_CTRL2 && (cmd.data[i] & BQ796XX_BAL_CTRL2_BAL_GO);
            if(is_go) {
                chain.bal_go++;
                if(chain.lose_bal_go > 0) {
                    chain.lose_bal_go--;
                    chain.bal_go_lost++;
                    lost_bal_go = true;
                }
            }
            for(int p=0; p<NUM_MODULES && (is_timer || is_go) && !lost_bal_go; p++) {
                if(cmd.type == BQ796XX_REQ_SINGLE_WRITE && !(chain.addressed[p] && chain.address[p] == cmd.dev)) {
                    continue;
                }
                if(is_timer) {
                    chain.cb_timer[p][BQ796XX_REG_CB_CELL1_CTRL - reg] = cmd.data[i];
                } else {
                    chip_balance_go(p, cmd.data[i]);
                }
            }
        }

        if(cmd.reg == BQ796XX_REG_CONTROL1 && cmd.type == BQ796XX_REQ_BROADCAST_WRITE) {
            uint8_t value = cmd.data[0];
            chain.reverse = value & BQ796XX_CONTROL1_DIR_SEL;
            if(value & BQ796XX_CONTROL1_ADDR_WR) {
                chain.next_to_address = 0;
            }
            if(value & BQ796XX_CONTROL1_GOTO_SLEEP) {
                // Balancing carries on in SLEEP
                chain.fets_on_at_sleep += fets_on();
                chain.asleep = true;
                // The ADC is frozen, and carries on after SLEEP to ACTIVE
                chain.adc_frozen = chain.adc_running;
                chain_adc_stop();
                chain.sleeps++;
            }
            if(value & BQ796XX_CONTROL1_GOTO_SHUTDOWN) {
                chain.fets_on_at_shutdown += fets_on();
                chain.awake = false;
                chain.shutdowns++;
            }
        } else if((cmd.reg == BQ796XX_REG_DIR0_ADDR || cmd.reg == BQ796XX_REG_DIR1_ADDR) &&
                chain.next_to_address >= 0 && chain.next_to_address < NUM_MODULES) {
            // Each chip keeps one address frame and passes the later ones on
            chain.address[chain.next_to_address] = cmd.data[0];
            chain.addressed[chain.next_to_address] = true;
            chain.address_reg = cmd.reg;
            chain.next_to_address++;
        } else if(cmd.reg == BQ796XX_REG_COMM_CTRL && cmd.type == BQ796XX_REQ_SINGLE_WRITE) {
            for(int p=0; p<NUM_MODULES; p++) {
                if(chain.addressed[p] && chain.address[p] == cmd.dev && (cmd.data[0] & BQ796XX_COMM_CTRL_TOP_STACK)) {
                    chain.top_position = p;
                }
            }
        } else if(cmd.reg == BQ796XX_REG_COMM_CTRL) {
            chain.next_to_address = -1;
        } else if(cmd.reg == BQ796XX_REG_FAULT_RST1 && cmd.type == BQ796XX_REQ_STACK_WRITE &&
                cmd.len == 2 && cmd.data[0] == 0xFF && cmd.data[1] == 0xFF) {
            chain.fault_resets++;
            memset(chain.fault_summary, 0, sizeof(chain.fault_summary));
            memset(chain.fault_otp, 0, sizeof(chain.fault_otp));
            memset(chain.fault_sys, 0, sizeof(chain.fault_sys));
            memset(chain.fault_misc, 0, sizeof(chain.fault_misc));
            memset(chain.fault_pwr, 0, sizeof(chain.fault_pwr));
            chain_check_crc();
        } else if(cmd.reg == BQ796XX_REG_GPIO_CONF1) {
            // In the customer OTP space: the computed CRC changes (to a
            // different value on each chip, as the pack's did)
            for(int p=0; p<NUM_MODULES; p++) {
                chain.crc_rslt[p] = (uint16_t)(0x4A00 + p);
                memcpy(chain.gpio_conf[p], cmd.data, cmd.len < 4 ? cmd.len : 4);
            }
            chain_check_crc();
        } else if(cmd.reg == BQ796XX_REG_CUST_CRC_HI && cmd.type == BQ796XX_REQ_SINGLE_WRITE && cmd.len == 2) {
            for(int p=0; p<NUM_MODULES; p++) {
                if(chain.addressed[p] && chain.address[p] == cmd.dev) {
                    chain.cust_crc[p] = (uint16_t)((cmd.data[0] << 8) | cmd.data[1]);
                    chain.crc_writes++;
                }
            }
        } else if(cmd.reg == BQ796XX_REG_ADC_CONF1) {
            // Also in the customer OTP space
            chain.adc_conf1 = cmd.data[0];
            for(int p=0; p<NUM_MODULES; p++) {
                if(p == chain.miss_adc_conf1_on) {
                    continue;
                }
                chain.adc_conf1_chip[p] = cmd.data[0];
                chain.crc_rslt[p] = (uint16_t)(0x5B00 + p);
            }
            chain.miss_adc_conf1_on = -1;
            chain_check_crc();
        } else if(cmd.reg == BQ796XX_REG_ADC_CTRL1) {
            // Only a write with MAIN_GO does anything ("Writing 0 has no
            // effect"); MAIN_MODE 0b00 stops, 0b10 runs continuously
            bool lpf = (cmd.data[0] & BQ796XX_ADC_CTRL1_LPF_VCELL_EN) != 0;
            int mode = (cmd.data[0] >> 1) & 3;
            if(chain.lose_adc_go > 0) {
                chain.lose_adc_go--;
            } else if((cmd.data[0] & 0x04) && mode == 0) {
                chain_adc_stop();
                if(!lpf) {
                    chain.lpf_needs_stop = false;
                }
            } else if(cmd.data[0] & 0x04) {
                if(lpf && chain.lpf_needs_stop) {
                    chain.lpf_restarts_without_stop++;
                    for(int p=0; p<NUM_MODULES; p++) {
                        chain.fault_misc[p] |= BQ796XX_FAULT_COMP_MISC_LPF_FAIL;
                    }
                    chain_check_crc();
                }
                chain.lpf_on = lpf;
                chain.lpf_needs_stop = lpf;
                chain.adc_started_us = now_us;
                if(chain.start_after_wake_pending) {
                    chain.start_after_wake_pending = false;
                    uint32_t after = now_us - chain.sleep_to_active_us;
                    if(after < chain.shortest_wake_to_adc_us) {
                        chain.shortest_wake_to_adc_us = after;
                    }
                }
                chain_adc_start();
            }
        }
        return;
    }

    // A stack read: the top chip answers first, each one below once the one
    // above it has. Without a top of stack nobody starts.
    if(cmd.type != BQ796XX_REQ_STACK_READ || chain.top_position < 0) {
        return;
    }
    if(cmd.reg == BQ796XX_REG_BAL_STAT && chain.no_balance_status) {
        return;
    }
    size_t count = (size_t)cmd.data[0] + 1;
    // The CRC check runs in the background all the time
    chain_check_crc();
    if(cmd.reg == BQ796XX_REG_VCELL16_HI) {
        if(chain.adc_running && chain.lpf_on && now_us - chain.adc_started_us < 5000) {
            chain.reads_before_lpf_settled++;
        }
        for(int p=0; p<NUM_MODULES; p++) {
            if(chain.fault_summary[p]) {
                chain.cell_reads_with_flags++;
                break;
            }
        }
    }
    for(int p=chain.top_position; p>=0; p--) {
        if(p == chain.silent_position || !chain.addressed[p]) {
            break;
        }
        uint8_t reply[BQ796XX_MAX_RESPONSE_LEN];
        reply[0] = (uint8_t)(count - 1);
        reply[1] = chain.address[p];
        reply[2] = (uint8_t)(cmd.reg >> 8);
        reply[3] = (uint8_t)cmd.reg;
        for(size_t i=0; i<count; i++) {
            reply[4 + i] = chip_register(p, (uint16_t)(cmd.reg + i));
        }
        uint16_t crc = bq796xx_crc16(reply, 4 + count);
        reply[4 + count] = (uint8_t)crc;
        reply[5 + count] = (uint8_t)(crc >> 8);
        queue_frame(reply, 6 + count);
    }
}

void bq796xx_phy_send_tone(bool positive, unsigned int couplets) {
    assert_true(positive);
    chain_watch();
    if(chain.deaf) {
        if(couplets == BQ796XX_TONE_WAKE) {
            chain.wake_tones++;
        }
    } else if(couplets == BQ796XX_TONE_WAKE) {
        // A wake tone resets every chip; the last hears it after 10ms a chip
        chain.wake_tones++;
        chain.awake = true;
        chain_reset_chips();
        chain.ready_us = now_us + 10000u * NUM_MODULES;
    } else if(couplets == BQ796XX_TONE_SLEEP_TO_ACTIVE) {
        chain.sleep_to_active_tones++;
        if(chain.awake && chain.asleep && !chain.miss_sleep_to_active) {
            chain.asleep = false;
            chain.sleep_to_active_us = now_us;
            chain.start_after_wake_pending = true;
            for(int p=0; p<NUM_MODULES; p++) {
                chain.fault_summary[p] |= chain.flags_on_wake;
                chain.fault_otp[p] |= chain.otp_on_wake;
                chain.fault_pwr[p][0] |= chain.pwr1_on_wake;
            }
            chain_check_crc();
            if(chain.adc_frozen && !chain.adc_stays_frozen) {
                chain_adc_start();
            }
            chain.adc_frozen = false;
        }
    } else {
        fail_msg("unexpected tone of %u couplets", couplets);
    }
    now_us += couplets * 11;
}

void bq796xx_phy_send_frame(const uint8_t *frame, size_t len) {
    // We hear our own frame, then whatever the chain answers. The driver only
    // listens after a read (it forgets what came before when it sends one).
    bool is_read = ((frame[0] >> 4) & 0x7) == BQ796XX_REQ_SINGLE_READ ||
        ((frame[0] >> 4) & 0x7) == BQ796XX_REQ_STACK_READ || ((frame[0] >> 4) & 0x7) == BQ796XX_REQ_BROADCAST_READ;
    if(is_read) {
        queue_frame(frame, len);
    }
    now_us += (uint32_t)len * 11;
    chain_command(frame, len);
}

void bq796xx_phy_rx_reset(void) {
    chain.queued = 0;
    chain.taken = 0;
}

bool bq796xx_phy_rx_poll(const uint8_t **frame, size_t *len) {
    if(chain.taken < chain.queued) {
        *frame = chain.queue[chain.taken];
        *len = chain.queue_len[chain.taken];
        chain.taken++;
        return true;
    }
    now_us += 20;
    return false;
}

// --- The tests ---

static void tick(void) {
    stored_timestep++;
    stored_millis += TIMESTEP_PERIOD_MS;
    stored_millis64 += TIMESTEP_PERIOD_MS;
    now_us += TIMESTEP_PERIOD_MS * 1000;
    if(chain.hot) {
        // Paused for heat: the timers stand still
        for(int p=0; p<NUM_MODULES; p++) {
            for(int input=1; input<=BQ796XX_CELLS_PER_DEVICE; input++) {
                if(input_balancing(p, input)) {
                    chain.fet_off_us[p][input - 1] += TIMESTEP_PERIOD_MS * 1000;
                }
            }
        }
    }
    chain_watch();

    // What the rest of the BMS makes of the stored cell voltages
    if(cells_stored > 0) {
        model.cell_voltage_min_mV = INT16_MAX;
        model.cell_voltage_max_mV = INT16_MIN;
        for(int cell=0; cell<NUM_CELLS; cell++) {
            int16_t mV = model.cell_voltages_mV[cell];
            model.cell_voltage_min_mV = mV < model.cell_voltage_min_mV ? mV : model.cell_voltage_min_mV;
            model.cell_voltage_max_mV = mV > model.cell_voltage_max_mV ? mV : model.cell_voltage_max_mV;
        }
    }

    bq796xx_tick(&model);
    chain_watch();
}

static void ticks(int count) {
    for(int i=0; i<count; i++) {
        tick();
    }
}

#define CYCLE 64
#define SLOW_CYCLE (BMB3Y_SLOW_MODE_PERIOD_MS / TIMESTEP_PERIOD_MS)

static int setup(void **state) {
    (void)state;
    stored_millis = 1000000;
    stored_millis64 = 1000000;
    for(int i = 0; i < ERR_HIGHEST; i++) {
        bms_event_slots[i] = (bms_event_slot_t){0};
    }
    extern uint16_t highest_level;
    highest_level = LEVEL_NONE;

    model = (bms_model_t){0};
    model.system_sm.state = SYSTEM_STATE_OPERATING;
    chain_power_on();
    bq796xx_auto = true;
    bq796xx_cell_filter = true;
    bq796xx_link_reset();
    bq796xx_balancing_enable(&model, true);
    cells_stored = thermistors_stored = dies_stored = 0;
    memset(stored_cell_mV, 0, sizeof(stored_cell_mV));
#ifndef BQ796XX_TEST_REAL_BALANCING
    memset(sm_request, 0, sizeof(sm_request));
    sm_pause_after = 0;
    sm_cycles_since_pause = 0;
    sm_ticks = 0;
#endif
    return 0;
}

// The cell number of a chip's input in the profile, or -1
static int cell_of_input(int position, int input) {
    uint32_t presence[] = CELL_PRESENCE_MASK;
    int physical_index = bq796xx_physical_index(position, input);
    return physical_index < 0 ? -1 : bmb3y_logical_index(presence, physical_index);
}

// What every test that balances must leave behind: the chips never refused
// what they were asked, never had a FET on where the profile has no cell,
// and none had more on than it allows
static void assert_chip_rules_kept(void) {
    assert_int_equal(chain.refusals, 0);
    assert_false(chain.empty_input_armed);
    assert_true(chain.most_fets_on_a_chip <= BQ796XX_CB_MAX_INPUTS);
    for(int p=0; p<NUM_MODULES; p++) {
        for(int input=1; input<=BQ796XX_CELLS_PER_DEVICE; input++) {
            if(fet_on(p, input)) {
                assert_true(cell_of_input(p, input) >= 0);
                assert_false(fet_on(p, input + 1));
            }
        }
    }
}

static bool link_is(const char *name) {
    return strcmp(bq796xx_link_state_name(), name) == 0;
}

// Run until the link is up and a full cycle has been read
static void bring_up(void) {
    for(int i=0; i<3*CYCLE && !link_is("up"); i++) {
        tick();
    }
    assert_true(link_is("up"));
    ticks(CYCLE);
}

static void test_wakes_addresses_and_reads(void **state) {
    (void)state;
    bring_up();

    // One wake tone, and nothing sent before the tone had reached the top chip
    assert_int_equal(chain.wake_tones, 1);
    assert_int_equal(chain.commands_while_not_ready, 0);
    // Addressed in order from the board, with the right register for our end
    for(int p=0; p<NUM_MODULES; p++) {
        assert_true(chain.addressed[p]);
        assert_int_equal(chain.address[p], BQ796XX_FIRST_ADDRESS_FOR_TEST + p);
    }
    assert_int_equal(chain.address_reg, BQ796XX_REVERSE_FOR_TEST ? BQ796XX_REG_DIR1_ADDR : BQ796XX_REG_DIR0_ADDR);
    assert_int_equal(chain.top_position, NUM_MODULES - 1);
    assert_true(chain.adc_running);

    // Every cell of the profile, each with its own chip's and input's value
    uint32_t presence[] = CELL_PRESENCE_MASK;
    int cells = 0;
    for(int p=0; p<NUM_MODULES; p++) {
        for(int input=1; input<=BQ796XX_MAPPED_INPUTS; input++) {
            int logical = bmb3y_logical_index(presence, bq796xx_physical_index(p, input));
            if(logical < 0) {
                continue;
            }
            cells++;
            assert_int_in_range(stored_cell_mV[logical], cell_mV(p, input) - 1, cell_mV(p, input) + 1);
            assert_int_equal(model.raw_cell_voltages_mV[logical], stored_cell_mV[logical]);
        }
    }
    assert_int_equal(cells, NUM_CELLS);
    assert_true(millis() - model.cell_voltages_millis < CYCLE * TIMESTEP_PERIOD_MS);

    // Thermistors at half scale are 25C, the dies 31.5C
    assert_true(thermistors_stored >= NUM_THERMISTORS);
    for(int i=0; i<NUM_THERMISTORS; i++) {
        assert_true(stored_thermistor_valid[i]);
        assert_int_in_range(stored_thermistor_dC[i], 248, 252);
    }
    assert_true(dies_stored >= NUM_MODULES);
    for(int p=0; p<NUM_MODULES; p++) {
        assert_int_equal(stored_die_dC[p], 315);
    }
    assert_true(millis() - model.thermistor_temperatures_millis < CYCLE * TIMESTEP_PERIOD_MS);
    assert_true(millis() - model.bmb_die_temperatures_millis < CYCLE * TIMESTEP_PERIOD_MS);

    assert_int_equal(get_event_level(ERR_ABSENT_CHANNEL_VOLTAGE), LEVEL_NONE);
    assert_int_equal(get_event_count(ERR_BMB_READ_ERROR), 0);
    assert_false(model.bmb_diag.presence_mismatch);
}

static void test_keeps_reading_every_cycle(void **state) {
    (void)state;
    bring_up();
    int before = cells_stored;
    ticks(10 * CYCLE);
    assert_int_equal(cells_stored - before, 10 * NUM_CELLS);
    assert_int_equal(chain.wake_tones, 1);
    assert_int_equal(get_event_count(ERR_BMB_READ_ERROR), 0);
}

static void test_a_silent_chip_is_an_error_and_then_a_fresh_start(void **state) {
    (void)state;
    bring_up();
    millis_t last_good = model.cell_voltages_millis;

    chain.silent_position = 2;
    ticks(CYCLE);
    // Nothing is stored from a cycle with a chip missing
    assert_true(get_event_count(ERR_BMB_READ_ERROR) > 0);
    assert_int_equal(model.cell_voltages_millis, last_good);
    assert_int_equal(chain.wake_tones, 1);

    // After a few such cycles the chain is woken and addressed again
    ticks(4 * CYCLE);
    assert_true(chain.wake_tones >= 2);
    assert_int_equal(model.cell_voltages_millis, last_good);

    // And reads again once the chip is back
    chain.silent_position = -1;
    ticks(4 * CYCLE);
    assert_true(link_is("up"));
    assert_true(millis() - model.cell_voltages_millis < CYCLE * TIMESTEP_PERIOD_MS);
}

static void test_a_chain_that_never_answers_is_woken_again_and_again(void **state) {
    (void)state;
    chain.silent_position = NUM_MODULES - 1;
    ticks(6 * CYCLE);
    assert_false(link_is("up"));
    assert_true(chain.wake_tones >= 4);
    assert_int_equal(cells_stored, 0);
    assert_int_equal(model.cell_voltages_millis, 0);
    assert_true(get_event_count(ERR_BMB_READ_ERROR) > 0);
}

static void test_a_cell_where_the_profile_has_none_is_flagged(void **state) {
    (void)state;
    // Half a volt on an empty input is normal for these chips
    bring_up();
    assert_int_equal(get_event_level(ERR_ABSENT_CHANNEL_VOLTAGE), LEVEL_NONE);

    // A cell's worth is not, on a mapped input or on the sixteenth
    chain.empty_input_mV = 3300;
    ticks(CYCLE);
    uint32_t presence[] = CELL_PRESENCE_MASK;
    bool profile_has_empty_inputs = false;
    for(int i=0; i<NUM_MODULES * CELL_MAP_CELLS_PER_MODULE; i++) {
        profile_has_empty_inputs |= bmb3y_logical_index(presence, i) < 0;
    }
    if(profile_has_empty_inputs) {
        assert_true(get_event_level(ERR_ABSENT_CHANNEL_VOLTAGE) != LEVEL_NONE);
        assert_true(model.bmb_diag.presence_mismatch);
    }

    chain.empty_input_mV = 450;
    ticks(CYCLE);
    assert_int_equal(get_event_level(ERR_ABSENT_CHANNEL_VOLTAGE), LEVEL_NONE);

    chain.unmapped_input_mV = 3300;
    ticks(CYCLE);
    assert_true(get_event_level(ERR_ABSENT_CHANNEL_VOLTAGE) != LEVEL_NONE);
}

static void test_no_cell_data_while_the_adc_has_none(void **state) {
    (void)state;
    bring_up();
    millis_t last_good = model.cell_voltages_millis;
    int before = cells_stored;

    // The ADC stops and its results are gone (as after a reset we didn't see)
    chain.adc_running = false;
    chain.adc_has_results = false;
    ticks(CYCLE);
    assert_int_equal(cells_stored, before);
    assert_int_equal(model.cell_voltages_millis, last_good);
    assert_true(get_event_count(ERR_BMB_READ_ERROR) > 0);

    // The fresh start that follows sets it running again
    ticks(5 * CYCLE);
    assert_true(chain.adc_running);
    assert_true(millis() - model.cell_voltages_millis < CYCLE * TIMESTEP_PERIOD_MS);
}

static void test_slow_mode_sleeps_between_reads(void **state) {
    (void)state;
    bring_up();

    // A low cell with the contactors open: slow mode
    model.system_sm.state = SYSTEM_STATE_INACTIVE;
    model.contactor_sm.state = CONTACTORS_STATE_OPEN;
    bms_event_slots[ERR_CELL_VOLTAGE_LOW].level = LEVEL_WARNING;
    ticks(CYCLE);
    assert_true(model.cell_voltage_slow_mode);

    // Each slow cycle: woken without a reset, read, put back to sleep
    int sleeps = chain.sleeps, tones = chain.sleep_to_active_tones, stored = cells_stored;
    ticks(3 * SLOW_CYCLE);
    assert_int_equal(chain.sleeps - sleeps, 3);
    assert_int_equal(chain.sleep_to_active_tones - tones, 3);
    assert_int_equal(cells_stored - stored, 3 * NUM_CELLS);
    assert_int_equal(chain.wake_tones, 1);
    assert_true(chain.asleep);
    assert_int_equal(get_event_count(ERR_BMB_READ_ERROR), 0);

    // Leaving slow mode, halfway through a sleep: woken and read at once,
    // and slow mode ends on those fresh readings
    ticks(SLOW_CYCLE / 2);
    assert_true(chain.asleep);
    millis_t asked_at = millis();
    bms_event_slots[ERR_CELL_VOLTAGE_LOW].level = LEVEL_NONE;
    model.system_sm.state = SYSTEM_STATE_OPERATING;
    int waited = 0;
    while(model.cell_voltages_millis <= asked_at && waited < 2 * CYCLE) {
        tick();
        waited++;
    }
    assert_true(waited <= 5);
    ticks(CYCLE);
    assert_false(model.cell_voltage_slow_mode);
    assert_false(chain.asleep);
    stored = cells_stored;
    ticks(4 * CYCLE);
    assert_int_equal(cells_stored - stored, 4 * NUM_CELLS);
    assert_true(millis() - model.cell_voltages_millis < CYCLE * TIMESTEP_PERIOD_MS);
}

// The flags every wake from sleep sets are cleared before that cycle's reads,
// so its responses aren't marked (on the pack, marked responses were sometimes
// lost)
static void test_flags_a_wake_sets_are_cleared_before_the_reads(void **state) {
    (void)state;
    bring_up();
    // As the pack's chips: comm flags, a corrected OTP bit, AVDD_OSC (which the
    // datasheet says to ignore after SLEEP to ACTIVE)
    chain.flags_on_wake = BQ796XX_FAULT_SUMMARY_COMM;
    chain.otp_on_wake = BQ796XX_FAULT_OTP_SEC_DET;
    chain.pwr1_on_wake = BQ796XX_FAULT_PWR1_AVDD_OSC;

    model.system_sm.state = SYSTEM_STATE_INACTIVE;
    model.contactor_sm.state = CONTACTORS_STATE_OPEN;
    bms_event_slots[ERR_CELL_VOLTAGE_LOW].level = LEVEL_WARNING;
    ticks(CYCLE);
    assert_true(model.cell_voltage_slow_mode);

    // (the first cycle's reads come before the customer CRC is set)
    chain.cell_reads_with_flags = 0;
    int tones = chain.sleep_to_active_tones, stored = cells_stored;
    ticks(3 * SLOW_CYCLE);
    assert_int_equal(chain.sleep_to_active_tones - tones, 3);
    assert_int_equal(cells_stored - stored, 3 * NUM_CELLS);
    assert_int_equal(chain.cell_reads_with_flags, 0);
    assert_int_equal(get_event_count(ERR_BMB_READ_ERROR), 0);
}

// bring_up's GPIO_CONF write changes each chip's customer CRC; each chip is
// given the CRC it computed, so FAULT_OTP[CUST_CRC] goes for good instead of
// marking every response
static void test_each_chip_gets_its_customer_crc_after_bring_up(void **state) {
    (void)state;
    bring_up();
    ticks(CYCLE);
    for(int p=0; p<NUM_MODULES; p++) {
        assert_int_equal(chain.cust_crc[p], chain.crc_rslt[p]);
        assert_int_equal(chain.fault_otp[p], 0);
    }
    assert_int_equal(chain.crc_writes, NUM_MODULES);

    chain.cell_reads_with_flags = 0;
    ticks(4 * CYCLE);
    assert_int_equal(chain.cell_reads_with_flags, 0);
    assert_int_equal(chain.crc_writes, NUM_MODULES);
    assert_int_equal(get_event_count(ERR_BMB_READ_ERROR), 0);
}

static void enter_slow_mode(void);

// A CRC that changes later, not after our own writes, is a real fault: it is
// not taken over, nothing more is stored, and the chain is started again
// (a reset reloads OTP)
static void test_a_customer_crc_change_later_is_not_taken_over(void **state) {
    (void)state;
    bring_up();
    ticks(8 * CYCLE);
    int writes = chain.crc_writes, tones = chain.wake_tones;

    chain.crc_rslt[3] = 0x1111;
    // (the cell read is only stored once the flag has been looked at)
    int stored = cells_stored;
    ticks(CYCLE);
    assert_int_equal(cells_stored, stored);
    assert_int_equal(chain.crc_writes, writes);
    assert_true(get_event_count(ERR_BMB_READ_ERROR) > 0);

    ticks(8 * CYCLE);
    assert_true(chain.wake_tones > tones);
    for(int p=0; p<NUM_MODULES; p++) {
        assert_int_equal(chain.cust_crc[p], chain.crc_rslt[p]);
    }
    stored = cells_stored;
    ticks(CYCLE);
    assert_int_equal(cells_stored - stored, NUM_CELLS);
}

// A chip whose configuration didn't take (an ADC_CONF1 write lost) is not
// given its CRC: the window closes, it is a fault, and the chain is started
// again, after which every chip takes it
static void test_a_chip_whose_configuration_didnt_take_keeps_its_crc_fault(void **state) {
    (void)state;
    chain.miss_adc_conf1_on = 2;
    bring_up();
    ticks(CYCLE);
    assert_int_not_equal(chain.cust_crc[2], chain.crc_rslt[2]);
    assert_int_equal(chain.cust_crc[1], chain.crc_rslt[1]);
    assert_int_equal(chain.crc_writes, NUM_MODULES - 1);

    int tones = chain.wake_tones;
    ticks(12 * CYCLE);
    assert_true(get_event_count(ERR_BMB_READ_ERROR) > 0);
    assert_true(chain.wake_tones > tones);
    for(int p=0; p<NUM_MODULES; p++) {
        assert_int_equal(chain.adc_conf1_chip[p], BQ796XX_ADC_CONF1_LPF_VCELL_53HZ);
        assert_int_equal(chain.cust_crc[p], chain.crc_rslt[p]);
    }
    int stored = cells_stored;
    ticks(CYCLE);
    assert_int_equal(cells_stored - stored, NUM_CELLS);
}

// An OTP block that didn't load (DED_DET) alongside bring_up's CRC flag: the
// CRC is not taken over on that chip, and its readings are never used
static void test_a_chip_with_a_bad_otp_load_is_never_read(void **state) {
    (void)state;
    chain.persistent_otp[1] = BQ796XX_FAULT_OTP_DED_DET;
    for(int i=0; i<12 * CYCLE; i++) {
        tick();
    }
    assert_int_equal(cells_stored, 0);
    assert_int_equal(thermistors_stored, 0);
    assert_int_not_equal(chain.cust_crc[1], chain.crc_rslt[1]);
    assert_true(get_event_count(ERR_BMB_READ_ERROR) > 0);
}

// The cell filter failing its own check, or the ADC reference failing, stops
// the readings until it clears; a chain restart is tried meanwhile
static void test_a_chip_with_lpf_fail_or_a_reference_fault_is_not_read(void **state) {
    (void)state;
    bring_up();
    ticks(CYCLE);
    int tones = chain.wake_tones;

    chain.persistent_misc[5] = BQ796XX_FAULT_COMP_MISC_LPF_FAIL;
    int stored = cells_stored;
    ticks(8 * CYCLE);
    assert_int_equal(cells_stored, stored);
    assert_true(chain.wake_tones > tones);
    assert_true(get_event_count(ERR_BMB_READ_ERROR) > 0);

    chain.persistent_misc[5] = 0;
    ticks(4 * CYCLE);
    stored = cells_stored;
    ticks(CYCLE);
    assert_int_equal(cells_stored - stored, NUM_CELLS);

    chain.persistent_pwr1[0] = BQ796XX_FAULT_PWR1_REFHM_OPEN;
    stored = cells_stored;
    ticks(4 * CYCLE);
    assert_int_equal(cells_stored, stored);
}

// A serious flag set while the chips slept is seen on the wake, before
// anything is read: that cycle stores nothing
static void test_a_flag_set_during_sleep_is_seen_on_the_wake(void **state) {
    (void)state;
    bring_up();
    enter_slow_mode();
    int stored = cells_stored;
    assert_true(chain.asleep);

    // While asleep: NEG5V_UV, which a clear would otherwise have hidden
    chain.fault_pwr[4][1] = BQ796XX_FAULT_PWR2_NEG5V_UV;
    chain.fault_summary[4] |= BQ796XX_FAULT_SUMMARY_PWR;
    int tones = chain.wake_tones;
    for(int i=0; i<2 * SLOW_CYCLE && chain.wake_tones == tones; i++) {
        tick();
    }
    // Nothing was stored from that wake: the chain was started again (a reset
    // clears the flag) before anything was read
    assert_true(chain.wake_tones > tones);
    assert_int_equal(cells_stored, stored);
    assert_true(get_event_count(ERR_BMB_READ_ERROR) > 0);
    // And then the readings come back
    ticks(3 * CYCLE);
    assert_true(cells_stored > stored);
}

// A flag a chip sets while awake is found and cleared within a cycle, and is
// not an error
static void test_a_flag_set_while_awake_is_cleared_within_a_cycle(void **state) {
    (void)state;
    bring_up();
    ticks(CYCLE);
    int resets = chain.fault_resets;

    chain.fault_summary[2] = 0x02;
    ticks(CYCLE);
    assert_int_equal(chain.fault_summary[2], 0);
    assert_true(chain.fault_resets > resets);
    assert_int_equal(get_event_count(ERR_BMB_READ_ERROR), 0);

    // Nothing set: nothing written
    resets = chain.fault_resets;
    ticks(2 * CYCLE);
    assert_int_equal(chain.fault_resets, resets);
}

static void test_very_low_cells_shut_the_chips_down(void **state) {
    (void)state;
    bring_up();
    bms_event_slots[ERR_CELL_VOLTAGE_VERY_LOW].level = LEVEL_FATAL;
    ticks(CYCLE);
    assert_int_equal(chain.shutdowns, 1);
    assert_false(chain.awake);

    // And nothing more is sent while that lasts
    int commands = chain.commands, tones = chain.wake_tones;
    ticks(5 * CYCLE);
    assert_int_equal(chain.commands, commands);
    assert_int_equal(chain.wake_tones, tones);

    // Cells recovered (charged from outside): start again
    bms_event_slots[ERR_CELL_VOLTAGE_VERY_LOW].level = LEVEL_NONE;
    ticks(4 * CYCLE);
    assert_true(link_is("up"));
    assert_true(millis() - model.cell_voltages_millis < CYCLE * TIMESTEP_PERIOD_MS);
}

// A low cell with the contactors open, then a whole slow cycle: the chips
// asleep, the readings from it stored
static void enter_slow_mode(void) {
    model.system_sm.state = SYSTEM_STATE_INACTIVE;
    model.contactor_sm.state = CONTACTORS_STATE_OPEN;
    bms_event_slots[ERR_CELL_VOLTAGE_LOW].level = LEVEL_WARNING;
    ticks(SLOW_CYCLE + CYCLE);
    assert_true(model.cell_voltage_slow_mode);
    assert_true(chain.asleep);
}

// Ticks until a reading is stored that is newer than `since`, at most `limit`
static int ticks_until_stored_after(millis_t since, int limit) {
    int n = 0;
    while(model.cell_voltages_millis <= since && n < limit) {
        tick();
        n++;
    }
    return n;
}

static void test_a_chain_that_misses_the_wake_from_sleep_is_started_again_at_once(void **state) {
    (void)state;
    bring_up();
    enter_slow_mode();
    millis_t last_good = model.cell_voltages_millis;
    int tones = chain.wake_tones;

    // The chips don't hear the SLEEP to ACTIVE tone: the driver sees it in
    // the same step, and wakes them with a reset instead
    chain.miss_sleep_to_active = true;
    int n = ticks_until_stored_after(last_good, 2 * SLOW_CYCLE);
    assert_true(chain.wake_tones > tones);
    // Back within a few seconds of the slow cycle's start, far inside the
    // slow-mode stale limit
    assert_true(model.cell_voltages_millis - last_good < BMB3Y_SLOW_MODE_PERIOD_MS + 5000);
    assert_true(n < 2 * SLOW_CYCLE);
    assert_true(model.cell_voltage_slow_mode);
}

static void test_a_slow_cycle_that_fails_is_dealt_with_at_the_fast_rate(void **state) {
    (void)state;
    bring_up();
    enter_slow_mode();
    millis_t last_good = model.cell_voltages_millis;
    int tones = chain.wake_tones;

    // At the next slow cycle the reads fail (a chip gone quiet): the chain is
    // started again straight away, and tried again at the fast rate, not once
    // a slow cycle
    chain.silent_position = 3;
    ticks(SLOW_CYCLE);
    assert_true(chain.wake_tones > tones);
    tones = chain.wake_tones;
    ticks(4 * CYCLE);
    assert_true(chain.wake_tones - tones >= 3);
    assert_int_equal(model.cell_voltages_millis, last_good);

    // Back: read, and asleep between slow cycles again
    chain.silent_position = -1;
    int n = ticks_until_stored_after(last_good, 2 * SLOW_CYCLE);
    assert_true(n < 10 * CYCLE);
    ticks(CYCLE);
    assert_true(chain.asleep);
    assert_true(model.cell_voltage_slow_mode);
    // Every reading the BMS kept on the way was well inside the slow-mode
    // stale limit
    assert_true(millis() - model.cell_voltages_millis < BMB3Y_SLOW_MODE_PERIOD_MS + 2000);
}

// The cells are read through the chips' 53 Hz filter, started cleanly (its
// bit written 0 before each start) and settled before each read, on the first
// bring_up and after every wake from sleep. Its setting changes the customer
// CRC like GPIO_CONF, and is taken over the same way.
static void test_cells_are_read_through_the_53hz_filter(void **state) {
    (void)state;
    bring_up();
    assert_int_equal(chain.adc_conf1, BQ796XX_ADC_CONF1_LPF_VCELL_53HZ);
    assert_true(chain.lpf_on);
    for(int p=0; p<NUM_MODULES; p++) {
        assert_int_equal(chain.cust_crc[p], chain.crc_rslt[p]);
        assert_int_equal(chain.fault_otp[p], 0);
    }

    enter_slow_mode();
    int tones = chain.sleep_to_active_tones, stored = cells_stored;
    ticks(3 * SLOW_CYCLE);
    assert_int_equal(chain.sleep_to_active_tones - tones, 3);
    assert_int_equal(cells_stored - stored, 3 * NUM_CELLS);
    assert_true(chain.lpf_on);
    assert_int_equal(chain.lpf_restarts_without_stop, 0);
    assert_int_equal(chain.reads_before_lpf_settled, 0);
    assert_int_equal(get_event_count(ERR_BMB_READ_ERROR), 0);
    // After each SLEEP to ACTIVE the ADC starts only once the tone has passed
    // every chip (230 us plus a 30-pulse tone of up to 15 us each) and the top
    // one's level shifters have settled (tAFE_SETTLE, 4 ms)
    assert_true(chain.shortest_wake_to_adc_us != UINT32_MAX);
    assert_true(chain.shortest_wake_to_adc_us >= NUM_MODULES * (230 + 30 * 15) + 4000);
}

// Switched off from the console, the next start runs without it
static void test_the_cell_filter_can_be_switched_off(void **state) {
    (void)state;
    bq796xx_cell_filter = false;
    bring_up();
    assert_false(chain.lpf_on);
    enter_slow_mode();
    ticks(SLOW_CYCLE);
    assert_false(chain.lpf_on);
    assert_int_equal(get_event_count(ERR_BMB_READ_ERROR), 0);
}

static void test_an_adc_that_stays_frozen_after_sleep_is_not_trusted(void **state) {
    (void)state;
    bring_up();
    enter_slow_mode();
    millis_t last_good = model.cell_voltages_millis;

    // The cells move while the chips sleep; on waking the ADC neither
    // carries on by itself nor takes our start. Its registers still hold the
    // readings from before the sleep, with nothing in them to show it.
    chain.cell_offset_mV = 60;
    chain.adc_stays_frozen = true;
    // (a start is two writes: stop, then go)
    chain.lose_adc_go = 2;
    int tones = chain.wake_tones;
    ticks_until_stored_after(last_good, 2 * SLOW_CYCLE);
    // The first readings stored after the sleep are the cells as they are
    // now: the chain was started afresh rather than read
    assert_true(chain.wake_tones > tones);
    assert_int_in_range(stored_cell_mV[0], cell_mV(0, 1) - 1, cell_mV(0, 1) + 1);
    assert_true(get_event_count(ERR_BMB_READ_ERROR) > 0);
}

static void test_very_low_cells_while_the_chain_wakes_still_shut_it_down(void **state) {
    (void)state;
    // The very first wake: the tone is on its way up when the cells turn out
    // too low
    for(int i=0; i<CYCLE && !link_is("waking"); i++) {
        tick();
    }
    assert_true(link_is("waking"));
    bms_event_slots[ERR_CELL_VOLTAGE_VERY_LOW].level = LEVEL_FATAL;
    ticks(CYCLE);
    assert_int_equal(chain.shutdowns, 1);
    assert_false(chain.awake);
    assert_int_equal(chain.commands_while_not_ready, 0);
}

static void test_a_thermistor_reference_that_is_off_makes_its_thermistors_faults(void **state) {
    (void)state;
    bring_up();
    // TSREF collapsed: the dividers still read something, but not a temperature
    chain.tsref_raw = 40;
    ticks(CYCLE);
    for(int i=0; i<NUM_THERMISTORS; i++) {
        assert_false(stored_thermistor_valid[i]);
    }
    // The cell readings carry on
    assert_true(millis() - model.cell_voltages_millis < CYCLE * TIMESTEP_PERIOD_MS);
    assert_true(link_is("up"));

    chain.tsref_raw = TSREF_RAW;
    ticks(CYCLE);
    for(int i=0; i<NUM_THERMISTORS; i++) {
        assert_true(stored_thermistor_valid[i]);
    }
}

static void test_a_negative_voltage_on_an_empty_input_is_flagged(void **state) {
    (void)state;
    bring_up();
    chain.unmapped_input_mV = -3300;
    ticks(CYCLE);
    assert_true(get_event_level(ERR_ABSENT_CHANNEL_VOLTAGE) != LEVEL_NONE);
}

static void test_switched_off_it_leaves_the_link_alone(void **state) {
    (void)state;
    bq796xx_auto = false;
    ticks(4 * CYCLE);
    assert_int_equal(chain.wake_tones, 0);
    assert_int_equal(chain.commands, 0);
}

// --- Balancing ---

static void test_nothing_balances_unasked(void **state) {
    (void)state;
    bring_up();
    ticks(5 * CYCLE);
    assert_int_equal(chain.bal_go, 0);
    assert_false(chain.fet_seen_on);
    assert_false(model.balancing_active);
}

#ifndef BQ796XX_TEST_REAL_BALANCING

// The first and last cells, and one in between that is not next to either
static void request_three_cells(int cells[3]) {
    cells[0] = 0;
    cells[1] = NUM_CELLS / 2;
    cells[2] = NUM_CELLS - 1;
    for(int i=0; i<3; i++) {
        request_cell(cells[i]);
    }
}

static bool cell_is_one_of(int cell, const int cells[3]) {
    return cell >= 0 && (cell == cells[0] || cell == cells[1] || cell == cells[2]);
}

// Balancing running on the three cells, and the cycle that started it over
static void start_balancing_three_cells(int cells[3]) {
    bring_up();
    request_three_cells(cells);
    ticks(CYCLE);
    assert_int_equal(fets_on(), 3);
}

static void test_balances_the_cells_asked_for(void **state) {
    (void)state;
    int cells[3];
    start_balancing_three_cells(cells);

    // Exactly those cells' inputs, on the chips that have them
    int true_mV[3] = {0, 0, 0};
    for(int p=0; p<NUM_MODULES; p++) {
        uint16_t armed = 0;
        for(int input=1; input<=BQ796XX_CELLS_PER_DEVICE; input++) {
            int cell = cell_of_input(p, input);
            assert_int_equal(fet_on(p, input), cell_is_one_of(cell, cells));
            if(fet_on(p, input)) {
                armed |= (uint16_t)(1u << (input - 1));
                for(int i=0; i<3; i++) {
                    if(cell == cells[i]) {
                        true_mV[i] = cell_mV(p, input);
                    }
                }
            }
        }
        assert_int_equal(bq796xx_balancing_inputs(p), armed);
    }

    // While it lasts the readings are skewed: none is stored, the raw ones
    // show it, and the supervisor is told
    ticks(CYCLE);
    int stored = cells_stored;
    millis_t stored_millis_before = model.cell_voltages_millis;
    int bal_go = chain.bal_go;
    ticks(3 * CYCLE);
    assert_true(model.balancing_active);
    assert_int_equal(cells_stored, stored);
    assert_int_equal(model.cell_voltages_millis, stored_millis_before);
    for(int i=0; i<3; i++) {
        assert_true(model.raw_cell_voltages_mV[cells[i]] < true_mV[i] - BLEED_SAG_mV / 2);
        assert_int_in_range(stored_cell_mV[cells[i]], true_mV[i] - 1, true_mV[i] + 1);
    }
    assert_int_equal(get_event_count(ERR_BMB_READ_ERROR), 0);

    // The timers are started again every cycle, so every FET always has
    // most of its ten seconds left
    assert_int_equal(chain.bal_go - bal_go, 3);
    for(int p=0; p<NUM_MODULES; p++) {
        for(int input=1; input<=BQ796XX_CELLS_PER_DEVICE; input++) {
            if(fet_on(p, input)) {
                assert_true(chain.fet_off_us[p][input - 1] - now_us > 8000000);
            }
        }
    }
    assert_int_equal(fets_on(), 3);

    // No longer asked for: off within a cycle, and the next cycle's readings
    // are stored again, undisturbed
    memset(sm_request, 0, sizeof(sm_request));
    ticks(CYCLE);
    assert_int_equal(fets_on(), 0);
    ticks(CYCLE);
    assert_false(model.balancing_active);
    assert_true(cells_stored > stored);
    for(int i=0; i<3; i++) {
        assert_int_in_range(stored_cell_mV[cells[i]], true_mV[i] - 1, true_mV[i] + 1);
    }
    assert_true(millis() - model.cell_voltages_millis < CYCLE * TIMESTEP_PERIOD_MS);

    // And nothing more is sent about balancing once the chips confirm it
    bal_go = chain.bal_go;
    ticks(3 * CYCLE);
    assert_int_equal(chain.bal_go, bal_go);
    assert_chip_rules_kept();
}

static void test_a_pause_gives_readings_that_are_stored(void **state) {
    (void)state;
    int cells[3];
    // Four cycles of balancing, then one without, as the state machine does
    sm_pause_after = 4;
    start_balancing_three_cells(cells);

    // Every pause yields one stored set of readings (store_cell_voltage
    // checks they were taken with the FETs off and the cells settled), and
    // the pause cycle is cut short
    int stored = cells_stored;
    int sets = 0, ticks_at_last_set = 0, ticks_between_sets = 0;
    int ticks_with_fets_on = 0;
    millis_t oldest = 0;
    const int total_ticks = 20 * CYCLE;
    for(int i=0; i<total_ticks; i++) {
        tick();
        ticks_with_fets_on += any_fet_on();
        if(cells_stored != stored) {
            assert_int_equal(cells_stored - stored, NUM_CELLS);
            stored = cells_stored;
            if(sets++ > 0) {
                ticks_between_sets = i - ticks_at_last_set;
                assert_true(ticks_between_sets < 5 * CYCLE - CYCLE / 2);
            }
            ticks_at_last_set = i;
        }
        millis_t age = millis() - model.cell_voltages_millis;
        oldest = age > oldest ? age : oldest;
    }
    assert_true(sets >= 4);
    // Well inside what the BMS and the supervisor allow between readings
    assert_true(oldest < CELL_VOLTAGE_STALE_THRESHOLD_MS / 2);
    // And the cells are bled most of the time
    assert_true(ticks_with_fets_on > total_ticks * 9 / 10);
    assert_int_equal(get_event_count(ERR_BMB_READ_ERROR), 0);
    assert_chip_rules_kept();
}

static void test_asked_for_every_cell_it_keeps_to_the_chips_rules(void **state) {
    (void)state;
    bring_up();
    // More than the state machine would ever ask: every cell, and cells
    // that don't exist
    memset(sm_request, 0xFF, sizeof(sm_request));
    ticks(3 * CYCLE);

    // Every chip balances what it can: every other input that has a cell
    for(int p=0; p<NUM_MODULES; p++) {
        int cells_on_chip = 0;
        for(int input=1; input<=BQ796XX_MAPPED_INPUTS; input++) {
            cells_on_chip += cell_of_input(p, input) >= 0;
        }
        if(cells_on_chip > 0) {
            assert_true(fets_on_chip(p) >= (cells_on_chip + 1) / 2 - 1);
            assert_true(fets_on_chip(p) <= BQ796XX_CB_MAX_INPUTS);
        } else {
            assert_int_equal(fets_on_chip(p), 0);
        }
        // Input 16 has no place in the cell map
        assert_false(fet_on(p, BQ796XX_CELLS_PER_DEVICE));
        assert_int_equal(chain.cb_timer[p][BQ796XX_CELLS_PER_DEVICE - 1], 0);
    }
    assert_chip_rules_kept();
}

static void test_no_balancing_on_a_pack_that_is_not_the_profiles(void **state) {
    (void)state;
    uint32_t presence[] = CELL_PRESENCE_MASK;
    bool profile_has_empty_inputs = false;
    for(int i=0; i<NUM_MODULES * CELL_MAP_CELLS_PER_MODULE; i++) {
        profile_has_empty_inputs |= bmb3y_logical_index(presence, i) < 0;
    }
    if(!profile_has_empty_inputs) {
        skip();
    }

    // Cells where the profile has none: the cell numbers can't be trusted
    chain.empty_input_mV = 3300;
    bring_up();
    assert_true(model.bmb_diag.presence_mismatch);
    memset(sm_request, 0xFF, sizeof(sm_request));
    ticks(3 * CYCLE);
    assert_int_equal(chain.bal_go, 0);
    assert_false(chain.fet_seen_on);
}

static void test_balancing_is_off_before_the_chips_sleep(void **state) {
    (void)state;
    int cells[3];
    start_balancing_three_cells(cells);

    // Slow mode, with a state machine that goes on asking (the real one
    // doesn't): nothing is armed any more, and the chips are only sent to
    // sleep with every FET off
    model.system_sm.state = SYSTEM_STATE_INACTIVE;
    model.contactor_sm.state = CONTACTORS_STATE_OPEN;
    bms_event_slots[ERR_CELL_VOLTAGE_LOW].level = LEVEL_WARNING;
    ticks(CYCLE);
    assert_true(model.cell_voltage_slow_mode);
    assert_true(chain.sleeps >= 1);
    assert_true(chain.asleep);
    assert_int_equal(fets_on(), 0);

    int stored = cells_stored;
    for(int i=0; i<2 * SLOW_CYCLE; i++) {
        tick();
        assert_int_equal(fets_on(), 0);
    }
    assert_int_equal(chain.fets_on_at_sleep, 0);
    assert_int_equal(chain.sleeps, 3);
    // The slow readings are stored: nothing skews them
    assert_int_equal(cells_stored - stored, 2 * NUM_CELLS);
    assert_false(model.balancing_active);
    assert_chip_rules_kept();
}

static void test_a_stop_the_chips_did_not_confirm_is_sent_again_before_sleep(void **state) {
    (void)state;
    int cells[3];
    start_balancing_three_cells(cells);

    // The stop's BAL_GO is lost on the way, and the chips don't answer the
    // status read that would show it
    chain.lose_bal_go = 1;
    chain.no_balance_status = true;
    model.system_sm.state = SYSTEM_STATE_INACTIVE;
    model.contactor_sm.state = CONTACTORS_STATE_OPEN;
    bms_event_slots[ERR_CELL_VOLTAGE_LOW].level = LEVEL_WARNING;
    ticks(CYCLE);
    assert_int_equal(chain.bal_go_lost, 1);
    assert_true(chain.asleep);
    assert_int_equal(chain.fets_on_at_sleep, 0);
    assert_int_equal(fets_on(), 0);
}

static void test_balancing_is_off_before_the_chips_shut_down(void **state) {
    (void)state;
    int cells[3];
    start_balancing_three_cells(cells);

    bms_event_slots[ERR_CELL_VOLTAGE_VERY_LOW].level = LEVEL_FATAL;
    ticks(CYCLE);
    assert_int_equal(chain.shutdowns, 1);
    assert_int_equal(chain.fets_on_at_shutdown, 0);
    assert_int_equal(fets_on(), 0);
    assert_false(model.balancing_active);

    // Back from it, the state machine's requests are honoured again
    bms_event_slots[ERR_CELL_VOLTAGE_VERY_LOW].level = LEVEL_NONE;
    ticks(5 * CYCLE);
    assert_true(link_is("up"));
    assert_int_equal(fets_on(), 3);
    assert_chip_rules_kept();
}

static void test_a_lost_stop_is_sent_again(void **state) {
    (void)state;
    int cells[3];
    start_balancing_three_cells(cells);

    // The frame that makes the chips take the zeroed timers doesn't arrive.
    // Their status shows them still balancing, and the stop goes out again
    // in the same cycle rather than being left to the timers.
    memset(sm_request, 0, sizeof(sm_request));
    chain.lose_bal_go = 1;
    ticks(CYCLE);
    assert_int_equal(chain.bal_go_lost, 1);
    assert_int_equal(fets_on(), 0);
    ticks(2 * CYCLE);
    assert_false(model.balancing_active);
    assert_true(millis() - model.cell_voltages_millis < CYCLE * TIMESTEP_PERIOD_MS);
}

static void test_a_lost_stop_that_cannot_be_checked_holds_the_readings_back(void **state) {
    (void)state;
    int cells[3];
    start_balancing_three_cells(cells);

    // The stop's BAL_GO is lost and the status read that would show it goes
    // unanswered: the FETs stay on, so nothing may be stored (the stand-in
    // store_cell_voltage fails the test if it is)
    memset(sm_request, 0, sizeof(sm_request));
    chain.lose_bal_go = 1;
    chain.no_balance_status = true;
    int stored = cells_stored;
    ticks(3 * CYCLE);
    assert_int_equal(chain.bal_go_lost, 1);
    assert_int_equal(cells_stored, stored);
    assert_true(model.balancing_active);

    // Once the chips can say they have stopped, readings are stored again
    chain.no_balance_status = false;
    ticks(3 * CYCLE);
    assert_int_equal(fets_on(), 0);
    assert_true(cells_stored > stored);
    assert_false(model.balancing_active);
}

static void test_a_chip_paused_for_heat_is_not_given_up_on(void **state) {
    (void)state;
    int cells[3];
    start_balancing_three_cells(cells);

    // Too hot: the chips pause, their timers standing still. Our stops are
    // lost for longer than the timers would have taken.
    chain.hot = true;
    memset(sm_request, 0, sizeof(sm_request));
    chain.lose_bal_go = 1000;
    ticks(20000 / TIMESTEP_PERIOD_MS);
    // The stops keep coming as long as the chips say they are balancing
    chain.lose_bal_go = 0;
    ticks(2 * CYCLE);
    // So when they cool down, nothing starts again
    chain.hot = false;
    ticks(CYCLE);
    assert_int_equal(fets_on(), 0);
    for(int p=0; p<NUM_MODULES; p++) {
        for(int input=1; input<=BQ796XX_CELLS_PER_DEVICE; input++) {
            assert_false(input_balancing(p, input));
        }
    }
    assert_false(model.balancing_active);
}

static void test_a_chip_that_stops_answering_stops_the_balancing(void **state) {
    (void)state;
    int cells[3];
    start_balancing_three_cells(cells);

    // The chips still hear us, but a cycle's reads fail: nothing stays armed
    // on readings we don't have, well before the chain is started afresh
    chain.silent_position = 2;
    ticks(CYCLE);
    assert_int_equal(chain.wake_tones, 1);
    assert_int_equal(fets_on(), 0);

    // Once the chain reads again, balancing picks up
    chain.silent_position = -1;
    ticks(6 * CYCLE);
    assert_true(link_is("up"));
    assert_int_equal(fets_on(), 3);
    assert_chip_rules_kept();
}

static void test_a_chain_out_of_reach_stops_on_its_own_timers(void **state) {
    (void)state;
    int cells[3];
    start_balancing_three_cells(cells);

    // Nothing we send arrives any more (a broken wire): our stop doesn't
    // either, so only the chips' own timers end it, ten seconds after the
    // last time they were started
    chain.deaf = true;
    int stored = cells_stored;
    ticks(5 * CYCLE);
    assert_int_equal(fets_on(), 3);
    ticks(10000 / TIMESTEP_PERIOD_MS - 5 * CYCLE + 2);
    assert_int_equal(fets_on(), 0);
    // Meanwhile the driver has been trying to start the chain again, and
    // has stored nothing
    assert_false(link_is("up"));
    assert_true(chain.wake_tones >= 3);
    assert_int_equal(cells_stored, stored);
    assert_false(model.balancing_active);

    // Wire mended: read, then balanced, again
    chain.deaf = false;
    ticks(6 * CYCLE);
    assert_true(link_is("up"));
    assert_true(cells_stored > stored);
    assert_int_equal(fets_on(), 3);
    assert_chip_rules_kept();
}

static void test_a_controller_that_stops_leaves_it_to_the_timers(void **state) {
    (void)state;
    int cells[3];
    start_balancing_three_cells(cells);

    // The controller hangs or loses power: no more ticks at all. The last
    // start was at most a cycle ago.
    now_us += 8000000;
    assert_int_equal(fets_on(), 3);
    now_us += 2000000;
    assert_int_equal(fets_on(), 0);
}

static void test_the_console_can_switch_balancing_off(void **state) {
    (void)state;
    int cells[3];
    start_balancing_three_cells(cells);
    model.balancing_sm.state = BALANCING_STATE_ACTIVE;
    model.balancing_sm.balance_time_remaining[cells[0]] = 100;

    // Off: at once, not at the next cycle, and the session is dropped
    bq796xx_balancing_enable(&model, false);
    assert_int_equal(fets_on(), 0);
    assert_false(bq796xx_balancing_enabled());
    assert_int_equal(model.balancing_sm.state, BALANCING_STATE_IDLE);
    assert_int_equal(model.balancing_sm.balance_time_remaining[cells[0]], 0);

    // It stays off whatever the state machine would ask, and readings are
    // stored every cycle again
    int asked = sm_ticks;
    ticks(CYCLE);
    int stored = cells_stored;
    ticks(4 * CYCLE);
    assert_int_equal(sm_ticks, asked);
    assert_int_equal(fets_on(), 0);
    assert_int_equal(cells_stored - stored, 4 * NUM_CELLS);
    assert_false(model.balancing_active);
    for(int p=0; p<NUM_MODULES; p++) {
        assert_int_equal(bq796xx_balancing_inputs(p), 0);
    }

    // On again
    bq796xx_balancing_enable(&model, true);
    ticks(CYCLE);
    assert_int_equal(fets_on(), 3);
    assert_chip_rules_kept();
}

static void test_stopping_the_cycle_by_hand_stops_the_balancing_first(void **state) {
    (void)state;
    int cells[3];
    start_balancing_three_cells(cells);

    // What `bq auto 0` does
    bq796xx_balancing_halt(&model);
    bq796xx_auto = false;
    bq796xx_link_reset();
    assert_int_equal(fets_on(), 0);
    assert_false(model.balancing_active);
    int commands = chain.commands;
    ticks(3 * CYCLE);
    assert_int_equal(chain.commands, commands);
}

#else // BQ796XX_TEST_REAL_BALANCING

// The real state machine, on a pack whose cells differ by up to 85mV
static void test_a_balancing_session_with_the_real_state_machine(void **state) {
    (void)state;
    sm_init((sm_t*)&model.balancing_sm, "balancing");
    model.auto_balancing_period_ms = 1000;
    model.balancing_periods_per_mV = 5;
    model.balance_min_offset_mV = 2;
    model.minimum_balancing_voltage_mV = 3000;
    model.balancing_start_voltage_mV = 3300;
    bring_up();
    ticks(2 * CYCLE);
    assert_int_equal(model.balancing_sm.state, BALANCING_STATE_ACTIVE);

    uint32_t presence[] = CELL_PRESENCE_MASK;
    int stored = cells_stored;
    int sets = 0;
    int ticks_with_fets_on = 0;
    millis_t oldest = 0;
    const int total_ticks = 30 * CYCLE;
    for(int i=0; i<total_ticks; i++) {
        tick();
        ticks_with_fets_on += any_fet_on();

        // Only cells the state machine wants bled are, and never the lowest
        for(int p=0; p<NUM_MODULES; p++) {
            for(int input=1; input<=BQ796XX_CELLS_PER_DEVICE; input++) {
                if(!fet_on(p, input)) {
                    continue;
                }
                int cell = bmb3y_logical_index(presence, bq796xx_physical_index(p, input));
                assert_true(cell >= 0);
                assert_true(stored_cell_mV[cell] > model.cell_voltage_min_mV + model.balance_min_offset_mV);
                assert_false(fet_on(p, input + 1));
            }
        }

        if(cells_stored != stored) {
            // (store_cell_voltage has checked the FETs were off, and for how long)
            assert_int_equal(cells_stored - stored, NUM_CELLS);
            stored = cells_stored;
            sets++;
        }
        millis_t age = millis() - model.cell_voltages_millis;
        oldest = age > oldest ? age : oldest;
    }
    // A pause for readings every fifth cycle, bleeding the rest of the time
    assert_true(sets >= 5);
    assert_true(oldest < CELL_VOLTAGE_STALE_THRESHOLD_MS / 2);
    assert_true(ticks_with_fets_on > total_ticks * 3 / 4);
    assert_int_equal(get_event_count(ERR_BMB_READ_ERROR), 0);
    // What was stored is the pack as it is, not as it reads while bleeding
    for(int p=0; p<NUM_MODULES; p++) {
        for(int input=1; input<=BQ796XX_MAPPED_INPUTS; input++) {
            int cell = bmb3y_logical_index(presence, bq796xx_physical_index(p, input));
            if(cell >= 0) {
                assert_int_in_range(stored_cell_mV[cell], cell_mV(p, input) - 1, cell_mV(p, input) + 1);
            }
        }
    }
    assert_chip_rules_kept();

    // Balancing switched off in the settings: the session ends, the chips stop
    model.auto_balancing_period_ms = 0;
    ticks(2 * CYCLE);
    assert_int_equal(model.balancing_sm.state, BALANCING_STATE_IDLE);
    assert_int_equal(fets_on(), 0);
    stored = cells_stored;
    ticks(3 * CYCLE);
    assert_int_equal(cells_stored - stored, 3 * NUM_CELLS);
    assert_false(model.balancing_active);
}

// In slow mode the real state machine asks for nothing, and the chips sleep
static void test_the_real_state_machine_stops_for_slow_mode(void **state) {
    (void)state;
    sm_init((sm_t*)&model.balancing_sm, "balancing");
    model.auto_balancing_period_ms = 1000;
    model.balancing_periods_per_mV = 5;
    model.balance_min_offset_mV = 2;
    model.minimum_balancing_voltage_mV = 3000;
    model.balancing_start_voltage_mV = 3300;
    bring_up();
    ticks(2 * CYCLE);
    assert_true(any_fet_on());

    model.system_sm.state = SYSTEM_STATE_INACTIVE;
    model.contactor_sm.state = CONTACTORS_STATE_OPEN;
    bms_event_slots[ERR_CELL_VOLTAGE_LOW].level = LEVEL_WARNING;
    ticks(CYCLE + 2 * SLOW_CYCLE);
    assert_true(model.cell_voltage_slow_mode);
    assert_int_equal(model.balancing_sm.state, BALANCING_STATE_IDLE);
    assert_true(chain.asleep);
    assert_int_equal(chain.fets_on_at_sleep, 0);
    assert_int_equal(fets_on(), 0);
    assert_chip_rules_kept();
}

#endif

int main(void) {
    const struct CMUnitTest tests[] = {
        cmocka_unit_test_setup(test_wakes_addresses_and_reads, setup),
        cmocka_unit_test_setup(test_keeps_reading_every_cycle, setup),
        cmocka_unit_test_setup(test_a_silent_chip_is_an_error_and_then_a_fresh_start, setup),
        cmocka_unit_test_setup(test_a_chain_that_never_answers_is_woken_again_and_again, setup),
        cmocka_unit_test_setup(test_a_cell_where_the_profile_has_none_is_flagged, setup),
        cmocka_unit_test_setup(test_no_cell_data_while_the_adc_has_none, setup),
        cmocka_unit_test_setup(test_slow_mode_sleeps_between_reads, setup),
        cmocka_unit_test_setup(test_flags_a_wake_sets_are_cleared_before_the_reads, setup),
        cmocka_unit_test_setup(test_cells_are_read_through_the_53hz_filter, setup),
        cmocka_unit_test_setup(test_the_cell_filter_can_be_switched_off, setup),
        cmocka_unit_test_setup(test_a_flag_set_while_awake_is_cleared_within_a_cycle, setup),
        cmocka_unit_test_setup(test_each_chip_gets_its_customer_crc_after_bring_up, setup),
        cmocka_unit_test_setup(test_a_customer_crc_change_later_is_not_taken_over, setup),
        cmocka_unit_test_setup(test_a_chip_whose_configuration_didnt_take_keeps_its_crc_fault, setup),
        cmocka_unit_test_setup(test_a_chip_with_a_bad_otp_load_is_never_read, setup),
        cmocka_unit_test_setup(test_a_chip_with_lpf_fail_or_a_reference_fault_is_not_read, setup),
        cmocka_unit_test_setup(test_a_flag_set_during_sleep_is_seen_on_the_wake, setup),
        cmocka_unit_test_setup(test_very_low_cells_shut_the_chips_down, setup),
        cmocka_unit_test_setup(test_a_chain_that_misses_the_wake_from_sleep_is_started_again_at_once, setup),
        cmocka_unit_test_setup(test_a_slow_cycle_that_fails_is_dealt_with_at_the_fast_rate, setup),
        cmocka_unit_test_setup(test_an_adc_that_stays_frozen_after_sleep_is_not_trusted, setup),
        cmocka_unit_test_setup(test_very_low_cells_while_the_chain_wakes_still_shut_it_down, setup),
        cmocka_unit_test_setup(test_a_thermistor_reference_that_is_off_makes_its_thermistors_faults, setup),
        cmocka_unit_test_setup(test_a_negative_voltage_on_an_empty_input_is_flagged, setup),
        cmocka_unit_test_setup(test_switched_off_it_leaves_the_link_alone, setup),
        cmocka_unit_test_setup(test_nothing_balances_unasked, setup),
#ifndef BQ796XX_TEST_REAL_BALANCING
        cmocka_unit_test_setup(test_balances_the_cells_asked_for, setup),
        cmocka_unit_test_setup(test_a_pause_gives_readings_that_are_stored, setup),
        cmocka_unit_test_setup(test_asked_for_every_cell_it_keeps_to_the_chips_rules, setup),
        cmocka_unit_test_setup(test_no_balancing_on_a_pack_that_is_not_the_profiles, setup),
        cmocka_unit_test_setup(test_balancing_is_off_before_the_chips_sleep, setup),
        cmocka_unit_test_setup(test_a_stop_the_chips_did_not_confirm_is_sent_again_before_sleep, setup),
        cmocka_unit_test_setup(test_balancing_is_off_before_the_chips_shut_down, setup),
        cmocka_unit_test_setup(test_a_lost_stop_is_sent_again, setup),
        cmocka_unit_test_setup(test_a_lost_stop_that_cannot_be_checked_holds_the_readings_back, setup),
        cmocka_unit_test_setup(test_a_chip_paused_for_heat_is_not_given_up_on, setup),
        cmocka_unit_test_setup(test_a_chip_that_stops_answering_stops_the_balancing, setup),
        cmocka_unit_test_setup(test_a_chain_out_of_reach_stops_on_its_own_timers, setup),
        cmocka_unit_test_setup(test_a_controller_that_stops_leaves_it_to_the_timers, setup),
        cmocka_unit_test_setup(test_the_console_can_switch_balancing_off, setup),
        cmocka_unit_test_setup(test_stopping_the_cycle_by_hand_stops_the_balancing_first, setup),
#else
        cmocka_unit_test_setup(test_a_balancing_session_with_the_real_state_machine, setup),
        cmocka_unit_test_setup(test_the_real_state_machine_stops_for_slow_mode, setup),
#endif
    };
    return cmocka_run_group_tests(tests, NULL, NULL);
}
