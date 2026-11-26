// The BQ796xx automatic cycle (bq796xx_tick), against a simulated daisy chain:
// chips that need a wake tone and time to pass it on, take their addresses
// one frame each, answer stack reads from the top down, and can be put to
// sleep, shut down, or made to misbehave.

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

bq796xx_phy_config_t bq796xx_phy_config;

// What the driver stores in the model
static int16_t stored_cell_mV[120];
static int cells_stored;
static int16_t stored_thermistor_dC[THERMISTOR_ARRAY_LEN];
static bool stored_thermistor_valid[THERMISTOR_ARRAY_LEN];
static int thermistors_stored;
static int16_t stored_die_dC[NUM_MODULES];
static int dies_stored;

void store_cell_voltage(bms_model_t *model, uint8_t logical_index, int16_t voltage_mV) {
    (void)model;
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
    uint16_t address_reg;  // register the addresses were written to

    // Misbehaviour
    int silent_position;   // this chip (and so every chip below it) doesn't answer
    int16_t unmapped_input_mV; // what input 16 reads
    int16_t empty_input_mV;    // what an input without a cell reads

    // What the driver did
    int wake_tones, sleep_to_active_tones, sleeps, shutdowns, commands;
    int commands_while_not_ready;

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
    chain.asleep = false;
}

static void chain_power_on(void) {
    memset(&chain, 0, sizeof(chain));
    chain_reset_chips();
    chain.silent_position = -1;
    chain.unmapped_input_mV = -14;
    chain.empty_input_mV = 450;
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
    return 3300 + 10 * position + input;
}

#define TSREF_RAW 0x7311
#define DIE_RAW 1260 // 31.5C

// One register byte of the chip at `position`
static uint8_t chip_register(int position, uint16_t reg) {
    uint32_t presence[] = CELL_PRESENCE_MASK;
    uint8_t pair[2];

    if(reg >= BQ796XX_REG_VCELL16_HI && reg < BQ796XX_REG_VCELL16_HI + 2 * BQ796XX_CELLS_PER_DEVICE) {
        int input = BQ796XX_CELLS_PER_DEVICE - (reg - BQ796XX_REG_VCELL16_HI) / 2;
        int physical_index = bq796xx_physical_index(position, input);
        int16_t raw;
        if(!chain.adc_running) {
            raw = BQ796XX_ADC_NOT_READ;
        } else if(physical_index < 0) {
            raw = mV_to_vcell(chain.unmapped_input_mV);
        } else if(bmb3y_logical_index(presence, physical_index) >= 0) {
            raw = mV_to_vcell(cell_mV(position, input));
        } else {
            raw = mV_to_vcell(chain.empty_input_mV);
        }
        put16(pair, raw);
        return pair[(reg - BQ796XX_REG_VCELL16_HI) % 2];
    }
    if(reg >= BQ796XX_REG_TSREF_HI && reg < BQ796XX_REG_TSREF_HI + 2) {
        put16(pair, TSREF_RAW);
        return pair[reg - BQ796XX_REG_TSREF_HI];
    }
    if(reg >= BQ796XX_REG_GPIO1_HI && reg < BQ796XX_REG_GPIO1_HI + 2 * BQ796XX_GPIOS_PER_DEVICE) {
        int gpio = 1 + (reg - BQ796XX_REG_GPIO1_HI) / 2;
        // A thermistor at 25C sits at half of TSREF; an unused GPIO near ground
        bool listed = bq796xx_thermistor_index(THERMISTOR_PRESENCE_BY_MODULE, position, gpio) >= 0;
        put16(pair, listed ? (int16_t)(0.5f * TSREF_RAW * BQ796XX_TSREF_UV_PER_LSB / BQ796XX_GPIO_UV_PER_LSB) : 0x0130);
        return pair[(reg - BQ796XX_REG_GPIO1_HI) % 2];
    }
    if(reg >= BQ796XX_REG_DIETEMP1_HI && reg < BQ796XX_REG_DIETEMP1_HI + 2) {
        put16(pair, DIE_RAW);
        return pair[reg - BQ796XX_REG_DIETEMP1_HI];
    }
    if(reg == BQ796XX_REG_DIR0_ADDR || reg == BQ796XX_REG_DIR1_ADDR) {
        return chain.address[position];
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
        } else if(cmd.reg == BQ796XX_REG_COMM_CTRL) {
            chain.top_position = -1;
        }
        return;
    }
    if(chain.reverse != (BQ796XX_REVERSE_FOR_TEST != 0)) {
        return;
    }

    if(is_write) {
        if(cmd.reg == BQ796XX_REG_CONTROL1 && cmd.type == BQ796XX_REQ_BROADCAST_WRITE) {
            uint8_t value = cmd.data[0];
            chain.reverse = value & BQ796XX_CONTROL1_DIR_SEL;
            if(value & BQ796XX_CONTROL1_ADDR_WR) {
                chain.next_to_address = 0;
            }
            if(value & BQ796XX_CONTROL1_GOTO_SLEEP) {
                chain.asleep = true;
                chain.adc_running = false;
                chain.sleeps++;
            }
            if(value & BQ796XX_CONTROL1_GOTO_SHUTDOWN) {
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
        } else if(cmd.reg == BQ796XX_REG_ADC_CTRL1) {
            chain.adc_running = (cmd.data[0] & 0x04) != 0;
        }
        return;
    }

    // A stack read: the top chip answers first, each one below once the one
    // above it has. Without a top of stack nobody starts.
    if(cmd.type != BQ796XX_REQ_STACK_READ || chain.top_position < 0) {
        return;
    }
    size_t count = (size_t)cmd.data[0] + 1;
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
    if(couplets == BQ796XX_TONE_WAKE) {
        // A wake tone resets every chip; the last hears it after 10ms a chip
        chain.wake_tones++;
        chain.awake = true;
        chain_reset_chips();
        chain.ready_us = now_us + 10000u * NUM_MODULES;
    } else if(couplets == BQ796XX_TONE_SLEEP_TO_ACTIVE) {
        chain.sleep_to_active_tones++;
        if(chain.awake) {
            chain.asleep = false;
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

bms_model_t model;

static void tick(void) {
    stored_timestep++;
    stored_millis += TIMESTEP_PERIOD_MS;
    stored_millis64 += TIMESTEP_PERIOD_MS;
    now_us += TIMESTEP_PERIOD_MS * 1000;
    bq796xx_tick(&model);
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
    bq796xx_link_reset();
    cells_stored = thermistors_stored = dies_stored = 0;
    memset(stored_cell_mV, 0, sizeof(stored_cell_mV));
    return 0;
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

    // The ADC stops by itself (as after a reset we didn't see)
    chain.adc_running = false;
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

    // Leaving slow mode: read at the fast rate again, on fresh readings
    bms_event_slots[ERR_CELL_VOLTAGE_LOW].level = LEVEL_NONE;
    model.system_sm.state = SYSTEM_STATE_OPERATING;
    ticks(SLOW_CYCLE + CYCLE);
    assert_false(model.cell_voltage_slow_mode);
    assert_false(chain.asleep);
    stored = cells_stored;
    ticks(4 * CYCLE);
    assert_int_equal(cells_stored - stored, 4 * NUM_CELLS);
    assert_true(millis() - model.cell_voltages_millis < CYCLE * TIMESTEP_PERIOD_MS);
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

static void test_switched_off_it_leaves_the_link_alone(void **state) {
    (void)state;
    bq796xx_auto = false;
    ticks(4 * CYCLE);
    assert_int_equal(chain.wake_tones, 0);
    assert_int_equal(chain.commands, 0);
}

int main(void) {
    const struct CMUnitTest tests[] = {
        cmocka_unit_test_setup(test_wakes_addresses_and_reads, setup),
        cmocka_unit_test_setup(test_keeps_reading_every_cycle, setup),
        cmocka_unit_test_setup(test_a_silent_chip_is_an_error_and_then_a_fresh_start, setup),
        cmocka_unit_test_setup(test_a_chain_that_never_answers_is_woken_again_and_again, setup),
        cmocka_unit_test_setup(test_a_cell_where_the_profile_has_none_is_flagged, setup),
        cmocka_unit_test_setup(test_no_cell_data_while_the_adc_has_none, setup),
        cmocka_unit_test_setup(test_slow_mode_sleeps_between_reads, setup),
        cmocka_unit_test_setup(test_very_low_cells_shut_the_chips_down, setup),
        cmocka_unit_test_setup(test_switched_off_it_leaves_the_link_alone, setup),
    };
    return cmocka_run_group_tests(tests, NULL, NULL);
}
