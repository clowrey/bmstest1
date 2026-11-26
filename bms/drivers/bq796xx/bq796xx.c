#include "bq796xx.h"
#include "bq796xx_cells.h"
#include "bq796xx_phy.h"

#include "app/model.h"
#include "config/limits.h"
#include "drivers/bmb3y/bmb3y_cells.h"
#include "drivers/bmb3y/bmb3y_power.h"
#include "sys/events/events.h"
#include "sys/logging/logging.h"
#include "sys/time/time.h"

#include "pico/stdlib.h"

#include <stdio.h>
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
//   step 5  in slow mode, put the chips to sleep until the next cycle
// A chain that has just been woken is addressed and configured once its
// devices have had time to pass the wake tone along.
//
// In slow mode the cycle is 41s, and the chips sleep in between: awake, each
// draws about 10mA from its own cells.

#define STEP_START 0
#define STEP_CELLS 1
#define STEP_THERMISTORS 2
#define STEP_DIE_TEMPS 3
#define STEP_SLEEP 5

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
    int n = bq796xx_read(BQ796XX_REQ_STACK_READ, 0, reg, count, raw, NUM_MODULES);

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
        return false;
    }
    return true;
}

// Address the chain and set it converting. True if every device answers.
static bool bring_up(void) {
    int n = bq796xx_address_chain(NUM_MODULES, BQ796XX_FIRST_ADDRESS, BQ796XX_REVERSE);
    if(n != NUM_MODULES) {
        error_printf("BQ796xx: %d of %d devices answer after addressing\n", n, NUM_MODULES);
        count_bms_event(ERR_BMB_READ_ERROR, 0x0500000000000000 | (uint64_t)n);
        return false;
    }

    // The thermistor reference, every GPIO as an ADC input, and the cell ADC
    // running continuously. The reset flag every wake sets is cleared so that
    // a later reset shows.
    const uint8_t gpio_adc[4] = {0x12, 0x12, 0x12, 0x12};
    const uint8_t clear_faults[2] = {0xFF, 0xFF};
    bq796xx_write_byte(BQ796XX_REQ_STACK_WRITE, 0, BQ796XX_REG_CONTROL2, BQ796XX_CONTROL2_TSREF_EN);
    bq796xx_write(BQ796XX_REQ_STACK_WRITE, 0, BQ796XX_REG_GPIO_CONF1, gpio_adc, sizeof(gpio_adc));
    bq796xx_write_byte(BQ796XX_REQ_STACK_WRITE, 0, BQ796XX_REG_ADC_CTRL1, BQ796XX_ADC_CTRL1_MAIN_CONTINUOUS);
    bq796xx_write(BQ796XX_REQ_STACK_WRITE, 0, BQ796XX_REG_FAULT_RST1, clear_faults, sizeof(clear_faults));
    return true;
}

// Check and store one cycle's cell voltages. False if a device didn't answer.
static bool read_cells(bms_model_t *model) {
    if(!read_all(BQ796XX_REG_VCELL16_HI, 2 * BQ796XX_CELLS_PER_DEVICE, 0x0100000000000000)) {
        return false;
    }

    uint32_t cell_presence_mask[] = CELL_PRESENCE_MASK;
    bmb3y_diagnostics_t *diag = &model->bmb_diag;
    bool not_converted = false;
    uint64_t absent_data = 0;
    bool absent_ok = true;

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
                if(mV != CELL_MV_NOT_READ && mV > BQ796XX_ABSENT_INPUT_MAX_mV) {
                    diag->observed_presence_mask[bmb3y_presence_word(physical_index)] |= bit;
                } else {
                    diag->observed_presence_mask[bmb3y_presence_word(physical_index)] &= ~bit;
                }
            }

            if(logical_index < 0) {
                // No cell here according to the profile: it must read as empty
                if(mV != CELL_MV_NOT_READ && mV > BQ796XX_ABSENT_INPUT_MAX_mV) {
                    absent_ok = false;
                    absent_data = ((uint64_t)position << 24) | ((uint64_t)input << 16) | (uint16_t)mV;
                }
                continue;
            }
            if(mV == CELL_MV_NOT_READ) {
                // The ADC hasn't delivered yet (just started, or stopped)
                not_converted = true;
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

    if(not_converted) {
        count_bms_event(ERR_BMB_READ_ERROR, 0x0600000000000000);
        return false;
    }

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
    for(int position=0; position<NUM_MODULES; position++) {
        const uint8_t *data = replies[position].data;
        int16_t tsref = be16(&data[0]);
        for(int gpio=1; gpio<=BQ796XX_GPIOS_PER_DEVICE; gpio++) {
            float ratio = bq796xx_ntc_ratio(be16(&data[2 * gpio]), tsref);
            gpio_ratio_e4[position][gpio - 1] = (int16_t)(ratio * 10000.0f);

            int index = bq796xx_thermistor_index(THERMISTOR_PRESENCE_BY_MODULE, position, gpio);
            if(index < 0) {
                continue;
            }
            bool valid = bq796xx_ntc_ratio_valid(ratio);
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
        int16_t raw = be16(replies[position].data);
        if(raw == BQ796XX_ADC_NOT_READ) {
            return false;
        }
        store_bmb_die_temperature(model, (uint8_t)position, bq796xx_dietemp_to_dC(raw));
    }
    model->bmb_die_temperatures_millis = millis();
    return true;
}

// Wake the chips we put to sleep. A SLEEP to ACTIVE tone keeps their
// addresses and settings, but the link needs its dummy frames again and the
// ADC has stopped.
static void wake_from_sleep(void) {
    static bq796xx_reply_t dummy[NUM_MODULES];
    const uint8_t zero = 0;
    bq796xx_phy_send_tone(true, BQ796XX_TONE_SLEEP_TO_ACTIVE);
    // Up to 230us per device to pass the tone on
    sleep_us(250 * NUM_MODULES);
    bq796xx_write(BQ796XX_REQ_STACK_WRITE, 0, BQ796XX_REG_OTP_ECC_DATAIN1, &zero, 1);
    bq796xx_read(BQ796XX_REQ_STACK_READ, 0, BQ796XX_REG_OTP_ECC_DATAIN1, 1, dummy, NUM_MODULES);
    bq796xx_write_byte(BQ796XX_REQ_STACK_WRITE, 0, BQ796XX_REG_ADC_CTRL1, BQ796XX_ADC_CTRL1_MAIN_CONTINUOUS);
}

void bq796xx_tick(bms_model_t *model) {
    if(!bq796xx_auto) {
        return;
    }

    if(bmb3y_should_stop(model)) {
        // Cells too low to keep feeding the chips: shut them down and stay
        // quiet (the stale cell voltages raise their own fault)
        if(link.state == LINK_UP || link.state == LINK_ASLEEP) {
            if(link.state == LINK_ASLEEP) {
                wake_from_sleep();
            }
            bq796xx_write_byte(BQ796XX_REQ_BROADCAST_WRITE, 0, BQ796XX_REG_CONTROL1,
                direction_bits() | BQ796XX_CONTROL1_GOTO_SHUTDOWN);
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
    int period_mask = model->cell_voltage_slow_mode ? slow_period_mask : 0x3f;

    int step = (int)((timestep() + (uint32_t)link.timestep_offset) & (uint32_t)period_mask);
    if(period_mask != link.period_mask) {
        // Entering or leaving slow mode: start a fresh cycle now
        link.timestep_offset = (link.timestep_offset - step) & period_mask;
        step = 0;
        link.period_mask = period_mask;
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
            bq796xx_send_wake();
            link.wake_timestep = timestep();
            link.state = LINK_WAKING;
        } else if(link.state == LINK_ASLEEP) {
            wake_from_sleep();
            link.state = LINK_UP;
        }
        return;
    }
    if(link.state != LINK_UP) {
        return;
    }

    if(step == STEP_CELLS) {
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

        if(link.cycle_failed) {
            if(++link.failed_cycles > MAX_FAILED_CYCLES) {
                error_printf("BQ796xx: chain lost, starting it again\n");
                link.state = LINK_DOWN;
            }
        } else {
            link.failed_cycles = 0;
            if(model->cell_voltage_slow_mode && !want_slow) {
                // Leave slow mode on fresh readings only
                model->cell_voltage_slow_mode = false;
                info_printf("BQ796xx exiting slow mode\n");
            }
        }
    } else if(step == STEP_SLEEP && model->cell_voltage_slow_mode) {
        bq796xx_write_byte(BQ796XX_REQ_BROADCAST_WRITE, 0, BQ796XX_REG_CONTROL1,
            direction_bits() | BQ796XX_CONTROL1_GOTO_SLEEP);
        link.state = LINK_ASLEEP;
    }
}

void bq796xx_link_reset(void) {
    link.state = LINK_DOWN;
    link.failed_cycles = 0;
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
                len += snprintf(&line[len], sizeof(line) - (size_t)len, " %d=%d.%dC(%d%%%s)", gpio,
                    dC / 10, dC < 0 ? -dC % 10 : dC % 10, (int)(ratio * 100.0f), listed);
            } else {
                len += snprintf(&line[len], sizeof(line) - (size_t)len, " %d=--(%d%%%s)", gpio, (int)(ratio * 100.0f), listed);
            }
        }
        int die = model->bmb_die_temperatures_raw_dC[position];
        snprintf(&line[len], sizeof(line) - (size_t)len, " die=%d.%dC", die / 10, die < 0 ? -die % 10 : die % 10);
        info_printf("%s\n", line);
    }
}
