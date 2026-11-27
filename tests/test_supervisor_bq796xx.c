// The supervisor's decoding of a BQ796xx pack's cell voltage scans from the
// snooped symbols (supervisor/cell_snoop_bq796xx.c), and the cell checks on
// what it decodes. The pack is the first one read with these chips: 108 LFP
// cells on eight devices.

#include <stddef.h>
#include <setjmp.h>
#include <stdarg.h>
#include <cmocka.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "supervisor_config.h"
#include "shared/cell_map.h"
#include "cell_snoop.h"
#include "supervisor_logic.h"
#include "drivers/bq796xx/bq796xx_cells.h"
#include "drivers/bq796xx/bq796xx_frame.h"
#include "drivers/bq796xx/bq796xx_regs.h"

#define DEVICES 8
// Inputs with a cell on each device, from the board outwards
static const int FIRST_INPUT[DEVICES] = {1, 2, 1, 1, 1, 2, 1, 1};
static const int LAST_INPUT[DEVICES] = {13, 14, 14, 14, 15, 14, 12, 14};

static cell_map_t pack_map(void) {
    cell_map_t map = {
        .chemistry = SUPERVISOR_CHEMISTRY,
        .num_cells = 108,
        .num_modules = DEVICES,
        .presence = { 0xdfff1fff, 0xf7ffefff, 0xfdfff7ff, 0x007ffe3f },
    };
    return map;
}

static bool has_cell(int device, int input) {
    return input >= FIRST_INPUT[device] && input <= LAST_INPUT[device];
}

// What each input reads; the tests change entries before sending a scan
static int16_t input_mV[DEVICES][BQ796XX_CELLS_PER_DEVICE + 1];

static void healthy_pack(void) {
    for(int d=0; d<DEVICES; d++) {
        for(int input=1; input<=BQ796XX_CELLS_PER_DEVICE; input++) {
            // Empty inputs float: a few mV, or about half a volt either way
            input_mV[d][input] = has_cell(d, input) ? (int16_t)(3260 + d + input) :
                (input % 2 ? -450 : 448);
        }
    }
}

// The snooper hands over two symbols per byte
static cell_snoop_t snoop;
static bool have_half;
static uint8_t half;

static void feed_symbol(uint8_t symbol) {
    if(!have_half) {
        half = symbol;
        have_half = true;
        return;
    }
    have_half = false;
    cell_snoop_feed(&snoop, (uint8_t)((half << 4) | symbol));
}

static void feed_frame(const uint8_t *frame, size_t len, bool mark_start) {
    for(size_t i=0; i<len; i++) {
        uint8_t symbols[BQ796XX_SLOTS_PER_BYTE + 1];
        size_t n = bq796xx_line_encode(frame[i], mark_start && i == 0, symbols);
        for(size_t j=0; j<n; j++) {
            feed_symbol(symbols[j]);
        }
    }
}

// A reply from a chain with a fault: each device that passes it on marks its
// three address bytes (DEV_CONF[FCOMM_EN]), as these chips do once our
// configuration writes have set their customer CRC fault
static void feed_reply_with_fault_marks(const uint8_t *frame, size_t len) {
    for(size_t i=0; i<len; i++) {
        uint8_t symbols[BQ796XX_SLOTS_PER_BYTE + 1];
        size_t n = bq796xx_line_encode(frame[i], i >= 1 && i <= 3, symbols);
        for(size_t j=0; j<n; j++) {
            feed_symbol(symbols[j]);
        }
    }
}

static void send_read_command(uint16_t reg, size_t count) {
    uint8_t frame[BQ796XX_MAX_COMMAND_LEN];
    size_t n = bq796xx_build_read(frame, BQ796XX_REQ_STACK_READ, 0, reg, count);
    feed_frame(frame, n, true);
}

static size_t build_vcell_reply(uint8_t *frame, int device) {
    frame[0] = 2 * BQ796XX_CELLS_PER_DEVICE - 1;
    frame[1] = (uint8_t)(device + 1);
    frame[2] = BQ796XX_REG_VCELL16_HI >> 8;
    frame[3] = BQ796XX_REG_VCELL16_HI & 0xFF;
    for(int input=1; input<=BQ796XX_CELLS_PER_DEVICE; input++) {
        int mV = input_mV[device][input];
        int16_t raw = (int16_t)((mV * 100000 + (mV >= 0 ? 9536 : -9536)) / 19073);
        uint8_t *at = &frame[4 + 2 * (BQ796XX_CELLS_PER_DEVICE - input)];
        at[0] = (uint8_t)((uint16_t)raw >> 8);
        at[1] = (uint8_t)raw;
    }
    size_t n = 4 + 2 * BQ796XX_CELLS_PER_DEVICE;
    uint16_t crc = bq796xx_crc16(frame, n);
    frame[n] = (uint8_t)crc;
    frame[n + 1] = (uint8_t)(crc >> 8);
    return n + 2;
}

// The BMS's cell voltage read and the answers of the devices in `answering`
// (a bit per device), top of the chain first
static void send_scan(uint16_t answering) {
    send_read_command(BQ796XX_REG_VCELL16_HI, 2 * BQ796XX_CELLS_PER_DEVICE);
    for(int d=DEVICES-1; d>=0; d--) {
        if(answering & (1U << d)) {
            uint8_t frame[BQ796XX_MAX_RESPONSE_LEN];
            size_t n = build_vcell_reply(frame, d);
            feed_frame(frame, n, false);
        }
    }
}

// The BMS's next read (the thermistors) ends the scan
static bool end_scan_with_next_command(void) {
    send_read_command(BQ796XX_REG_TSREF_HI, 18);
    return cell_snoop_take_scan(&snoop);
}

static int setup(void **state) {
    (void)state;
    cell_snoop_init(&snoop);
    have_half = false;
    healthy_pack();
    return 0;
}

static uint16_t check(int16_t *min_mV, int16_t *max_mV, uint8_t *cells_ok) {
    cell_map_t map = pack_map();
    assert_int_equal(cell_map_check(&map), 0);
    return sup_check_cells(&map, snoop.scan_mV, min_mV, max_mV, cells_ok);
}

static void test_a_healthy_scan(void **state) {
    (void)state;
    send_scan(0xFF);
    assert_false(cell_snoop_take_scan(&snoop)); // still waiting for more answers
    assert_true(end_scan_with_next_command());
    assert_int_equal(snoop.scan_module_ok, 0xFF);
    assert_int_equal(snoop.scans, 1);

    // Every cell where the map has one, with its own value
    for(int d=0; d<DEVICES; d++) {
        for(int input=1; input<=BQ796XX_MAPPED_INPUTS; input++) {
            int16_t mV = snoop.scan_mV[bq796xx_physical_index(d, input)];
            assert_int_in_range(mV, input_mV[d][input] - 1, input_mV[d][input] + 1);
        }
    }

    int16_t min_mV, max_mV;
    uint8_t cells_ok;
    assert_int_equal(check(&min_mV, &max_mV, &cells_ok), 0);
    assert_int_equal(cells_ok, 108);
    assert_int_in_range(min_mV, 3261, 3263);
    assert_int_in_range(max_mV, 3279, 3283);
}

static void test_scan_ends_when_the_line_goes_quiet(void **state) {
    (void)state;
    send_scan(0xFF);
    assert_false(cell_snoop_take_scan(&snoop));
    cell_snoop_idle(&snoop);
    assert_true(cell_snoop_take_scan(&snoop));
    assert_int_equal(snoop.scan_module_ok, 0xFF);

    // And only once
    cell_snoop_idle(&snoop);
    assert_false(cell_snoop_take_scan(&snoop));
}

static void test_scans_back_to_back(void **state) {
    (void)state;
    for(int i=0; i<5; i++) {
        input_mV[3][5] = (int16_t)(3300 + i);
        send_scan(0xFF);
        assert_true(end_scan_with_next_command());
        assert_int_in_range(snoop.scan_mV[bq796xx_physical_index(3, 5)], 3299 + i, 3301 + i);
    }
    assert_int_equal(snoop.scans, 5);
    assert_int_equal(snoop.incomplete_scans, 0);
}

static void test_a_device_that_does_not_answer(void **state) {
    (void)state;
    // The chain answers from the top down to the one above the silent device
    send_scan(0xF0);
    assert_true(end_scan_with_next_command());
    assert_int_equal(snoop.scan_module_ok, 0xF0);
    // Its channels are unread, not zero
    assert_int_equal(snoop.scan_mV[bq796xx_physical_index(2, 3)], CELL_MV_NOT_READ);

    // The supervisor treats that as a missing scan
    sup_logic_t logic;
    sup_logic_init(&logic);
    logic.map = pack_map();
    logic.have_map = true;
    sup_logic_on_scan(&logic, snoop.scan_mV, snoop.scan_module_ok, 1000);
    assert_int_equal(logic.incomplete_scans, 1);
    assert_int_equal(logic.scans, 0);

    // Nobody answering at all is not a scan
    send_scan(0x00);
    assert_false(end_scan_with_next_command());
    assert_int_equal(snoop.incomplete_scans, 1);
}

static void test_a_damaged_reply_is_not_used(void **state) {
    (void)state;
    send_read_command(BQ796XX_REG_VCELL16_HI, 2 * BQ796XX_CELLS_PER_DEVICE);
    for(int d=DEVICES-1; d>=0; d--) {
        uint8_t frame[BQ796XX_MAX_RESPONSE_LEN];
        size_t n = build_vcell_reply(frame, d);
        if(d == 5) {
            frame[10] ^= 0x04; // one bit of one cell
        }
        feed_frame(frame, n, false);
    }
    assert_true(end_scan_with_next_command());
    assert_int_equal(snoop.scan_module_ok, 0xFF & ~(1U << 5));
    assert_int_equal(snoop.scan_mV[bq796xx_physical_index(5, 4)], CELL_MV_NOT_READ);
    // The devices after the damaged frame are still decoded
    assert_int_in_range(snoop.scan_mV[bq796xx_physical_index(0, 4)], input_mV[0][4] - 1, input_mV[0][4] + 1);
}

// With fault marks on the address bytes, a damaged reply costs that device
// only, wherever it is in the chain: the next reply's first mark puts the
// decoder back in step
static void test_a_damaged_reply_among_fault_marked_ones_costs_only_itself(void **state) {
    (void)state;
    for(int damaged=0; damaged<DEVICES; damaged++) {
        send_read_command(BQ796XX_REG_VCELL16_HI, 2 * BQ796XX_CELLS_PER_DEVICE);
        for(int d=DEVICES-1; d>=0; d--) {
            uint8_t frame[BQ796XX_MAX_RESPONSE_LEN];
            size_t n = build_vcell_reply(frame, d);
            if(d == damaged) {
                frame[10] ^= 0x04;
            }
            feed_reply_with_fault_marks(frame, n);
        }
        assert_true(end_scan_with_next_command());
        assert_int_equal(snoop.scan_module_ok, 0xFF & ~(1U << damaged));
        for(int d=0; d<DEVICES; d++) {
            if(d != damaged) {
                assert_int_in_range(snoop.scan_mV[bq796xx_physical_index(d, 4)], input_mV[d][4] - 1, input_mV[d][4] + 1);
            }
        }
    }
    // And undamaged, every one
    send_read_command(BQ796XX_REG_VCELL16_HI, 2 * BQ796XX_CELLS_PER_DEVICE);
    for(int d=DEVICES-1; d>=0; d--) {
        uint8_t frame[BQ796XX_MAX_RESPONSE_LEN];
        size_t n = build_vcell_reply(frame, d);
        feed_reply_with_fault_marks(frame, n);
    }
    assert_true(end_scan_with_next_command());
    assert_int_equal(snoop.scan_module_ok, 0xFF);
}

// Input 16 has no channel: a cell's worth on it, either way round, spoils the
// device's readings
static void test_a_negative_voltage_on_the_sixteenth_input_is_seen(void **state) {
    (void)state;
    input_mV[2][16] = -3300;
    send_scan(0xFF);
    assert_true(end_scan_with_next_command());
    assert_int_equal(snoop.scan_module_ok, 0xFF & ~(1U << 2));
}

static void test_cells_where_the_map_has_none(void **state) {
    (void)state;
    int16_t min_mV, max_mV;
    uint8_t cells_ok;

    // A cell on an empty mapped input: the checks see it
    input_mV[0][14] = 3300;
    send_scan(0xFF);
    assert_true(end_scan_with_next_command());
    assert_int_equal(snoop.scan_module_ok, 0xFF);
    assert_true(check(&min_mV, &max_mV, &cells_ok) & SUP_REASON_ABSENT_READS);

    // A cell on the sixteenth input, which the map can't describe: that
    // device's readings are not accepted at all
    healthy_pack();
    input_mV[6][16] = 3300;
    send_scan(0xFF);
    assert_true(end_scan_with_next_command());
    assert_int_equal(snoop.scan_module_ok, 0xFF & ~(1U << 6));
}

static void test_bad_cells_are_seen(void **state) {
    (void)state;
    int16_t min_mV, max_mV;
    uint8_t cells_ok;

    input_mV[4][7] = CELL_VOLTAGE_HARD_MAX_mV + 20;
    input_mV[7][2] = CELL_VOLTAGE_HARD_MIN_mV - 20;
    input_mV[1][9] = 0;
    send_scan(0xFF);
    assert_true(end_scan_with_next_command());
    uint16_t reasons = check(&min_mV, &max_mV, &cells_ok);
    assert_true(reasons & SUP_REASON_CELL_HIGH);
    assert_true(reasons & SUP_REASON_CELL_LOW);
    assert_true(reasons & SUP_REASON_CELL_MISSING);
    assert_int_equal(cells_ok, 105);

    // A reversed cell is missing too, not "empty"
    healthy_pack();
    input_mV[2][2] = -300;
    send_scan(0xFF);
    assert_true(end_scan_with_next_command());
    assert_true(check(&min_mV, &max_mV, &cells_ok) & SUP_REASON_CELL_MISSING);
}

static void test_out_of_step_with_the_snooper_bytes(void **state) {
    (void)state;
    // One stray symbol puts every frame across the snooper's byte boundaries
    feed_symbol(BQ796XX_SYMBOL_GAP);
    send_scan(0xFF);
    assert_true(end_scan_with_next_command());
    assert_int_equal(snoop.scan_module_ok, 0xFF);

    int16_t min_mV, max_mV;
    uint8_t cells_ok;
    assert_int_equal(check(&min_mV, &max_mV, &cells_ok), 0);
    assert_int_equal(cells_ok, 108);
}

static void test_other_reads_are_not_scans(void **state) {
    (void)state;
    // Replies to another register, and cell replies nobody asked for
    send_read_command(BQ796XX_REG_DIETEMP1_HI, 2);
    for(int d=DEVICES-1; d>=0; d--) {
        uint8_t frame[BQ796XX_MAX_RESPONSE_LEN];
        size_t n = build_vcell_reply(frame, d);
        feed_frame(frame, n, false);
    }
    assert_false(end_scan_with_next_command());
    cell_snoop_idle(&snoop);
    assert_false(cell_snoop_take_scan(&snoop));
    assert_int_equal(snoop.scans, 0);
}

int main(void) {
    const struct CMUnitTest tests[] = {
        cmocka_unit_test_setup(test_a_healthy_scan, setup),
        cmocka_unit_test_setup(test_scan_ends_when_the_line_goes_quiet, setup),
        cmocka_unit_test_setup(test_scans_back_to_back, setup),
        cmocka_unit_test_setup(test_a_device_that_does_not_answer, setup),
        cmocka_unit_test_setup(test_a_damaged_reply_is_not_used, setup),
        cmocka_unit_test_setup(test_a_damaged_reply_among_fault_marked_ones_costs_only_itself, setup),
        cmocka_unit_test_setup(test_a_negative_voltage_on_the_sixteenth_input_is_seen, setup),
        cmocka_unit_test_setup(test_cells_where_the_map_has_none, setup),
        cmocka_unit_test_setup(test_bad_cells_are_seen, setup),
        cmocka_unit_test_setup(test_out_of_step_with_the_snooper_bytes, setup),
        cmocka_unit_test_setup(test_other_reads_are_not_scans, setup),
    };
    return cmocka_run_group_tests(tests, NULL, NULL);
}
