// The PCS frame decoder, against frames from a public log of a PCS charging
// at 500 W (damienmaguire/Tesla-Model-3-Charger, CAN_Logs/2022/
// 2020_pcs_success_day2_500w.csv)

#include <stdarg.h>
#include <stddef.h>
#include <setjmp.h>
#include <stdint.h>
#include <cmocka.h>

#include "drivers/pcs/pcs_frames.h"

static void test_dcdc_status_while_supporting_12v(void **state) {
    (void)state;
    pcs_state_t pcs = {0};
    const uint8_t d[8] = {0x44, 0x08, 0x3A, 0x00, 0x13, 0x01, 0x10, 0x08};
    assert_true(pcs_decode(&pcs, 0x224, 8, d, 1234));
    assert_int_equal(pcs.dcdc_precharge_status, 0);
    assert_int_equal(pcs.dcdc_12v_support_status, 1);
    assert_int_equal(pcs.dcdc_discharge_status, 0);
    assert_int_equal(pcs.dcdc_main_state, 1);
    assert_string_equal(pcs_dcdc_state_name(pcs.dcdc_main_state), "12V_SUPPORT_ACTIVE");
    assert_int_equal(pcs.dcdc_sub_state, 2);
    assert_false(pcs.dcdc_faulted);
    assert_float_equal(pcs.dcdc_A, 5.8f, 0.001f);
    assert_float_equal(pcs.dcdc_max_A, 220.0f, 0.001f);
    assert_true(pcs.dcdc_enable_line);
    assert_int_equal(pcs.dcdc_millis, 1234);
}

static void test_charger_status(void **state) {
    (void)state;
    pcs_state_t pcs = {0};
    const uint8_t d[8] = {0x66, 0x04, 0x26, 0x49, 0x00, 0x00, 0x16, 0x11};
    assert_true(pcs_decode(&pcs, 0x204, 8, d, 1));
    assert_int_equal(pcs.chg_main_state, 6);
    assert_int_equal(pcs.chg_status, 2);
    assert_int_equal(pcs.grid_config, 1);
    assert_float_equal(pcs.chg_instant_kW, 3.8f, 0.001f);
    assert_true(pcs.chg_enable_line);
}

static void test_ac_line_status(void **state) {
    (void)state;
    pcs_state_t pcs = {0};
    const uint8_t d[6] = {0x33, 0x00, 0x00, 0x00, 0xA0, 0x00};
    assert_true(pcs_decode(&pcs, 0x264, 6, d, 1));
    assert_float_equal(pcs.ac_V, 0x33 * 0.033f, 0.001f);
    assert_float_equal(pcs.ac_limit_A, 16.0f, 0.001f);
    assert_float_equal(pcs.ac_kW, 0.0f, 0.001f);
}

// Alert matrix page 1 with one bit: a076 (dcdcEnDeassertedErr, bit 19)
static void test_alert_matrix_numbers_alerts_as_the_dbc(void **state) {
    (void)state;
    pcs_state_t pcs = {0};
    const uint8_t d[8] = {0x01, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00};
    assert_true(pcs_decode(&pcs, 0x3A4, 8, d, 1));
    assert_int_equal(pcs.alerts[0], 0);
    // alert n is bit (n - 1) % 60 of page (n - 1) / 60
    assert_true(pcs.alerts[1] == (1ull << ((76 - 1) % PCS_ALERTS_PER_PAGE)));

    // Page 0, a001 (chgHwInputOc, bit 4) and a060 (bit 63)
    const uint8_t p0[8] = {0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80};
    assert_true(pcs_decode(&pcs, 0x3A4, 8, p0, 2));
    assert_true(pcs.alerts[0] == ((1ull << 0) | (1ull << 59)));
}

static void test_log_page_6_and_others(void **state) {
    (void)state;
    pcs_state_t pcs = {0};
    // Not page 6: ignored
    const uint8_t other[8] = {0x0A, 0x40, 0x00, 0x00, 0x97, 0xDF, 0x00, 0x00};
    assert_false(pcs_decode(&pcs, 0x2C4, 8, other, 1));
    assert_int_equal(pcs.hv_millis, 0);
    // Page 6 (0xC6): HV 0x9A0 * 0.146484 V
    const uint8_t p6[8] = {0xC6, 0x8C, 0xA0, 0x09, 0x00, 0x00, 0x00, 0x00};
    assert_true(pcs_decode(&pcs, 0x2C4, 8, p6, 2));
    assert_float_equal(pcs.hv_V, 0x9A0 * 0.146484f, 0.01f);
    assert_float_equal(pcs.lv_V, (float)(((0x8Cu << 9) | 0xC6u) >> 6) * 0.0390625f, 0.001f);
    // Short and unknown frames
    assert_false(pcs_decode(&pcs, 0x224, 4, p6, 3));
    assert_false(pcs_decode(&pcs, 0x123, 8, p6, 3));
}

// From the pack's PCS (2026-12-02)
static void test_bus_status(void **state) {
    (void)state;
    pcs_state_t pcs = {0};
    const uint8_t d[6] = {0x2D, 0x05, 0x60, 0x00, 0x00, 0x00};
    assert_true(pcs_decode(&pcs, 0x2B4, 6, d, 1));
    assert_float_equal(pcs.bus_lv_V, 301 * 0.0390625f, 0.001f);
    assert_float_equal(pcs.bus_lv_A, 0.0f, 0.001f);
}

static void test_info_pages_fill_the_serial_and_part_number(void **state) {
    (void)state;
    pcs_state_t pcs = {0};
    const uint8_t serial2[8] = {0x1E, '6', '2', '3', 'D', '0', '7', 'D'};
    const uint8_t serial1[8] = {0x1D, 'A', 'B', 'C', 'D', 'E', 'F', 'G'};
    const uint8_t part1[8] = {0x19, '1', '0', '4', '4', '3', '6', '1'};
    assert_true(pcs_decode(&pcs, 0x3C4, 8, serial2, 1));
    assert_true(pcs_decode(&pcs, 0x3C4, 8, serial1, 1));
    assert_true(pcs_decode(&pcs, 0x3C4, 8, part1, 1));
    assert_string_equal(pcs.serial_number, "ABCDEFG623D07D");
    assert_memory_equal(pcs.part_number, "1044361", 7);
    assert_true(pcs.info_pages & (1u << 30));
}

int main(void) {
    const struct CMUnitTest tests[] = {
        cmocka_unit_test(test_dcdc_status_while_supporting_12v),
        cmocka_unit_test(test_charger_status),
        cmocka_unit_test(test_ac_line_status),
        cmocka_unit_test(test_alert_matrix_numbers_alerts_as_the_dbc),
        cmocka_unit_test(test_log_page_6_and_others),
        cmocka_unit_test(test_bus_status),
        cmocka_unit_test(test_info_pages_fill_the_serial_and_part_number),
    };
    return cmocka_run_group_tests(tests, NULL, NULL);
}
