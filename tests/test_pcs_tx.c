// The frames we send the Tesla PCS, byte for byte

#include <stdarg.h>
#include <stddef.h>
#include <setjmp.h>
#include <stdint.h>
#include <cmocka.h>

#include "drivers/pcs/pcs_tx.h"

static void assert_frame(const pcs_frame_t *f, uint16_t id, const uint8_t *expected, uint8_t len) {
    assert_int_equal(f->id, id);
    assert_int_equal(f->len, len);
    assert_memory_equal(f->data, expected, len);
}

// Supporting the 12 V side with the HV bus at 375 V
static void test_control_support(void **state) {
    (void)state;
    pcs_frame_t f;
    pcs_tx_control(PCS_MODE_SUPPORT, 0.0f, 375.0f, &f);
    const uint8_t expected[4] = {0x00, 0x00, 0x79, 0x17};
    assert_frame(&f, 0x22A, expected, 4);
}

// Precharge to 345.6 V, nothing measured yet: request 2, DC-DC hardware on
static void test_control_precharge(void **state) {
    (void)state;
    pcs_frame_t f;
    pcs_tx_control(PCS_MODE_PRECHARGE, 345.6f, 0.0f, &f);
    // 3456 = 0x0D80; request 2 in bits 16-17, DC-DC bit 19
    const uint8_t expected[4] = {0x80, 0x0D, 0x0A, 0x00};
    assert_frame(&f, 0x22A, expected, 4);
}

static void test_control_standby_and_limits(void **state) {
    (void)state;
    pcs_frame_t f;
    pcs_tx_control(PCS_MODE_STANDBY, -5.0f, 2000.0f, &f);
    // Target clamped to 0, request shutdown, DC-DC off, measured clamped to 1023
    const uint8_t expected[4] = {0x00, 0x00, 0xF0, 0x3F};
    assert_frame(&f, 0x22A, expected, 4);
}

// Closed contactors
static void test_contactors(void **state) {
    (void)state;
    pcs_frame_t f;
    pcs_tx_contactors(PCS_MODE_SUPPORT, &f);
    const uint8_t closed[6] = {0xF6, 0x15, 0x09, 0x82, 0x18, 0x01};
    assert_frame(&f, 0x20A, closed, 6);

    // Precharge: negative pulled in (4), positive precharge (2), set closing (2)
    pcs_tx_contactors(PCS_MODE_PRECHARGE, &f);
    const uint8_t closing[6] = {0xD4, 0x12, 0x09, 0x82, 0x18, 0x01};
    assert_frame(&f, 0x20A, closing, 6);

    // Open, nothing allowed
    pcs_tx_contactors(PCS_MODE_STANDBY, &f);
    const uint8_t open[6] = {0xC9, 0x11, 0x09, 0x82, 0x00, 0x01};
    assert_frame(&f, 0x20A, open, 6);
}

// Charging intent while precharging, with the HV coming up and the contactors
// closing
static void test_bms_status(void **state) {
    (void)state;
    pcs_frame_t f;
    pcs_tx_bms_status(PCS_MODE_PRECHARGE, &f);
    assert_int_equal(f.id, 0x212);
    assert_int_equal(f.data[1] & 0x07, 3);  // contactors closing
    assert_int_equal(f.data[2] & 0x07, 1);  // HV coming up
    assert_int_equal(f.data[4] & 0x0F, 3);  // charge
    assert_int_equal(f.data[7] & 0x0F, 3);
    assert_true(f.data[3] & 0x20);          // charge request
    assert_true(f.data[0] & 0x80);          // PCS PWM enabled

    pcs_tx_bms_status(PCS_MODE_STANDBY, &f);
    assert_int_equal(f.data[1] & 0x07, 1);  // open
    assert_int_equal(f.data[2] & 0x07, 0);  // down
    assert_int_equal(f.data[4] & 0x0F, 0);  // standby
    assert_false(f.data[3] & 0x20);
}

// The heartbeat's first four frames
static void test_vcfront_heartbeat(void **state) {
    (void)state;
    static const uint8_t expected[4][8] = {
        {0x03, 0x19, 0x64, 0x32, 0x19, 0x00, 0x30, 0x45},
        {0x14, 0x00, 0x3F, 0x70, 0x9F, 0x01, 0x4A, 0xF7},
        {0x03, 0x19, 0x64, 0x32, 0x19, 0x00, 0x50, 0x65},
        {0x14, 0x00, 0x3F, 0x70, 0x9F, 0x01, 0x6A, 0x17},
    };
    for(uint32_t i = 0; i < 4; i++) {
        pcs_frame_t f;
        pcs_tx_vcfront(i, &f);
        assert_frame(&f, 0x545, expected[i], 8);
    }
    // The counter wraps after 16
    pcs_frame_t f;
    pcs_tx_vcfront(13, &f);
    assert_int_equal(f.data[6] >> 4, 0);
}

// The schedule: 0x22A and 0x3B2 every 10 ms, each 100 ms frame once per 100 ms,
// 0x545 every 50 ms, never more than three a slot; nothing when off
static void test_schedule(void **state) {
    (void)state;
    int counts[0x800] = {0};
    pcs_frame_t out[PCS_TX_MAX_PER_SLOT];
    for(uint32_t slot = 0; slot < 100; slot++) {
        int n = pcs_tx_slot(slot, PCS_MODE_STANDBY, 340.0f, 0.0f, out);
        assert_in_range(n, 2, PCS_TX_MAX_PER_SLOT);
        for(int i = 0; i < n; i++) {
            counts[out[i].id]++;
        }
    }
    assert_int_equal(counts[0x22A], 100);
    assert_int_equal(counts[0x3B2], 100);
    assert_int_equal(counts[0x545], 20);
    const uint16_t every_100ms[] = {0x20A, 0x212, 0x3A1, 0x21D, 0x23D, 0x232, 0x25D, 0x321, 0x333, 0x2B2};
    for(size_t i = 0; i < sizeof(every_100ms) / sizeof(every_100ms[0]); i++) {
        assert_int_equal(counts[every_100ms[i]], 10);
    }
    assert_int_equal(pcs_tx_slot(0, PCS_MODE_OFF, 340.0f, 0.0f, out), 0);
}

// The heartbeat counter runs on from frame to frame across the schedule
static void test_schedule_heartbeat_counter(void **state) {
    (void)state;
    pcs_frame_t out[PCS_TX_MAX_PER_SLOT];
    int seen = 0;
    for(uint32_t slot = 0; slot < 40; slot++) {
        int n = pcs_tx_slot(slot, PCS_MODE_STANDBY, 340.0f, 0.0f, out);
        for(int i = 0; i < n; i++) {
            if(out[i].id == 0x545) {
                assert_int_equal(out[i].data[6] >> 4, (seen + 3) & 0xF);
                seen++;
            }
        }
    }
    assert_int_equal(seen, 8);
}

// No charge power, and the clear-faults bit only while asked for
static void test_charger_request(void **state) {
    (void)state;
    pcs_frame_t f;
    pcs_tx_charger_request(&f);
    const uint8_t idle[5] = {0x00, 0x00, 0x00, 0x05, 0x78};
    assert_frame(&f, 0x2B2, idle, 5);
    pcs_tx_set_clear_faults(true);
    pcs_tx_charger_request(&f);
    const uint8_t clearing[5] = {0x00, 0x00, 0x01, 0x05, 0x78};
    assert_frame(&f, 0x2B2, clearing, 5);
    pcs_tx_set_clear_faults(false);
}

int main(void) {
    const struct CMUnitTest tests[] = {
        cmocka_unit_test(test_control_support),
        cmocka_unit_test(test_control_precharge),
        cmocka_unit_test(test_control_standby_and_limits),
        cmocka_unit_test(test_contactors),
        cmocka_unit_test(test_bms_status),
        cmocka_unit_test(test_vcfront_heartbeat),
        cmocka_unit_test(test_schedule),
        cmocka_unit_test(test_schedule_heartbeat_counter),
        cmocka_unit_test(test_charger_request),
    };
    return cmocka_run_group_tests(tests, NULL, NULL);
}
