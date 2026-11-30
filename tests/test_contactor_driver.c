// The contactor driver: which coil outputs each request drives, with the PWM
// pins replaced by a record of what was set. Built once as the standard board
// and once with FC_POS_CONTACTOR (FC-port output without the F4 jumper).

#include <stdarg.h>
#include <stddef.h>
#include <setjmp.h>
#include <stdint.h>
#include <string.h>
#include <cmocka.h>

#include "config/limits.h"
#include "config/pins.h"
#include "drivers/contactors/contactors.h"

void contactors_init(void);
void contactors_test_pre_bypass(bool closed);
extern uint32_t pos_level, pre_level, neg_level;

#define NUM_PINS 48
static bool pin_inited[NUM_PINS];
static int pin_sets[NUM_PINS];
static uint32_t pin_level[NUM_PINS];
static bool pin_invert[NUM_PINS];

void init_pwm_pin(unsigned int pin, bool invert_b) {
    assert_true(pin < NUM_PINS);
    pin_inited[pin] = true;
    pin_invert[pin] = invert_b;
}

void pwm_set(unsigned int pin, uint32_t level, bool invert_b) {
    assert_true(pin < NUM_PINS);
    assert_true(pin_inited[pin]);
    assert_int_equal(invert_b, pin_invert[pin]);
    pin_sets[pin]++;
    pin_level[pin] = level;
}

static bool on(unsigned int pin) {
    return pin_level[pin] != 0;
}

static int setup(void **state) {
    (void)state;
    memset(pin_inited, 0, sizeof(pin_inited));
    memset(pin_sets, 0, sizeof(pin_sets));
    memset(pin_level, 0, sizeof(pin_level));
    // Start each test from all off, as at boot
    contactors_init();
    contactors_set_pos_pre_neg(false, false, false);
    return 0;
}

// The precharge bypass is the FC- contactor on these boards
static void test_precharge_and_close_drive_the_expected_coils(void **state) {
    (void)state;
    // Precharge: Link+ and Link- closed, the bypass open so the PTC is in circuit
    contactors_set_pos_pre_neg(true, true, false);
    assert_true(on(PIN_CONTACTOR_POS));
    assert_true(on(PIN_CONTACTOR_NEG));
    assert_false(on(PIN_CONTACTOR_FC_NEG));

    // Closed: the bypass shorts the PTC out
    contactors_set_pos_pre_neg(true, false, true);
    assert_true(on(PIN_CONTACTOR_POS));
    assert_true(on(PIN_CONTACTOR_NEG));
    assert_true(on(PIN_CONTACTOR_FC_NEG));

    contactors_set_pos_pre_neg(false, false, false);
    assert_false(on(PIN_CONTACTOR_POS));
    assert_false(on(PIN_CONTACTOR_NEG));
    assert_false(on(PIN_CONTACTOR_FC_NEG));
}

#if IS_FC_POS_CONTACTOR()
// FC+ follows Link+ in every combination the state machine asks for, with the
// same pull-in and hold levels
static void test_fc_pos_follows_link_pos(void **state) {
    (void)state;
    assert_true(pin_inited[PIN_CONTACTOR_FC_POS]);
    for(int i = 0; i < 8; i++) {
        bool pos = i & 1, pre = i & 2, neg = i & 4;
        for(int repeat = 0; repeat < 5; repeat++) {
            contactors_set_pos_pre_neg(pos, pre, neg);
            assert_int_equal(on(PIN_CONTACTOR_FC_POS), on(PIN_CONTACTOR_POS));
            assert_int_equal(pin_level[PIN_CONTACTOR_FC_POS], pin_level[PIN_CONTACTOR_POS]);
        }
    }
}

// The precharge and the closed state both need FC+ for the FC port to see the
// pack
static void test_fc_pos_closed_for_precharge_and_while_closed(void **state) {
    (void)state;
    contactors_set_pos_pre_neg(true, true, false);
    assert_true(on(PIN_CONTACTOR_FC_POS));
    contactors_set_pos_pre_neg(true, false, true);
    assert_true(on(PIN_CONTACTOR_FC_POS));
    // Testing the precharge side alone (Link- through the PTC) leaves it open
    contactors_set_pos_pre_neg(false, true, false);
    assert_false(on(PIN_CONTACTOR_FC_POS));
    contactors_set_pos_pre_neg(false, false, false);
    assert_false(on(PIN_CONTACTOR_FC_POS));
}

// The weld test closes the bypass on its own: FC+ stays open
static void test_fc_pos_open_in_the_bypass_test(void **state) {
    (void)state;
    contactors_set_pos_pre_neg(true, false, true);
    contactors_test_pre_bypass(true);
    assert_false(on(PIN_CONTACTOR_FC_POS));
    assert_false(on(PIN_CONTACTOR_POS));
    assert_true(on(PIN_CONTACTOR_FC_NEG));
}
#else
// Without the option GPIO16 is left alone: the FC port gets its positive
// through the F4 jumper
static void test_fc_pos_not_driven(void **state) {
    (void)state;
    contactors_set_pos_pre_neg(true, true, false);
    contactors_set_pos_pre_neg(true, false, true);
    contactors_test_pre_bypass(true);
    assert_false(pin_inited[PIN_CONTACTOR_FC_POS]);
    assert_int_equal(pin_sets[PIN_CONTACTOR_FC_POS], 0);
}
#endif

int main(void) {
    const struct CMUnitTest tests[] = {
        cmocka_unit_test_setup(test_precharge_and_close_drive_the_expected_coils, setup),
#if IS_FC_POS_CONTACTOR()
        cmocka_unit_test_setup(test_fc_pos_follows_link_pos, setup),
        cmocka_unit_test_setup(test_fc_pos_closed_for_precharge_and_while_closed, setup),
        cmocka_unit_test_setup(test_fc_pos_open_in_the_bypass_test, setup),
#else
        cmocka_unit_test_setup(test_fc_pos_not_driven, setup),
#endif
    };
    return cmocka_run_group_tests(tests, NULL, NULL);
}
