// TI BQ796xx daisy-chain frames and wire decoding (drivers/bq796xx/bq796xx_frame.h),
// checked against traffic captured from a stock Tesla BMS on a pack with these
// BMBs (2026-11-25): its wake tone and its four start-up commands.

#include <stddef.h>
#include <setjmp.h>
#include <stdarg.h>
#include <cmocka.h>
#include <stdint.h>
#include <string.h>

#include "drivers/bq796xx/bq796xx_frame.h"

// The captured command burst, one snooper symbol per character, one byte (13
// slots and its gap) per line
static const char CAPTURED_COMMANDS[] =
    "aaa5555a5a55a0"
    "aaaa55aaaaaaa0"
    "aaaa55aaaa5aa0"
    "aaaaaaaaaaaaa0"
    "aaaaaaaaaaaaa0"
    "aaaaaaaaaaaaa0"
    "aaaaaaaaaaaaa0"
    "aaaaaaaaaaaaa0"
    "aaaaaaaaaaaaa0"
    "aaaaaaaaaaaaa0"
    "aaaaaaaaaaaaa0"
    "aaaa5aaaa55aa0"
    "aaaa5555a55aa0"
    "aaa5aaaa5a55a0"
    "aaaa55aaaaaaa0"
    "aaaa5aa5aaaaa0"
    "aaaa5aaaaaaaa0"
    "aaaa5555aaaaa0"
    "aaaaaa5a555aa0"
    "aaa5aaaa5a55a0"
    "aaaa55aaaaaaa0"
    "aaaaaaa5aaaaa0"
    "aaaaa5aaaaaaa0"
    "aaaaa555aa5aa0"
    "aaaa5a5aa555a0"
    "aaa5aaaa5aa5a0"
    "aaaaaaa5aaaaa0"
    "aaaa55aaaaaaa0"
    "aaaaaaa5aaaaa0"
    "aaaa55aaaaaaa0"
    "aaaa5aaa5a5aa0"
    "aaaaaa5555a5a0";

// The start of the captured wake tone (90 pulses in all)
static const char CAPTURED_TONE[] = "aa550aa550aa550aa550aa550aa550aa550aa550aa550aa550";

static const uint8_t FRAME_SYNC_WRITE[] = {0xd7, 0x03, 0x43, 0, 0, 0, 0, 0, 0, 0, 0, 0x61, 0x6f};
static const uint8_t FRAME_ADDR_WR[] = {0xd0, 0x03, 0x09, 0x01, 0x0f, 0x74};
static const uint8_t FRAME_STACK_DEV[] = {0xd0, 0x03, 0x08, 0x02, 0x4e, 0xe5};
static const uint8_t FRAME_TOP_OF_STACK[] = {0x90, 0x08, 0x03, 0x08, 0x03, 0x51, 0xbc};

static uint8_t symbol_of(char c) {
    return (uint8_t)(c >= 'a' ? c - 'a' + 10 : c - '0');
}

static void test_crc_of_captured_frames(void **state) {
    (void)state;
    assert_int_equal(bq796xx_crc16(FRAME_SYNC_WRITE, sizeof(FRAME_SYNC_WRITE)), 0);
    assert_int_equal(bq796xx_crc16(FRAME_ADDR_WR, sizeof(FRAME_ADDR_WR)), 0);
    assert_int_equal(bq796xx_crc16(FRAME_STACK_DEV, sizeof(FRAME_STACK_DEV)), 0);
    assert_int_equal(bq796xx_crc16(FRAME_TOP_OF_STACK, sizeof(FRAME_TOP_OF_STACK)), 0);
}

static void test_build_matches_captured_frames(void **state) {
    (void)state;
    uint8_t out[BQ796XX_MAX_COMMAND_LEN];
    uint8_t zeros[8] = {0};
    uint8_t value;

    size_t n = bq796xx_build_write(out, BQ796XX_REQ_BROADCAST_WRITE, 0, 0x0343, zeros, 8);
    assert_int_equal(n, sizeof(FRAME_SYNC_WRITE));
    assert_memory_equal(out, FRAME_SYNC_WRITE, n);

    value = 0x01;
    n = bq796xx_build_write(out, BQ796XX_REQ_BROADCAST_WRITE, 0, 0x0309, &value, 1);
    assert_int_equal(n, sizeof(FRAME_ADDR_WR));
    assert_memory_equal(out, FRAME_ADDR_WR, n);

    value = 0x02;
    n = bq796xx_build_write(out, BQ796XX_REQ_BROADCAST_WRITE, 0, 0x0308, &value, 1);
    assert_int_equal(n, sizeof(FRAME_STACK_DEV));
    assert_memory_equal(out, FRAME_STACK_DEV, n);

    value = 0x03;
    n = bq796xx_build_write(out, BQ796XX_REQ_SINGLE_WRITE, 8, 0x0308, &value, 1);
    assert_int_equal(n, sizeof(FRAME_TOP_OF_STACK));
    assert_memory_equal(out, FRAME_TOP_OF_STACK, n);
}

static void test_build_rejects_bad_arguments(void **state) {
    (void)state;
    uint8_t out[BQ796XX_MAX_COMMAND_LEN];
    uint8_t data[9] = {0};
    assert_int_equal(bq796xx_build_write(out, BQ796XX_REQ_STACK_WRITE, 0, 0x0300, data, 0), 0);
    assert_int_equal(bq796xx_build_write(out, BQ796XX_REQ_STACK_WRITE, 0, 0x0300, data, 9), 0);
    assert_int_equal(bq796xx_build_write(out, BQ796XX_REQ_STACK_READ, 0, 0x0300, data, 1), 0);
    assert_int_equal(bq796xx_build_read(out, BQ796XX_REQ_STACK_WRITE, 0, 0x0300, 1), 0);
    assert_int_equal(bq796xx_build_read(out, BQ796XX_REQ_STACK_READ, 0, 0x0300, 0), 0);
    assert_int_equal(bq796xx_build_read(out, BQ796XX_REQ_STACK_READ, 0, 0x0300, 129), 0);
}

static void test_read_command_layout(void **state) {
    (void)state;
    uint8_t out[BQ796XX_MAX_COMMAND_LEN];

    // Stack read of 32 bytes from 0x0568: no device address, count - 1
    size_t n = bq796xx_build_read(out, BQ796XX_REQ_STACK_READ, 0, 0x0568, 32);
    assert_int_equal(n, 6);
    assert_int_equal(out[0], 0xA0);
    assert_int_equal(out[1], 0x05);
    assert_int_equal(out[2], 0x68);
    assert_int_equal(out[3], 31);
    assert_int_equal(bq796xx_crc16(out, n), 0);

    // Single read carries the device address
    n = bq796xx_build_read(out, BQ796XX_REQ_SINGLE_READ, 3, 0x0500, 1);
    assert_int_equal(n, 7);
    assert_int_equal(out[0], 0x80);
    assert_int_equal(out[1], 3);
    assert_int_equal(out[4], 0);

    bq796xx_command_t cmd;
    assert_int_equal(bq796xx_parse_command(out, n, &cmd), 7);
    assert_int_equal(cmd.type, BQ796XX_REQ_SINGLE_READ);
    assert_int_equal(cmd.dev, 3);
    assert_int_equal(cmd.reg, 0x0500);
    assert_int_equal(cmd.len, 1);
}

static void test_parse_command(void **state) {
    (void)state;
    bq796xx_command_t cmd;
    assert_int_equal(bq796xx_parse_command(FRAME_TOP_OF_STACK, sizeof(FRAME_TOP_OF_STACK), &cmd), 7);
    assert_int_equal(cmd.type, BQ796XX_REQ_SINGLE_WRITE);
    assert_int_equal(cmd.dev, 8);
    assert_int_equal(cmd.reg, 0x0308);
    assert_int_equal(cmd.len, 1);
    assert_int_equal(cmd.data[0], 0x03);

    assert_int_equal(bq796xx_parse_command(FRAME_SYNC_WRITE, sizeof(FRAME_SYNC_WRITE), &cmd), 13);
    assert_int_equal(cmd.type, BQ796XX_REQ_BROADCAST_WRITE);
    assert_int_equal(cmd.reg, 0x0343);
    assert_int_equal(cmd.len, 8);

    // Too short, corrupted, and not a command
    assert_int_equal(bq796xx_parse_command(FRAME_SYNC_WRITE, sizeof(FRAME_SYNC_WRITE) - 1, &cmd), 0);
    uint8_t bad[sizeof(FRAME_ADDR_WR)];
    memcpy(bad, FRAME_ADDR_WR, sizeof(bad));
    bad[3] ^= 0x10;
    assert_int_equal(bq796xx_parse_command(bad, sizeof(bad), &cmd), 0);
    bq796xx_response_t response;
    assert_int_equal(bq796xx_parse_response(FRAME_ADDR_WR, sizeof(FRAME_ADDR_WR), &response), 0);
}

// A response of n data bytes from dev at reg
static size_t make_response(uint8_t *out, uint8_t dev, uint16_t reg, const uint8_t *data, size_t n) {
    out[0] = (uint8_t)(n - 1);
    out[1] = dev;
    out[2] = (uint8_t)(reg >> 8);
    out[3] = (uint8_t)(reg & 0xFF);
    memcpy(&out[4], data, n);
    uint16_t crc = bq796xx_crc16(out, 4 + n);
    out[4 + n] = (uint8_t)(crc & 0xFF);
    out[5 + n] = (uint8_t)(crc >> 8);
    return 6 + n;
}

static void test_parse_response(void **state) {
    (void)state;
    uint8_t data[32];
    for(size_t i=0; i<sizeof(data); i++) {
        data[i] = (uint8_t)(0x40 + i);
    }
    uint8_t frame[BQ796XX_MAX_RESPONSE_LEN];
    size_t n = make_response(frame, 5, 0x0568, data, sizeof(data));
    assert_int_equal(n, 38);

    bq796xx_response_t response;
    assert_int_equal(bq796xx_parse_response(frame, n, &response), 38);
    assert_int_equal(response.dev, 5);
    assert_int_equal(response.reg, 0x0568);
    assert_int_equal(response.len, 32);
    assert_memory_equal(response.data, data, 32);

    assert_int_equal(bq796xx_parse_response(frame, n - 1, &response), 0);
    frame[10] ^= 1;
    assert_int_equal(bq796xx_parse_response(frame, n, &response), 0);

    // The longest response
    uint8_t big[BQ796XX_MAX_RESPONSE_DATA] = {0};
    n = make_response(frame, 1, 0x0500, big, sizeof(big));
    assert_int_equal(n, BQ796XX_MAX_RESPONSE_LEN);
    assert_int_equal(bq796xx_parse_response(frame, n, &response), BQ796XX_MAX_RESPONSE_LEN);
    assert_int_equal(response.len, 128);
}

// The last frame the decoder reported: a frame is only valid until the next
// symbol is fed, so it is copied when it is reported
static uint8_t last_frame[BQ796XX_MAX_RESPONSE_LEN];
static size_t last_len;

static bool feed_symbol(bq796xx_line_t *line, uint8_t symbol) {
    if(bq796xx_line_feed(line, symbol) != BQ796XX_LINE_FRAME) {
        return false;
    }
    last_len = line->frame_ready_len;
    memcpy(last_frame, line->frame, last_len);
    return true;
}

static void test_line_decodes_captured_commands(void **state) {
    (void)state;
    bq796xx_line_t line;
    bq796xx_line_init(&line);

    const uint8_t *expected[] = {FRAME_SYNC_WRITE, FRAME_ADDR_WR, FRAME_STACK_DEV, FRAME_TOP_OF_STACK};
    const size_t expected_len[] = {sizeof(FRAME_SYNC_WRITE), sizeof(FRAME_ADDR_WR), sizeof(FRAME_STACK_DEV), sizeof(FRAME_TOP_OF_STACK)};
    int frames = 0;
    for(size_t i=0; i<sizeof(CAPTURED_COMMANDS) - 1; i++) {
        if(bq796xx_line_feed(&line, symbol_of(CAPTURED_COMMANDS[i])) == BQ796XX_LINE_FRAME) {
            assert_true(frames < 4);
            assert_int_equal(line.frame_ready_len, expected_len[frames]);
            assert_memory_equal(line.frame, expected[frames], expected_len[frames]);
            frames++;
        }
    }
    assert_int_equal(frames, 4);
    assert_int_equal(line.bytes, 32);
    assert_int_equal(line.frames_ok, 4);
    assert_int_equal(line.frames_bad, 0);
    assert_int_equal(line.bad_groups, 0);
    assert_int_equal(line.byte_errors, 0);
}

static void test_line_counts_tone_pulses(void **state) {
    (void)state;
    bq796xx_line_t line;
    bq796xx_line_init(&line);
    for(size_t i=0; i<sizeof(CAPTURED_TONE) - 1; i++) {
        assert_int_equal(bq796xx_line_feed(&line, symbol_of(CAPTURED_TONE[i])), BQ796XX_LINE_NOTHING);
    }
    assert_int_equal(line.tone_pulses, (sizeof(CAPTURED_TONE) - 1) / 5);
    assert_int_equal(line.bytes, 0);
    assert_int_equal(line.bad_groups, 0);
}

// Feed a frame's bytes as symbols; returns how many frames came out
static int feed_frame(bq796xx_line_t *line, const uint8_t *frame, size_t len, bool mark_start) {
    int frames = 0;
    for(size_t i=0; i<len; i++) {
        uint8_t symbols[BQ796XX_SLOTS_PER_BYTE + 1];
        size_t n = bq796xx_line_encode(frame[i], mark_start && i == 0, symbols);
        assert_int_equal(n, BQ796XX_SLOTS_PER_BYTE + 1);
        for(size_t j=0; j<n; j++) {
            if(feed_symbol(line, symbols[j])) {
                frames++;
            }
        }
    }
    return frames;
}

static void test_line_encode_matches_capture(void **state) {
    (void)state;
    // The first captured byte: 0xd7 with start of frame
    uint8_t symbols[BQ796XX_SLOTS_PER_BYTE + 1];
    bq796xx_line_encode(0xd7, true, symbols);
    for(size_t i=0; i<sizeof(symbols); i++) {
        assert_int_equal(symbols[i], symbol_of(CAPTURED_COMMANDS[i]));
    }
}

static void test_line_responses_without_start_mark(void **state) {
    (void)state;
    // Three devices answer a stack read back to back, with no start-of-frame
    // mark on any of them
    bq796xx_line_t line;
    bq796xx_line_init(&line);
    uint8_t data[6] = {1, 2, 3, 4, 5, 6};
    uint8_t frame[BQ796XX_MAX_RESPONSE_LEN];
    for(uint8_t dev=3; dev>=1; dev--) {
        size_t n = make_response(frame, dev, 0x0580, data, sizeof(data));
        assert_int_equal(feed_frame(&line, frame, n, false), 1);
        bq796xx_response_t response;
        assert_int_equal(bq796xx_parse_response(last_frame, last_len, &response), n);
        assert_int_equal(response.dev, dev);
    }
    assert_int_equal(line.frames_ok, 3);
    assert_int_equal(line.frames_bad, 0);
}

static void test_line_fault_marks_in_response(void **state) {
    (void)state;
    // A device with a fault sets the start mark on the response's device and
    // register address bytes: still one frame
    bq796xx_line_t line;
    bq796xx_line_init(&line);
    uint8_t data[2] = {0x21, 0x10};
    uint8_t frame[BQ796XX_MAX_RESPONSE_LEN];
    size_t n = make_response(frame, 8, 0x0500, data, sizeof(data));
    int frames = 0;
    for(size_t i=0; i<n; i++) {
        uint8_t symbols[BQ796XX_SLOTS_PER_BYTE + 1];
        size_t count = bq796xx_line_encode(frame[i], i >= 1 && i <= 3, symbols);
        for(size_t j=0; j<count; j++) {
            if(feed_symbol(&line, symbols[j])) {
                frames++;
            }
        }
    }
    assert_int_equal(frames, 1);
    assert_int_equal(last_len, n);
    assert_memory_equal(last_frame, frame, n);
    assert_int_equal(line.fault_marks, 3);
    assert_int_equal(line.frames_bad, 0);
}

static void test_line_last_byte_needs_no_gap(void **state) {
    (void)state;
    // The gap after the last byte of a burst can be held back by the snooper
    // until the next burst: the frame must be complete without it
    bq796xx_line_t line;
    bq796xx_line_init(&line);
    int frames = 0;
    size_t total = sizeof(FRAME_ADDR_WR);
    for(size_t i=0; i<total; i++) {
        uint8_t symbols[BQ796XX_SLOTS_PER_BYTE + 1];
        size_t n = bq796xx_line_encode(FRAME_ADDR_WR[i], i == 0, symbols);
        if(i == total - 1) {
            n--; // no gap after the last byte
        }
        for(size_t j=0; j<n; j++) {
            if(feed_symbol(&line, symbols[j])) {
                frames++;
            }
        }
    }
    assert_int_equal(frames, 1);
    assert_int_equal(last_len, total);
    assert_memory_equal(last_frame, FRAME_ADDR_WR, total);

    // A pause now is not a cut-off frame, and the late gap changes nothing
    bq796xx_line_idle(&line);
    assert_int_equal(line.frames_bad, 0);
    assert_int_equal(bq796xx_line_feed(&line, BQ796XX_SYMBOL_GAP), BQ796XX_LINE_NOTHING);
    assert_int_equal(feed_frame(&line, FRAME_STACK_DEV, sizeof(FRAME_STACK_DEV), true), 1);
    assert_int_equal(line.bad_groups, 0);
}

static void test_line_resyncs_after_joining_mid_frame(void **state) {
    (void)state;
    bq796xx_line_t line;
    bq796xx_line_init(&line);
    uint8_t data[4] = {0xde, 0xad, 0xbe, 0xef};
    uint8_t frame[BQ796XX_MAX_RESPONSE_LEN];
    size_t n = make_response(frame, 2, 0x0568, data, sizeof(data));

    // The tail of a frame we missed the start of, a pause, then two whole ones
    assert_int_equal(feed_frame(&line, &frame[3], n - 3, false), 0);
    bq796xx_line_idle(&line);
    assert_int_equal(line.frames_bad, 1);
    assert_int_equal(feed_frame(&line, frame, n, false) + feed_frame(&line, frame, n, false), 2);
    assert_int_equal(line.frames_ok, 2);

    // A byte lost inside a burst: a pause puts us back in step at once
    bq796xx_line_idle(&line);
    uint8_t short_data[2] = {0x12, 0x34};
    uint8_t short_frame[BQ796XX_MAX_RESPONSE_LEN];
    size_t short_n = make_response(short_frame, 4, 0x0500, short_data, sizeof(short_data));
    assert_int_equal(feed_frame(&line, short_frame, 3, false), 0);
    assert_int_equal(feed_frame(&line, &short_frame[4], short_n - 4, false), 0);
    bq796xx_line_idle(&line);
    assert_int_equal(feed_frame(&line, short_frame, short_n, false), 1);

    // Without a pause it still gets back in step, once enough bytes have
    // arrived to rule the damaged frame out
    bq796xx_line_idle(&line);
    assert_int_equal(feed_frame(&line, short_frame, 3, false), 0);
    int found = feed_frame(&line, &short_frame[4], short_n - 4, false);
    for(int i=0; i<60; i++) {
        found += feed_frame(&line, short_frame, short_n, false);
    }
    assert_true(found >= 1);
    assert_int_equal(feed_frame(&line, short_frame, short_n, false), 1);
    bq796xx_line_idle(&line);

    // A command's start mark drops whatever was being collected
    assert_int_equal(feed_frame(&line, frame, 5, false), 0);
    assert_int_equal(feed_frame(&line, FRAME_ADDR_WR, sizeof(FRAME_ADDR_WR), true), 1);
    assert_int_equal(last_len, sizeof(FRAME_ADDR_WR));
    assert_memory_equal(last_frame, FRAME_ADDR_WR, sizeof(FRAME_ADDR_WR));
}

static void test_line_rejects_other_traffic(void **state) {
    (void)state;
    // The other BMB family's symbols (6, 9) and wrong-length groups are not bytes
    bq796xx_line_t line;
    bq796xx_line_init(&line);
    const char other[] = "a509960669960aaaaaaaaaaaa0aaaaaaaaaaaaaa0aa5aaaaaaaaaa0";
    for(size_t i=0; i<sizeof(other) - 1; i++) {
        assert_int_equal(bq796xx_line_feed(&line, symbol_of(other[i])), BQ796XX_LINE_NOTHING);
    }
    // The 14-slot group starts like a byte: it is taken at its 13th slot and
    // then counted as bad for the pulse that follows
    assert_int_equal(line.bytes, 1);
    assert_int_equal(line.frames_ok, 0);
    assert_int_equal(line.bad_groups, 6);
}

int main(void) {
    const struct CMUnitTest tests[] = {
        cmocka_unit_test(test_crc_of_captured_frames),
        cmocka_unit_test(test_build_matches_captured_frames),
        cmocka_unit_test(test_build_rejects_bad_arguments),
        cmocka_unit_test(test_read_command_layout),
        cmocka_unit_test(test_parse_command),
        cmocka_unit_test(test_parse_response),
        cmocka_unit_test(test_line_decodes_captured_commands),
        cmocka_unit_test(test_line_counts_tone_pulses),
        cmocka_unit_test(test_line_encode_matches_capture),
        cmocka_unit_test(test_line_responses_without_start_mark),
        cmocka_unit_test(test_line_fault_marks_in_response),
        cmocka_unit_test(test_line_last_byte_needs_no_gap),
        cmocka_unit_test(test_line_resyncs_after_joining_mid_frame),
        cmocka_unit_test(test_line_rejects_other_traffic),
    };
    return cmocka_run_group_tests(tests, NULL, NULL);
}
