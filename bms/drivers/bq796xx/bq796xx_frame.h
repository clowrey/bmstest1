#pragma once

// TI BQ796xx daisy-chain protocol: command frames, response frames and the
// byte framing on the wire. No hardware in here, so it also builds for the
// supervisor and the host tests.
//
// Command frame:  INIT [DEV] REG_HI REG_LO DATA(1-8) CRC_LO CRC_HI
//   INIT = 1 | request type (3 bits) | 0 | data bytes - 1 (3 bits)
//   DEV is only present in single-device requests.
//   A read's single data byte is the number of bytes to read, minus one.
// Response frame: INIT DEV REG_HI REG_LO DATA(1-128) CRC_LO CRC_HI
//   INIT = 0 | data bytes - 1 (7 bits)
// The CRC is CRC-16-IBM (polynomial 0x8005, reflected, initial 0xFFFF) over
// everything before it, sent low byte first, so the CRC of a whole good frame
// is zero.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    BQ796XX_REQ_SINGLE_READ = 0,
    BQ796XX_REQ_SINGLE_WRITE = 1,
    BQ796XX_REQ_STACK_READ = 2,
    BQ796XX_REQ_STACK_WRITE = 3,
    BQ796XX_REQ_BROADCAST_READ = 4,
    BQ796XX_REQ_BROADCAST_WRITE = 5,
    BQ796XX_REQ_BROADCAST_WRITE_REVERSE = 6,
} bq796xx_req_t;

#define BQ796XX_MAX_WRITE_DATA 8
// INIT + DEV + two address bytes + data + CRC
#define BQ796XX_MAX_COMMAND_LEN (4 + BQ796XX_MAX_WRITE_DATA + 2)
#define BQ796XX_MAX_RESPONSE_DATA 128
#define BQ796XX_MAX_RESPONSE_LEN (4 + BQ796XX_MAX_RESPONSE_DATA + 2)

uint16_t bq796xx_crc16(const uint8_t *data, size_t len);

static inline bool bq796xx_req_is_single(bq796xx_req_t type) {
    return type == BQ796XX_REQ_SINGLE_READ || type == BQ796XX_REQ_SINGLE_WRITE;
}

// Build a write of len (1-8) bytes starting at reg. dev is ignored unless the
// request is a single-device one. Returns the frame length, or 0 if the
// arguments are invalid. out must hold BQ796XX_MAX_COMMAND_LEN bytes.
size_t bq796xx_build_write(uint8_t *out, bq796xx_req_t type, uint8_t dev, uint16_t reg,
                           const uint8_t *data, size_t len);

// Build a read of count (1-128) bytes starting at reg. Returns the frame
// length, or 0 if the arguments are invalid.
size_t bq796xx_build_read(uint8_t *out, bq796xx_req_t type, uint8_t dev, uint16_t reg, size_t count);

// A command frame taken apart (for the snooper and the tests)
typedef struct {
    bq796xx_req_t type;
    uint8_t dev; // 0 unless single-device
    uint16_t reg;
    const uint8_t *data; // points into the parsed buffer
    uint8_t len;
} bq796xx_command_t;

// A response frame taken apart
typedef struct {
    uint8_t dev;
    uint16_t reg;
    const uint8_t *data; // points into the parsed buffer
    uint8_t len;
} bq796xx_response_t;

// Both return the length of the frame at the start of buf (CRC checked), or 0
// when buf doesn't start with a complete valid frame of that kind.
size_t bq796xx_parse_command(const uint8_t *buf, size_t len, bq796xx_command_t *out);
size_t bq796xx_parse_response(const uint8_t *buf, size_t len, bq796xx_response_t *out);

// The length a frame starting with this INIT byte must have
size_t bq796xx_frame_len(uint8_t init);


// --- Bytes on the wire, as the isoSPI snooper reports them ---
//
// A daisy-chain byte takes 13 bit slots: preamble, SYNC (two zeros), start of
// frame, the eight data bits (LSB first) and the byte error flag. The snooper
// PIO (drivers/isospi/isosnoop.pio) samples each slot once and reports it as a
// 4-bit symbol: 0xA for a zero, 0x5 for a one, 0x0 for the gap after the byte.
// Tones (wake and friends) are trains of slower pulses, which read as groups
// of four symbols (A A 5 5) between gaps.

#define BQ796XX_SYMBOL_ZERO 0xA
#define BQ796XX_SYMBOL_ONE 0x5
#define BQ796XX_SYMBOL_GAP 0x0
#define BQ796XX_SLOTS_PER_BYTE 13

typedef struct {
    uint8_t slots[BQ796XX_SLOTS_PER_BYTE + 1];
    uint8_t num_slots;
    bool bad; // a symbol that is neither a zero nor a one in this group
    bool byte_taken; // the 13 slots collected have already been decoded
    bool overrun;    // and more pulses followed before the gap

    // Bytes collected towards a frame. After BQ796XX_LINE_FRAME the frame is
    // the first frame_ready_len bytes.
    uint8_t frame[BQ796XX_MAX_RESPONSE_LEN];
    uint16_t frame_len;
    uint16_t frame_ready_len;
    bool out_of_step; // the last candidate failed its CRC

    uint32_t bytes;
    uint32_t byte_errors;   // bytes with the error flag set
    uint32_t bad_groups;    // groups that are neither a byte nor a tone pulse
    uint32_t tone_pulses;
    uint32_t frames_ok;
    uint32_t frames_bad;    // times a frame was cut short or failed its CRC
    uint32_t fault_marks;   // start marks inside a response's address bytes (fault flags)
} bq796xx_line_t;

typedef enum {
    BQ796XX_LINE_NOTHING,
    BQ796XX_LINE_FRAME,   // a complete frame with a good CRC is in frame/frame_ready_len
} bq796xx_line_event_t;

void bq796xx_line_init(bq796xx_line_t *line);
// Feed one snooper symbol. On BQ796XX_LINE_FRAME the frame is valid until the
// next call.
bq796xx_line_event_t bq796xx_line_feed(bq796xx_line_t *line, uint8_t symbol);
// Call when the line has been quiet for a while (a few ms, or between
// transactions): whatever was being collected is not going to complete. Without
// it a cut-off frame would swallow the start of the next burst.
void bq796xx_line_idle(bq796xx_line_t *line);

// The 14 symbols (13 slots and the gap) of one byte, for tests and for
// checking what we transmit. Returns the number written.
size_t bq796xx_line_encode(uint8_t byte, bool start_of_frame, uint8_t *symbols);
