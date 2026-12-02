#pragma once

// The TI BQ796xx daisy chain on the isoSPI hardware: transmit through the
// RS-485 driver and transformer with our own waveform generator, receive with
// the isoSPI snooper (drivers/isospi/isosnoop), which already reports one
// symbol per bit slot of this protocol.
//
// On the wire (datasheet SLUSE81, "Daisy Chain Communication"):
//   bit    two half-bits of 250ns: 1 = + then -, 0 = - then +
//   byte   + half-bit, SYNC 0 0, start of frame, 8 data bits LSB first, byte
//          error, - half-bit: 6.5us, then at least 4us of idle
//   tone   couplets of 1us + then 1us - ("+" tone) or the reverse ("-" tone),
//          one every 11us: 90 "+" = WAKE, 30 "+" = SLEEP to ACTIVE,
//          270 "-" = SHUTDOWN, 810 "-" = HARDWARE RESET

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BQ796XX_TONE_WAKE 90
#define BQ796XX_TONE_SLEEP_TO_ACTIVE 30

// Timing and polarity, adjustable at run time while the driver is brought up
typedef struct {
    uint16_t slot_ns_x16;      // length of a slot (half a bit) in 1/16 ns; 4000 = 250ns
    uint8_t byte_pitch_slots;  // start of one byte to the start of the next (44 = 11us)
    uint8_t tone_half_slots;   // each half of a tone couplet (4 = 1us)
    uint8_t tone_pitch_slots;  // start of one couplet to the next (44 = 11us)
    bool tx_inverted;          // swap + and - on transmit
    bool rx_inverted;          // swap + and - on receive
    bool hold_data;            // keep the driver's data pin where it was while the driver turns off
} bq796xx_phy_config_t;

extern bq796xx_phy_config_t bq796xx_phy_config;

void bq796xx_phy_setup(unsigned int tx_pin_base, unsigned int rx_pin_base,
                       unsigned int snoop_sampling_pin, unsigned int snoop_timer_disable_pin);
// Apply a changed slot length
void bq796xx_phy_update_timing(void);

// Both block until the last slot has gone out (a WAKE tone takes 1ms, a
// 13-byte frame 0.15ms). The first byte of a frame carries the start mark.
void bq796xx_phy_send_tone(bool positive, unsigned int couplets);
void bq796xx_phy_send_frame(const uint8_t *frame, size_t len);

// Bench test of the driver chip's timing, for a scope on the pair. Sends six
// bursts of four half-bits (+ - + -) clocked in fine slots of two system clock
// periods, and turns the driver off lead_slots before the last half-bit's
// nominal end (negative: after it). hold keeps the data pin where it was while
// the driver turns off; without it the pin drops together with the enable.
// Returns the slot length in picoseconds; *half_slots is a half-bit in slots.
unsigned int bq796xx_phy_send_test(int lead_slots, bool hold, unsigned int *half_slots);

// Microseconds from a free-running clock, for timing out a wait
uint32_t bq796xx_phy_now_us(void);

// Forget anything received so far (call before a transaction)
void bq796xx_phy_rx_reset(void);
// Decode what the snooper has heard since the last call. Returns true with a
// complete frame (command or response, CRC good) in *frame; call again until
// it returns false. The frame is valid until the next call.
bool bq796xx_phy_rx_poll(const uint8_t **frame, size_t *len);

// The raw snooper bytes received since the last poll, reset or raw read (two
// symbols per byte), bypassing the decoder: for looking at the waveform
size_t bq796xx_phy_rx_raw(uint8_t *out, size_t max_len);
// Everything received since the last rx_reset, as raw snooper bytes, without
// consuming it: for dumping a transaction that went wrong
size_t bq796xx_phy_rx_since_reset(uint8_t *out, size_t max_len);

// What the receiver has seen since start-up (for the console)
typedef struct {
    uint32_t bytes, byte_errors, bad_groups, tone_pulses, frames_ok, frames_bad, fault_marks;
    uint32_t rx_stalls; // times the receiver stalled on a full FIFO (symbols lost)
    uint32_t stale_reads; // ring bytes read before the DMA had written them
} bq796xx_phy_stats_t;
void bq796xx_phy_get_stats(bq796xx_phy_stats_t *stats);
