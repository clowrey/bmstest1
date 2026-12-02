#include "bq796xx_phy.h"
#include "bq796xx_frame.h"
#include "bq796xx_tx.pio.h"

#include "config/allocations.h"
#include "drivers/isospi/isosnoop.h"
#include "drivers/isospi/isospi_polarity.h"

#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/pio.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"

#include <string.h>

#if defined(ISOSPI_LISTEN_ONLY) && ISOSPI_LISTEN_ONLY
// That build is for listening beside another master; this driver starts the
// chain itself (wake tones and all) and has no listen-only mode
#error "ISOSPI_LISTEN_ONLY is for the Tesla BMB driver; the BQ796xx driver always transmits"
#endif

// (see config/allocations.h: with BMS_PCS it shares the snooper's PIO, and
// borrows the sampler's state machine for each transmission)
#define TX_PIO BQ796XX_TX_PIO
#define TX_SM BQ796XX_TX_SM

#if BQ796XX_TX_SHARES_SNOOPER
static uint tx_offset;
static pio_sm_config tx_config;
#endif

// Pin codes: bit 0 is the driver enable, bit 1 the driver data. Which data
// level is the positive pulse was found on the bench: with the driver data
// low first, our own receiver reads a bit the way it reads a one from a
// stock BMS on the same connector (and so decodes its own frames).
#define CODE_IDLE 0x0u
#define CODE_DATA_LOW 0x1u
#define CODE_DATA_HIGH 0x3u

#define SLOTS_PER_WORD 16
// The longest transmission is a WAKE tone: 90 couplets at 44 slots
#define MAX_SLOTS (100 * 64)
#define MAX_WORDS (MAX_SLOTS / SLOTS_PER_WORD + 2)

bq796xx_phy_config_t bq796xx_phy_config = {
    .slot_ns_x16 = 4000,
    .byte_pitch_slots = 44,
    .tone_half_slots = 4,
    .tone_pitch_slots = 44,
    .tx_inverted = ISOSPI_INVERT,
    .rx_inverted = false, // isosnoop_read already applies ISOSPI_INVERT
    .hold_data = true,
};

static uint32_t words[MAX_WORDS];
static size_t num_slots;
static int tx_dma = -1;

static bq796xx_line_t line;
// Times the snooper stalled on a full RX FIFO (see isosnoop_rx_stalled)
static uint32_t rx_stalls;
// The second symbol of a snooper byte, when the first completed a frame
static bool have_held_symbol;
static uint8_t held_symbol;

static void set_tx_clkdiv(float clkdiv) {
#if BQ796XX_TX_SHARES_SNOOPER
    // Taken up at the next transmission (the state machine is the sampler's
    // in between)
    sm_config_set_clkdiv(&tx_config, clkdiv);
#else
    pio_sm_set_clkdiv(TX_PIO, TX_SM, clkdiv);
#endif
}

void bq796xx_phy_update_timing(void) {
    float slot_ns = (float)bq796xx_phy_config.slot_ns_x16 / 16.0f;
    float clkdiv = (float)clock_get_hz(clk_sys) * slot_ns / 1e9f;
    set_tx_clkdiv(clkdiv);
}

void bq796xx_phy_setup(unsigned int tx_pin_base, unsigned int rx_pin_base,
                       unsigned int snoop_sampling_pin, unsigned int snoop_timer_disable_pin) {
    float slot_ns = (float)bq796xx_phy_config.slot_ns_x16 / 16.0f;
    float clkdiv = (float)clock_get_hz(clk_sys) * slot_ns / 1e9f;
#if BQ796XX_TX_SHARES_SNOOPER
    // Loaded before the snooper starts its sampler on the same state machine
    tx_config = bq796xx_tx_program_load(TX_PIO, TX_SM, tx_pin_base, clkdiv, &tx_offset);
#else
    bq796xx_tx_program_init(TX_PIO, TX_SM, tx_pin_base, clkdiv);
#endif
    tx_dma = dma_claim_unused_channel(true);

    isosnoop_setup(rx_pin_base, snoop_sampling_pin, snoop_timer_disable_pin);
    bq796xx_line_init(&line);
}

static void clear_slots(void) {
    memset(words, 0, sizeof(words));
    num_slots = 0;
}

static void put(uint32_t code, unsigned int count) {
    for(unsigned int i=0; i<count && num_slots<MAX_SLOTS; i++) {
        words[num_slots / SLOTS_PER_WORD] |= code << (2 * (num_slots % SLOTS_PER_WORD));
        num_slots++;
    }
}

static uint32_t code_positive(void) {
    return bq796xx_phy_config.tx_inverted ? CODE_DATA_HIGH : CODE_DATA_LOW;
}

static uint32_t code_negative(void) {
    return bq796xx_phy_config.tx_inverted ? CODE_DATA_LOW : CODE_DATA_HIGH;
}

static void put_bit(bool one) {
    put(one ? code_positive() : code_negative(), 1);
    put(one ? code_negative() : code_positive(), 1);
}

// The gap after a byte or a tone couplet. The driver turns off more slowly than
// its data input acts, so dropping both pins together lets it drive the other
// way for a few nanoseconds: a kick of the opposite sign on the pair. So the
// first idle slot keeps the data pin where the last pulse had it, and the last
// one already has it where the next pulse wants it; it only moves while the
// driver is off.
static void put_gap(unsigned int count, uint32_t next_code) {
    if(count == 0) {
        return;
    }
    if(!bq796xx_phy_config.hold_data || count < 3 || num_slots == 0) {
        put(CODE_IDLE, count);
        return;
    }
    uint32_t last = (words[(num_slots - 1) / SLOTS_PER_WORD] >> (2 * ((num_slots - 1) % SLOTS_PER_WORD))) & 0x3u;
    put(last & 0x2u, 1);
    put(CODE_IDLE, count - 2);
    put(next_code & 0x2u, 1);
}

static void put_byte(uint8_t byte, bool start_of_frame) {
    size_t start = num_slots;
    put(code_positive(), 1); // preamble
    put_bit(false);          // SYNC
    put_bit(false);
    put_bit(start_of_frame);
    for(int bit=0; bit<8; bit++) {
        put_bit(byte & (1u << bit));
    }
    put_bit(false);          // no byte error
    put(code_negative(), 1); // postamble
    size_t used = num_slots - start;
    if(bq796xx_phy_config.byte_pitch_slots > used) {
        put_gap((unsigned int)(bq796xx_phy_config.byte_pitch_slots - used), code_positive());
    }
}

// Clock the prepared slots out and wait until the last has gone
static void transmit_words(void);

static void transmit(void) {
#if BQ796XX_TX_SHARES_SNOOPER
    // The pins keep their idle code from the last transmission while the
    // sampler has the state machine
    isosnoop_pause();
    pio_sm_init(TX_PIO, TX_SM, tx_offset, &tx_config);
    pio_sm_set_enabled(TX_PIO, TX_SM, true);
    transmit_words();
    pio_sm_set_enabled(TX_PIO, TX_SM, false);
    isosnoop_resume();
#else
    transmit_words();
#endif
}

static void transmit_words(void) {
    // A final idle word, so the driver is off when the state machine stalls
    size_t num_words = (num_slots + SLOTS_PER_WORD - 1) / SLOTS_PER_WORD + 1;

    dma_channel_config config = dma_channel_get_default_config((uint)tx_dma);
    channel_config_set_transfer_data_size(&config, DMA_SIZE_32);
    channel_config_set_read_increment(&config, true);
    channel_config_set_write_increment(&config, false);
    channel_config_set_dreq(&config, pio_get_dreq(TX_PIO, TX_SM, true));
    // The state machine sits stalled from the last transmission. Its stall
    // flag is cleared once the first word is in, and the DMA keeps the FIFO
    // filled from then on (a word lasts 16 slots), so the flag only sets
    // again once the last word is used up, however late we look for it.
    // Interrupts are held off for the moment that takes, so that an
    // interrupt can't push the clearing past the end of the transmission.
    const uint32_t stall = 1u << (PIO_FDEBUG_TXSTALL_LSB + TX_SM);
    uint32_t irq_state = save_and_disable_interrupts();
    dma_channel_configure((uint)tx_dma, &config, &TX_PIO->txf[TX_SM], words, num_words, true);
    while(pio_sm_is_tx_fifo_empty(TX_PIO, TX_SM) && dma_channel_is_busy((uint)tx_dma)) {
        tight_loop_contents();
    }
    TX_PIO->fdebug = stall;
    restore_interrupts(irq_state);

    // Twice the time it should take, plus a margin
    uint64_t expected_us = (uint64_t)num_words * SLOTS_PER_WORD * bq796xx_phy_config.slot_ns_x16 / 16000;
    absolute_time_t deadline = make_timeout_time_us(2 * expected_us + 500);

    while(dma_channel_is_busy((uint)tx_dma) || !pio_sm_is_tx_fifo_empty(TX_PIO, TX_SM)) {
        if(time_reached(deadline)) {
            dma_channel_abort((uint)tx_dma);
            break;
        }
    }
    while(!(TX_PIO->fdebug & stall) && !time_reached(deadline)) {
        tight_loop_contents();
    }
}

void bq796xx_phy_send_tone(bool positive, unsigned int couplets) {
    const bq796xx_phy_config_t *c = &bq796xx_phy_config;
    clear_slots();
    for(unsigned int i=0; i<couplets; i++) {
        size_t start = num_slots;
        put(positive ? code_positive() : code_negative(), c->tone_half_slots);
        put(positive ? code_negative() : code_positive(), c->tone_half_slots);
        size_t used = num_slots - start;
        if(c->tone_pitch_slots > used) {
            put_gap((unsigned int)(c->tone_pitch_slots - used), positive ? code_positive() : code_negative());
        }
    }
    transmit();
}

unsigned int bq796xx_phy_send_test(int lead_slots, bool hold, unsigned int *half_slots) {
    const float clkdiv = 2.0f; // whole system clock periods, so the slots don't jitter
    unsigned int slot_ps = (unsigned int)(clkdiv * 1e12f / (float)clock_get_hz(clk_sys));
    unsigned int half = (250000u + slot_ps / 2) / slot_ps;
    const unsigned int pitch = 800, bursts = 6;
    if(half_slots) {
        *half_slots = half;
    }
    if(lead_slots <= -(int)half || lead_slots >= (int)half - 1) {
        return 0;
    }

    clear_slots();
    for(unsigned int i=0; i<bursts; i++) {
        size_t start = num_slots;
        put(code_positive(), half);
        put(code_negative(), half);
        put(code_positive(), half);
        put(code_negative(), (unsigned int)((int)half - lead_slots));
        put(hold ? (code_negative() & 0x2u) : CODE_IDLE, half);
        put(CODE_IDLE, (unsigned int)(pitch - (num_slots - start)));
    }

    uint16_t saved = bq796xx_phy_config.slot_ns_x16;
    bq796xx_phy_config.slot_ns_x16 = (uint16_t)(slot_ps * 16u / 1000u); // for transmit's timeout
    set_tx_clkdiv(clkdiv);
    transmit();
    bq796xx_phy_config.slot_ns_x16 = saved;
    bq796xx_phy_update_timing();
    return slot_ps;
}

void bq796xx_phy_send_frame(const uint8_t *frame, size_t len) {
    clear_slots();
    for(size_t i=0; i<len; i++) {
        put_byte(frame[i], i == 0);
    }
    transmit();
}

uint32_t bq796xx_phy_now_us(void) {
    return time_us_32();
}

void bq796xx_phy_rx_reset(void) {
    if(isosnoop_rx_stalled()) {
        rx_stalls++;
    }
    isosnoop_flush();
    bq796xx_line_idle(&line);
    have_held_symbol = false;
}

static uint8_t rx_polarity(uint8_t symbol) {
    if(bq796xx_phy_config.rx_inverted) {
        return (uint8_t)(((symbol & 0xA) >> 1) | ((symbol & 0x5) << 1));
    }
    return symbol;
}

static bool feed(uint8_t symbol, const uint8_t **frame, size_t *len) {
    if(bq796xx_line_feed(&line, rx_polarity(symbol)) != BQ796XX_LINE_FRAME) {
        return false;
    }
    *frame = line.frame;
    *len = line.frame_ready_len;
    return true;
}

bool bq796xx_phy_rx_poll(const uint8_t **frame, size_t *len) {
    if(isosnoop_rx_stalled()) {
        rx_stalls++;
    }
    if(have_held_symbol) {
        have_held_symbol = false;
        if(feed(held_symbol, frame, len)) {
            return true;
        }
    }
    uint8_t byte;
    while(isosnoop_read(&byte, 1) == 1) {
        if(feed(byte >> 4, frame, len)) {
            held_symbol = byte & 0xF;
            have_held_symbol = true;
            return true;
        }
        if(feed(byte & 0xF, frame, len)) {
            return true;
        }
    }
    return false;
}

size_t bq796xx_phy_rx_since_reset(uint8_t *out, size_t max_len) {
    size_t len = isosnoop_copy_since_flush(out, max_len);
    for(size_t i=0; i<len; i++) {
        out[i] = (uint8_t)((rx_polarity(out[i] >> 4) << 4) | rx_polarity(out[i] & 0xF));
    }
    return len;
}

size_t bq796xx_phy_rx_raw(uint8_t *out, size_t max_len) {
    size_t len = isosnoop_read(out, max_len);
    for(size_t i=0; i<len; i++) {
        out[i] = (uint8_t)((rx_polarity(out[i] >> 4) << 4) | rx_polarity(out[i] & 0xF));
    }
    return len;
}

void bq796xx_phy_get_stats(bq796xx_phy_stats_t *stats) {
    // A stall latched since the last receive is counted now, not against the
    // next transaction
    if(isosnoop_rx_stalled()) {
        rx_stalls++;
    }
    stats->bytes = line.bytes;
    stats->byte_errors = line.byte_errors;
    stats->bad_groups = line.bad_groups;
    stats->tone_pulses = line.tone_pulses;
    stats->frames_ok = line.frames_ok;
    stats->frames_bad = line.frames_bad;
    stats->fault_marks = line.fault_marks;
    stats->rx_stalls = rx_stalls;
    stats->stale_reads = isosnoop_stale_reads();
}
