#include "isosnoop.h"
#include "config/allocations.h"
#include "isosnoop.pio.h"

#include "config/allocations.h"
#include "drivers/isospi/isospi_polarity.h"
#include "sys/logging/logging.h"

#include "hardware/dma.h"
#include "hardware/pio.h"
#include "hardware/sync.h"
#include "pico/time.h"

#include <stdio.h>

#define ISOSNOOP_SM 0

#define DMA_IRQ_PRIORITY PICO_SHARED_IRQ_HANDLER_DEFAULT_ORDER_PRIORITY
#define PIO_IRQ_PRIORITY PICO_SHARED_IRQ_HANDLER_DEFAULT_ORDER_PRIORITY
static int dma_channel_rx;
dma_channel_hw_t *dma_chan;

// 2**n byte buffer. The BQ796xx driver receives through the snooper: eight
// devices answering a cell read is 2.2KB of symbols.
#ifdef BMS_BMB_BQ796XX
#define ISOSNOOP_BUFFER_BITS 13
#else
#define ISOSNOOP_BUFFER_BITS 10
#endif

char read_buffer[1<<ISOSNOOP_BUFFER_BITS] __attribute__((aligned(1<<ISOSNOOP_BUFFER_BITS)));
uint32_t last_write_addr;

void isosnoop_dma_setup(PIO pio, uint sm);

void isosnoop_setup(uint rx_pin_base, uint sampling_pin, uint timer_disable_pin) {
    isosnoop_pio_setup(ISOSNOOP_PIO, rx_pin_base, sampling_pin, timer_disable_pin);
    isosnoop_dma_setup(ISOSNOOP_PIO, ISOSNOOP_SM);

    dma_chan = dma_channel_hw_addr(dma_channel_rx);
    last_write_addr = dma_chan->write_addr;
    //uint32_t buf_end = (uint32_t)(read_buffer + sizeof(read_buffer));
}

// The BQ796xx transmitter borrows the sampler's state machine for each
// transmission (with BMS_PCS, see config/allocations.h): its replies only
// start a chain delay after the command has gone, so nothing is missed but our
// own echo. The edge detectors and the gap timer keep running.
void isosnoop_pause(void) {
    pio_sm_set_enabled(ISOSNOOP_PIO, ISOSNOOP_SM, false);
}

void isosnoop_resume(void) {
    pio_sm_set_enabled(ISOSNOOP_PIO, ISOSNOOP_SM, false);
    pio_sm_init(ISOSNOOP_PIO, ISOSNOOP_SM, isosnoop_sampler_offset, &isosnoop_sampler_config);
    pio_sm_set_enabled(ISOSNOOP_PIO, ISOSNOOP_SM, true);
}

void isosnoop_dma_setup(PIO pio, uint sm) {
    dma_channel_rx = dma_claim_unused_channel(false);
    if (dma_channel_rx < 0) {
        panic("No free dma channels");
    }

    for(size_t i=0; i<sizeof(read_buffer); i++) {
        read_buffer[i] = i;
    }

    dma_channel_config config_rx = dma_channel_get_default_config(dma_channel_rx);
    channel_config_set_transfer_data_size(&config_rx, DMA_SIZE_8);
    channel_config_set_read_increment(&config_rx, false);
    channel_config_set_write_increment(&config_rx, true);

    channel_config_set_dreq(&config_rx, pio_get_dreq(pio, sm, false));

    // enable dma in ring buffer mode with specified bit size
    channel_config_set_ring(&config_rx, true, ISOSNOOP_BUFFER_BITS);
    // configure dma to read from pio fifo
    dma_channel_configure(dma_channel_rx, &config_rx, read_buffer, (io_ro_8*)&pio->rxf[sm] + 0, dma_encode_endless_transfer_count(), true); // dma started
}

void isosnoop_print_buffer() {
    uint32_t write_addr = dma_chan->write_addr;
    while(last_write_addr != write_addr) {
        uint8_t b = *((uint8_t *)last_write_addr);
        // Increment last_write_addr, wrapping within the (aligned) buffer
        last_write_addr = 
            (last_write_addr & ~((1<<ISOSNOOP_BUFFER_BITS)-1))
            | ((last_write_addr + 1) & ((1<<ISOSNOOP_BUFFER_BITS)-1));
        for(int i=0;i<2;i++) {
            uint8_t chunk = b & 0xf0;
            b <<= 4;
            
            // switch(chunk>>4) {
            // case 0xa:
            //     printf("CS1 ");
            //     break;
            // case 0x5:
            //     printf("CS0 ");
            //     break;
            // case 0x9:
            //     printf("1 ");
            //     break;
            // case 0x6:
            //     printf("0 ");
            //     break;
            // case 0x0:
            //     printf("_ ");
            //     break;
            // default:
            //     printf("? ");
            //     break;
            // }    
            switch(chunk>>4) {
            case 0b0000:
                debug_printf("_ ");
                break;
            case 0b0001:
                debug_printf("0001 ");
                break;
            case 0b0010:
                debug_printf("0010 ");
                break;
            case 0b0011:
                debug_printf("0011 ");
                break;
            case 0b0100:
                debug_printf("0100 ");
                break;
            case 0b0101:
                debug_printf("CS0 ");
                break;
            case 0b0110:
                debug_printf("0 ");
                break;
            case 0b0111:
                debug_printf("0111 ");
                break;
            case 0b1000:
                debug_printf("1000 ");
                break;
            case 0b1001:
                debug_printf("1 ");
                break;
            case 0b1010:
                debug_printf("CS1 ");
                break;
            case 0b1011:
                debug_printf("1011 ");
                break;
            case 0b1100:
                debug_printf("1100 ");
                break;
            case 0b1101:
                debug_printf("1101 ");
                break;
            case 0b1110:
                debug_printf("1110 ");
                break;
            case 0b1111:
                debug_printf("1111 ");
                break;
            }    




            // if(chunk==0xa0) {
            //     printf("CS1 ");
            // } else if(chunk==0x50) {
            //     printf("CS0 ");
            // } else if(chunk==0x90) {
            //     printf("1 ");
            // } else if(chunk==0x60) {
            //     printf("0 ");
            // } else if(chunk==0x00) {
            //     printf("_ ");
            // } else {
            //     printf("? ");
            // }
        }
    }

    // empty the ISR (this will throw away the sample that may be sitting in it)
    //pio_sm_exec(ISOSNOOP_PIO, ISOSNOOP_SM, pio_encode_mov(pio_isr, pio_null));

    debug_printf("\n");
}

// Where the last flush left the reader: everything received since is still in
// the ring (unless more than the ring's size came in)
static uint32_t flush_addr;

static void forget_rechecks(void);

void isosnoop_flush() {
    last_write_addr = dma_chan->write_addr;
    flush_addr = last_write_addr;
    forget_rechecks();
}

size_t isosnoop_copy_since_flush(uint8_t *out, size_t max_len) {
    const uint32_t mask = (1u << ISOSNOOP_BUFFER_BITS) - 1;
    uint32_t addr = flush_addr;
    if(addr == 0) {
        return 0; // never flushed
    }
    uint32_t write_addr = dma_chan->write_addr;
    // The DMA's writes up to write_addr before the reads of them
    __dmb();
    size_t len = 0;
    while(addr != write_addr && len < max_len) {
        out[len++] = (uint8_t)isospi_rx_polarity(*((volatile uint8_t *)addr));
        addr = (addr & ~mask) | ((addr + 1) & mask);
    }
    return len;
}

// The program autopushes with stall: a full RX FIFO stops it at its `in`
// while the line carries on. The PIO latches that in FDEBUG[RXSTALL].
bool isosnoop_rx_stalled(void) {
    const uint32_t bit = 1u << (PIO_FDEBUG_RXSTALL_LSB + ISOSNOOP_SM);
    if(ISOSNOOP_PIO->fdebug & bit) {
        ISOSNOOP_PIO->fdebug = bit; // write 1 to clear
        return true;
    }
    return false;
}

// Reading right behind the DMA: on a pack, a reply the controller decoded as it
// arrived was lost about every 50s in fast mode, while the same bytes dumped
// from the ring a moment later decoded fine. So a byte read at the head of the
// ring can be one the DMA hasn't finished writing yet. The reader keeps
// HEAD_LAG bytes behind the head while it is moving, and takes the rest once
// it has stood still for HEAD_SETTLE_US (a burst has ended), so nothing waits
// for the next one. (Reading the ring as volatile, with the recheck below in
// front, also made it go away, but only by its timing: the margin is kept on
// purpose. 20 min in fast mode, 34560 frames: none bad, either way.)
bool isosnoop_lag = true;
#define HEAD_LAG 2
#define HEAD_SETTLE_US 4
static uint32_t head_addr, head_since_us;

// Recent reads, checked again once the DMA is well past them: a byte that has
// changed since was read before it was written (a stale read)
#define RECHECK_SLOTS 16
#define RECHECK_DISTANCE 16
static struct { uint32_t addr; uint8_t value; } recheck[RECHECK_SLOTS];
static unsigned recheck_next;
static uint32_t stale_reads;

uint32_t isosnoop_stale_reads(void) {
    return stale_reads;
}

static void recheck_reads(uint32_t write_addr);

// A flush starts a new transaction: the bytes read before it are checked
// once more where they stand, then dropped, so none is compared with a later
// lap of the ring
static void forget_rechecks(void) {
    recheck_reads(dma_chan->write_addr);
    for(unsigned i=0; i<RECHECK_SLOTS; i++) {
        recheck[i].addr = 0;
    }
}

static void recheck_reads(uint32_t write_addr) {
    const uint32_t mask = (1u << ISOSNOOP_BUFFER_BITS) - 1;
    for(unsigned i=0; i<RECHECK_SLOTS; i++) {
        if(recheck[i].addr == 0) {
            continue;
        }
        uint32_t ahead = (write_addr - recheck[i].addr) & mask;
        if(ahead >= RECHECK_DISTANCE && ahead < (mask + 1) / 2) {
            if(*((volatile uint8_t *)recheck[i].addr) != recheck[i].value) {
                stale_reads++;
            }
            recheck[i].addr = 0;
        }
    }
}

size_t isosnoop_read(uint8_t *out, size_t max_len) {
    const uint32_t mask = (1u << ISOSNOOP_BUFFER_BITS) - 1;
    uint32_t write_addr = dma_chan->write_addr;
    // The DMA's writes up to write_addr before the reads of them
    __dmb();
    recheck_reads(write_addr);

    size_t available = (write_addr - last_write_addr) & mask;
    if(isosnoop_lag) {
        uint32_t now = time_us_32();
        if(write_addr != head_addr) {
            head_addr = write_addr;
            head_since_us = now;
        }
        if(now - head_since_us < HEAD_SETTLE_US) {
            available = available > HEAD_LAG ? available - HEAD_LAG : 0;
        }
    }

    size_t len = 0;
    while(len < available && len < max_len) {
        uint8_t raw = *((volatile uint8_t *)last_write_addr);
        out[len++] = (uint8_t)isospi_rx_polarity(raw);
        recheck[recheck_next].addr = last_write_addr;
        recheck[recheck_next].value = raw;
        recheck_next = (recheck_next + 1) % RECHECK_SLOTS;
        // Increment last_write_addr, wrapping within the (aligned) buffer
        last_write_addr = (last_write_addr & ~mask) | ((last_write_addr + 1) & mask);
    }
    return len;
}
