#include "bq796xx.h"
#include "bq796xx_phy.h"

#include "app/bms.h"
#include "app/model.h"
#include "sys/logging/logging.h"

#include "pico/stdlib.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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
    uint64_t wait_us = 2 * CHAIN_DELAY_US + (uint64_t)max_replies * (count + 6) * RESPONSE_BYTE_US + 300;
    absolute_time_t deadline = make_timeout_time_us(wait_us);

    int num_replies = 0;
    while(num_replies < max_replies) {
        const uint8_t *frame;
        size_t len;
        if(!bq796xx_phy_rx_poll(&frame, &len)) {
            if(time_reached(deadline)) {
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

static void wait_ms(uint32_t ms) {
    // Long waits are only for the console; the main loop allows for them
    sleep_ms(ms);
}

int bq796xx_start_chain(int num_devices, int first_address, bool reverse) {
    static bq796xx_reply_t replies[BQ796XX_MAX_DEVICES];
    const uint8_t zeros[8] = {0};

    if(num_devices < 1 || num_devices > BQ796XX_MAX_DEVICES || first_address < 0 ||
            first_address + num_devices > 64) {
        return 0;
    }

    // Each device takes up to 10ms to wake and pass the tone on
    bq796xx_phy_send_tone(true, BQ796XX_TONE_WAKE);
    wait_ms((uint32_t)(10 * num_devices + 10));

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

void bq796xx_tick(bms_model_t *model) {
    // Reading the pack every cycle comes once the link is proven on a pack
    (void)model;
}


// --- Console ---

static int16_t be16(const uint8_t *data) {
    return (int16_t)((data[0] << 8) | data[1]);
}

static void print_reply(const bq796xx_reply_t *reply) {
    char hex[3 * 40 + 8];
    size_t n = 0;
    for(int i=0; i<reply->len && i<40; i++) {
        n += (size_t)snprintf(&hex[n], sizeof(hex) - n, "%02x ", reply->data[i]);
    }
    if(reply->len > 40) {
        snprintf(&hex[n], sizeof(hex) - n, "...");
    }
    info_printf("bq reply: dev %u reg 0x%04x, %u bytes: %s\n", reply->dev, reply->reg, reply->len, hex);
}

static void print_outcome(int num_replies) {
    info_printf("bq: %d replies, own command %s%s\n", num_replies,
        bq796xx_last.echo ? "heard" : "NOT heard",
        bq796xx_last.other_frames ? ", plus other frames" : "");
}

// "b", "s" or "d<address>"; returns false if it is none of them
static bool parse_target(const char *word, bool is_read, bq796xx_req_t *type, uint8_t *dev) {
    *dev = 0;
    if(strcmp(word, "b") == 0) {
        *type = is_read ? BQ796XX_REQ_BROADCAST_READ : BQ796XX_REQ_BROADCAST_WRITE;
    } else if(strcmp(word, "s") == 0) {
        *type = is_read ? BQ796XX_REQ_STACK_READ : BQ796XX_REQ_STACK_WRITE;
    } else if(strcmp(word, "rev") == 0 && !is_read) {
        *type = BQ796XX_REQ_BROADCAST_WRITE_REVERSE;
    } else if(word[0] == 'd' && word[1]) {
        *type = is_read ? BQ796XX_REQ_SINGLE_READ : BQ796XX_REQ_SINGLE_WRITE;
        *dev = (uint8_t)strtoul(&word[1], NULL, 0);
    } else {
        return false;
    }
    return true;
}

static const char *cli_config(char *name, char *value) {
    bq796xx_phy_config_t *c = &bq796xx_phy_config;
    if(name && value) {
        long v = strtol(value, NULL, 0);
        if(strcmp(name, "slot") == 0 && v >= 1600 && v <= 16000) {
            c->slot_ns_x16 = (uint16_t)v;
            bq796xx_phy_update_timing();
        } else if(strcmp(name, "pitch") == 0 && v >= 26 && v <= 63) {
            c->byte_pitch_slots = (uint8_t)v;
        } else if(strcmp(name, "tonehalf") == 0 && v >= 1 && v <= 16) {
            c->tone_half_slots = (uint8_t)v;
        } else if(strcmp(name, "tonepitch") == 0 && v >= 2 && v <= 63) {
            c->tone_pitch_slots = (uint8_t)v;
        } else if(strcmp(name, "txinv") == 0) {
            // A reversed pair is reversed both ways
            c->tx_inverted = v != 0;
            c->rx_inverted = v != 0;
        } else if(strcmp(name, "rxinv") == 0) {
            c->rx_inverted = v != 0;
        } else {
            return "bq cfg: slot 1600-16000 (1/16 ns), pitch 26-63, tonehalf 1-16, tonepitch 2-63, txinv 0|1, rxinv 0|1";
        }
    }
    info_printf("bq cfg: slot %u (%.1f ns), pitch %u, tonehalf %u, tonepitch %u, txinv %d, rxinv %d\n",
        c->slot_ns_x16, (double)c->slot_ns_x16 / 16.0, c->byte_pitch_slots, c->tone_half_slots,
        c->tone_pitch_slots, c->tx_inverted, c->rx_inverted);
    return NULL;
}

static void cli_listen(uint32_t ms) {
    absolute_time_t deadline = make_timeout_time_ms(ms);
    int frames = 0;
    while(!time_reached(deadline) && frames < 40) {
        const uint8_t *frame;
        size_t len;
        if(!bq796xx_phy_rx_poll(&frame, &len)) {
            continue;
        }
        char hex[3 * 24 + 8];
        size_t n = 0;
        for(size_t i=0; i<len && i<24; i++) {
            n += (size_t)snprintf(&hex[n], sizeof(hex) - n, "%02x ", frame[i]);
        }
        info_printf("bq heard: %u bytes: %s%s\n", (unsigned)len, hex, len > 24 ? "..." : "");
        frames++;
    }
    info_printf("bq: %d frames heard\n", frames);
}

static const char *cli_cells(int devices) {
    static bq796xx_reply_t replies[BQ796XX_MAX_DEVICES];
    bq796xx_write_byte(BQ796XX_REQ_STACK_WRITE, 0, BQ796XX_REG_ADC_CTRL1, BQ796XX_ADC_CTRL1_MAIN_CONTINUOUS);
    // Eight round robins of 192us, and the settling time after a wake
    sleep_ms(6);
    int n = bq796xx_read(BQ796XX_REQ_STACK_READ, 0, BQ796XX_REG_VCELL16_HI,
        2 * BQ796XX_CELLS_PER_DEVICE, replies, devices);
    print_outcome(n);
    for(int i=0; i<n; i++) {
        const bq796xx_reply_t *r = &replies[i];
        if(r->len != 2 * BQ796XX_CELLS_PER_DEVICE) {
            print_reply(r);
            continue;
        }
        char text[16 * 6 + 8];
        size_t pos = 0;
        long sum_mV = 0;
        // Cell 16 comes first in the data
        for(int cell=1; cell<=BQ796XX_CELLS_PER_DEVICE; cell++) {
            int16_t raw = be16(&r->data[2 * (BQ796XX_CELLS_PER_DEVICE - cell)]);
            if(raw == BQ796XX_ADC_NOT_READ) {
                pos += (size_t)snprintf(&text[pos], sizeof(text) - pos, " ----");
            } else {
                int mV = (int)((float)raw * BQ796XX_VCELL_UV_PER_LSB / 1000.0f);
                sum_mV += mV;
                pos += (size_t)snprintf(&text[pos], sizeof(text) - pos, " %4d", mV);
            }
        }
        info_printf("bq dev %u cells 1-16 mV:%s | sum %ld mV\n", r->dev, text, sum_mV);
    }
    return NULL;
}

static const char *cli_id(int devices) {
    static bq796xx_reply_t replies[BQ796XX_MAX_DEVICES];
    static const struct { uint16_t reg; uint8_t count; const char *name; } items[] = {
        {BQ796XX_REG_PARTID, 2, "PARTID, DIE_ID1"},
        {BQ796XX_REG_DEV_CONF, 2, "DEV_CONF, ACTIVE_CELL"},
        {BQ796XX_REG_COMM_TIMEOUT_CONF, 1, "COMM_TIMEOUT_CONF"},
        {BQ796XX_REG_COMM_CTRL, 2, "COMM_CTRL, CONTROL1"},
        {BQ796XX_REG_FAULT_SUMMARY, 1, "FAULT_SUMMARY"},
        {BQ796XX_REG_FAULT_SYS, 1, "FAULT_SYS"},
        {BQ796XX_REG_DIETEMP1_HI, 2, "DIETEMP1"},
    };
    for(size_t k=0; k<sizeof(items)/sizeof(items[0]); k++) {
        int n = bq796xx_read(BQ796XX_REQ_STACK_READ, 0, items[k].reg, items[k].count, replies, devices);
        char text[BQ796XX_MAX_DEVICES * 12 + 8];
        size_t pos = 0;
        text[0] = 0;
        for(int i=0; i<n; i++) {
            pos += (size_t)snprintf(&text[pos], sizeof(text) - pos, " %u:", replies[i].dev);
            for(int b=0; b<replies[i].len && b<4; b++) {
                pos += (size_t)snprintf(&text[pos], sizeof(text) - pos, "%02x", replies[i].data[b]);
            }
        }
        info_printf("bq %s (0x%04x): %d replies, dev:value%s\n", items[k].name, items[k].reg, n, text);
    }
    return NULL;
}

const char *bq796xx_cli(char *args) {
    static bq796xx_reply_t replies[BQ796XX_MAX_DEVICES];
    static const char usage[] =
        "bq wake | s2a | tone <couplets> <+|-> | init <devices> [first address=1] | "
        "initr <devices> [first address=1] (from the far end of the chain) | "
        "w <b|s|rev|d<addr>> <reg hex> <byte hex>... | r <b|s|d<addr>> <reg hex> <count> [replies] | "
        "cells [devices] | id [devices] | listen <ms> | raw [bytes] | cfg [name value] | stat";

    char *words[12];
    int num_words = 0;
    for(char *word = strtok(args, " "); word && num_words < 12; word = strtok(NULL, " ")) {
        words[num_words++] = word;
    }
    if(num_words == 0) {
        return usage;
    }
    // These block for longer than a time step
    model.ignore_missed_deadline = true;

    const char *cmd = words[0];
    if(strcmp(cmd, "wake") == 0) {
        bq796xx_phy_rx_reset();
        bq796xx_phy_send_tone(true, BQ796XX_TONE_WAKE);
        return NULL;
    } else if(strcmp(cmd, "s2a") == 0) {
        bq796xx_phy_send_tone(true, BQ796XX_TONE_SLEEP_TO_ACTIVE);
        return NULL;
    } else if(strcmp(cmd, "tone") == 0 && num_words == 3) {
        long couplets = strtol(words[1], NULL, 0);
        if(couplets < 1 || couplets > 100) {
            return "bq tone: 1 to 100 couplets";
        }
        bq796xx_phy_send_tone(words[2][0] == '+', (unsigned int)couplets);
        return NULL;
    } else if((strcmp(cmd, "init") == 0 || strcmp(cmd, "initr") == 0) && num_words >= 2) {
        int devices = (int)strtol(words[1], NULL, 0);
        int first = num_words >= 3 ? (int)strtol(words[2], NULL, 0) : 1;
        if(devices < 1 || devices > BQ796XX_MAX_DEVICES) {
            return "bq init: 1 to 16 devices";
        }
        bool reverse = strcmp(cmd, "initr") == 0;
        int n = bq796xx_start_chain(devices, first, reverse);
        info_printf("bq %s: %d of %d devices answer\n", cmd, n, devices);
        return NULL;
    } else if(strcmp(cmd, "w") == 0 && num_words >= 4) {
        bq796xx_req_t type;
        uint8_t dev;
        if(!parse_target(words[1], false, &type, &dev)) {
            return usage;
        }
        uint8_t data[BQ796XX_MAX_WRITE_DATA];
        int len = 0;
        for(int i=3; i<num_words && len<BQ796XX_MAX_WRITE_DATA; i++) {
            data[len++] = (uint8_t)strtoul(words[i], NULL, 16);
        }
        bq796xx_phy_rx_reset();
        if(!bq796xx_write(type, dev, (uint16_t)strtoul(words[2], NULL, 16), data, (size_t)len)) {
            return "bq w: bad arguments";
        }
        return NULL;
    } else if(strcmp(cmd, "r") == 0 && num_words >= 4) {
        bq796xx_req_t type;
        uint8_t dev;
        if(!parse_target(words[1], true, &type, &dev)) {
            return usage;
        }
        long count = strtol(words[3], NULL, 0);
        long want = num_words >= 5 ? strtol(words[4], NULL, 0) : (type == BQ796XX_REQ_SINGLE_READ ? 1 : 8);
        if(count < 1 || count > BQ796XX_MAX_RESPONSE_DATA || want < 1 || want > BQ796XX_MAX_DEVICES) {
            return "bq r: count 1-128, replies 1-16";
        }
        int n = bq796xx_read(type, dev, (uint16_t)strtoul(words[2], NULL, 16), (size_t)count, replies, (int)want);
        print_outcome(n);
        for(int i=0; i<n; i++) {
            print_reply(&replies[i]);
        }
        return NULL;
    } else if(strcmp(cmd, "cells") == 0) {
        return cli_cells(num_words >= 2 ? (int)strtol(words[1], NULL, 0) : 8);
    } else if(strcmp(cmd, "id") == 0) {
        return cli_id(num_words >= 2 ? (int)strtol(words[1], NULL, 0) : 8);
    } else if(strcmp(cmd, "listen") == 0 && num_words == 2) {
        long ms = strtol(words[1], NULL, 0);
        if(ms < 1 || ms > 1000) {
            return "bq listen: 1 to 1000 ms";
        }
        cli_listen((uint32_t)ms);
        return NULL;
    } else if(strcmp(cmd, "raw") == 0) {
        // The symbols as the snooper saw them, 64 per line
        static uint8_t raw[512];
        long want = num_words >= 2 ? strtol(words[1], NULL, 0) : 256;
        if(want < 1 || want > (long)sizeof(raw)) {
            return "bq raw: 1 to 512 bytes";
        }
        size_t n = bq796xx_phy_rx_raw(raw, (size_t)want);
        for(size_t i=0; i<n; i+=32) {
            char hex[65];
            size_t pos = 0;
            for(size_t j=i; j<n && j<i+32; j++) {
                pos += (size_t)snprintf(&hex[pos], sizeof(hex) - pos, "%02x", raw[j]);
            }
            info_printf("bq raw %03u: %s\n", (unsigned)i, hex);
        }
        info_printf("bq raw: %u bytes\n", (unsigned)n);
        return NULL;
    } else if(strcmp(cmd, "cfg") == 0) {
        return cli_config(num_words >= 3 ? words[1] : NULL, num_words >= 3 ? words[2] : NULL);
    } else if(strcmp(cmd, "stat") == 0) {
        bq796xx_phy_stats_t s;
        bq796xx_phy_get_stats(&s);
        info_printf("bq stat: %lu bytes (%lu with error flag), %lu frames ok, %lu bad, %lu tone pulses, %lu other groups, %lu fault marks\n",
            (unsigned long)s.bytes, (unsigned long)s.byte_errors, (unsigned long)s.frames_ok,
            (unsigned long)s.frames_bad, (unsigned long)s.tone_pulses, (unsigned long)s.bad_groups,
            (unsigned long)s.fault_marks);
        return NULL;
    }
    return usage;
}
