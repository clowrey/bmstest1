#include "bq796xx.h"
#include "bq796xx_phy.h"

#include "app/bms.h"
#include "app/model.h"
#include "drivers/isospi/isospi_polarity.h"
#include "drivers/isospi/isosnoop.h"
#include "sys/logging/logging.h"

#include "pico/stdlib.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// The `bq` console command: single steps of the link, for bringing it up and
// for looking at a pack. The automatic cycle (bq796xx_tick) shares the link, so
// stop it first with `bq auto 0` when sending anything that changes the chain.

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
        char *end;
        long v = strtol(value, &end, 0);
        if(end == value || *end != 0) {
            return "bq cfg: the value must be a number";
        }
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
            // A pair reversed (from what this build expects) is reversed both
            // ways. The snooper already applies the build's ISOSPI_INVERT to
            // what it hears; the transmitter doesn't.
            c->tx_inverted = (v != 0) != (ISOSPI_INVERT != 0);
            c->rx_inverted = v != 0;
        } else if(strcmp(name, "rxinv") == 0) {
            c->rx_inverted = v != 0;
        } else if(strcmp(name, "hold") == 0) {
            c->hold_data = v != 0;
        } else if(strcmp(name, "lag") == 0) {
            isosnoop_lag = v != 0;
        } else if(strcmp(name, "lpf") == 0) {
            // From the next ADC start: `bq noise`, a wake, or a fresh start
            bq796xx_cell_filter = v != 0;
        } else {
            return "bq cfg: slot 1600-16000 (1/16 ns), pitch 26-63, tonehalf 1-16, tonepitch 2-63, txinv 0|1, rxinv 0|1, hold 0|1, lag 0|1, lpf 0|1";
        }
    }
    info_printf("bq cfg: slot %u (%.1f ns), pitch %u, tonehalf %u, tonepitch %u, txinv %d, rxinv %d, hold %d, lag %d, lpf %d\n",
        c->slot_ns_x16, (double)c->slot_ns_x16 / 16.0, c->byte_pitch_slots, c->tone_half_slots,
        c->tone_pitch_slots, c->tx_inverted, c->rx_inverted, c->hold_data, isosnoop_lag, bq796xx_cell_filter);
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

// Commands that start the ADC and read on their own: not while the cycle does
// (they would restart its ADC under it, and hold up the main loop)
static const char *needs_auto_off(void) {
    return bq796xx_auto ? "bq: the automatic cycle is on: `bq auto 0` first" : NULL;
}

static const char *cli_cells(int devices) {
    static bq796xx_reply_t replies[BQ796XX_MAX_DEVICES];
    if(needs_auto_off()) {
        return needs_auto_off();
    }
    bq796xx_start_adc();
    // The settling time after a wake, and the cell filter's (as the cycle)
    sleep_ms(20);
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

// Spreads are kept in 1/100 mV
static int compare_int(const void *a, const void *b) {
    int x = *(const int *)a, y = *(const int *)b;
    return (x > y) - (x < y);
}

// Starts the ADC (with the filter as `bq cfg lpf` says), reads every cell
// `reads` times 20 ms apart, and prints how far each input's readings spread
// (highest - lowest). Inputs below 0.5 V (no cell) are left out.
static const char *cli_noise(int reads, int devices) {
    static bq796xx_reply_t replies[BQ796XX_MAX_DEVICES];
    static int16_t lo[BQ796XX_MAX_DEVICES][BQ796XX_CELLS_PER_DEVICE];
    static int16_t hi[BQ796XX_MAX_DEVICES][BQ796XX_CELLS_PER_DEVICE];
    static int spreads[BQ796XX_MAX_DEVICES * BQ796XX_CELLS_PER_DEVICE];
    const int16_t min_raw = (int16_t)(500000.0f / BQ796XX_VCELL_UV_PER_LSB);
    if(needs_auto_off()) {
        return needs_auto_off();
    }
    for(int d=0; d<BQ796XX_MAX_DEVICES; d++) {
        for(int c=0; c<BQ796XX_CELLS_PER_DEVICE; c++) {
            lo[d][c] = INT16_MAX;
            hi[d][c] = INT16_MIN;
        }
    }

    bq796xx_start_adc();
    int good = 0;
    for(int k=0; k<reads; k++) {
        sleep_ms(20);
        int n = bq796xx_read(BQ796XX_REQ_STACK_READ, 0, BQ796XX_REG_VCELL16_HI,
            2 * BQ796XX_CELLS_PER_DEVICE, replies, devices);
        // Every chip once, by its address (the top answers first; chip 1 is
        // the lowest address)
        int first = 255;
        for(int i=0; i<n; i++) {
            first = replies[i].dev < first ? replies[i].dev : first;
        }
        uint32_t seen = 0;
        for(int i=0; i<n; i++) {
            int position = (int)replies[i].dev - first;
            if(position >= 0 && position < devices && replies[i].reg == BQ796XX_REG_VCELL16_HI &&
                    replies[i].len == 2 * BQ796XX_CELLS_PER_DEVICE) {
                seen |= 1u << position;
            }
        }
        if(n != devices || seen != (1u << devices) - 1) {
            continue;
        }
        good++;
        for(int i=0; i<n; i++) {
            int position = (int)replies[i].dev - first;
            for(int c=0; c<BQ796XX_CELLS_PER_DEVICE; c++) {
                int16_t raw = be16(&replies[i].data[2 * c]);
                if(raw < lo[position][c]) lo[position][c] = raw;
                if(raw > hi[position][c]) hi[position][c] = raw;
            }
        }
    }
    if(good < 2) {
        info_printf("bq noise: only %d complete reads of %d\n", good, reads);
        return NULL;
    }

    int total = 0, worst = -1, worst_dev = 0, worst_input = 0;
    long sum = 0;
    for(int i=0; i<devices; i++) {
        int count = 0, dev_worst = -1, dev_worst_input = 0;
        int *dev_spreads = &spreads[total];
        for(int c=0; c<BQ796XX_CELLS_PER_DEVICE; c++) {
            if(lo[i][c] < min_raw || lo[i][c] == BQ796XX_ADC_NOT_READ) {
                continue;
            }
            // Cell 16 comes first in the data
            int input = BQ796XX_CELLS_PER_DEVICE - c;
            int s = (int)((float)(hi[i][c] - lo[i][c]) * BQ796XX_VCELL_UV_PER_LSB / 10.0f + 0.5f);
            dev_spreads[count++] = s;
            sum += s;
            if(s > dev_worst) {
                dev_worst = s;
                dev_worst_input = input;
            }
            if(s > worst) {
                worst = s;
                worst_dev = i + 1;
                worst_input = input;
            }
        }
        if(count == 0) {
            continue;
        }
        qsort(dev_spreads, (size_t)count, sizeof(int), compare_int);
        info_printf("bq noise chip %d: %d inputs, spread median %.2f mV, max %.2f mV (input %d)\n",
            i + 1, count, dev_spreads[count / 2] / 100.0, dev_worst / 100.0, dev_worst_input);
        total += count;
    }
    if(total == 0) {
        info_printf("bq noise: no inputs above 0.5 V\n");
        return NULL;
    }
    qsort(spreads, (size_t)total, sizeof(int), compare_int);
    info_printf("bq noise: filter %s, %d of %d reads 20 ms apart, %d inputs: spread median %.2f mV, "
        "mean %.2f, 90%% %.2f, max %.2f mV (chip %d input %d); 1 LSB = %.2f mV\n",
        bq796xx_cell_filter ? "53 Hz" : "off", good, reads, total, spreads[total / 2] / 100.0,
        (double)sum / total / 100.0, spreads[total * 9 / 10] / 100.0, worst / 100.0, worst_dev,
        worst_input, BQ796XX_VCELL_UV_PER_LSB / 1000.0);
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
        "cells [devices] | id [devices] | noise [reads=30, 2-50] [devices] (spread of each cell's readings) | "
        "listen <ms> | raw [bytes] | cfg [name value] | stat | "
        "txtest <lead slots> [hold=1] (driver timing pattern for a scope) | "
        "bal [off|on] (what is being balanced; off stops it and keeps it off) | "
        "auto [0|1] (the automatic cycle; turn it off before sending anything else)";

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
    } else if(strcmp(cmd, "txtest") == 0 && num_words >= 2) {
        // Bench test of the driver chip's turn-off: see bq796xx_phy_send_test
        int lead = (int)strtol(words[1], NULL, 0);
        bool hold = num_words < 3 || strtol(words[2], NULL, 0) != 0;
        unsigned int half = 0;
        unsigned int slot_ps = bq796xx_phy_send_test(lead, hold, &half);
        if(slot_ps == 0) {
            return "bq txtest <lead slots> [hold=1]: the lead must leave at least two slots of the last half-bit";
        }
        info_printf("bq txtest: slot %u ps, half-bit %u slots, enable cut %d slots (%d ps) early, hold %d\n",
            slot_ps, half, lead, lead * (int)slot_ps, hold);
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
    } else if(strcmp(cmd, "cells") == 0 || strcmp(cmd, "id") == 0) {
        long devices = num_words >= 2 ? strtol(words[1], NULL, 0) : 8;
        if(devices < 1 || devices > BQ796XX_MAX_DEVICES) {
            return "bq cells|id: 1-16 devices";
        }
        return strcmp(cmd, "cells") == 0 ? cli_cells((int)devices) : cli_id((int)devices);
    } else if(strcmp(cmd, "noise") == 0) {
        long reads = num_words >= 2 ? strtol(words[1], NULL, 0) : 30;
        long devices = num_words >= 3 ? strtol(words[2], NULL, 0) : 8;
        if(reads < 2 || reads > 50 || devices < 1 || devices > BQ796XX_MAX_DEVICES) {
            return "bq noise: 2-50 reads, 1-16 devices";
        }
        return cli_noise((int)reads, (int)devices);
    } else if(strcmp(cmd, "listen") == 0 && num_words == 2) {
        long ms = strtol(words[1], NULL, 0);
        if(ms < 1 || ms > 1000) {
            return "bq listen: 1 to 1000 ms";
        }
        cli_listen((uint32_t)ms);
        return NULL;
    } else if(strcmp(cmd, "bal") == 0) {
        if(num_words >= 2) {
            if(strcmp(words[1], "off") == 0) {
                bq796xx_balancing_enable(&model, false);
            } else if(strcmp(words[1], "on") == 0) {
                bq796xx_balancing_enable(&model, true);
            } else {
                return "bq bal [off|on]";
            }
        }
        bq796xx_print_balancing(&model);
        return NULL;
    } else if(strcmp(cmd, "auto") == 0) {
        if(num_words >= 2) {
            bool on;
            if(strcmp(words[1], "1") == 0 || strcmp(words[1], "on") == 0) {
                on = true;
            } else if(strcmp(words[1], "0") == 0 || strcmp(words[1], "off") == 0) {
                on = false;
            } else {
                return "bq auto: 0|1";
            }
            // Nothing is left balancing on the chips' timers alone
            bq796xx_balancing_halt(&model);
            bq796xx_auto = on;
            // Whatever was done by hand, the cycle starts from a fresh wake
            bq796xx_link_reset();
        }
        info_printf("bq auto: %s, link %s\n", bq796xx_auto ? "on" : "off", bq796xx_link_state_name());
        if(bq796xx_auto && (!bq796xx_cell_filter || !isosnoop_lag)) {
            warning_printf("bq auto: running with%s%s off (bq cfg)\n", bq796xx_cell_filter ? "" : " the cell filter",
                isosnoop_lag ? "" : " the receive lag");
        }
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
        info_printf("bq stat: %lu bytes (%lu with error flag), %lu frames ok, %lu bad, %lu tone pulses, %lu other groups, %lu fault marks, %lu receiver stalls, %lu stale reads\n",
            (unsigned long)s.bytes, (unsigned long)s.byte_errors, (unsigned long)s.frames_ok,
            (unsigned long)s.frames_bad, (unsigned long)s.tone_pulses, (unsigned long)s.bad_groups,
            (unsigned long)s.fault_marks, (unsigned long)s.rx_stalls, (unsigned long)s.stale_reads);
        return NULL;
    }
    return usage;
}
