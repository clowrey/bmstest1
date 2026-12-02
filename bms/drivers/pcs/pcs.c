#include "pcs.h"
#include "pcs_frames.h"
#include "pcs_tx.h"

#include "app/state_machines/system.h"
#include "config/allocations.h"
#include "config/pins.h"
#include "sys/logging/logging.h"
#include "sys/time/time.h"

#include "can2040.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"
#include "pico/time.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static struct can2040 pcs_bus;

// --- The IPC CAN ---
//
// 500 kbit/s at logic level, through the PCS's own isolator (powered from our
// 3.3 V on J6 pin 29); no transceiver. The PCS's CAN controller sends on J6
// pin 6 and listens on pin 5, and it must hear the whole bus there, its own
// bits included. On the board pin 5 is driven by core 1 as pin 6 AND our TX
// (see pcs_merge.c), and can2040 listens to pin 5 too.

static const uint32_t pcs_bitrate = 500000;

// Frames from the interrupt to the main loop
#define RX_QUEUE 32
static struct can2040_msg rx_queue[RX_QUEUE];
static volatile uint32_t rx_head, rx_tail, rx_dropped;

static void pcs_can_cb(struct can2040 *cd, uint32_t notify, struct can2040_msg *msg) {
    (void)cd;
    if(notify != CAN2040_NOTIFY_RX) {
        return;
    }
    uint32_t next = (rx_head + 1) % RX_QUEUE;
    if(next == rx_tail) {
        rx_dropped++;
        return;
    }
    rx_queue[rx_head] = *msg;
    rx_head = next;
}

static void pcs_can_irq(void) {
    can2040_pio_irq_handler(&pcs_bus);
}

// --- The enable lines ---
//
// PCS Enable wakes it; DCDC and Charge enable those stages in hardware (they
// run only when also told to over the CAN). All off at boot and whenever the
// BMS is in fault. Active high, 3.3 V.

static struct {
    bool enable, dcdc, charge;
} lines;

static void put_lines(void) {
    gpio_put(PIN_PCS_ENABLE, lines.enable);
    gpio_put(PIN_PCS_DCDC, lines.dcdc);
    gpio_put(PIN_PCS_CHARGE, lines.charge);
}

// --- What we send ---
//
// In place of the HV controller: its control frame and the frames the
// PCS expects alongside, every 10 ms from a timer (pcs_tx.c). The mode says
// what it is asked for; the enable lines follow it (DC-DC hardware enable on
// the CAN and the DCDC line agree, or the PCS flags a mismatch).
//
// Precharge: the PCS raises the HV bus from the 12 V side to the target (the
// pack voltage). It is watched here: done once the PCS reports its precharge
// active and the bus at 95 % of the target, given up (back to standby) on a
// precharge fault or after PRECHARGE_TIMEOUT_MS. Closing the contactors after
// it is up to whoever asked for it.

#define PRECHARGE_TIMEOUT_MS 15000
#define PRECHARGE_DONE_FRACTION 0.95f

static volatile pcs_mode_t mode = PCS_MODE_OFF;
static volatile float target_V, measured_V;
static volatile uint32_t tx_slot, tx_frames, tx_full;
static struct repeating_timer tx_timer;
static bool tx_timer_on;
static millis_t mode_millis;
static bool precharge_done;
static millis_t clear_until;  // asking the PCS to clear its faults until then

static bool tx_tick(struct repeating_timer *t) {
    (void)t;
    pcs_frame_t frames[PCS_TX_MAX_PER_SLOT];
    int n = pcs_tx_slot(tx_slot++, mode, target_V, measured_V, frames);
    for(int i = 0; i < n; i++) {
        struct can2040_msg m = {0};
        m.id = frames[i].id;
        m.dlc = frames[i].len;
        memcpy(m.data, frames[i].data, frames[i].len);
        if(can2040_transmit(&pcs_bus, &m) < 0) {
            tx_full++;
        } else {
            tx_frames++;
        }
    }
    return true;
}

static void stop_tx(void) {
    if(tx_timer_on) {
        cancel_repeating_timer(&tx_timer);
        tx_timer_on = false;
    }
}

static const char *mode_name(pcs_mode_t m) {
    static const char *const names[] = {"off", "standby", "precharge", "support"};
    return (unsigned)m < sizeof(names) / sizeof(names[0]) ? names[m] : "?";
}

// --- What the PCS sends ---

#define MAX_IDS 48
static struct {
    uint32_t id;
    uint8_t len;
    uint8_t data[8];
    uint32_t count;
    millis_t last_millis;
} seen[MAX_IDS];
static int num_seen;
static uint32_t ids_overflow;

static pcs_state_t pcs;

static bool log_frames;
static uint32_t frames_total;

static void note(const struct can2040_msg *m) {
    frames_total++;
    int i;
    for(i = 0; i < num_seen && seen[i].id != m->id; i++) {
    }
    if(i == num_seen) {
        if(num_seen == MAX_IDS) {
            ids_overflow++;
            return;
        }
        num_seen++;
        seen[i].id = m->id;
        seen[i].count = 0;
    }
    seen[i].len = (uint8_t)(m->dlc > 8 ? 8 : m->dlc);
    memcpy(seen[i].data, m->data, seen[i].len);
    seen[i].count++;
    seen[i].last_millis = millis();
}

static void start_can(void);
static void release_pins(void);
static bool can_running;

static void set_mode(pcs_mode_t m, float target) {
    target_V = target;
    mode = m;
    mode_millis = millis();
    precharge_done = false;
    bool dcdc = m == PCS_MODE_PRECHARGE || m == PCS_MODE_SUPPORT;
    lines.enable = m != PCS_MODE_OFF;
    lines.dcdc = dcdc;
    lines.charge = false;
    put_lines();
    if(m == PCS_MODE_OFF) {
        stop_tx();
    } else if(!tx_timer_on) {
        tx_slot = 0;
        tx_timer_on = add_repeating_timer_ms(-10, tx_tick, NULL, &tx_timer);
    }
    info_printf("PCS: mode %s%s\n", mode_name(m), m == PCS_MODE_PRECHARGE ? " (raising the HV bus)" : "");
}

void pcs_init(void) {
    gpio_init(PIN_PCS_ENABLE);
    gpio_init(PIN_PCS_DCDC);
    gpio_init(PIN_PCS_CHARGE);
    put_lines();
    gpio_set_dir(PIN_PCS_ENABLE, GPIO_OUT);
    gpio_set_dir(PIN_PCS_DCDC, GPIO_OUT);
    gpio_set_dir(PIN_PCS_CHARGE, GPIO_OUT);

    irq_set_exclusive_handler(PCS_CAN_PIO_IRQ0, pcs_can_irq);
    irq_set_priority(PCS_CAN_PIO_IRQ0, 1);
    irq_set_enabled(PCS_CAN_PIO_IRQ0, true);
    // The CAN stays off (both pins plain inputs, nothing driven) until `pcs can
    // on`: experimental, and the PCS isn't on every pack
    release_pins();
    info_printf("PCS: IPC CAN off (pcs can on), enable lines off\n");
}

void pcs_tick(bms_model_t *model) {
    if(model->system_sm.state == SYSTEM_STATE_FAULT && (mode != PCS_MODE_OFF || lines.enable || lines.dcdc || lines.charge)) {
        set_mode(PCS_MODE_OFF, 0.0f);
        info_printf("PCS: off (BMS fault)\n");
    }
    // The PCS's own HV reading, echoed back to it
    measured_V = millis_recent_enough(pcs.bus_millis, 500) ? pcs.bus_hv_V : 0.0f;
    if(clear_until && (int32_t)(millis() - clear_until) >= 0) {
        clear_until = 0;
        pcs_tx_set_clear_faults(false);
    }
    if(mode == PCS_MODE_PRECHARGE) {
        millis_t took = millis() - mode_millis;
        if(pcs.dcdc_precharge_status == 2 && millis_recent_enough(pcs.dcdc_millis, 500)) {
            error_printf("PCS: precharge faulted after %lu ms (bus %.1f V of %.1f V), back to standby\n",
                (unsigned long)took, (double)measured_V, (double)target_V);
            set_mode(PCS_MODE_STANDBY, target_V);
        } else if(!precharge_done && pcs.dcdc_main_state == 3 && measured_V >= PRECHARGE_DONE_FRACTION * target_V) {
            precharge_done = true;
            info_printf("PCS: precharge done in %lu ms: bus %.1f V of %.1f V\n", (unsigned long)took,
                (double)measured_V, (double)target_V);
        } else if(!precharge_done && took > PRECHARGE_TIMEOUT_MS) {
            error_printf("PCS: precharge timed out (bus %.1f V of %.1f V, DC-DC %s), back to standby\n",
                (double)measured_V, (double)target_V, pcs_dcdc_state_name(pcs.dcdc_main_state));
            set_mode(PCS_MODE_STANDBY, target_V);
        }
    }
    // At most a queue's worth per tick
    for(int n = 0; n < RX_QUEUE && rx_tail != rx_head; n++) {
        struct can2040_msg m = rx_queue[rx_tail];
        rx_tail = (rx_tail + 1) % RX_QUEUE;
        note(&m);
        pcs_decode(&pcs, m.id & 0x1FFFFFFF, m.dlc, m.data, millis());
        if(log_frames) {
            char hex[3 * 8 + 1];
            size_t pos = 0;
            hex[0] = 0;
            for(uint32_t k = 0; k < m.dlc && k < 8; k++) {
                pos += (size_t)snprintf(&hex[pos], sizeof(hex) - pos, " %02X", m.data[k]);
            }
            info_printf("pcs rx %03lX [%lu]%s\n", (unsigned long)(m.id & 0x1FFFFFFF), (unsigned long)m.dlc, hex);
        }
    }
}

// The IPC lines themselves, for when no frame arrives: the RX level now and how
// often it changes in 20 ms (busy at 500 kbit/s: hundreds), and the TX level
static void print_lines(void) {
    uint32_t edges = 0, high = 0, samples = 0;
    bool last = gpio_get(PIN_PCS_IPC_FROM_PCS);
    absolute_time_t end = make_timeout_time_ms(20);
    while(!time_reached(end)) {
        bool now = gpio_get(PIN_PCS_IPC_FROM_PCS);
        edges += now != last;
        high += now;
        samples++;
        last = now;
    }
    info_printf("pcs lines: RX (GPIO%d) %s, %lu changes in 20 ms, high %lu%% of %lu samples; TX (GPIO%d) %d\n",
        PIN_PCS_IPC_FROM_PCS, last ? "high" : "low", (unsigned long)edges,
        (unsigned long)(samples ? 100u * high / samples : 0), (unsigned long)samples,
        PIN_PCS_IPC_TO_PCS, gpio_get(PIN_PCS_IPC_TO_PCS));
}

// A poor man's scope on the RX line: from the next edge, the lengths of the
// next RUNS high and low runs, in ns (interrupts off while it samples, at most
// about 150 ms). The shortest runs give the bit time.
#define RUNS 96
static void scope_line(void) {
    static uint32_t len[RUNS];
    static uint8_t level[RUNS];
    bool last = gpio_get(PIN_PCS_IPC_FROM_PCS);
    absolute_time_t give_up = make_timeout_time_ms(50);
    while(gpio_get(PIN_PCS_IPC_FROM_PCS) == last) {
        if(time_reached(give_up)) {
            info_printf("pcs scope: no edge in 50 ms\n");
            return;
        }
    }
    uint32_t irq = save_and_disable_interrupts();
    last = gpio_get(PIN_PCS_IPC_FROM_PCS);
    int n = 0;
    uint32_t count = 0, total = 0;
    uint32_t t0 = time_us_32();
    while(n < RUNS && total < 1000000) {
        bool now = gpio_get(PIN_PCS_IPC_FROM_PCS);
        count++;
        total++;
        if(now != last) {
            len[n] = count;
            level[n] = last;
            n++;
            count = 0;
            last = now;
        }
    }
    uint32_t t1 = time_us_32();
    restore_interrupts(irq);
    float ns_per_sample = total ? (float)(t1 - t0) * 1000.0f / (float)total : 0.0f;
    uint32_t shortest = UINT32_MAX;
    for(int i = 0; i < n; i++) {
        shortest = len[i] < shortest ? len[i] : shortest;
    }
    info_printf("pcs scope: %d runs, %.1f ns a sample, shortest %.0f ns\n", n, (double)ns_per_sample,
        (double)((float)shortest * ns_per_sample));
    for(int i = 0; i < n; i += 12) {
        char text[12 * 9 + 1];
        size_t pos = 0;
        text[0] = 0;
        for(int k = i; k < n && k < i + 12; k++) {
            pos += (size_t)snprintf(&text[pos], sizeof(text) - pos, " %c%.0f", level[k] ? 'H' : 'L',
                (double)((float)len[k] * ns_per_sample));
        }
        info_printf("pcs scope:%s\n", text);
    }
}

// Both IPC pins as inputs, nothing driven, no pulls
static void release_pins(void) {
    const uint pins[2] = {PIN_PCS_IPC_FROM_PCS, PIN_PCS_IPC_TO_PCS};
    for(int i = 0; i < 2; i++) {
        gpio_init(pins[i]);
        gpio_set_dir(pins[i], GPIO_IN);
        gpio_disable_pulls(pins[i]);
    }
}

static void stop_can(void) {
    if(mode != PCS_MODE_OFF) {
        set_mode(PCS_MODE_OFF, 0.0f);
    }
    if(can_running) {
        pcs_merge_on = false;
        can2040_stop(&pcs_bus);
        can_running = false;
        sleep_us(10);
    }
    release_pins();
}

// The PCS's CAN controller must see its own bits on its RX (pin 5), or it goes
// bus-off (see `pcs scope`). This copies pin 6 (its TX) onto pin 5 for `ms`,
// from the CPU with interrupts off, and records pin 6's runs meanwhile: the
// PCS then completes its frames (unacknowledged, so it repeats them), and the
// runs can be decoded. CAN must be off.
#define MIRROR_RUNS 600
static void mirror_line(uint32_t ms) {
    static uint16_t len[MIRROR_RUNS];
    static uint8_t level[MIRROR_RUNS];
    gpio_init(PIN_PCS_IPC_TO_PCS);
    gpio_put(PIN_PCS_IPC_TO_PCS, true);
    gpio_set_dir(PIN_PCS_IPC_TO_PCS, GPIO_OUT);
    uint32_t irq = save_and_disable_interrupts();
    bool last = gpio_get(PIN_PCS_IPC_FROM_PCS);
    uint32_t count = 0, total = 0;
    int n = 0;
    uint32_t t0 = time_us_32(), limit_us = ms * 1000u;
    while(time_us_32() - t0 < limit_us) {
        bool now = gpio_get(PIN_PCS_IPC_FROM_PCS);
        gpio_put(PIN_PCS_IPC_TO_PCS, now);
        count++;
        total++;
        if(now != last) {
            if(n < MIRROR_RUNS) {
                len[n] = (uint16_t)(count > 65535 ? 65535 : count);
                level[n] = last;
                n++;
            }
            count = 0;
            last = now;
        }
    }
    uint32_t t1 = time_us_32();
    restore_interrupts(irq);
    release_pins();
    float ns_per_sample = total ? (float)(t1 - t0) * 1000.0f / (float)total : 0.0f;
    info_printf("pcs mirror: %lu ms, %d runs, %.1f ns a sample (runs in ns, H/L as on its TX)\n",
        (unsigned long)ms, n, (double)ns_per_sample);
    for(int i = 0; i < n; i += 16) {
        char text[16 * 9 + 1];
        size_t pos = 0;
        text[0] = 0;
        for(int k = i; k < n && k < i + 16; k++) {
            pos += (size_t)snprintf(&text[pos], sizeof(text) - pos, " %c%.0f", level[k] ? 'H' : 'L',
                (double)((float)len[k] * ns_per_sample));
        }
        info_printf("pcs mirror:%s\n", text);
    }
}

static void start_can(void) {
    can_running = true;
    can2040_setup(&pcs_bus, PCS_CAN_PIO_NUM);
    can2040_callback_config(&pcs_bus, pcs_can_cb);
    // can2040 transmits on the internal pin and listens to pin 5, the bus as
    // core 1 makes it (pin 6 AND our TX); pin 5 goes back to SIO for core 1
    // (the PIO still reads it)
    can2040_start(&pcs_bus, SYS_CLK_HZ, pcs_bitrate, PIN_PCS_IPC_TO_PCS, PIN_PCS_CAN_TX_INTERNAL);
    gpio_set_input_enabled(PIN_PCS_CAN_TX_INTERNAL, true);
    gpio_init(PIN_PCS_IPC_TO_PCS);
    gpio_put(PIN_PCS_IPC_TO_PCS, true);
    pcs_merge_on = true;
}

// Both IPC pins as plain inputs (nothing driven, a weak pull-down so an
// undriven pin reads low), each watched for 200 ms, then the CAN restarted:
// which line carries the PCS's frames, without risking two outputs fighting
static void probe_lines(void) {
    bool was_running = can_running;
    stop_can();
    const uint pins[2] = {PIN_PCS_IPC_FROM_PCS, PIN_PCS_IPC_TO_PCS};
    for(int i = 0; i < 2; i++) {
        gpio_init(pins[i]);
        gpio_set_dir(pins[i], GPIO_IN);
        gpio_pull_down(pins[i]);
    }
    sleep_us(100);
    for(int i = 0; i < 2; i++) {
        uint32_t edges = 0, high = 0, samples = 0;
        bool last = gpio_get(pins[i]);
        absolute_time_t end = make_timeout_time_ms(200);
        while(!time_reached(end)) {
            bool now = gpio_get(pins[i]);
            edges += now != last;
            high += now;
            samples++;
            last = now;
        }
        info_printf("pcs probe: GPIO%u (J6 pin %d) undriven: %lu changes in 200 ms, high %lu%%\n", pins[i],
            pins[i] == 34 ? 6 : 5, (unsigned long)edges,
            (unsigned long)(samples ? 100u * high / samples : 0));
    }
    release_pins();
    if(was_running) {
        start_can();
    }
}

static void print_status(void) {
    print_lines();
    struct can2040_stats st = {0};
    if(can_running) {
        can2040_get_statistics(&pcs_bus, &st);
    }
    info_printf("pcs: IPC CAN %s\n", can_running ? "on" : "off (pins released)");
    info_printf("pcs: mode %s for %lu ms, target %.1f V, echoing %.1f V; sent %lu frames, %lu refused (queue full)%s\n",
        mode_name(mode), (unsigned long)(millis() - mode_millis), (double)target_V, (double)measured_V,
        (unsigned long)tx_frames, (unsigned long)tx_full, precharge_done ? ", precharge done" : "");
    millis_t now = millis();
    info_printf("pcs: enable %d, dcdc %d, charge %d; %lu frames, %d ids, %lu dropped, can rx %lu tx %lu parse errors %lu\n",
        lines.enable, lines.dcdc, lines.charge, (unsigned long)frames_total, num_seen,
        (unsigned long)rx_dropped, (unsigned long)st.rx_total, (unsigned long)st.tx_total,
        (unsigned long)st.parse_error);
    if(pcs.dcdc_millis) {
        info_printf("pcs: DC-DC %s (sub %u), precharge %u (sub %u, %u retries, %u restarts), 12 V support %u, "
            "discharge %u%s, %.1f A (max %.1f), its enable line %d (%lu ms ago)\n",
            pcs_dcdc_state_name(pcs.dcdc_main_state), pcs.dcdc_sub_state, pcs.dcdc_precharge_status,
            pcs.dcdc_precharge_sub_state, pcs.dcdc_precharge_retries, pcs.dcdc_precharge_restarts,
            pcs.dcdc_12v_support_status, pcs.dcdc_discharge_status,
            pcs.dcdc_faulted ? ", FAULTED" : "", (double)pcs.dcdc_A, (double)pcs.dcdc_max_A, pcs.dcdc_enable_line,
            (unsigned long)(now - pcs.dcdc_millis));
    }
    if(pcs.hv_millis) {
        info_printf("pcs: HV bus %.1f V, 12 V side %.2f V (%lu ms ago)\n", (double)pcs.hv_V, (double)pcs.lv_V,
            (unsigned long)(now - pcs.hv_millis));
    }
    if(pcs.chg_millis) {
        info_printf("pcs: charger state %u, status %u, grid config %u, %.1f kW, its enable line %d (%lu ms ago)\n",
            pcs.chg_main_state, pcs.chg_status, pcs.grid_config, (double)pcs.chg_instant_kW, pcs.chg_enable_line,
            (unsigned long)(now - pcs.chg_millis));
    }
    if(pcs.ac_millis) {
        info_printf("pcs: AC %.1f V %.1f A %.1f kW, limit %.1f A (%lu ms ago)\n", (double)pcs.ac_V,
            (double)pcs.ac_A, (double)pcs.ac_kW, (double)pcs.ac_limit_A, (unsigned long)(now - pcs.ac_millis));
    }
    if(pcs.bus_millis) {
        info_printf("pcs: DC-DC bus: 12 V side %.2f V, %.1f A; HV side %.1f V (%lu ms ago)\n", (double)pcs.bus_lv_V,
            (double)pcs.bus_lv_A, (double)pcs.bus_hv_V, (unsigned long)(now - pcs.bus_millis));
    }
    if(pcs.temp_millis) {
        info_printf("pcs: temperatures: charger %.1f %.1f %.1f C, DC-DC %.1f C, ambient %.1f C\n",
            (double)pcs.temp_C[0], (double)pcs.temp_C[1], (double)pcs.temp_C[2], (double)pcs.temp_C[3],
            (double)pcs.temp_C[4]);
    }
    if(pcs.info_pages) {
        info_printf("pcs: part number '%s', serial '%s', app git %014llx, build config %u, hardware %u, "
            "component %u (info pages 0x%08lx)\n", pcs.part_number, pcs.serial_number,
            (unsigned long long)pcs.app_git_hash, pcs.build_config_id, pcs.hardware_id, pcs.component_id,
            (unsigned long)pcs.info_pages);
    }
    if(pcs.alerts_millis) {
        // Alerts a001-a089
        char text[160];
        size_t pos = 0;
        text[0] = 0;
        for(int page = 0; page < PCS_ALERT_PAGES; page++) {
            for(int i = 0; i < PCS_ALERTS_PER_PAGE && pos < sizeof(text) - 6; i++) {
                if(pcs.alerts[page] & (1ull << i)) {
                    pos += (size_t)snprintf(&text[pos], sizeof(text) - pos, " a%03d", page * PCS_ALERTS_PER_PAGE + i + 1);
                }
            }
        }
        info_printf("pcs: alerts:%s (%lu ms ago)\n", pos ? text : " none", (unsigned long)(now - pcs.alerts_millis));
    }
}

static void print_frames(void) {
    millis_t now = millis();
    for(int i = 0; i < num_seen; i++) {
        char hex[3 * 8 + 1];
        size_t pos = 0;
        hex[0] = 0;
        for(int k = 0; k < seen[i].len; k++) {
            pos += (size_t)snprintf(&hex[pos], sizeof(hex) - pos, " %02X", seen[i].data[k]);
        }
        info_printf("pcs id %03lX: %lu frames, last %lu ms ago:%s\n", (unsigned long)(seen[i].id & 0x1FFFFFFF),
            (unsigned long)seen[i].count, (unsigned long)(now - seen[i].last_millis), hex);
    }
    if(ids_overflow) {
        info_printf("pcs: %lu frames of ids past the first %d not kept\n", (unsigned long)ids_overflow, MAX_IDS);
    }
}

const char *pcs_cli(char *args) {
    static const char usage[] =
        "pcs [status] | mode off|standby|precharge [target V]|support | clear (its faults) | frames (every id seen, last data) | probe (watch both IPC lines undriven) | scope (run lengths on RX) | can on|off | log on|off (print each frame) | "
        "en|dcdc|chg 0|1 (drive the enable lines; dcdc and chg need en)";
    char *words[4];
    int num_words = 0;
    for(char *word = strtok(args, " "); word && num_words < 4; word = strtok(NULL, " ")) {
        words[num_words++] = word;
    }
    if(num_words == 0 || strcmp(words[0], "status") == 0) {
        print_status();
        return NULL;
    }
    if(strcmp(words[0], "frames") == 0) {
        print_frames();
        return NULL;
    }
    if(strcmp(words[0], "probe") == 0) {
        probe_lines();
        return NULL;
    }
    if(strcmp(words[0], "scope") == 0) {
        scope_line();
        return NULL;
    }
    if(strcmp(words[0], "clear") == 0) {
        if(mode == PCS_MODE_OFF) {
            return "pcs: only while sending (pcs mode standby)";
        }
        pcs_tx_set_clear_faults(true);
        clear_until = millis() + 1000;
        if(clear_until == 0) {
            clear_until = 1;
        }
        info_printf("pcs: asking the PCS to clear its faults for 1 s\n");
        return NULL;
    }
    if(strcmp(words[0], "mode") == 0 && num_words >= 2) {
        pcs_mode_t m;
        if(strcmp(words[1], "off") == 0) {
            m = PCS_MODE_OFF;
        } else if(strcmp(words[1], "standby") == 0) {
            m = PCS_MODE_STANDBY;
        } else if(strcmp(words[1], "precharge") == 0) {
            m = PCS_MODE_PRECHARGE;
        } else if(strcmp(words[1], "support") == 0) {
            m = PCS_MODE_SUPPORT;
        } else {
            return "pcs mode off|standby|precharge [target V]|support";
        }
        if(m != PCS_MODE_OFF && !can_running) {
            return "pcs: `pcs can on` first";
        }
        if(m != PCS_MODE_OFF && model.system_sm.state == SYSTEM_STATE_FAULT) {
            return "pcs: not while the BMS is in fault";
        }
        // The target: given, or the pack's voltage
        float target = target_V;
        if(num_words >= 3) {
            char *end;
            target = strtof(words[2], &end);
            if(end == words[2] || *end != 0) {
                return "pcs mode precharge [target V]: the target must be a number";
            }
        } else if(millis_recent_enough(model.high_voltages.battery_millis, BATTERY_VOLTAGE_STALE_THRESHOLD_MS)) {
            target = model.high_voltages.battery;
        }
        if(m == PCS_MODE_PRECHARGE && (target < 50.0f || target > 450.0f)) {
            return "pcs: precharge target out of 50-450 V (no fresh pack voltage? give one)";
        }
        set_mode(m, target);
        print_status();
        return NULL;
    }
    if(strcmp(words[0], "mirror") == 0) {
        if(can_running) {
            return "pcs: `pcs can off` first";
        }
        long ms = num_words >= 2 ? strtol(words[1], NULL, 10) : 20;
        if(ms < 1 || ms > 100) {
            return "pcs mirror [ms 1-100]: copy its TX to its RX meanwhile, and record its TX";
        }
        mirror_line((uint32_t)ms);
        return NULL;
    }
    if(num_words != 2) {
        return usage;
    }
    bool on;
    if(strcmp(words[1], "1") == 0 || strcmp(words[1], "on") == 0) {
        on = true;
    } else if(strcmp(words[1], "0") == 0 || strcmp(words[1], "off") == 0) {
        on = false;
    } else {
        return usage;
    }
    if(strcmp(words[0], "can") == 0) {
        if(on && !can_running) {
            start_can();
        } else if(!on) {
            stop_can();
        }
    } else if(strcmp(words[0], "log") == 0) {
        log_frames = on;
    } else if(strcmp(words[0], "en") == 0) {
        lines.enable = on;
        if(!on) {
            lines.dcdc = lines.charge = false;
        }
    } else if(strcmp(words[0], "dcdc") == 0 || strcmp(words[0], "chg") == 0) {
        if(on && !lines.enable) {
            return "pcs: `pcs en 1` first";
        }
        if(on && model.system_sm.state == SYSTEM_STATE_FAULT) {
            return "pcs: not while the BMS is in fault";
        }
        if(words[0][0] == 'd') {
            lines.dcdc = on;
        } else {
            lines.charge = on;
        }
    } else {
        return usage;
    }
    put_lines();
    print_status();
    return NULL;
}
