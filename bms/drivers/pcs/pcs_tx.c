#include "pcs_tx.h"

#include <string.h>

static void set_bits(uint8_t *data, unsigned start, unsigned len, uint32_t value) {
    for(unsigned i = 0; i < len; i++) {
        unsigned bit = start + i;
        if(value & (1u << i)) {
            data[bit / 8] |= (uint8_t)(1u << (bit % 8));
        } else {
            data[bit / 8] &= (uint8_t)~(1u << (bit % 8));
        }
    }
}

static void put(pcs_frame_t *f, uint16_t id, const uint8_t *data, uint8_t len) {
    f->id = id;
    f->len = len;
    memset(f->data, 0, sizeof(f->data));
    memcpy(f->data, data, len);
}

// 0x22A, HV controller to PCS: the target voltage (0.1 V, signed, bits 0-15),
// the request (bits 16-17), charger hardware enabled (18), DC-DC hardware
// enabled (19), and the HV bus voltage as the PCS measures it, echoed (1 V,
// signed, bits 20-30).
void pcs_tx_control(pcs_mode_t mode, float target_V, float measured_V, pcs_frame_t *f) {
    uint8_t d[4] = {0};
    int32_t target = (int32_t)(target_V * 10.0f + 0.5f);
    if(target < 0) {
        target = 0;
    } else if(target > 32767) {
        target = 32767;
    }
    int32_t measured = (int32_t)(measured_V + 0.5f);
    if(measured < 0) {
        measured = 0;
    } else if(measured > 1023) {
        measured = 1023;
    }
    uint32_t request = mode == PCS_MODE_PRECHARGE ? PCS_REQUEST_PRECHARGE
                     : mode == PCS_MODE_SUPPORT ? PCS_REQUEST_SUPPORT : PCS_REQUEST_SHUTDOWN;
    bool dcdc = mode == PCS_MODE_PRECHARGE || mode == PCS_MODE_SUPPORT;
    set_bits(d, 0, 16, (uint32_t)target);
    set_bits(d, 16, 2, request);
    set_bits(d, 18, 1, 0);
    set_bits(d, 19, 1, dcdc);
    set_bits(d, 20, 11, (uint32_t)measured);
    put(f, 0x22A, d, 4);
}

// 0x20A, the contactors as the PCS is told they are: pack negative (bits 0-2)
// and positive (3-5), their set (8-11), closing allowed (35), DC link allowed
// to energize (36). The fast charge contactors stay open and the HVIL OK.
void pcs_tx_contactors(pcs_mode_t mode, pcs_frame_t *f) {
    uint8_t d[6] = {0xC9, 0x11, 0x09, 0x82, 0x00, 0x01};
    uint32_t neg = 1, pos = 1, set = 1, allowed = 0;  // open
    if(mode == PCS_MODE_PRECHARGE) {
        neg = 4;  // pulled in
        pos = 2;  // precharge
        set = 2;  // closing
        allowed = 1;
    } else if(mode == PCS_MODE_SUPPORT) {
        neg = 6;  // economized
        pos = 6;
        set = 5;  // closed
        allowed = 1;
    }
    set_bits(d, 0, 3, neg);
    set_bits(d, 3, 3, pos);
    set_bits(d, 8, 4, set);
    set_bits(d, 35, 1, allowed);
    set_bits(d, 36, 1, allowed);
    put(f, 0x20A, d, 6);
}

// 0x212, the BMS's state: contactors (bits 8-10), HV state (16-18), charge
// request (29), BMS state (32-35) and the state it asks for (56-59). PCS PWM
// enabled (bit 7) and update allowed stay set.
void pcs_tx_bms_status(pcs_mode_t mode, pcs_frame_t *f) {
    uint8_t d[8] = {0xB9, 0x1C, 0x94, 0xAD, 0xC3, 0x15, 0x06, 0x63};
    uint32_t contactors = 1, hv = 0, state = 0, charge_request = 0;  // open, down, standby
    if(mode == PCS_MODE_PRECHARGE) {
        contactors = 3;  // closing
        hv = 1;          // coming up
        state = 3;       // charge
        charge_request = 1;
    } else if(mode == PCS_MODE_SUPPORT) {
        contactors = 4;  // closed
        hv = 6;          // up
        state = 2;       // support
    }
    set_bits(d, 8, 3, contactors);
    set_bits(d, 16, 3, hv);
    set_bits(d, 29, 1, charge_request);
    set_bits(d, 32, 4, state);
    set_bits(d, 56, 4, state);
    put(f, 0x212, d, 8);
}

// 0x545, the vehicle front controller's heartbeat: two pages in turn, a
// counter in the high nibble of byte 6, and byte 7 the sum of bytes 0-6 plus
// both bytes of the id
void pcs_tx_vcfront(uint32_t count, pcs_frame_t *f) {
    static const uint8_t page_a[6] = {0x03, 0x19, 0x64, 0x32, 0x19, 0x00};
    static const uint8_t page_b[6] = {0x14, 0x00, 0x3F, 0x70, 0x9F, 0x01};
    uint8_t d[8];
    bool b = count & 1u;
    memcpy(d, b ? page_b : page_a, 6);
    d[6] = (uint8_t)(((count + 3u) & 0xFu) << 4 | (b ? 0x0Au : 0x00u));
    uint32_t sum = 0x45u + 0x05u;
    for(int i = 0; i < 7; i++) {
        sum += d[i];
    }
    d[7] = (uint8_t)sum;
    put(f, 0x545, d, 8);
}

static volatile bool clear_faults;

void pcs_tx_set_clear_faults(bool clear) {
    clear_faults = clear;
}

// 0x2B2, the BMS's charger request: AC charge power (1 W, bits 0-15), clear
// faults (bit 16), AC charge enable (bit 17). No charging here.
void pcs_tx_charger_request(pcs_frame_t *f) {
    uint8_t d[5] = {0x00, 0x00, 0x00, 0x05, 0x78};
    set_bits(d, 16, 1, clear_faults);
    put(f, 0x2B2, d, 5);
}

int pcs_tx_slot(uint32_t slot, pcs_mode_t mode, float target_V, float measured_V,
                pcs_frame_t out[PCS_TX_MAX_PER_SLOT]) {
    if(mode == PCS_MODE_OFF) {
        return 0;
    }
    // Fixed frames the PCS expects from the rest of the car
    static const uint8_t bms_log_a[8] = {0xE3, 0x5D, 0xFB, 0xFF, 0x0C, 0x66, 0xBB, 0x06};
    static const uint8_t bms_log_b[8] = {0xE5, 0x0D, 0xEB, 0xFF, 0x0C, 0x66, 0xBB, 0x11};
    static const uint8_t vehicle_status[8] = {0x09, 0x62, 0x78, 0x9D, 0x08, 0x2C, 0x12, 0x5A};
    static const uint8_t evse_status[8] = {0x2D, 0x7E, 0x00, 0x20, 0x80, 0x00, 0x60, 0x10};
    static const uint8_t charge_status[4] = {0x0A, 0x40, 0xFF, 0x0F};
    static const uint8_t contactor_request[8] = {0x0A, 0x02, 0xD5, 0x09, 0xCB, 0x04, 0x00, 0x00};
    static const uint8_t frame_25d[8] = {0xD9, 0x8C, 0x01, 0xB5, 0x4A, 0xC1, 0x0A, 0xE0};
    static const uint8_t sensors[8] = {0x2C, 0xB6, 0xA8, 0x7F, 0x02, 0x7F, 0x00, 0x00};
    static const uint8_t charge_request[4] = {0x04, 0x30, 0x29, 0x07};

    int n = 0;
    pcs_tx_control(mode, target_V, measured_V, &out[n++]);
    put(&out[n++], 0x3B2, (slot & 1u) ? bms_log_b : bms_log_a, 8);
    switch(slot % 10) {
    case 0: pcs_tx_contactors(mode, &out[n++]); break;
    case 1: pcs_tx_bms_status(mode, &out[n++]); break;
    case 2: put(&out[n++], 0x3A1, vehicle_status, 8); break;
    case 3: put(&out[n++], 0x21D, evse_status, 8); break;
    case 4: put(&out[n++], 0x23D, charge_status, 4); break;
    case 5: put(&out[n++], 0x232, contactor_request, 8); break;
    case 6: put(&out[n++], 0x25D, frame_25d, 8); break;
    case 7: put(&out[n++], 0x321, sensors, 8); break;
    case 8: put(&out[n++], 0x333, charge_request, 4); break;
    case 9: pcs_tx_charger_request(&out[n++]); break;
    default: break;
    }
    if(slot % 5 == 0) {
        pcs_tx_vcfront(slot / 5, &out[n++]);
    }
    return n;
}
