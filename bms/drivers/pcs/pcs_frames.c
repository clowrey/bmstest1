#include "pcs_frames.h"

#include <string.h>

// A little-endian (Intel) signal: `len` bits from bit `start`
static uint32_t bits(const uint8_t *data, unsigned start, unsigned len) {
    uint64_t v = 0;
    for(int i = 7; i >= 0; i--) {
        v = (v << 8) | data[i];
    }
    return (uint32_t)((v >> start) & ((1ull << len) - 1));
}

bool pcs_decode(pcs_state_t *pcs, uint32_t id, uint32_t dlc, const uint8_t *data, uint32_t now_millis) {
    uint8_t b[8] = {0};
    memcpy(b, data, dlc > 8 ? 8 : dlc);

    switch(id) {
    case 0x264:
        if(dlc < 6) {
            return false;
        }
        pcs->ac_V = (float)(((b[1] << 8) | b[0]) & 0x3FFF) * 0.033f;
        // (not yet checked against a meter)
        pcs->ac_A = (float)((((uint32_t)b[2] << 9) | b[1]) >> 7) * 0.1f;
        pcs->ac_kW = (float)b[3] * 0.1f;
        pcs->ac_limit_A = (float)(((b[5] << 8) | b[4]) & 0x3FF) * 0.1f;
        pcs->ac_millis = now_millis;
        return true;

    case 0x224:
        if(dlc < 8) {
            return false;
        }
        pcs->dcdc_precharge_status = (uint8_t)bits(b, 0, 2);
        pcs->dcdc_12v_support_status = (uint8_t)bits(b, 2, 2);
        pcs->dcdc_discharge_status = (uint8_t)bits(b, 4, 2);
        pcs->dcdc_main_state = (uint8_t)bits(b, 6, 4);
        pcs->dcdc_sub_state = (uint8_t)bits(b, 10, 5);
        pcs->dcdc_faulted = bits(b, 15, 1);
        pcs->dcdc_A = (float)bits(b, 16, 12) * 0.1f;
        pcs->dcdc_max_A = (float)bits(b, 29, 12) * 0.1f;
        pcs->dcdc_enable_line = bits(b, 52, 1);
        pcs->dcdc_precharge_retries = (uint8_t)bits(b, 41, 3);
        pcs->dcdc_precharge_restarts = (uint8_t)bits(b, 56, 3);
        pcs->dcdc_precharge_sub_state = (uint8_t)bits(b, 59, 5);
        pcs->dcdc_millis = now_millis;
        return true;

    case 0x204:
        if(dlc < 8) {
            return false;
        }
        pcs->chg_main_state = (uint8_t)bits(b, 0, 4);
        pcs->chg_status = (uint8_t)bits(b, 4, 2);
        pcs->grid_config = (uint8_t)bits(b, 6, 2);
        pcs->chg_instant_kW = (float)bits(b, 16, 8) * 0.1f;
        pcs->chg_enable_line = bits(b, 56, 1);
        pcs->chg_millis = now_millis;
        return true;

    case 0x2C4:
        // A muxed stream; page 6 has the HV bus and the 12 V side
        if(dlc < 4 || (b[0] & 0x1F) != 6) {
            return false;
        }
        pcs->hv_V = (float)(((b[3] << 8) | b[2]) & 0xFFF) * 0.146484f;
        pcs->lv_V = (float)((((uint32_t)b[1] << 9) | b[0]) >> 6) * 0.0390625f;
        pcs->hv_millis = now_millis;
        return true;

    case 0x2B4:
        if(dlc < 5) {
            return false;
        }
        pcs->bus_lv_V = (float)bits(b, 0, 10) * 0.0390625f;
        pcs->bus_hv_V = (float)bits(b, 10, 12) * 0.146484375f;
        pcs->bus_lv_A = (float)bits(b, 24, 12) * 0.1f;
        pcs->bus_millis = now_millis;
        return true;

    case 0x2A4: {
        if(dlc < 8) {
            return false;
        }
        static const uint8_t start[5] = {0, 11, 24, 35, 48};
        for(int i = 0; i < 5; i++) {
            pcs->temp_C[i] = (float)bits(b, start[i], 11) * 0.1f + 40.0f;
        }
        pcs->temp_millis = now_millis;
        return true;
    }

    case 0x3C4: {
        if(dlc < 8) {
            return false;
        }
        unsigned page = b[0];
        // Text pages: 7 characters each (part number 25-27, serial 29-30)
        char *text = NULL;
        size_t at = 0, size = 0;
        if(page >= 25 && page <= 27) {
            text = pcs->part_number;
            at = (page - 25) * 7;
            size = sizeof(pcs->part_number);
        } else if(page >= 29 && page <= 30) {
            text = pcs->serial_number;
            at = (page - 29) * 7;
            size = sizeof(pcs->serial_number);
        }
        if(text) {
            for(int i = 0; i < 7 && at + (size_t)i < size - 1; i++) {
                text[at + (size_t)i] = (b[1 + i] >= 0x20 && b[1 + i] < 0x7F) ? (char)b[1 + i] : ' ';
            }
            text[size - 1] = 0;
        } else if(page == 17) {
            uint64_t v = 0;
            for(int i = 7; i >= 0; i--) {
                v = (v << 8) | b[i];
            }
            pcs->app_git_hash = v >> 10;
        } else if(page == 10) {
            pcs->build_config_id = (uint16_t)bits(b, 16, 16);
            pcs->hardware_id = (uint16_t)bits(b, 32, 16);
            pcs->component_id = (uint16_t)bits(b, 48, 16);
        }
        if(page < 32) {
            pcs->info_pages |= 1u << page;
        }
        return true;
    }

    case 0x3A4: {
        if(dlc < 8) {
            return false;
        }
        unsigned page = bits(b, 0, 4);
        if(page >= PCS_ALERT_PAGES) {
            return false;
        }
        uint64_t v = 0;
        for(int i = 7; i >= 0; i--) {
            v = (v << 8) | b[i];
        }
        pcs->alerts[page] = v >> 4;
        pcs->alerts_millis = now_millis;
        return true;
    }

    default:
        return false;
    }
}

const char *pcs_dcdc_state_name(uint8_t state) {
    static const char *const names[] = {
        "STANDBY", "12V_SUPPORT_ACTIVE", "PRECHARGE_STARTUP", "PRECHARGE_ACTIVE",
        "DIS_HVBUS_ACTIVE", "SHUTDOWN", "FAULTED",
    };
    return state < sizeof(names) / sizeof(names[0]) ? names[state] : "?";
}
