#pragma once

// What the Tesla PCS sends on its IPC CAN, decoded. No hardware here, so the
// host tests can check it against frames from public logs.
//
// Layouts: 0x264, 0x2C4 and the DC-DC current in 0x224 from the public sketch
// in damienmaguire/Tesla-Model-3-Charger (MIT); 0x204, 0x224's states and
// 0x3A4 from the community Model 3 DBC (onyx-m2-dbc), where the PCS sends the
// same frames on the vehicle bus.

#include <stdbool.h>
#include <stdint.h>

#define PCS_ALERT_PAGES 2   // 0x3A4 pages 0 and 1: alerts 1-89
#define PCS_ALERTS_PER_PAGE 60

typedef struct {
    // 0x264 (AC input)
    float ac_V, ac_A, ac_kW, ac_limit_A;
    uint32_t ac_millis;
    // 0x224 (DC-DC)
    uint8_t dcdc_precharge_status;  // 0 idle, 1 active, 2 faulted
    uint8_t dcdc_12v_support_status;
    uint8_t dcdc_discharge_status;
    uint8_t dcdc_main_state;        // see pcs_dcdc_state_name
    uint8_t dcdc_sub_state;
    bool dcdc_faulted;
    bool dcdc_enable_line;          // the PCS's view of our DCDC line
    float dcdc_A, dcdc_max_A;
    uint32_t dcdc_millis;
    // 0x204 (charger)
    uint8_t chg_main_state;
    uint8_t chg_status;
    uint8_t grid_config;
    bool chg_enable_line;
    float chg_instant_kW;
    uint32_t chg_millis;
    // 0x2C4 page 6
    float hv_V, lv_V;
    uint32_t hv_millis;
    // 0x3A4: active alerts, bit n-1 of page (n-1)/60 is alert n
    uint64_t alerts[PCS_ALERT_PAGES];
    uint32_t alerts_millis;
    // 0x2B4 (DC-DC bus status)
    float bus_lv_V, bus_hv_V, bus_lv_A;
    uint32_t bus_millis;
    // 0x2A4 (temperatures, C): charger phases A-C, DC-DC, ambient
    float temp_C[5];
    uint32_t temp_millis;
    // 0x3C4 (identity, muxed): part and serial number text, the app's git
    // hash, and the ids page
    char part_number[21];
    char serial_number[15];
    uint64_t app_git_hash;
    uint16_t build_config_id, hardware_id, component_id;
    uint32_t info_pages;   // bit n: page n seen
} pcs_state_t;

// True if the frame was one of the decoded ones
bool pcs_decode(pcs_state_t *pcs, uint32_t id, uint32_t dlc, const uint8_t *data, uint32_t now_millis);

const char *pcs_dcdc_state_name(uint8_t state);
