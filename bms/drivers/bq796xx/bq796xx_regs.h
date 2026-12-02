#pragma once

// BQ79616 family registers used by the driver (datasheet SLUSE81, register map).
// ADC results are 16-bit two's complement, high byte first, and read 0x8000
// until a conversion has run.

// Kept in OTP, writable at run time (reloaded from OTP by a reset or a WAKE)
#define BQ796XX_REG_DEV_CONF            0x0002 // reset 0x54: NO_ADJ_CB, FCOMM_EN, NFAULT_EN
#define BQ796XX_REG_ACTIVE_CELL         0x0003 // number of cells - 6
#define BQ796XX_REG_ADC_CONF1           0x0007
#define BQ796XX_REG_ADC_CONF2           0x0008
#define BQ796XX_REG_GPIO_CONF1          0x000E // GPIO1 in bits 2:0, GPIO2 in bits 5:3; then CONF2-4
#define BQ796XX_REG_FAULT_MSK1          0x0016
#define BQ796XX_REG_FAULT_MSK2          0x0017
#define BQ796XX_REG_COMM_TIMEOUT_CONF   0x0019 // reset 0: no timeouts
// The expected CRC of the customer OTP space (the registers above, GPIO_CONF
// among them); CUST_CRC_LO follows. A write to a covered register must be
// followed by a new value here, or FAULT_OTP[CUST_CRC] stays set (SLUSF21A
// 6.3.6.4.4.1).
#define BQ796XX_REG_CUST_CRC_HI         0x0036

#define BQ796XX_REG_DIR0_ADDR           0x0306
#define BQ796XX_REG_DIR1_ADDR           0x0307
#define BQ796XX_REG_COMM_CTRL           0x0308
#define BQ796XX_REG_CONTROL1            0x0309
#define BQ796XX_REG_CONTROL2            0x030A
#define BQ796XX_REG_ADC_CTRL1           0x030D
#define BQ796XX_REG_ADC_CTRL2           0x030E
#define BQ796XX_REG_ADC_CTRL3           0x030F
#define BQ796XX_REG_CB_CELL16_CTRL      0x0318 // balance timer of input n at 0x0318 + (16 - n)
#define BQ796XX_REG_CB_CELL8_CTRL       0x0320
#define BQ796XX_REG_CB_CELL1_CTRL       0x0327
#define BQ796XX_REG_VCB_DONE_THRESH     0x032A // reset 0: no stop on cell voltage
#define BQ796XX_REG_OTCB_THRESH         0x032B
#define BQ796XX_REG_BAL_CTRL1           0x032E // DUTY, auto balancing only
#define BQ796XX_REG_BAL_CTRL2           0x032F
#define BQ796XX_REG_BAL_CTRL3           0x0330
#define BQ796XX_REG_FAULT_RST1          0x0331
#define BQ796XX_REG_FAULT_RST2          0x0332
#define BQ796XX_REG_OTP_ECC_DATAIN1     0x0343 // 8 bytes written and read as a dummy to sync the link

#define BQ796XX_REG_PARTID              0x0500 // 0x21 BQ79616, 0x01 BQ79614, 0x02 BQ79612, 0x04 BQ79656
#define BQ796XX_REG_DIE_ID1             0x0501 // silicon revision
#define BQ796XX_REG_CUST_CRC_RSLT_HI    0x050C // the CRC the chip computes; _LO follows
#define BQ796XX_REG_ADC_STAT1           0x0527
#define BQ796XX_REG_BAL_STAT            0x052B
#define BQ796XX_REG_DEV_STAT            0x052C
#define BQ796XX_REG_FAULT_SUMMARY       0x052D
#define BQ796XX_FAULT_SUMMARY_PROT      0x80
#define BQ796XX_FAULT_SUMMARY_COMP_ADC  0x40 // any FAULT_COMP_*, FAULT_COMP_MISC among them
#define BQ796XX_FAULT_SUMMARY_OTP       0x20
#define BQ796XX_FAULT_SUMMARY_COMM      0x10
#define BQ796XX_FAULT_SUMMARY_OTUT      0x08
#define BQ796XX_FAULT_SUMMARY_OVUV      0x04
#define BQ796XX_FAULT_SUMMARY_SYS       0x02
#define BQ796XX_FAULT_SUMMARY_PWR       0x01 // any of FAULT_PWR1-3
#define BQ796XX_REG_FAULT_COMM1         0x0530
#define BQ796XX_REG_FAULT_COMM3         0x0532 // [FCOMM_DET] 0x08: a chip above has a fault
#define BQ796XX_REG_FAULT_OTP           0x0535 // FAULT_SYS follows
#define BQ796XX_FAULT_OTP_DED_DET       0x40 // a two-bit error in an OTP block: it wasn't loaded
#define BQ796XX_FAULT_OTP_SEC_DET       0x20 // a one-bit error, corrected (the wakes set it)
#define BQ796XX_FAULT_OTP_CUST_CRC      0x10 // CUST_CRC_HI/LO don't match CUST_CRC_RSLT
#define BQ796XX_FAULT_OTP_FACT_CRC      0x08 // the factory registers changed
#define BQ796XX_FAULT_OTP_CUSTLDERR     0x04 // these three: "must not be considered reliable"
#define BQ796XX_FAULT_OTP_FACTLDERR     0x02
#define BQ796XX_FAULT_OTP_GBLOVERR      0x01
#define BQ796XX_REG_FAULT_SYS           0x0536
#define BQ796XX_FAULT_SYS_LFO           0x80
#define BQ796XX_FAULT_SYS_GPIO          0x20
#define BQ796XX_FAULT_SYS_DRST          0x10
#define BQ796XX_FAULT_SYS_CTL           0x08
#define BQ796XX_FAULT_SYS_CTS           0x04
#define BQ796XX_FAULT_SYS_TSHUT         0x02
#define BQ796XX_FAULT_SYS_TWARN         0x01
#define BQ796XX_REG_FAULT_COMP_MISC     0x0550
#define BQ796XX_FAULT_COMP_MISC_ABORT   0x02
#define BQ796XX_FAULT_COMP_MISC_LPF_FAIL 0x01 // the cell filter failed its own check
#define BQ796XX_REG_FAULT_PWR1          0x0552 // FAULT_PWR2 and 3 follow
#define BQ796XX_FAULT_PWR1_CVSS_OPEN    0x80
#define BQ796XX_FAULT_PWR1_DVSS_OPEN    0x40
#define BQ796XX_FAULT_PWR1_REFHM_OPEN   0x20 // the ADC reference's ground
#define BQ796XX_FAULT_PWR1_CVDD_UV      0x10
#define BQ796XX_FAULT_PWR1_CVDD_OV      0x08
#define BQ796XX_FAULT_PWR1_DVDD_OV      0x04
#define BQ796XX_FAULT_PWR1_AVDD_OSC     0x02 // "could trigger when transitioning from SLEEP to ACTIVE"
#define BQ796XX_FAULT_PWR1_AVDD_OV      0x01
#define BQ796XX_FAULT_PWR2_PWRBIST_FAIL 0x40
#define BQ796XX_FAULT_PWR2_REFH_OSC     0x10 // the ADC reference
#define BQ796XX_FAULT_PWR2_NEG5V_UV     0x08 // the ADC's charge pump
#define BQ796XX_FAULT_PWR2_TSREF_OSC    0x04
#define BQ796XX_FAULT_PWR2_TSREF_UV     0x02
#define BQ796XX_FAULT_PWR2_TSREF_OV     0x01
#define BQ796XX_FAULT_PWR3_AVDDUV_DRST  0x01
#define BQ796XX_REG_CB_COMPLETE1        0x0556 // inputs 16-9 done, then CB_COMPLETE2 for 8-1
#define BQ796XX_REG_BAL_TIME            0x0558
#define BQ796XX_REG_VCELL16_HI          0x0568 // cell n at 0x0568 + 2 * (16 - n)
#define BQ796XX_REG_BUSBAR_HI           0x0588
#define BQ796XX_REG_TSREF_HI            0x058C
#define BQ796XX_REG_GPIO1_HI            0x058E // GPIO n at 0x058E + 2 * (n - 1)
#define BQ796XX_REG_DIETEMP1_HI         0x05AE
#define BQ796XX_REG_DIETEMP2_HI         0x05B0

#define BQ796XX_COMM_CTRL_TOP_STACK     0x01
#define BQ796XX_COMM_CTRL_STACK_DEV     0x02

#define BQ796XX_CONTROL1_ADDR_WR        0x01
#define BQ796XX_CONTROL1_SOFT_RESET     0x02
#define BQ796XX_CONTROL1_GOTO_SLEEP     0x04
#define BQ796XX_CONTROL1_GOTO_SHUTDOWN  0x08
#define BQ796XX_CONTROL1_SEND_SLPTOACT  0x10
#define BQ796XX_CONTROL1_SEND_WAKE      0x20
#define BQ796XX_CONTROL1_SEND_SHUTDOWN  0x40
#define BQ796XX_CONTROL1_DIR_SEL        0x80

#define BQ796XX_CONTROL2_TSREF_EN       0x01

// Main ADC: go, continuous
#define BQ796XX_ADC_CTRL1_MAIN_CONTINUOUS 0x06
// Main ADC: go, stopped (MAIN_MODE 0b00). Writing MAIN_GO 0 does nothing: "0 =
// Ready. Writing 0 has no effect" (SLUSF21A ADC_CTRL1), and continuous run
// "stops if [MAIN_MODE1:0] = 0b00 and a GO is sent" (table 6-2).
#define BQ796XX_ADC_CTRL1_MAIN_STOP     0x04
// The cells' post-ADC low-pass filter (SLUSF21A 6.3.2.1.1.3): single pole, on
// every cell channel, cut-off from ADC_CONF1[LPF_VCELL]
#define BQ796XX_ADC_CTRL1_LPF_VCELL_EN  0x08
// ADC_CONF1[LPF_VCELL] = 53 Hz (a 19 ms average, settled within about 10 ms
// of a start), the setting the datasheet's cell accuracy is given for.
// AUX_SETTLE and LPF_BB stay at their reset 0.
#define BQ796XX_ADC_CONF1_LPF_VCELL_53HZ 0x03

#define BQ796XX_DEV_STAT_MAIN_RUN       0x01 // the Main ADC is running

// The level shifters settle this long after the chip enters ACTIVE mode (from
// SLEEP or SHUTDOWN); cell readings taken sooner are off (tAFE_SETTLE, 4ms)
#define BQ796XX_AFE_SETTLE_US           4000
// A SLEEP to ACTIVE tone takes this long to pass one chip on: up to 230us from
// the end of the tone it hears to the start of the one it sends
// (tSU(SLP2ACT)), plus that tone itself, 30 pulses of up to 15us
// (nSLPtoACT, tCOMTONE)
#define BQ796XX_SLP2ACT_HOP_US          700
// After CONTROL2[TSREF_EN]: "user shall wait 1.35ms before sending the next
// command" (SLUSF21A 6.3.1.6)
#define BQ796XX_TSREF_START_US          1350
// A customer CRC check takes up to 175us (tCRC_CUST)
#define BQ796XX_CRC_CHECK_US            250

// TSREF, the thermistors' 5V reference, as the raw TSREF register: anything
// outside 4.5-5.5V means the reference is off or broken
#define BQ796XX_TSREF_MIN_RAW           26542
#define BQ796XX_TSREF_MAX_RAW           32441

// --- Cell balancing (datasheet SLUSE81F, 7.3.3 and 7.5.4.7) ---
//
// Each input has a FET across it, in series with the board's resistors. A
// non-zero CB_CELLn_CTRL arms input n; nothing changes until BAL_GO is
// written, which samples every balancing register at once and starts the
// timers. A FET goes off when its timer runs out, and the timers run in the
// chip, also in SLEEP mode: balancing carries on there. Writing the timers to
// zero and BAL_GO again stops it.
//
// With AUTO_BAL = 0 (manual control) the chip turns on exactly the armed
// inputs, and refuses the whole set (BAL_STAT[INVALID_CBCONF], nothing turns
// on) if more than eight are armed or, with DEV_CONF[NO_ADJ_CB] set (the
// reset value), two neighbouring inputs are. With NO_ADJ_CB clear, two in a
// row are allowed and three are not.
//
// The chip pauses balancing by itself (FETs off, timers frozen,
// BAL_STAT[CB_INPAUSE] and [OT_PAUSE_DET]) while its die near the FETs is
// above 105C, resuming 10C lower. A second pause, on the thermistor inputs
// (OTCB_EN, OTCB_THRESH), needs the OT protector running and is not used.
// Rated for 240mA per input with eight on at 75C ambient; FET 1.45-4.6 ohm.

// CB_CELLn_CTRL TIME[4:0]
#define BQ796XX_CB_TIME_STOP            0x00
#define BQ796XX_CB_TIME_10S             0x01
#define BQ796XX_CB_TIME_30S             0x02
#define BQ796XX_CB_TIME_60S             0x03
#define BQ796XX_CB_TIME_300S            0x04 // 0x05-0x10: 10 to 120 min in 10 min steps;
                                             // 0x11-0x1F: 150 to 540 min in 30 min steps, then 600 min

#define BQ796XX_CB_MAX_INPUTS           8    // armed at once per chip, manual control

#define BQ796XX_DEV_CONF_NO_ADJ_CB      0x40

#define BQ796XX_BAL_CTRL2_AUTO_BAL      0x01 // the chip alternates odd and even inputs itself
#define BQ796XX_BAL_CTRL2_BAL_GO        0x02 // sample the balancing registers and start; clears itself
#define BQ796XX_BAL_CTRL2_BAL_ACT_SLEEP    0x04 // when all timers are done: go to SLEEP
#define BQ796XX_BAL_CTRL2_BAL_ACT_SHUTDOWN 0x08 // or to SHUTDOWN
#define BQ796XX_BAL_CTRL2_OTCB_EN       0x10
#define BQ796XX_BAL_CTRL2_FLTSTOP_EN    0x20 // any unmasked fault stops balancing
#define BQ796XX_BAL_CTRL2_CB_PAUSE      0x40 // FETs off, timers frozen (acts at once)

#define BQ796XX_BAL_STAT_CB_DONE        0x01 // every armed input has finished
#define BQ796XX_BAL_STAT_MB_DONE        0x02
#define BQ796XX_BAL_STAT_ABORTFLT       0x04 // stopped by a fault (FLTSTOP_EN)
#define BQ796XX_BAL_STAT_CB_RUN         0x08 // at least one input balancing (also while paused)
#define BQ796XX_BAL_STAT_MB_RUN         0x10
#define BQ796XX_BAL_STAT_CB_INPAUSE     0x20
#define BQ796XX_BAL_STAT_OT_PAUSE_DET   0x40 // paused for temperature
#define BQ796XX_BAL_STAT_INVALID_CBCONF 0x80 // the armed set was refused at the last BAL_GO

#define BQ796XX_CELLS_PER_DEVICE 16
#define BQ796XX_GPIOS_PER_DEVICE 8

// Conversions
#define BQ796XX_VCELL_UV_PER_LSB   190.73f
#define BQ796XX_BUSBAR_UV_PER_LSB  30.52f
#define BQ796XX_TSREF_UV_PER_LSB   169.54f
#define BQ796XX_GPIO_UV_PER_LSB    152.59f
#define BQ796XX_DIETEMP_C_PER_LSB  0.025f
#define BQ796XX_ADC_NOT_READ       ((int16_t)0x8000)
