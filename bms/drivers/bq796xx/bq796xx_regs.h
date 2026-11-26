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

#define BQ796XX_REG_DIR0_ADDR           0x0306
#define BQ796XX_REG_DIR1_ADDR           0x0307
#define BQ796XX_REG_COMM_CTRL           0x0308
#define BQ796XX_REG_CONTROL1            0x0309
#define BQ796XX_REG_CONTROL2            0x030A
#define BQ796XX_REG_ADC_CTRL1           0x030D
#define BQ796XX_REG_ADC_CTRL2           0x030E
#define BQ796XX_REG_ADC_CTRL3           0x030F
#define BQ796XX_REG_CB_CELL16_CTRL      0x0318 // down to cell 1 at 0x0327
#define BQ796XX_REG_BAL_CTRL1           0x032E
#define BQ796XX_REG_BAL_CTRL2           0x032F
#define BQ796XX_REG_FAULT_RST1          0x0331
#define BQ796XX_REG_FAULT_RST2          0x0332
#define BQ796XX_REG_OTP_ECC_DATAIN1     0x0343 // 8 bytes written and read as a dummy to sync the link

#define BQ796XX_REG_PARTID              0x0500 // 0x21 BQ79616, 0x01 BQ79614, 0x02 BQ79612, 0x04 BQ79656
#define BQ796XX_REG_DIE_ID1             0x0501 // silicon revision
#define BQ796XX_REG_ADC_STAT1           0x0527
#define BQ796XX_REG_BAL_STAT            0x052B
#define BQ796XX_REG_DEV_STAT            0x052C
#define BQ796XX_REG_FAULT_SUMMARY       0x052D
#define BQ796XX_REG_FAULT_COMM1         0x0530
#define BQ796XX_REG_FAULT_SYS           0x0536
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

#define BQ796XX_CELLS_PER_DEVICE 16
#define BQ796XX_GPIOS_PER_DEVICE 8

// Conversions
#define BQ796XX_VCELL_UV_PER_LSB   190.73f
#define BQ796XX_BUSBAR_UV_PER_LSB  30.52f
#define BQ796XX_TSREF_UV_PER_LSB   169.54f
#define BQ796XX_GPIO_UV_PER_LSB    152.59f
#define BQ796XX_DIETEMP_C_PER_LSB  0.025f
#define BQ796XX_ADC_NOT_READ       ((int16_t)0x8000)
