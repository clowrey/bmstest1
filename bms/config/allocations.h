#include <pico/stdlib.h>

#define INA228_I2C i2c0

#define ADS1115_I2C i2c1

#define CAN2040_PIO_NUM 0
#define CAN2040_PIO_IRQ0 PIO0_IRQ_0

#define ISOSPI_MASTER_PIO pio1
#define ISOSPI_MASTER_PIO_IRQ0 PIO1_IRQ_0
#define ISOSNOOP_PIO pio2

// The Tesla PCS's IPC CAN (BMS_PCS) is a second can2040, which needs a whole
// PIO block (all four state machines, all 32 instructions).
// - BQ796xx build: pio0 is the inverter CAN, the snooper (the BQ receiver)
//   is in pio2 (all four state machines), the BQ transmitter would be in pio1.
//   As isospi_master does with its own, the transmitter shares the sampler's
//   state machine (pio2 SM0), swapped in for each transmission, and pio1 is
//   the PCS CAN.
// - Tesla BMB build: pio1 is isospi_master and pio2 is free unless the
//   snooper debug dump (BMS_ISOSNOOP) is on: the PCS CAN goes in pio2.
#if defined(BMS_PCS) && BMS_PCS
#if defined(BMS_BMB_BQ796XX) && BMS_BMB_BQ796XX
#define BQ796XX_TX_SHARES_SNOOPER 1
#define BQ796XX_TX_PIO pio2
#define BQ796XX_TX_SM 0
#define PCS_CAN_PIO_NUM 1
#define PCS_CAN_PIO_IRQ0 PIO1_IRQ_0
#else
#if defined(BMS_ISOSNOOP) && BMS_ISOSNOOP
#error "BMS_PCS and BMS_ISOSNOOP both need pio2 in the Tesla BMB build"
#endif
#define PCS_CAN_PIO_NUM 2
#define PCS_CAN_PIO_IRQ0 PIO2_IRQ_0
#endif
#endif

#ifndef BQ796XX_TX_SHARES_SNOOPER
#define BQ796XX_TX_SHARES_SNOOPER 0
#endif
#ifndef BQ796XX_TX_PIO
#define BQ796XX_TX_PIO ISOSPI_MASTER_PIO
#define BQ796XX_TX_SM 0
#endif

#define INTERNAL_SERIAL_DUART duart0
#define HMI_SERIAL_DUART duart1
