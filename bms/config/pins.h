#define PIN_3V3_SENSE 40
#define PIN_5V_SENSE 41
#define PIN_12V_SENSE 42
#define PIN_CONTACTOR_SENSE 43
// PCB revision strap (see app/board_id.h): Rev0 floating, Rev1.0 to GND,
// Rev1.1+ 10k to 3V3 plus a per-revision resistor to GND
#define PIN_BOARD_REV 47

#define PIN_CONTACTOR_POS 18
#define PIN_CONTACTOR_NEG 17
#define PIN_CONTACTOR_FC_POS 16
#define PIN_CONTACTOR_FC_NEG 15

//#define PIN_AUX_CONTACTOR_PRE 9
#define PIN_AUX_CONTACTOR_FC_POS 9
#define PIN_AUX_CONTACTOR_FC_NEG 10

#define PIN_INA228_I2C_SDA 24
#define PIN_INA228_I2C_SCL 21

#define PIN_ADS1115_I2C_SDA 22
#define PIN_ADS1115_I2C_SCL 23

#define PIN_CAN_TX 19
#define PIN_CAN_RX 20

// The Tesla PCS on the penthouse connector J6 (rev1 boards, experimental
// jumpers JP30-JP34; JP35 gives it 3.3 V on J6 pin 29). Its IPC CAN is logic
// level, and the schematic names the lines from the PCS side: its TX
// ("PCS IPC CAN TX", J6 pin 6) is our RX; found on the pack, where pin 6 is
// driven high at idle and pin 5 floats.
#define PIN_PCS_DCDC 33          // JP30, J6 pin 1
#define PIN_PCS_IPC_FROM_PCS 34  // JP33, J6 pin 6, "PCS IPC CAN TX": the PCS sends
#define PIN_PCS_IPC_TO_PCS 35    // JP32, J6 pin 5, "PCS IPC CAN RX": the PCS listens
// can2040's own TX: not wired to the PCS but merged onto pin 5 by core 1 (see
// drivers/pcs/pcs_merge.c). Only test point TP23 is on it.
#define PIN_PCS_CAN_TX_INTERNAL 32
#define PIN_PCS_ENABLE 36      // JP31, J6 pin 2
#define PIN_PCS_CHARGE 37      // JP34, J6 pin 15

#define PIN_INTERCAN_TX 4
#define PIN_INTERCAN_RX 5

#define PIN_MCU_CHECK 0
#define PIN_ESTOP 11
#define PIN_EXTRA_INPUT 12
#define PIN_EXTRA_OUTPUT_1 13
#define PIN_EXTRA_OUTPUT_2 14
#define PIN_LED 25

#define PIN_INTERNAL_SERIAL_RX 1
#define PIN_INTERNAL_SERIAL_TX 2

#define PIN_HMI_SERIAL_RX 39  // was 38
#define PIN_HMI_SERIAL_TX 38  // was 39

#define PIN_ISOSPI_TX_EN 26
#define PIN_ISOSPI_TX_DATA 27
#define PIN_ISOSPI_RX_HIGH 28
#define PIN_ISOSPI_RX_LOW 29
#define PIN_ISOSPI_RX_DEBUG 31
#define PIN_ISOSNOOP_RX_DEBUG 32
// The isosnoop state machines pass a flag through this pin (one sets it, another
// tests it with jmp pin), so it must be in the PIO's GPIO window and driven by
// nothing else. GPIO30 isn't bonded to anything on the rev1 PCB.
#define PIN_ISOSNOOP_TIMER_DISABLE 30

// USB VBUS through a 3.3k/5.1k divider (J12 pin 2), for USB_VBUS_SENSE boards
#define PIN_USB_VBUS_SENSE 3

// Each PIO SM can only see 32 GPIOs (0-31 by default? but can be remapped to
// 16-47 via the GPIOBASE register)

/* ADS1115 inputs:

ADC A (0x48, all board revs):
AIN0 = bat pos
AIN1 = bat neg
AIN2 = FC pos
AIN3 = FC neg

bat voltage: AIN0 - AIN1
fc voltage: AIN2 - AIN3

ADC B (0x49, rev1 boards only):
AIN0 = link neg
AIN1 = out pos (drive unit positive, before the F4 fuse/jumper)
AIN2 = bat pos
AIN3 = link pos

pos contactor (K6 Link Positive): AIN2 - AIN3
link voltage (negated): AIN0 - AIN3
fuse/jumper drop: AIN1 - AIN3
*/