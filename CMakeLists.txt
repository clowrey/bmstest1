cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)

# The Pico SDK's description of the chip package and flash, the same on every
# revision (not a BMS board: those are in boards/, selected with BMS_BOARD)
set(PICO_BOARD_HEADER_DIRS ${CMAKE_CURRENT_LIST_DIR}/bms/config/boards)
set(PICO_BOARD bms_rp2354b)
set(PICO_PLATFORM rp2350)

# Limit the linker's flash region to 1.5MB to reserve space for NVM/LittleFS.
# Must be set before pico_sdk_init(), which generates the linker script.
# disabled as it causes writes to panic!
#set(PICO_FLASH_SIZE_BYTES 1572864)

# Support for anonymous structs
add_definitions("-fms-extensions")

# Locate the SDK via PICO_SDK_PATH (environment or -D), must be before project()
include(pico_sdk_import.cmake)

project(bms C CXX ASM)

# initialize the Raspberry Pi Pico SDK
pico_sdk_init()

######

include_directories(bms vendor/can2040/src)

include(profiles/profiles.cmake)
include(boards/boards.cmake)

set(BMS_BOARD "" CACHE STRING "Board to build for (see boards/README.md)")

# Which BMBs the pack has: bmb3y for the Tesla ones on isoSPI, bq796xx for TI
# BQ796xx chips on their daisy chain (same connector and wiring).
set(BMS_BMB_DRIVER "bmb3y" CACHE STRING "BMB driver: bmb3y or bq796xx")
set_property(CACHE BMS_BMB_DRIVER PROPERTY STRINGS bmb3y bq796xx)
if(BMS_BMB_DRIVER STREQUAL "bmb3y")
    set(BMS_BMB_DRIVER_SOURCES
        bms/drivers/bmb3y/bmb3y.c
        bms/drivers/bmb3y/crc.c
        bms/drivers/isospi/isospi_master.c
        bms/drivers/isospi/isospi_master_async.c
    )
elseif(BMS_BMB_DRIVER STREQUAL "bq796xx")
    set(BMS_BMB_DRIVER_SOURCES
        bms/drivers/bq796xx/bq796xx.c
        bms/drivers/bq796xx/bq796xx_cli.c
        bms/drivers/bq796xx/bq796xx_frame.c
        bms/drivers/bq796xx/bq796xx_phy.c
    )
    add_compile_definitions(BMS_BMB_BQ796XX=1)
else()
    message(FATAL_ERROR "BMS_BMB_DRIVER must be bmb3y or bq796xx, not '${BMS_BMB_DRIVER}'")
endif()
message(STATUS "BMB driver: ${BMS_BMB_DRIVER}")

add_executable(bms
    bms/app/bms.c
    bms/app/board_id.c
    bms/app/firmware_id.c
    bms/app/isolation.c
    bms/app/hardware_checks.c
    bms/app/init.c
    bms/app/model.c
    bms/drivers/contactors/contactors.c
    bms/drivers/sensors/internal_adc.c
    bms/drivers/sensors/ina228.c
    bms/drivers/sensors/ads1115.c
    bms/drivers/comms/duart.c
    bms/drivers/chip/nvm.c
    bms/drivers/chip/i2c.c
    bms/drivers/chip/pwm.c
    bms/sys/time/time.c
    bms/drivers/chip/watchdog.c
    ${BMS_BMB_DRIVER_SOURCES}
    bms/app/battery/balancing.c
    bms/app/battery/current_limits.c
    bms/app/battery/safety_checks.c
    bms/app/calibration/common.c
    bms/app/calibration/calibration.c
    bms/app/estimators/basic_count.c
    bms/app/estimators/ekf.c
    bms/app/estimators/lifetime.c
    bms/app/estimators/fancy_count.c
    bms/app/estimators/ocv_learn.c
    bms/app/estimators/voltage_based.c
    bms/app/monitoring/counters.c
    bms/sys/events/events.c
    bms/sys/logging/logging.c
    bms/protocols/cli/cli.c
    bms/protocols/hmi_serial/hmi_serial.c
    bms/protocols/hmi_serial/hmi_registers.c
    bms/protocols/hmi_serial/hmi_arrays.c
    bms/protocols/internal_serial/internal_serial.c
    bms/protocols/inverter/can.c
    bms/protocols/inverter/byd_can.c
    bms/drivers/isospi/isosnoop.c
    bms/app/state_machines/base.c
    bms/app/state_machines/contactors.c
    bms/app/state_machines/system.c
    bms/lib/sampler.c
    bms/config/config_check.c
    bms/shared/cell_map.c
    bms/shared/supervisor_protocol.c
    bms/shared/duart_frame.c
    vendor/can2040/src/can2040.c
    vendor/littlefs/lfs.c
    vendor/littlefs/lfs_util.c
    main.c
    )

# The commit and time of this build (bms/app/firmware_id.c). Regenerated on every
# build so a rebuild after a commit or an edit is never stale.
set(BMS_FIRMWARE_ID_HEADER ${CMAKE_BINARY_DIR}/generated/firmware_id_generated.h)
add_custom_target(bms_firmware_id ALL
    COMMAND ${CMAKE_COMMAND} -DSRC=${CMAKE_CURRENT_LIST_DIR} -DOUT=${BMS_FIRMWARE_ID_HEADER}
        -P ${CMAKE_CURRENT_LIST_DIR}/cmake/firmware_id.cmake
    BYPRODUCTS ${BMS_FIRMWARE_ID_HEADER}
    COMMENT "Stamping the firmware ID"
)
add_dependencies(bms bms_firmware_id)
target_include_directories(bms PRIVATE ${CMAKE_BINARY_DIR}/generated)

pico_generate_pio_header(bms ${CMAKE_CURRENT_LIST_DIR}/vendor/can2040/pio/can2040.pio)

if(BMS_BMB_DRIVER STREQUAL "bq796xx")
    pico_generate_pio_header(bms ${CMAKE_CURRENT_LIST_DIR}/bms/drivers/bq796xx/bq796xx_tx.pio)
else()
    pico_generate_pio_header(bms ${CMAKE_CURRENT_LIST_DIR}/bms/drivers/isospi/isospi_master.pio)
endif()
pico_generate_pio_header(bms ${CMAKE_CURRENT_LIST_DIR}/bms/drivers/isospi/isosnoop.pio)
#pico_generate_pio_header(isosnooper ${CMAKE_CURRENT_LIST_DIR}/isospi_scope.pio)
#pico_generate_pio_header(isosnooper ${CMAKE_CURRENT_LIST_DIR}/isospi_device.pio)

# Disable C++ in this project
target_compile_definitions(bms PRIVATE PICO_CXX_DISABLE_ALLOCATION_OVERRIDES=1)
set_target_properties(bms PROPERTIES LINKER_LANGUAGE C)

set_source_files_properties(bms/config/config_check.c PROPERTIES COMPILE_OPTIONS -pedantic-errors)
bms_use_board(bms "${BMS_BOARD}")
message(STATUS "Board: ${BMS_BOARD}")
pico_set_program_description(bms "Pack profile: ${BMS_PROFILE}, board: ${BMS_BOARD}")

# Passive isoSPI listener that dumps the raw bus symbols when a BMB CRC fails.
# Bench debugging only: it uses all of one PIO, a DMA channel and GPIO30.
option(BMS_ISOSNOOP "Enable the isoSPI snooper debug dump" OFF)
if(BMS_ISOSNOOP)
    add_compile_definitions(BMS_ISOSNOOP=1)
endif()

# The Tesla PCS on its IPC CAN (rev1 boards with JP30-JP35 fitted): listens,
# decodes, and lets the console drive its enable lines. A second can2040 (see
# config/allocations.h for where it goes).
option(BMS_PCS "Tesla PCS on its IPC CAN (experimental)" OFF)
if(BMS_PCS)
    add_compile_definitions(BMS_PCS=1)
    target_sources(bms PRIVATE bms/drivers/pcs/pcs.c bms/drivers/pcs/pcs_frames.c bms/drivers/pcs/pcs_merge.c bms/drivers/pcs/pcs_tx.c)
    # Core 1 runs the PCS CAN loop from RAM and never uses flash
    target_compile_definitions(bms PRIVATE PICO_FLASH_ASSUME_CORE1_SAFE=1)
    message(STATUS "PCS: IPC CAN on")
endif()

# For a pack whose isoSPI pair reaches the board the other way round (see
# bms/drivers/isospi/isospi_polarity.h). Build the supervisor with it too.
option(ISOSPI_INVERT "Invert the isoSPI pulse polarity" OFF)
if(ISOSPI_INVERT)
    add_compile_definitions(ISOSPI_INVERT=1)
    message(STATUS "isoSPI polarity: inverted")
endif()

# Debugging only: the BMS never transmits on isoSPI, so the board can sit on a
# chain that another master (a stock BMS) is driving while the supervisor
# listens. The BMS reads no cells in this build.
option(ISOSPI_LISTEN_ONLY "Never transmit on isoSPI (listen to another master)" OFF)
if(ISOSPI_LISTEN_ONLY)
    add_compile_definitions(ISOSPI_LISTEN_ONLY=1)
    message(STATUS "isoSPI: listen only")
endif()

target_compile_options(bms PUBLIC
    -Wall
    -Wextra
    -Wnull-dereference
    -Wuninitialized
    #-Wunused
    -Wno-unused-function
    -Wno-unused-variable
    -Wcast-align
    -Wcast-qual
    -Wfloat-equal
    -Wmissing-format-attribute
)

# Third-party code: don't apply our stricter warnings
set_source_files_properties(
    vendor/can2040/src/can2040.c
    vendor/littlefs/lfs.c
    vendor/littlefs/lfs_util.c
    PROPERTIES COMPILE_OPTIONS "-Wno-unused-parameter;-Wno-cast-qual;-Wno-null-dereference"
)


# pull in common dependencies
target_link_libraries(bms 
    pico_stdlib
    pico_multicore
    pico_flash
    pico_float
    hardware_adc
    hardware_dma
    hardware_flash
    hardware_i2c
    hardware_pio
    hardware_pwm
    cmsis_core
    m # lroundf: linking as C leaves libm out
)

target_compile_definitions(bms PRIVATE
    USBD_MANUFACTURER="S3XY-BMS"
    USBD_PRODUCT="Controller"
    PICO_STDIO_USB_CONNECT_WAIT_TIMEOUT_MS=3000
)

# enable usb output, disable uart output
pico_enable_stdio_usb(bms 1)
pico_enable_stdio_uart(bms 0)

# create map/bin/hex file etc.
pico_add_extra_outputs(bms)
