/*
 * This file is part of Betaflight.
 * Target configuration for C-DAC ARIES v3.0 (THEJAS32 / VEGA ET1031 RISC-V RV32IM @ 100 MHz).
 *
 * Citations:
 *   - knowledgebase/components/09_BUILD_LINKER_AND_MEMORY.md
 *   - knowledgebase/codebase_evaluations/14_EVAL_TARGET_H_AND_CONFIG.md
 *   - PLAN/02_BUILD_SYSTEM_AND_MEMORY_OPTIMIZATION.md (Microcomponent 02_C)
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define TARGET_BOARD_IDENTIFIER "ARV3"
#define USBD_PRODUCT_STRING     "ARIES v3.0"

#define SYSTEM_HSE_MHZ          100
#define DEFAULT_CPU_OVERCLOCK   0

// DMA attributes for architecture without hardware DMA
#define DMA_RAM
#define DMA_RW_AXI
#define DMA_RAM_R
#define DMA_RAM_W
#define DMA_RAM_RW
#define DMA_DATA_ZERO_INIT      __attribute__((aligned(4)))
#define DMA_DATA                __attribute__((aligned(4)))
#define STATIC_DMA_DATA_AUTO    static

// Prune memory-heavy and unsupported subsystems to guarantee <= 248 KB SRAM binary footprint
#undef USE_VCP
#undef USE_USB_MSC
#undef USE_USB_CDC_HID
#undef USE_SDCARD
#undef USE_MAX7456
#undef USE_CAMERA_CONTROL
#undef USE_PINIO
#undef USE_PINIOBOX
#undef USE_TRANSPONDER
#undef USE_DSHOT
#undef USE_DSHOT_BITBANG
#undef USE_DSHOT_DMAR
#undef USE_DSHOT_TELEMETRY
#undef USE_DSHOT_TELEMETRY_STATS
#undef USE_RPM_FILTER
#undef USE_RPM_LIMIT
#undef USE_ESC_SENSOR
#undef USE_ESC_SENSOR_INFO
#undef USE_ESC_SENSOR_TELEMETRY
#define USE_EXTI
#undef USE_OCTOSPI
#undef USE_QUADSPI
#undef USE_FLASH
#undef USE_FLASH_CHIP
#undef USE_FLASH_TOOLS
#undef USE_FLASHFS
#undef USE_RX_SPI
#undef USE_RX_PWM
#undef USE_RX_PPM
#undef USE_RX_MSP
#undef USE_RX_MSP_OVERRIDE
#undef USE_LED_STRIP
#undef USE_CANVAS
#undef USE_OSD
#undef USE_OSD_SD
#undef USE_OSD_HD
#undef USE_OSD_QUICK_MENU
#undef USE_OSD_ADJUSTMENTS
#undef USE_OSD_PROFILES
#undef USE_OSD_STICK_OVERLAY
#undef USE_OSD_CUSTOM_TEXT
#undef ENABLE_OSD_CUSTOM_TEXT
#define ENABLE_OSD_CUSTOM_TEXT 0
#undef USE_RC_STATS
#undef USE_SPEC_PREARM_SCREEN
#undef USE_BLACKBOX
#undef USE_CMS
#undef USE_CMS_FAILSAFE_MENU
#undef USE_EXTENDED_CMS_MENUS
#undef USE_MSP_DISPLAYPORT
#undef USE_OSD_OVER_MSP_DISPLAYPORT
#undef USE_VTX
#undef USE_VTX_COMMON
#undef USE_VTX_CONTROL
#undef USE_VTX_SMARTAUDIO
#undef USE_VTX_TRAMP
#undef USE_VTX_MSP
#undef USE_VTX_TABLE
#undef USE_VTX_RTC6705
#undef USE_VTX_RTC6705_SOFTSPI
#undef USE_SERVOS
#undef USE_GPS
#if defined(ARIES_GPS_UBLOX) || (defined(ARIES_M10_GPS_BENCH) && (ARIES_M10_GPS_BENCH > 0) && !defined(ARIES_GPS_NONE))
#ifndef USE_GPS
#define USE_GPS
#endif
#ifndef USE_GPS_UBLOX
#define USE_GPS_UBLOX
#endif
#if !defined(GPS_MINIMAL_UBLOX_ONLY)
#define GPS_MINIMAL_UBLOX_ONLY 1
#endif
#if !defined(ARIES_GPS_PROBE_STATS)
#define ARIES_GPS_PROBE_STATS 1
#endif
#if !defined(ARIES_GPS_UBLOX) && defined(ARIES_M10_GPS_BENCH) && (ARIES_M10_GPS_BENCH > 0)
#ifndef DEFAULT_GPS_BAUD
#define DEFAULT_GPS_BAUD BAUD_230400
#endif
#ifndef DEFAULT_GPS_AUTOCONFIG
#define DEFAULT_GPS_AUTOCONFIG GPS_AUTOCONFIG_OFF
#endif
#ifndef DEFAULT_GPS_AUTOBAUD
#define DEFAULT_GPS_AUTOBAUD GPS_AUTOBAUD_OFF
#endif
#ifndef GPS_FIXED_STREAM_NO_AUTOCONFIG
#define GPS_FIXED_STREAM_NO_AUTOCONFIG 1
#endif
#ifndef ARIES_GPS_BENCH_RECOVERY
#define ARIES_GPS_BENCH_RECOVERY 1
#endif
#endif
#endif
#undef USE_GPS_PLUS_CODES
#if defined(ARIES_NAV) && (ARIES_NAV > 0)
#ifndef USE_GPS_RESCUE
#define USE_GPS_RESCUE
#endif
#ifndef USE_ALTITUDE_HOLD
#define USE_ALTITUDE_HOLD
#endif
#ifndef USE_POSITION_HOLD
#define USE_POSITION_HOLD
#endif
#ifndef USE_FLIGHT_PLAN
#define USE_FLIGHT_PLAN
#endif
#else
#undef USE_GPS_RESCUE
#undef USE_ALTITUDE_HOLD
#undef USE_POSITION_HOLD
#endif
#undef USE_TELEMETRY
#undef USE_TELEMETRY_CRSF
#undef USE_TELEMETRY_FRSKY_HUB
#undef USE_TELEMETRY_SMARTPORT
#undef USE_TELEMETRY_GHST
#undef USE_TELEMETRY_SRXL
#undef USE_MSP_OVER_TELEMETRY
#undef USE_CRSF_V3
#undef USE_CRSF_ACCGYRO_TELEMETRY
#undef USE_CRSF_CMS_TELEMETRY
#undef USE_SERIALRX_GHST
#undef USE_SERIALRX_IBUS
#undef USE_SERIALRX_SBUS
#undef USE_SERIALRX_SPEKTRUM
#undef USE_SERIALRX_FPORT
#undef USE_SERIALRX_XBUS
#undef USE_SERIALRX_SRXL2
#undef USE_SERIALRX_JETIEXBUS
#undef USE_SERIALRX_SUMD
#undef USE_SERIALRX_SUMH
#undef USE_SERIALRX_MAVLINK
#undef USE_SPEKTRUM_BIND
#undef USE_SPEKTRUM_BIND_PLUG
#undef USE_SPEKTRUM_REAL_RSSI
#undef USE_SPEKTRUM_VIRTUAL_RSSI
#undef USE_SPEKTRUM_RSSI_PERCENT_CONVERSION
#undef USE_SPEKTRUM_VTX_CONTROL
#undef USE_SPEKTRUM_VTX_TELEMETRY
#undef USE_SPEKTRUM_CMS_TELEMETRY
#undef USE_HOTT_TEXTMODE
#undef USE_RCDEVICE
#undef USE_DASHBOARD
#undef USE_LAUNCH_CONTROL
#undef USE_RUNAWAY_TAKEOFF
#undef USE_YAW_SPIN_RECOVERY
#undef USE_GYRO_OVERFLOW_CHECK
#undef USE_VIRTUAL_CURRENT_METER
#undef USE_BATTERY_CONTINUE
#undef USE_BATTERY_VOLTAGE_SAG_COMPENSATION
#undef USE_PERSISTENT_STATS
#undef USE_PROFILE_NAMES
#undef USE_CUSTOM_BOX_NAMES
#undef USE_SENSOR_NAMES
#undef USE_UNCOMMON_MIXERS
#undef USE_RTC_TIME
#undef USE_SIGNATURE
#undef USE_SERIAL_4WAY_BLHELI_BOOTLOADER
#undef USE_SERIAL_4WAY_SK_BOOTLOADER
#undef USE_SERIAL_4WAY_BLHELI_INTERFACE
#undef USE_SERIAL_PASSTHROUGH
#undef USE_GYRO_REGISTER_DUMP
#undef USE_BEEPER
// Phase 3: Forgotten common_pre.h racing/info/batch defaults disabled for 242 KB SRAM headroom
#undef USE_CLI_BATCH
#undef USE_RESOURCE_MGMT
#undef USE_GYRO_LPF2
#undef USE_DYN_LPF
#undef USE_D_MAX
#undef USE_THROTTLE_BOOST
#undef USE_ITERM_RELAX
#undef USE_RC_SMOOTHING_FILTER
#undef USE_THRUST_LINEARIZATION
#undef USE_BOARD_INFO
#undef USE_GYRO_DLPF_EXPERIMENTAL
#undef USE_TELEMETRY_SENSORS_DISABLED_DETAILS
#undef USE_FEEDFORWARD
#undef USE_SIMPLIFIED_TUNING
#undef USE_CRAFTNAME_MSGS
#undef USE_CHIRP
// Retain only Betaflight's default RATES_TYPE_ACTUAL curve in rc.c (~1.8 KB saved)
#define USE_SINGLE_RC_RATE_ACTUAL
// Phase 4: Single PG profile counts, reduced mode slots, no RC adjustments, Quad-X only mixer
#undef USE_RC_ADJUSTMENTS
#define USE_QUAD_MIXER_ONLY
#undef PID_PROFILE_COUNT
#define PID_PROFILE_COUNT                   1
#undef CONTROL_RATE_PROFILE_COUNT
#define CONTROL_RATE_PROFILE_COUNT          1
#undef BATTERY_PROFILE_COUNT
#define BATTERY_PROFILE_COUNT               1
#define MAX_MODE_ACTIVATION_CONDITION_COUNT 10
// Phase 6: Non-blocking I2C (_REG8 I2C0/I2C2), ADS1015 U9 @ 0x48 Battery V/I, and provisional Baro/Mag
// NOTE [PENDING CONFIRMATION]: BMP388, LIS3MDL, and PDB divider scaling (110/400) are provisional until hardware lock.
#define USE_I2C
#define USE_I2C_DEVICE_0
#define USE_I2C_DEVICE_2
#define I2C_DEVICE              I2CDEV_0
#define I2C0_SCL_PIN            PB6     // Dedicated SoC Pin 33 -> J10_12
#define I2C0_SDA_PIN            PB7     // Dedicated SoC Pin 34 -> J10_10
#define I2C0_CLOCKSPEED         400     // Fast-mode 400 kHz max for LIS3MDL/BMP388 safety
#define I2C2_SCL_PIN            PB10    // Dedicated SoC Pin 32 -> Onboard U9_10 (ADS1015)
#define I2C2_SDA_PIN            PB11    // Dedicated SoC Pin 31 -> Onboard U9_9  (ADS1015)
#define I2C2_CLOCKSPEED         400

#define USE_ADC
#undef USE_ADC_INTERNAL
#define ADC_VBAT_PIN            PB10    // Virtual Port B (routes via ADS1015 AIN0 on I2C2)
#define ADC_CURR_PIN            PB11    // Virtual Port B (routes via ADS1015 AIN1 on I2C2)
#define DEFAULT_VOLTAGE_METER_SOURCE VOLTAGE_METER_ADC
#define DEFAULT_CURRENT_METER_SOURCE CURRENT_METER_ADC
#define DEFAULT_VOLTAGE_METER_SCALE  110
#define DEFAULT_CURRENT_METER_SCALE  400

#if defined(ARIES_BARO_NONE)
#undef USE_BARO
#undef USE_BARO_BMP388
#else
#ifndef USE_BARO
#define USE_BARO
#endif
#ifndef USE_BARO_BMP388
#define USE_BARO_BMP388
#endif
#endif
#define BARO_I2C_INSTANCE       I2CDEV_0

#if defined(ARIES_MAG_NONE)
#undef USE_MAG
#undef USE_MAG_SINGLE_DRIVER
#else
#ifndef USE_MAG
#define USE_MAG
#endif
#ifndef USE_MAG_SINGLE_DRIVER
#define USE_MAG_SINGLE_DRIVER
#endif
#if defined(ARIES_MAG_IST8310) || defined(USE_MAG_IST8310)
#ifndef USE_MAG_IST8310
#define USE_MAG_IST8310
#endif
#elif defined(ARIES_MAG_LIS3MDL) || defined(USE_MAG_LIS3MDL)
#ifndef USE_MAG_LIS3MDL
#define USE_MAG_LIS3MDL
#endif
#elif defined(ARIES_M10_GPS_BENCH) && (ARIES_M10_GPS_BENCH > 0)
#define USE_MAG_IST8310
#else
#define USE_MAG_LIS3MDL
#endif
#endif
#define MAG_I2C_INSTANCE        I2CDEV_0

// Core flight features
#define TARGET_PREINIT
#define USE_SPI
#define USE_SPI_DEVICE_1
#if defined(ARIES_IMU_NONE)
#undef USE_GYRO
#undef USE_GYRO_SPI_ICM42688P
#undef USE_ACC
#undef USE_ACC_SPI_ICM42688P
#else
#ifndef USE_GYRO
#define USE_GYRO
#endif
#ifndef USE_GYRO_SPI_ICM42688P
#define USE_GYRO_SPI_ICM42688P
#endif
#ifndef USE_ACC
#define USE_ACC
#endif
#ifndef USE_ACC_SPI_ICM42688P
#define USE_ACC_SPI_ICM42688P
#endif
#endif
#define USE_CLI
#define USE_SERIAL_UART
#define USE_STACK_CHECK
#define FAST_MATH

/*
 * Flight loop rate clamping for 100 MHz RV32IM soft-float core (Ground Truth 4):
 * Clamps the PID loop to exactly 1.0 kHz (1000 us), maintaining > 65% idle CPU headroom.
 */
#define DEFAULT_PID_PROCESS_DENOM 8

// Phase 9: Bounded 50 Hz navigation/hold task cadence for 100 MHz RV32IM soft-float headroom
// while preserving 2x Nyquist margin over 40 ms baro and 5x over 10 Hz GNSS updates.
#define TASK_POSITION_RATE_HZ   50
#define ALTHOLD_TASK_RATE_HZ    50
#define POSHOLD_TASK_RATE_HZ    50

/*
 * In-SRAM Parameter Group Configuration (Ground Truth 3 + Phase 4 PG Shrinking):
 * Single PID/Rate/Battery profile + 10 mode slots + no RC adjustments/customMotorMixer
 * keeps the serialized configuration compact within the 8 KiB .noinit allocation.
 */
#define CONFIG_IN_RAM
#define EEPROM_SIZE                     8192
#undef CONFIG_IN_FLASH
#undef ENABLE_CONFIG_FLASH_INIT

/*
 * -----------------------------------------------------------------------------
 * Zero-Conflict 12-Pin Allocation Matrix (Headers J1 & J2)
 * Reference: knowledgebase/codebase_evaluations/14_EVAL_TARGET_H_AND_CONFIG.md
 * -----------------------------------------------------------------------------
 * Header J1:
 *   - PA0: Gyro EXTI DRDY (ICM-42688P Data Ready Interrupt)
 *   - PA4: Motor 4 PWM Output
 *   - PA5: SPI0 SCK  (12.5 MHz Clamped)
 *   - PA6: SPI0 SDI  (MISO)
 *   - PA7: SPI0 SDO  (MOSI)
 *   - PA8: SPI0 CS   (ICM-42688P Chip Select)
 *
 * Header J2:
 *   - PA1: Motor 1 PWM Output
 *   - PA2: Motor 2 PWM Output
 *   - PA3: Motor 3 PWM Output
 *   (PA16..PA21 on J10 and PA25..PA31 on J9 remain free GPIO lines)
 *
 * Onboard / Dedicated SoC Peripheral Pads (Virtual Port B PB0..PB5, non-GPIO):
 *   - PA22: LED0 (LD1_4 Green LED, active-LOW; PA23 Blue & PA24 Red unowned High-Z)
 *   - PB0/PB1: UART0 TX/RX (Dedicated SoC Pins 108/107 -> CP2102N USB Bridge)
 *   - PB2/PB3: UART1 TX/RX (Dedicated SoC Pins 45/50 -> Header J2_13/J2_15, CRSF)
 *   - PB4/PB5: UART2 TX/RX (Dedicated SoC Pins 106/105 -> Header J5_2/J5_1)
 *   - PB6/PB7: I2C0 SCL/SDA (Dedicated SoC Pins 33/34 -> Header J10_12/J10_10, Baro/Mag)
 *   - PB10/PB11: I2C2 SCL/SDA (Dedicated SoC Pins 32/31 -> Onboard U9 ADS1015 @ 0x48)
 * -----------------------------------------------------------------------------
 */

// Status Indicator & Beeper
#define LED0_PIN                PA22
#define BEEPER_PIN              NONE

// Immediate Enter/'#' CLI during bench bring-up; ARIES_DEV_LOGGING=0 enforces 100 ms Configurator guard
#if defined(ARIES_DEV_LOGGING) && (ARIES_DEV_LOGGING > 0)
#define USE_IMMEDIATE_CLI
#endif

// Phase 5: Bench vs Flight Build Profile Isolation (BENCH | LEAN_MSP | MAVLINK_ONLY)
// BENCH preserves full MSP with optional CLI; LEAN_MSP strips CLI and trims non-essential MSP handlers;
// MAVLINK_ONLY strips both CLI and MSP while retaining 8 KB stack & 1 kHz flight loop.
#if defined(ARIES_FLIGHT_MODE_LEAN_MSP) || defined(ARIES_FLIGHT_MODE_MAVLINK_ONLY) \
    || (defined(ARIES_BENCH_CLI) && ARIES_BENCH_CLI == 0)
#undef USE_CLI
#undef USE_CLI_BATCH
#undef USE_IMMEDIATE_CLI
#undef USE_SERIAL_PASSTHROUGH
#undef USE_GYRO_REGISTER_DUMP
#endif

#if defined(ARIES_FLIGHT_MODE_LEAN_MSP)
#ifndef USE_MSP
#define USE_MSP
#endif
#define USE_MSP_LEAN
#elif defined(ARIES_FLIGHT_MODE_MAVLINK_ONLY)
#undef USE_MSP
#undef USE_MSP_LEAN
// TEMPORARY (Phase 8 USB bench test): route MAVLink v2 over UART0 (CP2102N USB @ 115200)
// until [PENDING CONFIRMATION 1..3] locks the airborne TARANG UART1/2 wiring.
#undef MSP_UART
#endif

#if defined(ARIES_TELEM_NONE)
#undef USE_TELEMETRY
#undef USE_TELEMETRY_MAVLINK
#elif defined(ARIES_TELEM_MAVLINK_UART1)
#ifndef USE_TELEMETRY
#define USE_TELEMETRY
#endif
#ifndef USE_TELEMETRY_MAVLINK
#define USE_TELEMETRY_MAVLINK
#endif
#ifndef DEFAULT_FEATURES
#define DEFAULT_FEATURES        FEATURE_TELEMETRY
#endif
#ifndef MAVLINK_TELEMETRY_UART
#define MAVLINK_TELEMETRY_UART  SERIAL_PORT_USART1
#endif
#ifndef MAVLINK_TELEMETRY_BAUD
#define MAVLINK_TELEMETRY_BAUD  BAUD_57600
#endif
#elif defined(ARIES_FLIGHT_MODE_MAVLINK_ONLY) || defined(ARIES_FLIGHT_MODE_BENCH_DUAL_USB)
#define USE_TELEMETRY
#define USE_TELEMETRY_MAVLINK
#define DEFAULT_FEATURES        FEATURE_TELEMETRY
#define MAVLINK_TELEMETRY_UART  SERIAL_PORT_UART0
#define MAVLINK_TELEMETRY_BAUD  BAUD_115200
#endif
// Phase 10: Onboard SPI3 (0x10200200, U5 AT25SF161) async binary flight logger
#ifndef USE_ARIES_MAVLINK_GROUND_LOG
#define USE_ARIES_SPI3_LOGGER
#endif
#define USE_UART_POLLED_DRAIN
#define UART_TX_BUFFER_SIZE     1024
#define UART1_TX_BUFFER_SIZE    128
#define UART2_TX_BUFFER_SIZE    128

// Onboard USB-UART Bridge (CP2102N, dedicated SoC pins 108/107)
#define USE_UART0
#define UART0_TX_PIN            PB0
#define UART0_RX_PIN            PB1
#if !defined(ARIES_FLIGHT_MODE_MAVLINK_ONLY)
#define MSP_UART                SERIAL_PORT_UART0
#endif

// ARIESV3 receiver wiring (UART1, dedicated SoC pins 45/50 on Header J2_13/15)
#define USE_UART1
#define UART1_TX_PIN            PB2
#define UART1_RX_PIN            PB3
#if !defined(ARIES_RX_NONE)
#define SERIALRX_UART           SERIAL_PORT_USART1
#endif

// Auxiliary UART2 Controller (0x10000300, IRQ 2, dedicated SoC pins 106/105 on Header J5_2/1)
#define USE_UART2
#define UART2_TX_PIN            PB4
#define UART2_RX_PIN            PB5
#if defined(ARIES_GPS_UBLOX) || (defined(ARIES_M10_GPS_BENCH) && (ARIES_M10_GPS_BENCH > 0) && !defined(ARIES_GPS_NONE))
#ifndef GPS_UART
#define GPS_UART                SERIAL_PORT_USART2
#endif
#undef DEFAULT_FEATURES
#if defined(USE_TELEMETRY_MAVLINK)
#define DEFAULT_FEATURES        (FEATURE_GPS | FEATURE_TELEMETRY)
#else
#define DEFAULT_FEATURES        FEATURE_GPS
#endif
#endif

// Motor PWM Actuator Outputs (Timer 1 Non-Blocking Deadline Scheduler)
#define USE_PWM_OUTPUT
#define USE_MOTOR
#define DEFAULT_MOTOR_PROTOCOL  MOTOR_PROTOCOL_PWM
#define DEFAULT_MOTOR_PWM_RATE  400
#define MOTOR1_PIN              PA1
#define MOTOR2_PIN              PA2
#define MOTOR3_PIN              PA3
#define MOTOR4_PIN              PA4

// SPI0 & IMU Sensor Bus Mappings (Header J1)
#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PA6     // MISO
#define SPI1_SDO_PIN            PA7     // MOSI
#define GYRO_1_CS_PIN           PA8
#define GYRO_1_EXTI_PIN         PA0
#define GYRO_1_SPI_INSTANCE     SPI1
#define GYRO_1_ALIGN            CW0_DEG
#define ACC_1_ALIGN             CW0_DEG

// Receiver protocol selection for the device connected to the target UART
#define USE_SERIALRX
#if defined(ARIES_RX_NONE)
#undef USE_SERIALRX_CRSF
#define SERIALRX_PROVIDER       SERIALRX_NONE
#ifndef DEFAULT_RX_FEATURE
#define DEFAULT_RX_FEATURE      0
#endif
#else
#ifndef USE_SERIALRX_CRSF
#define USE_SERIALRX_CRSF
#endif
#define SERIALRX_PROVIDER       SERIALRX_CRSF
#endif

// Enforce target configuration static assertion guards
#include "config.h"

#if defined(ARIES_SIZE_TRIM) && (ARIES_SIZE_TRIM > 0)
#undef USE_ADVANCED_TPA
#undef USE_RANGEFINDER
#undef USE_RANGEFINDER_HCSR04
#undef USE_RANGEFINDER_NOOPLOOP
#undef USE_RANGEFINDER_TF
#undef USE_RANGEFINDER_UPT1
#undef USE_OPTICALFLOW_MT
#undef USE_LAUNCH_WING
#endif
