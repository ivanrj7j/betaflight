/*
 * Temporary M10 Betaflight Configurator profile specification.
 * Compile with ARIES_M10_GPS_BENCH so the default target keeps its own tests.
 * The M10 bench capture establishes UART2 receive at divisor 27 / nominal
 * 230400; it does not establish a working GNSS RX command path.
 */

#include "gtest/gtest.h"

#define ARIES_M10_STRINGIFY_RAW(value) #value
#define ARIES_M10_STRINGIFY(value) ARIES_M10_STRINGIFY_RAW(value)

extern "C" {
#include "../../main/platform.h"
#include "config/feature.h"
#include "drivers/bus_i2c.h"
#include "io/gps.h"
#include "io/serial.h"
#include "pg/gps.h"
#include "pg/pg.h"
}

TEST(AriesM10GpsBench, OptInProfile_RoutesGpsToUart2AndPreservesUart0Msp)
{
    // Arrange: this translation unit is compiled with the opt-in profile.
    // Act: inspect the resolved target contract after common_post.h.
    // Assert: Configurator remains on USB UART0; GNSS receive owns J5_1 RX2.
#ifndef ARIES_M10_GPS_BENCH
    FAIL() << "The M10 bench suite must compile with its opt-in profile";
#endif
#ifndef USE_GPS
    FAIL() << "The M10 bench profile must enable Betaflight GPS";
#endif
#ifndef USE_GPS_UBLOX
    FAIL() << "The captured M10 stream uses UBX NAV-PVT";
#endif
#ifndef USE_UART2
    FAIL() << "UART2 must receive GPS TX from J5_1";
#endif
#ifndef USE_MSP
    FAIL() << "Configurator needs MSP on UART0";
#endif
#ifdef GPS_UART
    EXPECT_EQ(GPS_UART, SERIAL_PORT_USART2);
#else
    FAIL() << "GPS_UART must select UART2";
#endif
#ifdef SERIALRX_UART
    EXPECT_EQ(SERIALRX_UART, SERIAL_PORT_USART1);
#else
    FAIL() << "The existing CRSF receiver must remain on UART1";
#endif
#ifdef UART2_RX_PIN
    EXPECT_STREQ(ARIES_M10_STRINGIFY(UART2_RX_PIN), "PB5");
#else
    FAIL() << "M10 TX must reach the PB5 / J5_1 receive pin";
#endif
#ifdef MSP_UART
    EXPECT_EQ(MSP_UART, SERIAL_PORT_UART0);
#else
    FAIL() << "MSP_UART must remain on USB UART0";
#endif
}

TEST(AriesM10GpsBench, OptInProfile_DoesNotEnableFlightNavigationOrNmea)
{
    // Arrange: USE_ACC remains enabled for ordinary board operation.
    // Act: inspect secondary feature macros after target/common_post.h.
    // Assert: displaying GPS must not silently compile rescue or NMEA paths.
#ifdef USE_GPS_RESCUE
    FAIL() << "GPS Rescue is outside this temporary display-only test";
#endif
#ifdef USE_GPS_NMEA
    FAIL() << "The tested M10 port emitted UBX only";
#endif
#if defined(USE_ALTITUDE_HOLD) || defined(USE_POSITION_HOLD) || defined(USE_FLIGHT_PLAN)
    FAIL() << "A GPS display test must not enable hold or mission control";
#endif
}

TEST(AriesM10GpsBench, FreshGpsConfig_UsesObservedPortAndDisablesAutoConfig)
{
    // Arrange: discard any stale in-RAM parameter-group state.
    // Act: apply the firmware's GPS defaults.
    // Assert: a first flash selects the observed port/baud and avoids CFG
    // commands. The separate startup test checks MON-VER polls and baud sweeps.
#ifdef USE_GPS
    pgResetAll();
    EXPECT_EQ(gpsConfig()->provider, GPS_UBLOX);
    EXPECT_EQ(gpsConfig()->gps_uart, SERIAL_PORT_USART2);
    EXPECT_EQ(gpsConfig()->gps_baud, BAUD_230400);
    EXPECT_EQ(gpsConfig()->autoConfig, GPS_AUTOCONFIG_OFF);
    EXPECT_EQ(gpsConfig()->autoBaud, GPS_AUTOBAUD_OFF);
    // The module emitted about 5 NAV-PVT frames/s during the bench test.
    // With autoConfig off, this parameter does not change the receiver rate.
#else
    FAIL() << "GPS parameter defaults are absent while USE_GPS is disabled";
#endif
}

TEST(AriesM10GpsBench, FreshFeatureMask_StartsGpsTaskForConfigurator)
{
    // Arrange: a new bench flash has no saved feature configuration.
    // Act: inspect its compiled default feature mask.
    // Assert: GPS is active so init.c and tasks.c start GPS and MSP_RAW_GPS
    // can report its position; rescue and telemetry are not opted in.
#ifdef DEFAULT_FEATURES
    EXPECT_NE(DEFAULT_FEATURES & FEATURE_GPS, 0u);
    EXPECT_EQ(DEFAULT_FEATURES & FEATURE_TELEMETRY, 0u);
#else
    FAIL() << "The test profile must explicitly enable GPS by default";
#endif
}

TEST(AriesM10GpsBench, Sku12040Compass_SelectsIst8310OnExternalI2c0Only)
{
    // Arrange: Holybro SKU12040 is the IST8310 10-pin variant. Its SCL/SDA
    // pins are separate from the GPS UART pins used in the successful test.
    // Act: resolve this opt-in target's compass and bus configuration.
    // Assert: a wrong driver or bus would silently leave Configurator without
    // compass data even though GPS fixes and coordinates still arrive.
#ifndef USE_MAG
    FAIL() << "The M10 test profile must include compass support";
#endif
#ifndef USE_MAG_SINGLE_DRIVER
    FAIL() << "The small ARIES build must select one compass driver";
#endif
#ifndef USE_MAG_IST8310
    FAIL() << "SKU12040 requires the IST8310 driver";
#endif
#ifdef USE_MAG_LIS3MDL
    FAIL() << "Keep the LIS3MDL source, but do not select it in the M10 build";
#endif
#ifdef MAG_I2C_INSTANCE
    EXPECT_EQ(MAG_I2C_INSTANCE, I2CDEV_0);
#else
    FAIL() << "The M10 compass must use external I2C0";
#endif
#ifdef I2C0_SCL_PIN
    EXPECT_STREQ(ARIES_M10_STRINGIFY(I2C0_SCL_PIN), "PB6");
#else
    FAIL() << "External I2C0 SCL must reach J10_12";
#endif
#ifdef I2C0_SDA_PIN
    EXPECT_STREQ(ARIES_M10_STRINGIFY(I2C0_SDA_PIN), "PB7");
#else
    FAIL() << "External I2C0 SDA must reach J10_10";
#endif
}
