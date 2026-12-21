/*
 * Holybro M10 receive-only bench contract. The user proved GPS TX -> ARIES
 * UART2 RX, but did not prove the receiver's RX command input. With automatic
 * configuration disabled, startup must read at the measured 230400 baud
 * without emitting UBX polls or sweeping away from that rate.
 */

#include <cstdint>
#include <sstream>
#include <string>
#include <vector>

#include "gtest/gtest.h"

extern "C" {
#include "platform.h"
#include "build/debug.h"
#include "drivers/system.h"
#include "drivers/time.h"
#include "fc/runtime_config.h"
#include "io/beeper.h"
#include "io/gps.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "pg/gps_rescue_multirotor.h"
#include "scheduler/scheduler.h"

static serialPort_t benchPort;
static uint32_t benchNowMs;
static unsigned benchTxBytes;
static unsigned benchBaudChanges;
static std::vector<uint8_t> benchRx;
static size_t benchRxOffset;

int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode;
const uint32_t baudRates[BAUD_COUNT] = {
    0, 9600, 19200, 38400, 57600, 115200, 230400, 250000,
    400000, 460800, 500000, 921600
};
PG_REGISTER(gpsRescueConfig_t, gpsRescueConfig, PG_GPS_RESCUE, 0);

timeMs_t millis(void) { return benchNowMs; }
timeUs_t micros(void) { return benchNowMs * 1000; }
uint32_t clockMicrosToCycles(uint32_t microseconds) { return microseconds * 100; }
uint32_t getCycleCounter(void) { return 0; }
void rescheduleTask(taskId_e, timeDelta_t) {}
void schedulerSetNextStateTime(timeDelta_t) {}
void beeper(beeperMode_e) {}
void ledToggle(int) {}
serialType_e serialType(serialPortIdentifier_e) { return SERIALTYPE_UART; }
serialPort_t *openSerialPort(serialPortIdentifier_e, serialPortFunction_e,
    serialReceiveCallbackPtr, void *, uint32_t baudRate, portMode_e, portOptions_e)
{
    benchPort.baudRate = baudRate;
    return &benchPort;
}
uint32_t serialRxBytesWaiting(const serialPort_t *) { return benchRx.size() - benchRxOffset; }
uint8_t serialRead(serialPort_t *) { return benchRx[benchRxOffset++]; }
bool isSerialTransmitBufferEmpty(const serialPort_t *) { return true; }
void serialWrite(serialPort_t *, uint8_t) { ++benchTxBytes; }
void serialWriteBuf(serialPort_t *, const uint8_t *, int count) { benchTxBytes += count; }
void serialPrint(serialPort_t *, const char *data)
{
    while (*data++) { ++benchTxBytes; }
}

static std::vector<uint8_t> capturedHex(const char *hex)
{
    std::istringstream input(hex);
    std::vector<uint8_t> bytes;
    unsigned value;
    while (input >> std::hex >> value) {
        bytes.push_back(static_cast<uint8_t>(value));
    }
    return bytes;
}
uint32_t serialGetBaudRate(serialPort_t *port) { return port->baudRate; }
void serialSetBaudRate(serialPort_t *port, uint32_t baudRate)
{
    ++benchBaudChanges;
    port->baudRate = baudRate;
}
}

TEST(AriesM10GpsStartup, AutoConfigOff_DoesNotTransmitOrSweepBaudWithoutReceiverReplies)
{
    // Arrange: no GNSS RX command path and no incoming bytes. The physical
    // capture established divisor 27, while 115200 produced undecodable bytes.
    pgResetAll();
    gpsConfigMutable()->provider = GPS_UBLOX;
    gpsConfigMutable()->gps_uart = SERIAL_PORT_USART2;
    gpsConfigMutable()->gps_baud = BAUD_230400;
    gpsConfigMutable()->autoConfig = GPS_AUTOCONFIG_OFF;
    gpsConfigMutable()->autoBaud = GPS_AUTOBAUD_OFF;
    benchNowMs = 0;
    benchTxBytes = 0;
    benchBaudChanges = 0;
    benchRx.clear();
    benchRxOffset = 0;
    gpsInit();
    ASSERT_EQ(benchPort.baudRate, 230400u);
    EXPECT_EQ(gpsData.state, GPS_STATE_RECEIVING_DATA);

    // Act: advance beyond both the three-poll detect window and the 2.5 s
    // lost-communication timeout, as if GPS TX were disconnected.
    for (benchNowMs = 0; benchNowMs <= 5000; benchNowMs += 100) {
        gpsUpdate(benchNowMs * 1000);
    }

    // Assert: a receive-only bench setup never sends MON-VER/CFG bytes or
    // changes UART2 baud while waiting for a packet.
    EXPECT_EQ(benchTxBytes, 0u);
    EXPECT_EQ(benchBaudChanges, 0u);
    EXPECT_EQ(benchPort.baudRate, 230400u);
}

TEST(AriesM10GpsStartup, PhysicalOutdoorNavPvt_ReachesGpsSolutionWithoutCommandReply)
{
    // Arrange: exact checksum-valid frame from the outdoor COM9 bench capture.
    // The receiver command input has not been proven, so there is no ACK or
    // MON-VER reply in this simulated wire stream.
    pgResetAll();
    gpsConfigMutable()->provider = GPS_UBLOX;
    gpsConfigMutable()->gps_uart = SERIAL_PORT_USART2;
    gpsConfigMutable()->gps_baud = BAUD_230400;
    gpsConfigMutable()->autoConfig = GPS_AUTOCONFIG_OFF;
    gpsConfigMutable()->autoBaud = GPS_AUTOBAUD_OFF;
    benchNowMs = 1000;
    benchTxBytes = 0;
    benchBaudChanges = 0;
    benchRxOffset = 0;
    benchRx = capturedHex(
        "B5 62 01 07 5C 00 20 F2 34 22 EA 07 0C 0C 0F 18 25 37 1F 00 00 00 10 FC E4 0B 03 01 AA 06 "
        "65 68 AB 2D 56 9D FE 05 B5 F0 FE FF 78 60 00 00 FD 0B 00 00 AC 1D 00 00 42 FE FF FF F8 FE FF FF "
        "74 00 00 00 07 02 00 00 CC 03 22 02 69 02 00 00 BD 3E 2F 00 21 01 00 00 5C 40 56 2F 00 00 00 00 "
        "00 00 00 00 86 A0");
    ASSERT_EQ(benchRx.size(), 100u);
    DISABLE_STATE(GPS_FIX);
    gpsInit();

    // Act: consume the full packet through the real GPS task and parser.
    gpsUpdate(benchNowMs * 1000);

    // Assert: a usable 3D solution reaches Betaflight with no command TX.
    EXPECT_EQ(benchRxOffset, benchRx.size());
    EXPECT_TRUE(STATE(GPS_FIX));
    EXPECT_EQ(gpsSol.numSat, 6u);
    EXPECT_EQ(gpsSol.llh.lat, 100572502);
    EXPECT_EQ(gpsSol.llh.lon, 766208101);
    EXPECT_EQ(benchTxBytes, 0u);
    EXPECT_EQ(benchBaudChanges, 0u);
    EXPECT_EQ(benchPort.baudRate, 230400u);
}

// =============================================================================
// Runtime Concurrency Audit Batch 4 — RT4-03 (Stale UBX Response Across Baud)
// =============================================================================

static std::vector<uint8_t> buildUbxMonVerFrame(const char *hwVersion)
{
    std::vector<uint8_t> frame = {
        0xB5, 0x62, // UBX sync
        0x0A, 0x04, // CLASS_MON, MSG_MON_VER
        0x28, 0x00, // 40-byte base payload (swVersion[30] + hwVersion[10])
    };
    frame.resize(6 + 40, 0);
    const char *sw = "ROM SPG 5.10";
    for (size_t i = 0; sw[i] != '\0' && i < 30; ++i) {
        frame[6 + i] = static_cast<uint8_t>(sw[i]);
    }
    for (size_t i = 0; hwVersion[i] != '\0' && i < 10; ++i) {
        frame[36 + i] = static_cast<uint8_t>(hwVersion[i]);
    }
    uint8_t ckA = 0;
    uint8_t ckB = 0;
    for (size_t i = 2; i < frame.size(); ++i) {
        ckA = static_cast<uint8_t>(ckA + frame[i]);
        ckB = static_cast<uint8_t>(ckB + ckA);
    }
    frame.push_back(ckA);
    frame.push_back(ckB);
    return frame;
}

TEST(AriesM10GpsStartup, AuditRt4_03_BaudSwitch_DiscardsPartialOldUbxMonVerFrame)
{
    // Arrange: Enable UBX auto-config baud sweep starting at 115200 baud.
    // Split a checksum-valid MON-VER (M10: "000A0000") across a baud transition,
    // mimicking a late partial frame left in the UBX parser / RX ring across
    // serialSetBaudRate() (which preserves buffered RX on ARIES).
    pgResetAll();
    gpsConfigMutable()->provider = GPS_UBLOX;
    gpsConfigMutable()->gps_uart = SERIAL_PORT_USART2;
    gpsConfigMutable()->gps_baud = BAUD_115200;
    gpsConfigMutable()->autoConfig = GPS_AUTOCONFIG_ON;
    gpsConfigMutable()->autoBaud = GPS_AUTOBAUD_ON;
    benchNowMs = 0;
    benchTxBytes = 0;
    benchBaudChanges = 0;
    benchRxOffset = 0;
    const auto monVer = buildUbxMonVerFrame("000A0000");
    ASSERT_EQ(monVer.size(), 48u);
    benchRx.assign(monVer.begin(), monVer.begin() + 24);
    gpsInit();
    ASSERT_EQ(gpsData.state, GPS_STATE_DETECT_BAUD);

    // Feed first half of MON-VER at the initial baud rate.
    gpsUpdate(benchNowMs * 1000);
    ASSERT_EQ(benchRxOffset, 24u);

    // Advance until gpsConfigureUblox() steps to the next baud rate.
    for (int step = 0; step < 25 && benchBaudChanges == 0u; ++step) {
        benchNowMs += 100;
        gpsUpdate(benchNowMs * 1000);
    }
    ASSERT_EQ(benchBaudChanges, 1u) << "Expected UBX baud detection to advance to next baud rate";
    ASSERT_EQ(gpsData.state, GPS_STATE_DETECT_BAUD);

    // Act: Deliver the remaining half of the OLD baud rate's MON-VER frame right
    // after the rate switch, with no response generated at the new rate.
    benchRx.insert(benchRx.end(), monVer.begin() + 24, monVer.end());
    benchNowMs += 10;
    gpsUpdate(benchNowMs * 1000);

    // Assert: Stale partial response from the previous baud rate must NOT advance
    // detection to GPS_STATE_CHANGE_BAUD on the wrong new rate.
    EXPECT_EQ(gpsData.state, GPS_STATE_DETECT_BAUD)
        << "RT4-03: Partial old MON-VER survived baud switch and falsely confirmed the new baud rate";

    // Real-world flight consequence:
    // Firmware locks onto the wrong UART baud rate after attributing a stale
    // MON-VER response from the prior rate to the newly selected speed.
}
