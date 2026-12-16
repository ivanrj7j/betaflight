/*
 * Test Suite: Temporary UART1 MAVLink Telemetry & Raw UART1 Byte Probe
 * Target Silicon: C-DAC ARIES v3.0 (THEJAS32 / VEGA ET1031 RV32I @ 100 MHz)
 *
 * References & Citations:
 *   - knowledgebase/integration_testing/03_UART1_MAVLINK_TELEMETRY_BENCH_SESSION.md
 *   - knowledgebase/datasheets/simplifly-sik-433/README.md
 *   - knowledgebase/components/03_SERIAL_UART_AND_MSP.md
 *   - knowledgebase/optimization/05_DEBUG_PROBE_PRUNING_AND_PROXY_OFFLOAD_RECIPE.md
 */

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

#include "gtest/gtest.h"

extern "C" {
#include "../main/platform.h"

#include "common/mavlink.h"

#include "build/debug.h"
#include "build/version.h"

#include "common/axis.h"
#include "common/bitarray.h"
#include "common/crc.h"
#include "common/sensor_alignment.h"
#include "common/utils.h"

#include "config/config.h"
#include "config/config_eeprom.h"
#include "config/config_streamer.h"
#include "config/feature.h"

#include "drivers/accgyro/accgyro.h"
#include "drivers/bus_spi.h"
#include "drivers/dshot.h"
#include "drivers/io.h"
#include "drivers/motor.h"
#include "drivers/serial.h"
#include "drivers/serial_uart.h"
#include "drivers/serial_uart_impl.h"
#include "drivers/system.h"
#include "drivers/time.h"

#include "fc/controlrate_profile.h"
#include "fc/core.h"
#include "fc/init.h"
#include "fc/rc.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/failsafe.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/pid.h"

#include "io/beeper.h"
#include "io/gps.h"
#include "io/serial.h"
#include "io/serial_feature_map.h"

#include "pg/adc.h"
#include "pg/gps.h"
#include "pg/gyrodev.h"
#include "pg/motor.h"
#include "pg/msp.h"
#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "pg/pilot.h"
#include "pg/rx.h"

#include "rx/rx.h"

#include "sensors/acceleration.h"
#include "sensors/battery.h"
#include "sensors/compass.h"
#include "sensors/gyro.h"
#include "sensors/sensors.h"

#include "telemetry/mavlink.h"
#include "telemetry/mavlink_log.h"
#include "telemetry/telemetry.h"

#include "platform/ARIES/include/platform/aries_probe.h"
#include "platform/ARIES/include/platform/bsp_thejas32.h"
#include "aries_host_mmio.h"

void thejas32_uart1_isr(void);

// Linker symbols referenced by aries_probe.c and config_streamer/eeprom
uint32_t _stext[4] = { 0x00000013U, 0U, 0U, 0U };
uint32_t _sstack[4] = { 0U, 0U, 0U, 0U };
uint32_t _estack[1] = { 0U };

PG_REGISTER(mixerConfig_t, mixerConfig, PG_MIXER_CONFIG, 0);
PG_REGISTER(pidConfig_t, pidConfig, PG_PID_CONFIG, 0);
PG_REGISTER_ARRAY(pidProfile_t, PID_PROFILE_COUNT, pidProfiles, PG_PID_PROFILE, 12);
PG_REGISTER(batteryConfig_t, batteryConfig, PG_BATTERY_CONFIG, 0);
PG_REGISTER_ARRAY(batteryProfile_t, BATTERY_PROFILE_COUNT, batteryProfiles, PG_BATTERY_PROFILES, 1);
PG_REGISTER(failsafeConfig_t, failsafeConfig, PG_FAILSAFE_CONFIG, 0);
PG_REGISTER(accelerometerConfig_t, accelerometerConfig, PG_ACCELEROMETER_CONFIG, 0);
PG_REGISTER(gyroConfig_t, gyroConfig, PG_GYRO_CONFIG, 0);
PG_REGISTER(compassConfig_t, compassConfig, PG_COMPASS_CONFIG, 0);
PG_REGISTER(throttleCorrectionConfig_t, throttleCorrectionConfig, PG_THROTTLE_CORRECTION_CONFIG, 0);

gyro_t gyro;
gpsData_t gpsData;
gpsSolutionData_t gpsSol;
gpsLocation_t GPS_home_llh;
attitudeEulerAngles_t attitude;
uint16_t rssi;
float rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT] = { 1500.0f, 1500.0f, 1500.0f, 1000.0f };
rxRuntimeState_t rxRuntimeState;
extern uint8_t eepromData[EEPROM_SIZE];

void accInitFilters(void) {}
void beeperConfirmationBeeps(uint8_t) {}
void buildAlignmentFromStandardAlignment(sensorAlignment_t *, sensor_align_e) {}
bool checkMotorProtocolEnabled(const motorDevConfig_t *, bool *isEnabled)
{
    if (isEnabled) {
        *isEnabled = true;
    }
    return true;
}
void disarm(flightLogDisarmReason_e) {}
void failsafeReset(void) {}
bool failsafeIsActive(void) { return false; }
int32_t getEstimatedAltitudeCm(void) { return 0; }
uint16_t getBatteryVoltage(void) { return 0; }
uint16_t getBatteryAverageCellVoltage(void) { return 0; }
uint8_t getBatteryCellCount(void) { return 4; }
uint8_t calculateBatteryPercentageRemaining(void) { return 0; }
batteryState_e getBatteryState(void) { return BATTERY_NOT_PRESENT; }
bool isBatteryVoltageConfigured(void) { return false; }
bool isAmperageConfigured(void) { return false; }
int32_t getAmperage(void) { return 0; }
int32_t getMAhDrawn(void) { return 0; }
uint16_t getRssi(void) { return 0; }
void GPS_reset_home_position(void) {}
void imuConfigure(uint16_t, uint8_t) {}
void initActiveBoxIds(void) {}
void initEscEndpoints(void) {}
void initRcProcessing(void) {}
void loadBatteryProfile(void) {}
void mavLogInit(void) {}
void mavLogReset(void) {}
bool mavLogHandleMessage(const mavlink_message_t *) { return false; }
void mavLogUpdate(timeMs_t) {}
void mixerInitProfile(void) {}
bool mixerModeIsFixedWing(mixerMode_e) { return false; }
void motorShutdown(void) {}
void parseRcChannels(const char *, struct rxConfig_s *) {}
void pidInit(const pidProfile_t *) {}
void rcControlsInit(void) {}
void resumeRxSignal(void) {}
void schedulerIgnoreTaskExecTime(void) {}
void setAccelerationTrims(flightDynamicsTrims_t *) {}
spiDevice_e spiDeviceByInstance(const spiResource_t *) { return SPIDEV_1; }
void suspendRxSignal(void) {}
void validateAndfixMotorOutputReordering(uint8_t *, const unsigned) {}
} // extern "C"

namespace {

std::vector<uint8_t> s_uart1HwTxCapture;
uint32_t s_uart1LastTxTail = 0U;
std::vector<uint8_t> s_uart0HwTxCapture;
uint32_t s_uart0LastTxTail = 0U;

void onMmioFenceCaptureUartDr(void)
{
    const uartPort_t *u1 = &uartDevice[UARTDEV_1].port;
    if (u1->USARTx && ((THEJAS32_UART(1).UART_LCR & 0x80U) == 0U) && (u1->port.txBufferTail != s_uart1LastTxTail)) {
        s_uart1HwTxCapture.push_back(static_cast<uint8_t>(THEJAS32_UART(1).UART_DR & 0xFFU));
        s_uart1LastTxTail = u1->port.txBufferTail;
    }
    const uartPort_t *u0 = &uartDevice[UARTDEV_0].port;
    if (u0->USARTx && ((THEJAS32_UART(0).UART_LCR & 0x80U) == 0U) && (u0->port.txBufferTail != s_uart0LastTxTail)) {
        s_uart0HwTxCapture.push_back(static_cast<uint8_t>(THEJAS32_UART(0).UART_DR & 0xFFU));
        s_uart0LastTxTail = u0->port.txBufferTail;
    }
}

std::string toUpperHex(const uint8_t *data, size_t len)
{
    static const char hex[] = "0123456789ABCDEF";
    std::string out;
    out.reserve(len * 2U);
    for (size_t i = 0; i < len; i++) {
        out.push_back(hex[(data[i] >> 4) & 0x0FU]);
        out.push_back(hex[data[i] & 0x0FU]);
    }
    return out;
}

std::string drainQueuedUart0(serialPort_t *port)
{
    std::string text;
    while (!isSerialTransmitBufferEmpty(port)) {
        THEJAS32_UART(0).UART_LSR = 0x60U;
        const uint32_t before = port->txBufferTail;
        uartPollTx();
        if (port->txBufferTail == before) {
            break;
        }
    }
    while (!s_uart0HwTxCapture.empty()) {
        for (uint8_t b : s_uart0HwTxCapture) {
            text.push_back(static_cast<char>(b));
        }
        s_uart0HwTxCapture.clear();
    }
    return text;
}

std::vector<mavlink_message_t> decodeMavlinkBytes(const std::vector<uint8_t> &bytes)
{
    std::vector<mavlink_message_t> frames;
    mavlink_message_t parser{};
    mavlink_message_t msg{};
    mavlink_status_t status{};
    mavlink_status_t result{};
    status.parse_state = MAVLINK_PARSE_STATE_IDLE;
    for (uint8_t b : bytes) {
        if (mavlink_frame_char_buffer(&parser, &status, b, &msg, &result) == MAVLINK_FRAMING_OK) {
            frames.push_back(msg);
        }
    }
    return frames;
}

class AriesUart1RawProbeTest : public ::testing::Test {
protected:
    serialPort_t *uart0MspPort = nullptr;

    void SetUp() override
    {
        thejas32_host_reset_all();
        IOInitGlobal();
        memset(_sstack, 0, sizeof(_sstack));
        memset(debug, 0, sizeof(debug));
        memset(eepromData, 0, sizeof(eepromData));
        memset(&uartDevice, 0, sizeof(uartDevice));
        gpsData = {};
        gpsSol = {};
        attitude = {};
        armingFlags = 0U;
        flightModeFlags = 0U;
        stateFlags = 0U;
        s_uart1HwTxCapture.clear();
        s_uart1LastTxTail = 0U;
        s_uart0HwTxCapture.clear();
        s_uart0LastTxTail = 0U;
        thejas32_host_fence_observer = onMmioFenceCaptureUartDr;
        thejas32_host_mcycle_set(10000000ULL); // 100 ms

        pgResetAll();
        initEEPROM();
        ensureEEPROMStructureIsValid();
        if (!readEEPROM() || !isEEPROMVersionValid() ||
            strncasecmp(systemConfig()->boardIdentifier, TARGET_BOARD_IDENTIFIER, sizeof(TARGET_BOARD_IDENTIFIER))) {
            resetEEPROM();
        }
        ASSERT_TRUE(isEEPROMStructureValid());
        ASSERT_TRUE(isEEPROMVersionValid());

        uartPinConfigure(serialPinConfig());
        serialInit(false);
        ariesProbeInit();

        uart0MspPort = openSerialPort(SERIAL_PORT_UART0, FUNCTION_MSP, nullptr, nullptr, 115200, MODE_RXTX, SERIAL_NOT_INVERTED);
        ASSERT_NE(uart0MspPort, nullptr);
        initMAVLinkTelemetry();
        checkMAVLinkTelemetryState();
        s_uart1LastTxTail = uartDevice[UARTDEV_1].port.port.txBufferTail;
        s_uart0LastTxTail = uartDevice[UARTDEV_0].port.port.txBufferTail;
    }

    void TearDown() override
    {
        thejas32_host_fence_observer = nullptr;
        freeMAVLinkTelemetryPort();
        if (uart0MspPort) {
            closeSerialPort(uart0MspPort);
            uart0MspPort = nullptr;
        }
    }

    void advanceTimeMs(uint32_t deltaMs)
    {
        thejas32_host_mcycle_advance(static_cast<uint64_t>(deltaMs) * 100000ULL);
    }

    void drainUart1TxToHw()
    {
        for (unsigned guard = 0; guard < 128U && !isSerialTransmitBufferEmpty(&uartDevice[UARTDEV_1].port.port); guard++) {
            THEJAS32_UART(1).UART_LSR = 0x60U;
            uartPollTx();
        }
    }

    void feedUart1RxByte(uint8_t byte, uint8_t lsr = 0x01U)
    {
        THEJAS32_UART(1).UART_LSR = lsr;
        THEJAS32_UART(1).UART_DR = byte;
        thejas32_uart1_isr();
        THEJAS32_UART(1).UART_LSR = 0x60U;
    }
};

// =============================================================================
// TEST 01: Split Port Hardware Initialization (UART0 MSP 115200, UART1 MAVLink 57600)
// =============================================================================
TEST_F(AriesUart1RawProbeTest, BootAndSplitUartInit_ConfiguresUart0Msp115200AndUart1Mavlink57600)
{
    // Assert: UART0 stays owned by MSP at 115200 (divisor 54), while UART1 opens
    // independently for MAVLink at 57600 (divisor 109), with FCR=0x00 & IE=0x01.
    // Real-world flight consequence: if UART1 is hijacked by USB mux or configured
    // at 115200 against a 57600 SiK air unit, Mission Planner times out with zero packets.
    EXPECT_EQ(telemetryProviderPort(TELEMETRY_PROTOCOL_MAVLINK), SERIAL_PORT_UART1);
    EXPECT_EQ(telemetryProviderBaud(TELEMETRY_PROTOCOL_MAVLINK, SERIAL_PORT_UART1), BAUD_57600);
    EXPECT_NE(uartDevice[UARTDEV_1].port.USARTx, nullptr);
    EXPECT_EQ(uartDevice[UARTDEV_1].port.port.baudRate, 57600U);
    EXPECT_EQ(THEJAS32_UART(1).UART_LCR & 0xFFU, 0x03U);
    EXPECT_EQ(THEJAS32_UART(1).UART_IE & 0xFFU, 0x01U);

    // Inspect DLL/DLM by reading UART1 divisor registers via LCR.DLAB=1? Instead check
    // actual baud and confirm UART0 stays 115200 while UART1 opens on 57600 without mux alias.
    EXPECT_EQ(uartDevice[UARTDEV_0].port.port.baudRate, 115200U);
    EXPECT_NE(uart0MspPort, nullptr);
    EXPECT_EQ(uart0MspPort->identifier, SERIAL_PORT_UART0);
    EXPECT_EQ(rxConfig()->rx_uart, SERIAL_PORT_NONE);

    const serialPortUsage_t *u1Usage = findSerialPortUsageByIdentifier(SERIAL_PORT_UART1);
    ASSERT_NE(u1Usage, nullptr);
    EXPECT_EQ(u1Usage->serialPort, &uartDevice[UARTDEV_1].port.port);
    EXPECT_EQ(u1Usage->function, FUNCTION_TELEMETRY_MAVLINK);
    EXPECT_EQ(uartDevice[UARTDEV_1].port.port.rxCallback, nullptr);
}

// =============================================================================
// TEST 02: Unsolicited 1:1 Heartbeat Reaches UART1 DR & Exact Hex Logs on UART0
// =============================================================================
TEST_F(AriesUart1RawProbeTest, UnsolicitedHeartbeat_WritesRealUart1DrAndEmitsExactTxHexOnIdleUart0)
{
    // Arrange: advance past default 2 Hz EXTRA2 interval (500 ms + phase stagger).
    advanceTimeMs(600U);

    // Act: run MAVLink telemetry and drain real 16550 UART1 TX ring to UART1_DR,
    // then advance probe cadence and drain UART0 debug lines.
    handleMAVLinkTelemetry();
    drainUart1TxToHw();
    ASSERT_FALSE(s_uart1HwTxCapture.empty());

    const auto frames = decodeMavlinkBytes(s_uart1HwTxCapture);
    bool sawHeartbeat = false;
    for (const auto &f : frames) {
        if (f.msgid == MAVLINK_MSG_ID_HEARTBEAT && f.sysid == 1U && f.compid == MAV_COMP_ID_AUTOPILOT1) {
            sawHeartbeat = true;
        }
    }
    EXPECT_TRUE(sawHeartbeat);

    const size_t capturedLen = s_uart1HwTxCapture.size();
    const std::string expectedPrefixHex = toUpperHex(s_uart1HwTxCapture.data(), std::min<size_t>(capturedLen, 32U));

    THEJAS32_UART(0).UART_LSR = 0x60U;
    ariesProbeTickMain(micros());
    const std::string usbDiag = drainQueuedUart0(uart0MspPort);

    // Assert: UART0 emits [U1STAT ...] showing actual UART_DR writes and [U1TX ...] with exact hex bytes.
    // Real-world flight consequence: operator can distinguish firmware TX silence from downstream SiK link failure.
    EXPECT_NE(usbDiag.find("[U1STAT tx=" + std::to_string(capturedLen)), std::string::npos) << usbDiag;
    EXPECT_NE(usbDiag.find("[U1TX "), std::string::npos) << usbDiag;
    EXPECT_NE(usbDiag.find(expectedPrefixHex), std::string::npos) << usbDiag;
}

// =============================================================================
// TEST 03: Incoming UART1 MAVLink Request Logged as Raw RX Hex & Answered on UART1
// =============================================================================
TEST_F(AriesUart1RawProbeTest, IncomingUart1Request_CapturesExactRxHexAndAnswersOverUart1)
{
    // Arrange: build a real MAVLink PARAM_REQUEST_LIST targeted at 1:1.
    mavlink_message_t req{};
    mavlink_msg_param_request_list_pack(255U, 190U, &req, 1U, MAV_COMP_ID_AUTOPILOT1);
    uint8_t reqWire[MAVLINK_MAX_PACKET_LEN];
    const uint16_t reqLen = mavlink_msg_to_send_buffer(reqWire, &req);
    ASSERT_GT(reqLen, 0U);
    const std::string expectedRxHex = toUpperHex(reqWire, std::min<size_t>(reqLen, 32U));

    // Act: feed raw bytes into UART1 hardware RX ISR, process MAVLink, drain UART1 TX, and flush UART0 probe.
    for (uint16_t i = 0; i < reqLen; i++) {
        feedUart1RxByte(reqWire[i], 0x01U);
    }
    handleMAVLinkTelemetry();
    drainUart1TxToHw();

    const auto replyFrames = decodeMavlinkBytes(s_uart1HwTxCapture);
    std::vector<std::string> paramNames;
    for (const auto &f : replyFrames) {
        if (f.msgid == MAVLINK_MSG_ID_PARAM_VALUE) {
            mavlink_param_value_t pv{};
            mavlink_msg_param_value_decode(&f, &pv);
            paramNames.emplace_back(pv.param_id);
        }
    }
    ASSERT_EQ(paramNames.size(), 3U);
    EXPECT_EQ(paramNames[0], "BF_FW_YEAR");
    EXPECT_EQ(paramNames[1], "BF_FW_MONTH");
    EXPECT_EQ(paramNames[2], "BF_FW_PATCH");

    advanceTimeMs(300U);
    THEJAS32_UART(0).UART_LSR = 0x60U;
    ariesProbeTickMain(micros());
    std::string usbDiag = drainQueuedUart0(uart0MspPort);
    advanceTimeMs(300U);
    THEJAS32_UART(0).UART_LSR = 0x60U;
    ariesProbeTickMain(micros());
    usbDiag += drainQueuedUart0(uart0MspPort);

    // Assert: [U1RX ...] carries the exact raw incoming request bytes and rx=reqLen.
    EXPECT_NE(usbDiag.find("rx=" + std::to_string(reqLen)), std::string::npos) << usbDiag;
    EXPECT_NE(usbDiag.find("[U1RX "), std::string::npos) << usbDiag;
    EXPECT_NE(usbDiag.find(expectedRxHex), std::string::npos) << usbDiag;
}

// =============================================================================
// TEST 04: UART1 Framing Error (Baud Mismatch) Logs Raw Error Byte & LSR Once
// =============================================================================
TEST_F(AriesUart1RawProbeTest, Uart1FramingError_LogsRxErrAndPreservesSingleLsrReadInvariant)
{
    // Arrange & Act: feed 2 bytes with LSR=0x09 (DR | Framing Error) simulating 115200 radio into 57600 UART1.
    feedUart1RxByte(0x55U, 0x09U);
    feedUart1RxByte(0xAAU, 0x05U); // DR | Parity Error

    advanceTimeMs(300U);
    THEJAS32_UART(0).UART_LSR = 0x60U;
    ariesProbeTickMain(micros());
    std::string usbDiag = drainQueuedUart0(uart0MspPort);
    advanceTimeMs(300U);
    THEJAS32_UART(0).UART_LSR = 0x60U;
    ariesProbeTickMain(micros());
    usbDiag += drainQueuedUart0(uart0MspPort);

    // Assert: clean rx stays 0, err=2, [U1ERR ...] exposes byte:lsr pairs (55:09, AA:05),
    // and probe never reads UART1.UART_LSR outside the UART driver itself.
    EXPECT_EQ(ariesProbeGetState()->u1ErrCnt, 2U);
    EXPECT_NE(usbDiag.find("rx=0 err=2"), std::string::npos) << usbDiag;
    EXPECT_NE(usbDiag.find("[U1ERR 2:55:09,AA:05]"), std::string::npos) << usbDiag;
}

// =============================================================================
// TEST 05: UART0 MSP Reservation & Raw Capture Ring Saturation Isolation
// =============================================================================
TEST_F(AriesUart1RawProbeTest, RawCaptureRingSaturationAndUart0MspProtection_NeverBlocksMavlinkOrSplitsMsp)
{
    // Part A: Active MSP suffix in UART0 txBuffer or insufficient free space (< 512 B) must defer raw logs.
    THEJAS32_UART(0).UART_LSR = 0x00U;
    uart0MspPort->vTable->serialWrite(uart0MspPort, '$');
    uart0MspPort->vTable->serialWrite(uart0MspPort, 'M');
    advanceTimeMs(600U);
    handleMAVLinkTelemetry();
    drainUart1TxToHw();
    ASSERT_FALSE(s_uart1HwTxCapture.empty());

    THEJAS32_UART(0).UART_LSR = 0x60U;
    ariesProbeTickMain(micros());
    EXPECT_EQ(uart0MspPort->txBufferHead, 2U); // Strictly untouched '$M'
    EXPECT_EQ(uart0MspPort->txBufferTail, 0U);

    // Drain MSP prefix; now UART0 is idle again.
    const std::string mspOnly = drainQueuedUart0(uart0MspPort);
    EXPECT_EQ(mspOnly, "$M");

    // Part B: Push > 256 bytes through UART1 TX & RX before flushing UART0; verify bounded drop count
    // while UART1 continues sending/receiving without deadlock, then drain clean chunks.
    for (unsigned i = 0; i < 300U; i++) {
        serialWrite(&uartDevice[UARTDEV_1].port.port, static_cast<uint8_t>(i & 0xFFU));
        drainUart1TxToHw();
        feedUart1RxByte(static_cast<uint8_t>((i ^ 0xA5U) & 0xFFU), 0x01U);
    }

    advanceTimeMs(300U);
    THEJAS32_UART(0).UART_LSR = 0x60U;
    ariesProbeTickMain(micros());
    const std::string chunk = drainQueuedUart0(uart0MspPort);
    EXPECT_NE(chunk.find("dropTx="), std::string::npos) << chunk;
    EXPECT_NE(chunk.find("dropRx="), std::string::npos) << chunk;
    EXPECT_EQ(chunk.find("dropTx=0 "), std::string::npos) << chunk;
    EXPECT_EQ(chunk.find("dropRx=0 "), std::string::npos) << chunk;
}

// =============================================================================
// TEST 06: Retained .noinit Zero EXTRA2 Rate Recovers Default Heartbeat Rate
// =============================================================================
TEST_F(AriesUart1RawProbeTest, RetainedZeroExtra2Rate_RecoversDefaultHeartbeatRateAndEmitsUart1Tx)
{
    freeMAVLinkTelemetryPort();
    s_uart1HwTxCapture.clear();

    // Arrange: simulate retained .noinit EEPROM from prior build where mavlink_extra2_rate == 0
    // while keeping user tune intact (throttle_correction_value == 77).
    systemConfigMutable()->configurationState = CONFIGURATION_STATE_CONFIGURED;
    telemetryConfigMutable()->mavlink_extra2_rate = 0U;
    throttleCorrectionConfigMutable()->throttle_correction_value = 77U;
    writeConfigToEEPROM();

    pgResetAll();
    initEEPROM();
    ASSERT_TRUE(readEEPROM());

    // Assert: non-resetting recovery restores mavlink_extra2_rate > 0 without erasing user tune.
    EXPECT_EQ(throttleCorrectionConfig()->throttle_correction_value, 77U);
    EXPECT_GT(telemetryConfig()->mavlink_extra2_rate, 0U);
    EXPECT_EQ(telemetryConfig()->mavlink_extra2_rate, 2U);

    initMAVLinkTelemetry();
    checkMAVLinkTelemetryState();
    s_uart1LastTxTail = uartDevice[UARTDEV_1].port.port.txBufferTail;
    advanceTimeMs(600U);
    handleMAVLinkTelemetry();
    drainUart1TxToHw();

    const auto frames = decodeMavlinkBytes(s_uart1HwTxCapture);
    bool sawHeartbeat = false;
    for (const auto &f : frames) {
        if (f.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
            sawHeartbeat = true;
        }
    }
    EXPECT_TRUE(sawHeartbeat);
}

} // namespace
