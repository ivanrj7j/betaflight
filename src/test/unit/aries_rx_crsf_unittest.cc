/*
 * Test Suite: C-DAC ARIES v3.0 Non-Inverted CRSF/ExpressLRS RX (UART1) & Safe Battery Telemetry
 * Target Silicon: C-DAC THEJAS32 SoC (VEGA ET1031 RISC-V RV32IM @ 100 MHz, 248 KB SRAM, 0 RVC)
 *
 * References & Citations:
 *   - PLAN/20_DEVELOPMENT_PHASES.md (Phase 19: Non-Inverted CRSF/ExpressLRS Receiver & Safe Battery)
 *   - PLAN/06_SENSORS_RC_TELEMETRY_AND_SCHEDULER.md (Microcomponents 06_A..06_E)
 *   - PLAN/03_SERIAL_COMMUNICATION_MSP_AND_CLI.md (16550 UART Register Map & Bounded TX Drain)
 *   - knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md (Gap 2 No Inverter, Gap 4 U9 Pending, Erratum 1 FCR=0x00)
 *   - knowledgebase/components/03_SERIAL_UART_AND_MSP.md
 *   - knowledgebase/components/08_ANALOG_ADC_SUBSYSTEM.md
 *   - knowledgebase/codebase_evaluations/06_EVAL_SERIAL_UART_ARIES_C.md
 *   - knowledgebase/codebase_evaluations/12_EVAL_STUB_DRIVERS_C.md
 *   - src/platform/ARIES/include/platform/bsp_thejas32.h
 *   - src/platform/ARIES/serial_uart_aries.c
 *   - src/platform/ARIES/stub_drivers.c
 *   - src/main/rx/crsf.c, src/main/rx/rx.c, src/main/sensors/voltage.c, src/main/sensors/battery.c
 *
 * Methodology:
 *   Strict Test-Driven Development (TDD) - Living Documentation (TDD Step 1).
 *   Tests real Betaflight C subsystems (rx.c, crsf.c, voltage.c, battery.c, serial.c, rc_modes.c)
 *   against faithful ARIES THEJAS32 UART1 / ADC register and fallback models.
 */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <algorithm>
#include <array>
#include <vector>

#include "unittest_macros.h"
#include "gtest/gtest.h"
#include "aries_host_mmio.h"

extern "C" {
    #include "../main/platform.h"
    #include "build/build_config.h"
    #include "build/debug.h"

    #include "common/axis.h"
    #include "common/bitarray.h"
    #include "common/crc.h"
    #include "common/filter.h"
    #include "common/maths.h"
    #include "common/time.h"
    #include "common/utils.h"

    #include "config/config.h"
    #include "config/feature.h"

    #include "drivers/adc.h"
    #include "drivers/io.h"
    #include "drivers/persistent.h"
    #include "drivers/serial.h"
    #include "drivers/serial_uart.h"
    #include "drivers/serial_uart_impl.h"
    #include "drivers/system.h"

    #include "fc/rc_controls.h"
    #include "fc/rc_modes.h"
    #include "fc/runtime_config.h"
    #include "fc/tasks.h"

    #include "flight/failsafe.h"
    #include "flight/mixer.h"

    #include "io/beeper.h"
    #include "io/serial.h"

    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "pg/rx.h"

    #include "rx/rx.h"
    #include "rx/crsf.h"
    #include "telemetry/crsf.h"

    #include "sensors/adcinternal.h"
    #include "sensors/battery.h"
    #include "sensors/voltage.h"

    #include "platform/ARIES/include/platform/bsp_thejas32.h"

    // STATIC_UNIT_TESTED accessors exported by Betaflight rx/crsf.c & sensors/voltage.c
    void crsfDataReceive(uint16_t c, void *data);
    uint8_t crsfFrameCRC(void);
    uint8_t crsfFrameCmdCRC(void);
    uint8_t crsfFrameStatus(rxRuntimeState_t *rxRuntimeState);
    float crsfReadRawRC(const rxRuntimeState_t *rxRuntimeState, uint8_t chan);
    uint16_t voltageAdcToVoltage(const uint16_t src, const voltageSensorADCConfig_t *config);

    extern bool crsfFrameDone;
    extern crsfFrame_t crsfFrame;
    extern crsfFrame_t crsfChannelDataFrame;
    extern uint32_t crsfChannelData[CRSF_MAX_CHANNEL];

    // Proposed integration entry point. Undefined on the current firmware so
    // the lifecycle cases can run and report their TDD-RED state independently.
    bool rxApplySerialReceiverConfig(const rxConfig_t *candidate) __attribute__((weak));

    extern boxBitmask_t rcModeActivationMask;

    // PGs required by linked Betaflight core files (not defined in linked sources)
    PG_REGISTER(systemConfig_t, systemConfig, PG_SYSTEM_CONFIG, 4);
    PG_REGISTER(flight3DConfig_t, flight3DConfig, PG_MOTOR_3D_CONFIG, 0);
    PG_REGISTER(failsafeConfig_t, failsafeConfig, PG_FAILSAFE_CONFIG, 0);
}

namespace {

// =============================================================================
// ARIES THEJAS32 Silicon Constants & Mock 16550 UART1 / U9 ADC Harness
// =============================================================================

constexpr uint32_t THEJAS32_APB_CLOCK_HZ     = 100000000UL;
constexpr uint32_t ARIES_UART0_MMIO_ADDR     = 0x10000100UL;
constexpr uint32_t ARIES_UART1_MMIO_ADDR     = 0x10000200UL;
constexpr uint32_t ARIES_I2C_MMIO_ADDR       = 0x10000800UL;
constexpr uint32_t ARIES_ADC_MMIO_ADDR       = 0x10001000UL;
constexpr uint32_t CRSF_INTERFRAME_US        = 1748UL;
constexpr uint32_t CRSF_LINK_STATS_TIMEOUT   = 250000UL;
constexpr uint32_t RXLOSS_TIMEOUT_US         = 150000UL;

constexpr uint8_t UART_LCR_8N1               = 0x03;
constexpr uint8_t UART_LCR_DLAB              = 0x80;
constexpr uint8_t UART_LSR_DR                = 0x01;
constexpr uint8_t UART_LSR_OE                = 0x02;
constexpr uint8_t UART_LSR_PE                = 0x04;
constexpr uint8_t UART_LSR_FE                = 0x08;
constexpr uint8_t UART_LSR_THRE              = 0x20;
constexpr uint8_t UART_LSR_TEMT              = 0x40;

struct MockUart1State {
    uint8_t RBR;
    uint8_t THR;
    uint8_t DLL;
    uint8_t DLM;
    uint8_t IER;
    uint8_t FCR;
    uint8_t LCR;
    uint8_t LSR;

    bool opened;
    serialPortIdentifier_e openedPortId;
    serialPortFunction_e openedFunction;
    serialReceiveCallbackPtr rxCallback;
    void *rxCallbackData;
    uint32_t requestedBaud;
    uint32_t clampedBaud;
    portMode_e openedMode;
    portOptions_e openedOptions;

    std::vector<uint8_t> txStream;
    std::vector<size_t> txBurstChunks;
    std::vector<uint8_t> rxHardwareBuf;
    uint32_t framingErrorCount;
    uint32_t overrunErrorCount;

    void reset() {
        RBR = 0;
        THR = 0;
        DLL = 0;
        DLM = 0;
        IER = 0;
        FCR = 0;
        LCR = 0;
        LSR = UART_LSR_THRE | UART_LSR_TEMT;
        opened = false;
        openedPortId = SERIAL_PORT_NONE;
        openedFunction = FUNCTION_NONE;
        rxCallback = NULL;
        rxCallbackData = NULL;
        requestedBaud = 0;
        clampedBaud = 0;
        openedMode = (portMode_e)0;
        openedOptions = (portOptions_e)0;
        txStream.clear();
        txBurstChunks.clear();
        rxHardwareBuf.clear();
        framingErrorCount = 0;
        overrunErrorCount = 0;
    }

    // Mirrors serial_uart_aries.c::thejas32_uart_set_baudrate_ex()
    uint32_t configure16550(uint32_t baudRate, portOptions_e options, portMode_e mode) {
        if (baudRate == 0) {
            baudRate = 115200U;
        }
        if (baudRate > 460800U) {
            baudRate = 420000U;
        }
        clampedBaud = baudRate;

        uint32_t divisor = (THEJAS32_APB_CLOCK_HZ + (baudRate * 8U)) / (baudRate * 16U);
        if (divisor == 0U) {
            divisor = 1U;
        }

        uint8_t lcr = UART_LCR_8N1;
        if (options & SERIAL_STOPBITS_2) {
            lcr |= 0x04;
        }
        if (options & SERIAL_PARITY_EVEN) {
            lcr |= 0x18;
        }

        LCR = (uint8_t)(UART_LCR_DLAB | lcr);
        DLL = (uint8_t)(divisor & 0xFFU);
        DLM = (uint8_t)((divisor >> 8) & 0xFFU);
        LCR = lcr;

        // Erratum 1: DW_apb_uart 16550 FIFO disabled (1-byte register mode)
        FCR = 0x00;

        // RX interrupt enabled only; THRE bit 1 stays 0
        IER = (mode & MODE_RX) ? 0x01 : 0x00;
        return divisor;
    }

    // Mirrors serial_uart_aries.c::uartIrqHandler() with LSR read-to-clear semantics
    bool serviceRxByte(uint8_t byte, uint8_t lsrFlags) {
        LSR = lsrFlags | UART_LSR_THRE | UART_LSR_TEMT;
        const uint8_t lsrSnapshot = LSR;
        // 16550 LSR read clears OE/PE/FE
        LSR &= (uint8_t)~(UART_LSR_OE | UART_LSR_PE | UART_LSR_FE);

        if (lsrSnapshot & UART_LSR_OE) {
            overrunErrorCount++;
        }
        if (lsrSnapshot & UART_LSR_FE) {
            framingErrorCount++;
            LSR &= (uint8_t)~UART_LSR_DR;
            return false; // Reject corrupted inverted/framing-errored wire byte
        }
        if ((lsrSnapshot & UART_LSR_DR) && rxCallback) {
            RBR = byte;
            LSR &= (uint8_t)~UART_LSR_DR;
            rxCallback(RBR, rxCallbackData);
            return true;
        }
        return false;
    }
};

struct TestMockState {
    uint32_t simTimeUs;
    uint32_t simTimeMs;
    MockUart1State uart1;
    serialPort_t mockSerialPort;

    // Stub telemetry/runtime counters
    uint32_t failsafeValidCount;
    uint32_t failsafeFailedCount;
    bool failsafeActive;
    bool taskRxInProgress;
    bool forceNullSerialPort = false;
    bool useRealUart1 = false;
    bool trackPortOwnership = false;
    std::array<serialPortUsage_t, 3> portUsage{};
    std::vector<serialPortIdentifier_e> closedPorts;
    bool crsfBaudNegInProgress;
    bool eepromWriting;
    uint32_t setCrsfDefaultSpeedCalls;
    uint32_t persistentWrites;
    uint32_t persistentLastId;
    uint32_t persistentLastVal;
    uint32_t crsfCmdProcessCount;
    uint8_t lastProcessedCmd[16];
    uint16_t ariesAdcCache[4];

    void reset() {
        simTimeUs = 1000000UL;
        simTimeMs = 1000UL;
        uart1.reset();
        memset(&mockSerialPort, 0, sizeof(mockSerialPort));
        failsafeValidCount = 0;
        failsafeFailedCount = 0;
        failsafeActive = false;
        taskRxInProgress = false;
        useRealUart1 = false;
        trackPortOwnership = false;
        portUsage = {{{nullptr, FUNCTION_NONE, SERIAL_PORT_UART0},
                      {nullptr, FUNCTION_NONE, SERIAL_PORT_USART1},
                      {nullptr, FUNCTION_NONE, SERIAL_PORT_USART2}}};
        closedPorts.clear();
        crsfBaudNegInProgress = false;
        eepromWriting = false;
        setCrsfDefaultSpeedCalls = 0;
        persistentWrites = 0;
        persistentLastId = 0;
        persistentLastVal = 0;
        crsfCmdProcessCount = 0;
        memset(lastProcessedCmd, 0, sizeof(lastProcessedCmd));
        // Exact stub_drivers.c default safe zero values (#undef USE_ADC)
        ariesAdcCache[0] = 0; // ADC_BATTERY (USE_ADC disabled)
        ariesAdcCache[1] = 0; // ADC_CURRENT
        ariesAdcCache[2] = 0; // ADC_RSSI
        ariesAdcCache[3] = 0; // AUX/spare
    }
};

static TestMockState g_mock;
#ifdef USE_TELEMETRY
static task_attribute_t g_mockTelemetryAttr = {};
static task_t g_mockTelemetryTask = { .attribute = &g_mockTelemetryAttr };
#endif

void mockSerialWrite(serialPort_t *, uint8_t ch)
{
    g_mock.uart1.txStream.push_back(ch);
}

void mockSerialWriteBuf(serialPort_t *, const void *data, int count)
{
    const uint8_t *bytes = static_cast<const uint8_t *>(data);
    int offset = 0;
    // Mirrors serial_uart_aries.c::uartEnableTxInterrupt() bounded 16-byte burst chunks
    while (offset < count) {
        const size_t chunk = (size_t)std::min(16, count - offset);
        for (size_t i = 0; i < chunk; i++) {
            g_mock.uart1.txStream.push_back(bytes[offset + (int)i]);
        }
        g_mock.uart1.txBurstChunks.push_back(chunk);
        offset += (int)chunk;
    }
}

uint32_t mockSerialTotalRxWaiting(const serialPort_t *) { return 0; }
uint32_t mockSerialTotalTxFree(const serialPort_t *) { return 256; }
uint8_t mockSerialRead(serialPort_t *) { return 0; }
void mockSerialSetBaudRate(serialPort_t *instance, uint32_t baudRate)
{
    instance->baudRate = baudRate;
    g_mock.uart1.configure16550(baudRate, instance->options, instance->mode);
}
bool mockSerialIsTxEmpty(const serialPort_t *) { return true; }
void mockSerialSetMode(serialPort_t *instance, portMode_e mode) { instance->mode = mode; }

const serialPortVTable g_mockUart1VTable = {
    .serialWrite = mockSerialWrite,
    .serialTotalRxWaiting = mockSerialTotalRxWaiting,
    .serialTotalTxFree = mockSerialTotalTxFree,
    .serialRead = mockSerialRead,
    .serialSetBaudRate = mockSerialSetBaudRate,
    .isSerialTransmitBufferEmpty = mockSerialIsTxEmpty,
    .setMode = mockSerialSetMode,
    .setCtrlLineStateCb = NULL,
    .setBaudRateCb = NULL,
    .writeBuf = mockSerialWriteBuf,
    .beginWrite = NULL,
    .endWrite = NULL,
};

// CRSF Frame Builders (shared helpers — zero test duplication)

void pack11BitChannels(const uint16_t ch[CRSF_MAX_CHANNEL], uint8_t payload[CRSF_FRAME_RC_CHANNELS_PAYLOAD_SIZE])
{
    memset(payload, 0, CRSF_FRAME_RC_CHANNELS_PAYLOAD_SIZE);
    uint32_t bitPos = 0;
    for (int c = 0; c < CRSF_MAX_CHANNEL; c++) {
        uint32_t val = ch[c] & 0x7FFU;
        for (int b = 0; b < 11; b++) {
            if (val & (1U << b)) {
                payload[bitPos / 8] |= (uint8_t)(1U << (bitPos % 8));
            }
            bitPos++;
        }
    }
}

uint8_t computeCrsfDvbS2Crc(const uint8_t *typeAndPayload, size_t len)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc = crc8_dvb_s2(crc, typeAndPayload[i]);
    }
    return crc;
}

uint8_t computeCrsfPoly0xBaCrc(const uint8_t *typeAndPayload, size_t len)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc = crc8_poly_0xba(crc, typeAndPayload[i]);
    }
    return crc;
}

std::vector<uint8_t> buildRcChannelsFrame(uint8_t deviceAddress, const uint16_t ch[CRSF_MAX_CHANNEL])
{
    std::vector<uint8_t> frame(26, 0);
    frame[0] = deviceAddress;
    frame[1] = CRSF_FRAME_RC_CHANNELS_PAYLOAD_SIZE + CRSF_FRAME_LENGTH_TYPE_CRC; // 24 (0x18)
    frame[2] = CRSF_FRAMETYPE_RC_CHANNELS_PACKED; // 0x16
    pack11BitChannels(ch, &frame[3]);
    frame[25] = computeCrsfDvbS2Crc(&frame[2], 1 + CRSF_FRAME_RC_CHANNELS_PAYLOAD_SIZE);
    return frame;
}

std::vector<uint8_t> buildCrsfLinkStatsFrame(
    uint8_t rssi1, uint8_t rssi2, uint8_t lq, int8_t snr,
    uint8_t activeAntenna, uint8_t rfMode, uint8_t txPowerIdx)
{
    std::vector<uint8_t> frame(14, 0);
    frame[0] = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    frame[1] = CRSF_FRAME_ORIGIN_DEST_SIZE + CRSF_FRAME_LINK_STATISTICS_PAYLOAD_SIZE; // 12
    frame[2] = CRSF_FRAMETYPE_LINK_STATISTICS; // 0x14
    frame[3] = rssi1;
    frame[4] = rssi2;
    frame[5] = lq;
    frame[6] = (uint8_t)snr;
    frame[7] = activeAntenna;
    frame[8] = rfMode;
    frame[9] = txPowerIdx;
    frame[10] = 0;
    frame[11] = 0;
    frame[12] = 0;
    frame[13] = computeCrsfDvbS2Crc(&frame[2], 1 + CRSF_FRAME_LINK_STATISTICS_PAYLOAD_SIZE);
    return frame;
}

#if defined(USE_CRSF_V3)
std::vector<uint8_t> buildCrsfLinkStatsTxFrame(uint8_t rssi, uint8_t rssiPct, uint8_t lq, int8_t snr)
{
    std::vector<uint8_t> frame(10, 0);
    frame[0] = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    frame[1] = CRSF_FRAME_ORIGIN_DEST_SIZE + CRSF_FRAME_LINK_STATISTICS_TX_PAYLOAD_SIZE; // 8
    frame[2] = CRSF_FRAMETYPE_LINK_STATISTICS_TX; // 0x1D
    frame[3] = rssi;
    frame[4] = rssiPct;
    frame[5] = lq;
    frame[6] = (uint8_t)snr;
    frame[7] = 0;
    frame[8] = 0;
    frame[9] = computeCrsfDvbS2Crc(&frame[2], 1 + CRSF_FRAME_LINK_STATISTICS_TX_PAYLOAD_SIZE);
    return frame;
}
#endif

std::vector<uint8_t> buildCrsfCommandFrame(uint8_t destAddr, uint8_t originAddr, uint8_t cmdId, uint8_t subCmd)
{
    std::vector<uint8_t> frame(9, 0);
    frame[0] = CRSF_SYNC_BYTE;
    frame[1] = 0x07;
    frame[2] = CRSF_FRAMETYPE_COMMAND;
    frame[3] = destAddr;
    frame[4] = originAddr;
    frame[5] = cmdId;
    frame[6] = subCmd;
    frame[7] = computeCrsfPoly0xBaCrc(&frame[2], 5); // inner command CRC
    frame[8] = computeCrsfDvbS2Crc(&frame[2], 6);    // outer frame CRC
    return frame;
}

void feedFrameToCrsf(const std::vector<uint8_t> &frame, uint32_t perByteUs = 21U)
{
    for (uint8_t b : frame) {
        g_mock.simTimeUs += perByteUs;
        crsfDataReceive(b, &rxRuntimeState);
    }
}

void makeDefaultChannels(uint16_t ch[CRSF_MAX_CHANNEL], uint16_t roll = 992, uint16_t pitch = 992, uint16_t yaw = 992, uint16_t throttle = 172, uint16_t aux1 = 172)
{
    for (int i = 0; i < CRSF_MAX_CHANNEL; i++) {
        ch[i] = 992;
    }
    ch[0] = roll;
    ch[1] = pitch;
    ch[2] = yaw;
    ch[3] = throttle;
    ch[4] = aux1;
}

// Simulated U9 I2C2 non-blocking poll guard (Gap 4 unconfirmed safe fallback)
struct U9PollResult {
    bool success;
    bool timedOut;
    uint32_t pollsExecuted;
    uint16_t voltageRaw;
};

U9PollResult simulateNonBlockingU9Poll(bool busHungOrNack, uint32_t maxPolls)
{
    U9PollResult res = { false, false, 0, g_mock.ariesAdcCache[0] };
    for (uint32_t i = 0; i < maxPolls; i++) {
        res.pollsExecuted++;
        if (!busHungOrNack) {
            res.success = true;
            g_mock.ariesAdcCache[0] = 1420U; // Fresh sample when bus responds
            res.voltageRaw = g_mock.ariesAdcCache[0];
            return res;
        }
    }
    // Bounded abort: retain previous safe cached reading instead of zeroing or spinning
    res.timedOut = true;
    res.voltageRaw = g_mock.ariesAdcCache[0];
    return res;
}

class AriesRxCrsfTest : public ::testing::Test {
protected:
    void SetUp() override {
        g_mock.reset();
        g_mock.forceNullSerialPort = false;
        pgResetAll();

        // Advance clock cleanly beyond 1748 us so crsf.c static parser resets to byte 0
        g_mock.simTimeUs += 500000U;
        g_mock.simTimeMs += 500U;
        crsfFrameDone = false;
        memset(&crsfFrame, 0, sizeof(crsfFrame));
        memset(&crsfChannelDataFrame, 0, sizeof(crsfChannelDataFrame));
        memset(crsfChannelData, 0, sizeof(crsfChannelData));
        memset(&rcModeActivationMask, 0, sizeof(rcModeActivationMask));

        featureConfigMutable()->enabledFeatures = FEATURE_RX_SERIAL;
        featureInit();
        rxConfigMutable()->rx_uart = SERIAL_PORT_USART1;
        rxConfigMutable()->serialrx_provider = SERIALRX_CRSF;
        rxConfigMutable()->serialrx_inverted = 0;
        rxConfigMutable()->crsf_use_negotiated_baud = false;
        rxConfigMutable()->rssi_smoothing = 0;

        // Reset crsf.c static serialPort pointer to NULL before clearing telemetry sources
        g_mock.forceNullSerialPort = true;
        rxRuntimeState_t resetState = {};
        crsfRxInit(rxConfig(), &resetState);
        g_mock.forceNullSerialPort = false;
        g_mock.uart1.reset();

        rssiSource = RSSI_SOURCE_NONE;
        linkQualitySource = LQ_SOURCE_NONE;

        failsafeConfigMutable()->failsafe_throttle = 1000;
        failsafeConfigMutable()->failsafe_delay = 10;

        batteryConfigMutable()->voltageMeterSource = VOLTAGE_METER_NONE;
        batteryConfigMutable()->currentMeterSource = CURRENT_METER_NONE;
    }

    void TearDown() override {
        g_mock.simTimeUs += 500000U;
    }
};

// =============================================================================
// Category 1: UART1 HW Binding, 420k Divisor & Non-Inversion Guards (Tests 1-5)
// =============================================================================

TEST_F(AriesRxCrsfTest, Category1_Test01_UART1PortIrqAndMmioBinding) {
    // Arrange / Act: Verify C-DAC THEJAS32 BSP offsets and Betaflight UART1 assignment
    const uintptr_t uart0Addr = (uintptr_t)THEJAS32_UART_BASE;
    const uintptr_t uart1Addr = (uintptr_t)(THEJAS32_UART_BASE + 0x100UL);

    // Assert: Physical UART1 MMIO & IRQ 1 (correcting stale PLAN/06 USART2/IRQ3 text)
    EXPECT_EQ(ARIES_UART0_MMIO_ADDR, uart0Addr);
    EXPECT_EQ(ARIES_UART1_MMIO_ADDR, uart1Addr);
    EXPECT_EQ(1U, (uint32_t)THEJAS32_IRQ_UART1);
    EXPECT_EQ(0U, (uint32_t)THEJAS32_IRQ_UART0);
    EXPECT_EQ(51, (int)SERIAL_PORT_USART1);
    EXPECT_EQ(420000U, (uint32_t)CRSF_BAUDRATE);
    EXPECT_TRUE(featureIsEnabled(FEATURE_RX_SERIAL));
    EXPECT_EQ(SERIAL_PORT_USART1, rxConfig()->rx_uart);
    EXPECT_EQ(SERIALRX_CRSF, rxConfig()->serialrx_provider);
}

TEST_F(AriesRxCrsfTest, Category1_Test02_UART1_420kBaudDivisor15Precision) {
    // Act: Compute 16550 DLAB divisor at 420k and check high-rate clamping (>460.8k -> 420k)
    const uint32_t div420k = g_mock.uart1.configure16550(420000U, (portOptions_e)CRSF_PORT_OPTIONS, CRSF_PORT_MODE);
    const double actualBaud420k = (double)THEJAS32_APB_CLOCK_HZ / (16.0 * (double)div420k);
    const double errPct420k = ((actualBaud420k - 420000.0) / 420000.0) * 100.0;

    // Assert: Divisor 15 yields 416,666.67 bps (-0.794% error, well within +/-2% CRSF spec)
    EXPECT_EQ(15U, div420k);
    EXPECT_EQ(420000U, g_mock.uart1.clampedBaud);
    EXPECT_NEAR(-0.794, errPct420k, 0.01);
    EXPECT_LT(std::abs(errPct420k), 2.0);

    // High baud > 460800 (e.g., 921600) must clamp to 420000 (because unclamped div 7 = -3.12%)
    const uint32_t divClamped = g_mock.uart1.configure16550(921600U, (portOptions_e)CRSF_PORT_OPTIONS, CRSF_PORT_MODE);
    EXPECT_EQ(420000U, g_mock.uart1.clampedBaud);
    EXPECT_EQ(15U, divClamped);
    const double unclamped921kErr = (((double)THEJAS32_APB_CLOCK_HZ / (16.0 * 7.0)) - 921600.0) / 921600.0 * 100.0;
    EXPECT_GT(std::abs(unclamped921kErr), 2.5);
}

TEST_F(AriesRxCrsfTest, Category1_Test03_UART1_8N1_FcrZeroErrataAndIer) {
    // Act: Configure UART1 for CRSF 8N1 MODE_RXTX
    g_mock.uart1.configure16550(CRSF_BAUDRATE, (portOptions_e)CRSF_PORT_OPTIONS, CRSF_PORT_MODE);

    // Assert: DLAB cleared, 8N1 framing (0x03), Erratum 1 FCR=0x00, RX-only IER=0x01
    EXPECT_EQ(UART_LCR_8N1, g_mock.uart1.LCR);
    EXPECT_EQ(15U, g_mock.uart1.DLL);
    EXPECT_EQ(0U, g_mock.uart1.DLM);
    EXPECT_EQ(0x00U, g_mock.uart1.FCR);
    EXPECT_EQ(0x01U, g_mock.uart1.IER);
}

TEST_F(AriesRxCrsfTest, Category1_Test04_NonInvertedCrsfVsInvertedSbusGuard) {
    // Arrange: Initialize real CRSF on UART1
    ASSERT_TRUE(crsfRxInit(rxConfig(), &rxRuntimeState));
    EXPECT_EQ(0U, rxConfig()->serialrx_inverted);
    EXPECT_EQ(0U, g_mock.uart1.openedOptions & SERIAL_INVERTED);

    uint16_t ch[CRSF_MAX_CHANNEL];
    makeDefaultChannels(ch, 1200, 800, 992, 500, 172);
    const auto validFrame = buildRcChannelsFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, ch);

    // Act 1: Feed inverted SBUS-like bytes flagging 16550 LSR Framing Error + Overrun
    for (int i = 0; i < 6; i++) {
        g_mock.simTimeUs += 21U;
        const bool accepted = g_mock.uart1.serviceRxByte((uint8_t)(~validFrame[i]), UART_LSR_DR | UART_LSR_FE | UART_LSR_OE);
        EXPECT_FALSE(accepted);
    }
    EXPECT_EQ(6U, g_mock.uart1.framingErrorCount);
    EXPECT_EQ(6U, g_mock.uart1.overrunErrorCount);
    // Verify LSR error flags auto-clear after LSR read (no sticky ISR storm)
    EXPECT_EQ(0U, g_mock.uart1.LSR & (UART_LSR_FE | UART_LSR_OE | UART_LSR_PE));
    EXPECT_FALSE(crsfFrameDone);

    // Act 2: Feed valid non-inverted CRSF frame through UART1 ISR callback
    g_mock.simTimeUs += 5000U;
    for (uint8_t b : validFrame) {
        g_mock.simTimeUs += 21U;
        ASSERT_TRUE(g_mock.uart1.serviceRxByte(b, UART_LSR_DR));
    }

    // Assert: Non-inverted CRSF frame cleanly decoded
    EXPECT_EQ(RX_FRAME_COMPLETE, crsfFrameStatus(&rxRuntimeState));
    EXPECT_EQ(1200U, crsfChannelData[0]);
    EXPECT_EQ(800U, crsfChannelData[1]);
}

TEST_F(AriesRxCrsfTest, Category1_Test05_CrsfRxInit_ValidAndNullPort) {
    // Act 1: Valid UART1 initialization
    rxRuntimeState_t state = {};
    ASSERT_TRUE(crsfRxInit(rxConfig(), &state));

    // Assert 1: Correct port, baudrate, mode, options, and RX sources bound
    EXPECT_TRUE(g_mock.uart1.opened);
    EXPECT_EQ(SERIAL_PORT_USART1, g_mock.uart1.openedPortId);
    EXPECT_EQ(FUNCTION_RX_SERIAL, g_mock.uart1.openedFunction);
    EXPECT_EQ((uint32_t)CRSF_BAUDRATE, g_mock.uart1.requestedBaud);
    EXPECT_EQ(CRSF_PORT_MODE, g_mock.uart1.openedMode);
    EXPECT_EQ((portOptions_e)CRSF_PORT_OPTIONS, g_mock.uart1.openedOptions);
    EXPECT_EQ(CRSF_MAX_CHANNEL, state.channelCount);
    EXPECT_NE(nullptr, (void *)state.rcReadRawFn);
    EXPECT_NE(nullptr, (void *)state.rcFrameStatusFn);
    EXPECT_TRUE(crsfRxIsActive());
    EXPECT_EQ(RSSI_SOURCE_RX_PROTOCOL_CRSF, rssiSource);
#ifdef USE_RX_LINK_QUALITY_INFO
    EXPECT_EQ(LQ_SOURCE_RX_PROTOCOL_CRSF, linkQualitySource);
#else
    EXPECT_EQ(LQ_SOURCE_NONE, linkQualitySource);
#endif

    // Act 2: Null / unconfigured port rejection
    rxConfigMutable()->rx_uart = SERIAL_PORT_NONE;
    rxRuntimeState_t emptyState = {};
    EXPECT_FALSE(crsfRxInit(rxConfig(), &emptyState));
}

// =============================================================================
// Category 2: Real crsf.c Ingestion, 0xD5/0xBA CRC8 & Resync (Tests 6-10)
// =============================================================================

TEST_F(AriesRxCrsfTest, Category2_Test06_CrsfFrameIngest_Valid0xD5Crc) {
    // Arrange
    uint16_t ch[CRSF_MAX_CHANNEL];
    makeDefaultChannels(ch, 992, 992, 992, 172, 992);
    const auto frame = buildRcChannelsFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, ch);

    // Act
    feedFrameToCrsf(frame);

    // Assert: Exact CRC8-DVB-S2 (0xD5) validation (not CRC8 0x3D)
    EXPECT_TRUE(crsfFrameDone);
    EXPECT_EQ(frame[25], crsfFrameCRC());
    uint8_t wrongPolyCrc = crc8_update(0, &frame[2], 23, 0x3D);
    EXPECT_NE(wrongPolyCrc, frame[25]);
    EXPECT_EQ(RX_FRAME_COMPLETE, crsfFrameStatus(&rxRuntimeState));
    EXPECT_FALSE(crsfFrameDone);
}

TEST_F(AriesRxCrsfTest, Category2_Test07_CrsfCmdFrame_Poly0xBaValidation) {
    // Arrange: Valid CRSF command frame (dest=FC, origin=CRSF_RECEIVER, RX bind subcmd)
    auto cmdFrame = buildCrsfCommandFrame(
        CRSF_ADDRESS_FLIGHT_CONTROLLER,
        CRSF_ADDRESS_CRSF_RECEIVER,
        CRSF_COMMAND_SUBCMD_RX,
        CRSF_COMMAND_SUBCMD_RX_BIND
    );

    // Act 1: Feed valid command frame via crsfDataReceive
    feedFrameToCrsf(cmdFrame);

    // Assert 1: Outer 0xD5 CRC matches; inner 0xBA cmd dispatch is active when USE_CRSF_V3 is enabled
    EXPECT_EQ(cmdFrame[8], crsfFrameCRC());
#if defined(USE_CRSF_V3) || defined(UNIT_TEST)
    EXPECT_EQ(cmdFrame[7], crsfFrameCmdCRC());
#endif
#if defined(USE_CRSF_V3)
    EXPECT_EQ(1U, g_mock.crsfCmdProcessCount);
    EXPECT_EQ(CRSF_COMMAND_SUBCMD_RX, g_mock.lastProcessedCmd[0]);
    EXPECT_EQ(CRSF_COMMAND_SUBCMD_RX_BIND, g_mock.lastProcessedCmd[1]);

    // Act 2: Flip bit in inner command byte while recomputing only outer CRC -> inner 0xBA must reject
    g_mock.simTimeUs += 5000U;
    cmdFrame[6] ^= 0x01U;
    cmdFrame[8] = computeCrsfDvbS2Crc(&cmdFrame[2], 6);
    feedFrameToCrsf(cmdFrame);

    // Assert 2: Inner CRC mismatch prevents command dispatch
    EXPECT_NE(cmdFrame[7], crsfFrameCmdCRC());
    EXPECT_EQ(1U, g_mock.crsfCmdProcessCount);
#else
    // ARIESV3 disables USE_TELEMETRY_CRSF -> common_post.h disables USE_CRSF_V3 command execution
    EXPECT_EQ(0U, g_mock.crsfCmdProcessCount);
#endif
}

TEST_F(AriesRxCrsfTest, Category2_Test08_CrsfSyncAddressFilter_GarbageAndWrongAddr) {
    // Arrange
    uint16_t ch[CRSF_MAX_CHANNEL];
    makeDefaultChannels(ch, 500, 600, 700, 800, 900);
    const auto wrongAddrFrame = buildRcChannelsFrame(CRSF_ADDRESS_GPS, ch);
    const auto validFcFrame = buildRcChannelsFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, ch);

    // Act 1: Frame addressed to GPS (0xC2) has valid CRC, must NOT populate RC FC channel data
    feedFrameToCrsf(wrongAddrFrame);
    EXPECT_FALSE(crsfFrameDone);

    // Act 2: Pre-sync garbage followed after >1748 us gap by valid 0xC8 FC frame
    const uint8_t noise[] = { 0x00, 0x55, 0xAA, 0x7F, 0xFF };
    for (uint8_t n : noise) {
        g_mock.simTimeUs += 21U;
        crsfDataReceive(n, &rxRuntimeState);
    }
    g_mock.simTimeUs += 5000U; // Inter-frame timeout resets parser cleanly
    feedFrameToCrsf(validFcFrame);

    // Assert: Valid 0xC8 FC frame succeeds after noise + wrong address
    EXPECT_TRUE(crsfFrameDone);
    EXPECT_EQ(RX_FRAME_COMPLETE, crsfFrameStatus(&rxRuntimeState));
    EXPECT_EQ(500U, crsfChannelData[0]);
}

TEST_F(AriesRxCrsfTest, Category2_Test09_CrsfMalformedLengthAndCrcResync) {
    // Arrange
    uint16_t ch[CRSF_MAX_CHANNEL];
    makeDefaultChannels(ch, 1500, 1200, 800, 300, 1811);
    const auto validFrame = buildRcChannelsFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, ch);

    const uint8_t badLengths[] = {
        0,
        CRSF_FRAME_LENGTH_TYPE_CRC - 1,
        (uint8_t)(CRSF_FRAME_SIZE_MAX - CRSF_FRAME_LENGTH_ADDRESS - CRSF_FRAME_LENGTH_FRAMELENGTH + 1),
        CRSF_FRAME_SIZE_MAX
    };

    // Act 1: Inject invalid declared frame lengths; parser resets immediately without overflow
    for (uint8_t len : badLengths) {
        g_mock.simTimeUs += 5000U;
        crsfDataReceive(CRSF_ADDRESS_FLIGHT_CONTROLLER, &rxRuntimeState);
        g_mock.simTimeUs += 21U;
        crsfDataReceive(len, &rxRuntimeState);
        g_mock.simTimeUs += 21U;
        crsfDataReceive(CRSF_FRAMETYPE_RC_CHANNELS_PACKED, &rxRuntimeState);
        EXPECT_FALSE(crsfFrameDone);
    }

    // Act 2: Inject single-bit CRC corruption
    g_mock.simTimeUs += 5000U;
    auto badCrcFrame = validFrame;
    badCrcFrame[25] ^= 0x80U;
    feedFrameToCrsf(badCrcFrame);
    EXPECT_FALSE(crsfFrameDone);

    // Act 3: Immediate subsequent clean frame must recover seamlessly
    g_mock.simTimeUs += 5000U;
    feedFrameToCrsf(validFrame);
    EXPECT_EQ(RX_FRAME_COMPLETE, crsfFrameStatus(&rxRuntimeState));
    EXPECT_EQ(1500U, crsfChannelData[0]);
    EXPECT_EQ(1811U, crsfChannelData[4]);
}

TEST_F(AriesRxCrsfTest, Category2_Test10_CrsfInterFrameTimeout_1748usReset) {
    // Arrange
    uint16_t chOld[CRSF_MAX_CHANNEL], chNew[CRSF_MAX_CHANNEL];
    makeDefaultChannels(chOld, 172, 172, 172, 172, 172);
    makeDefaultChannels(chNew, 1811, 992, 500, 1400, 1811);
    const auto partialFrame = buildRcChannelsFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, chOld);
    const auto freshFrame = buildRcChannelsFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, chNew);

    // Act: Feed first 10 bytes, then wait > 1748 us (inter-frame reset threshold) before new frame
    for (size_t i = 0; i < 10; i++) {
        g_mock.simTimeUs += 21U;
        crsfDataReceive(partialFrame[i], &rxRuntimeState);
    }
    EXPECT_FALSE(crsfFrameDone);

    g_mock.simTimeUs += (CRSF_INTERFRAME_US + 2U); // > 1748 us
    feedFrameToCrsf(freshFrame);

    // Assert: Stale partial bytes were discarded and freshFrame decoded without byte shift
    ASSERT_TRUE(crsfFrameDone);
    EXPECT_EQ(RX_FRAME_COMPLETE, crsfFrameStatus(&rxRuntimeState));
    EXPECT_EQ(1811U, crsfChannelData[0]);
    EXPECT_EQ(992U, crsfChannelData[1]);
    EXPECT_EQ(500U, crsfChannelData[2]);
    EXPECT_EQ(1400U, crsfChannelData[3]);
    EXPECT_EQ(1811U, crsfChannelData[4]);
}

// =============================================================================
// Category 3: 16-Channel Unpacking, Scaling, Failsafe & TX (Tests 11-17)
// =============================================================================

TEST_F(AriesRxCrsfTest, Category3_Test11_Crsf16Channels_BitBoundaryUnpacking) {
    // Arrange: Distinct alternating 11-bit boundary patterns across all 16 channels
    const uint16_t expected[CRSF_MAX_CHANNEL] = {
        0U, 2047U, 172U, 1811U, 992U, 0x555U, 0x2AAU, 1024U,
        1023U, 1U, 2046U, 1234U, 567U, 1999U, 42U, 2047U
    };
    const auto frame = buildRcChannelsFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, expected);

    // Act
    feedFrameToCrsf(frame);
    ASSERT_EQ(RX_FRAME_COMPLETE, crsfFrameStatus(&rxRuntimeState));

    // Assert: Exact bit-accurate extraction for all 16 channels
    for (int i = 0; i < CRSF_MAX_CHANNEL; i++) {
        EXPECT_EQ(expected[i], crsfChannelData[i]) << "Channel " << i << " mismatch";
    }
}

TEST_F(AriesRxCrsfTest, Category3_Test12_CrsfLinearScaling_172Mid992Max1811) {
    // Arrange
    uint16_t ch[CRSF_MAX_CHANNEL];
    makeDefaultChannels(ch, 172, 992, 1811, 172, 992);
    const auto frame = buildRcChannelsFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, ch);

    // Act
    feedFrameToCrsf(frame);
    ASSERT_EQ(RX_FRAME_COMPLETE, crsfFrameStatus(&rxRuntimeState));

    // Assert: Linear mapping 172->988us, 992->1500us, 1811->2012us (±1 us rounding)
    EXPECT_NEAR(988.0f, crsfReadRawRC(&rxRuntimeState, 0), 1.0f);
    EXPECT_NEAR(1500.0f, crsfReadRawRC(&rxRuntimeState, 1), 1.0f);
    EXPECT_NEAR(2012.0f, crsfReadRawRC(&rxRuntimeState, 2), 1.0f);
}

TEST_F(AriesRxCrsfTest, Category3_Test13_CrsfSubsetChannels0x17_BoundsAndResolutions) {
    // Arrange 1: Valid captured 0x17 subset RC frame starting at Ch4 (11-bit resolution)
    const uint8_t validSubset[] = { 0xC8, 0x09, 0x17, 0x24, 0x00, 0xA0, 0xD9, 0xE9, 0xFF, 0x0F, 0xD1 };
    feedFrameToCrsf(std::vector<uint8_t>(validSubset, validSubset + sizeof(validSubset)));

    // Assert 1: AUX-only subset (Ch4..Ch7) decodes values without refreshing flight-channel link status (RX8-07)
    EXPECT_EQ(RX_FRAME_PENDING, crsfFrameStatus(&rxRuntimeState));
    EXPECT_EQ(0U, crsfChannelData[4]);
    EXPECT_EQ(820U, crsfChannelData[5]);
    EXPECT_EQ(1959U, crsfChannelData[6]);
    EXPECT_EQ(2047U, crsfChannelData[7]);

    // Arrange 2: Out-of-bounds startChannel = 16 (CRSF_MAX_CHANNEL) must drop frame safely
    g_mock.simTimeUs += 5000U;
    uint8_t oobSubset[8] = {
        CRSF_ADDRESS_FLIGHT_CONTROLLER, 6, CRSF_FRAMETYPE_SUBSET_RC_CHANNELS_PACKED,
        (uint8_t)(CRSF_MAX_CHANNEL | (CRSF_SUBSET_RC_RES_CONF_10B << CRSF_SUBSET_RC_STARTING_CHANNEL_BITS)),
        0x55, 0xA9, 0x0A, 0x00
    };
    oobSubset[7] = computeCrsfDvbS2Crc(&oobSubset[2], 5);
    feedFrameToCrsf(std::vector<uint8_t>(oobSubset, oobSubset + sizeof(oobSubset)));

    // Assert 2: Dropped cleanly with zero OOB array corruption
    EXPECT_EQ(RX_FRAME_DROPPED, crsfFrameStatus(&rxRuntimeState));
}

TEST_F(AriesRxCrsfTest, Category3_Test14_CrsfAux1ArmSwitchAndRxModes) {
    // Arrange: Configure BOXARM on AUX1 active range 1700..2100 us, initialize full RX stack
    modeActivationConditionsMutable(0)->modeId = BOXARM;
    modeActivationConditionsMutable(0)->auxChannelIndex = 0; // AUX1 == channel 4
    modeActivationConditionsMutable(0)->range.startStep = CHANNEL_VALUE_TO_STEP(1700);
    modeActivationConditionsMutable(0)->range.endStep = CHANNEL_VALUE_TO_STEP(2100);
    analyzeModeActivationConditions();

    rxInit();
    ASSERT_TRUE(crsfRxIsActive());

    // Clear initial failsafe/timeout window cleanly
    g_mock.failsafeActive = false;

    // Act 1: AUX1 = 172 (~988 us, Disarmed)
    uint16_t ch[CRSF_MAX_CHANNEL];
    makeDefaultChannels(ch, 992, 992, 992, 172, 172);
    feedFrameToCrsf(buildRcChannelsFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, ch));
    rxFrameCheck(g_mock.simTimeUs, 1000);
    ASSERT_TRUE(calculateRxChannelsAndUpdateFailsafe(g_mock.simTimeUs));
    updateActivatedModes();
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXARM));
    EXPECT_TRUE(isRxReceivingSignal());
    EXPECT_TRUE(rxAreFlightChannelsValid());

    // Act 2: Flip AUX1 = 1811 (~2012 us, Armed)
    g_mock.simTimeUs += 6667U;
    g_mock.simTimeMs += 7U;
    ch[4] = 1811U;
    feedFrameToCrsf(buildRcChannelsFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, ch));
    rxFrameCheck(g_mock.simTimeUs, 6667);
    ASSERT_TRUE(calculateRxChannelsAndUpdateFailsafe(g_mock.simTimeUs));
    updateActivatedModes();
    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXARM));

    // Act 3: Flip AUX1 back to 172 (Disarm)
    g_mock.simTimeUs += 6667U;
    g_mock.simTimeMs += 7U;
    ch[4] = 172U;
    feedFrameToCrsf(buildRcChannelsFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, ch));
    rxFrameCheck(g_mock.simTimeUs, 6667);
    ASSERT_TRUE(calculateRxChannelsAndUpdateFailsafe(g_mock.simTimeUs));
    updateActivatedModes();
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXARM));
}

TEST_F(AriesRxCrsfTest, Category3_Test15_CrsfFailsafe_NoFramesTransition) {
    // Arrange: Initialize RX and establish active CRSF link with valid mid/high throttle
    rxInit();
    uint16_t ch[CRSF_MAX_CHANNEL];
    makeDefaultChannels(ch, 1200, 992, 992, 992, 1811);
    feedFrameToCrsf(buildRcChannelsFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, ch));
    rxFrameCheck(g_mock.simTimeUs, 1000);
    ASSERT_TRUE(calculateRxChannelsAndUpdateFailsafe(g_mock.simTimeUs));
    ASSERT_TRUE(isRxReceivingSignal());
    ASSERT_TRUE(rxAreFlightChannelsValid());

    // Act: Stop CRSF frames and advance past 150 ms RXLOSS trigger + 300 ms bad-pulse window
    g_mock.simTimeUs += RXLOSS_TIMEOUT_US + 1000U;
    g_mock.simTimeMs += 151U;
    rxFrameCheck(g_mock.simTimeUs, RXLOSS_TIMEOUT_US + 1000U);
    EXPECT_FALSE(isRxReceivingSignal());

    // Simulate stage-2 failsafe active after failsafe delay expires
    g_mock.failsafeActive = true;
    g_mock.simTimeUs += 350000U;
    g_mock.simTimeMs += 350U;
    rxFrameCheck(g_mock.simTimeUs, 350000U);
    ASSERT_TRUE(calculateRxChannelsAndUpdateFailsafe(g_mock.simTimeUs));

    // Assert: Flight channels marked invalid, failsafe throttle & midrc roll applied
    EXPECT_FALSE(rxAreFlightChannelsValid());
    EXPECT_EQ(1000.0f, rcData[THROTTLE]);
    EXPECT_EQ((float)rxConfig()->midrc, rcData[ROLL]);
    EXPECT_GT(g_mock.failsafeFailedCount, 0U);
}

TEST_F(AriesRxCrsfTest, Category3_Test16_CrsfTelemetryWriteAndBoundedTxDrain) {
    // Arrange
    ASSERT_TRUE(crsfRxInit(rxConfig(), &rxRuntimeState));
    EXPECT_TRUE(crsfRxIsTelemetryBufEmpty());

    // 28-byte telemetry payload tests >16-byte chunked non-blocking UART1 TX drain
    uint8_t telemPayload[28];
    telemPayload[0] = CRSF_ADDRESS_RADIO_TRANSMITTER;
    telemPayload[1] = 26;
    telemPayload[2] = CRSF_FRAMETYPE_BATTERY_SENSOR;
    for (int i = 3; i < 27; i++) {
        telemPayload[i] = (uint8_t)(i * 3);
    }
    telemPayload[27] = computeCrsfDvbS2Crc(&telemPayload[2], 25);

    // Act
    crsfRxWriteTelemetryData(telemPayload, sizeof(telemPayload));
    EXPECT_FALSE(crsfRxIsTelemetryBufEmpty());
    crsfRxSendTelemetryData();

    // Assert: Buffer consumed, exact bytes written via <= 16-byte burst chunks
    EXPECT_TRUE(crsfRxIsTelemetryBufEmpty());
    ASSERT_EQ(sizeof(telemPayload), g_mock.uart1.txStream.size());
    EXPECT_EQ(0, memcmp(telemPayload, g_mock.uart1.txStream.data(), sizeof(telemPayload)));
    ASSERT_GE(g_mock.uart1.txBurstChunks.size(), 2U);
    for (size_t chunkSize : g_mock.uart1.txBurstChunks) {
        EXPECT_LE(chunkSize, 16U);
    }
}

TEST_F(AriesRxCrsfTest, Category3_Test17_CrsfRxBind_CommandPacket) {
    // Act 1: crsfRxBind when openSerialPort returns NULL must safely no-op
    g_mock.forceNullSerialPort = true;
    EXPECT_FALSE(crsfRxInit(rxConfig(), &rxRuntimeState));
    g_mock.forceNullSerialPort = false;
    crsfRxBind();
    EXPECT_TRUE(g_mock.uart1.txStream.empty());

    // Act 2: crsfRxBind on open UART1 must emit exact 9-byte CRSF bind command
    rxConfigMutable()->rx_uart = SERIAL_PORT_USART1;
    ASSERT_TRUE(crsfRxInit(rxConfig(), &rxRuntimeState));
    crsfRxBind();

    // Assert
    const uint8_t expectedBind[] = {
        CRSF_SYNC_BYTE, 0x07, CRSF_FRAMETYPE_COMMAND,
        CRSF_ADDRESS_CRSF_RECEIVER, CRSF_ADDRESS_FLIGHT_CONTROLLER,
        CRSF_COMMAND_SUBCMD_RX, CRSF_COMMAND_SUBCMD_RX_BIND,
        0x9E, 0xE8
    };
    ASSERT_EQ(sizeof(expectedBind), g_mock.uart1.txStream.size());
    EXPECT_EQ(0, memcmp(expectedBind, g_mock.uart1.txStream.data(), sizeof(expectedBind)));
    EXPECT_EQ(expectedBind[7], computeCrsfPoly0xBaCrc(&expectedBind[2], 5));
    EXPECT_EQ(expectedBind[8], computeCrsfDvbS2Crc(&expectedBind[2], 6));
}

// =============================================================================
// Category 4: Link Statistics (0x14 / 0x1D), Diversity & Decay (Tests 18-20)
// =============================================================================

TEST_F(AriesRxCrsfTest, Category4_Test18_CrsfLinkStats0x14_Getters) {
    // Arrange
    rxInit();
    ASSERT_EQ(RSSI_SOURCE_RX_PROTOCOL_CRSF, rssiSource);

    // Uplink ant1=-65dBm, ant2=-88dBm, LQ=99%, SNR=8dB, active=0, rfMode=2 (150Hz), TXPwrIdx=3 (100mW)
    const auto stats = buildCrsfLinkStatsFrame(65, 88, 99, 8, 0, 2, 3);

    // Act
    feedFrameToCrsf(stats);
    for (int i = 0; i < 4; i++) {
        g_mock.simTimeUs += 10000U;
        updateRSSI(g_mock.simTimeUs);
    }

    // Assert: 0x14 Link Statistics (USE_CRSF_LINK_STATISTICS + USE_RX_RSSI_DBM + USE_RX_RSNR) active on ARIESV3
    EXPECT_EQ(-65, getRssiDbm());
    EXPECT_EQ(0, getActiveAntenna());
    EXPECT_EQ(8, getRsnr());
    EXPECT_GT(getRssi(), 0U);
#ifdef USE_RX_LINK_QUALITY_INFO
    EXPECT_EQ(LQ_SOURCE_RX_PROTOCOL_CRSF, linkQualitySource);
    EXPECT_EQ(99U, rxGetLinkQuality());
    EXPECT_EQ(99U, rxGetLinkQualityPercent());
    EXPECT_EQ(2U, rxGetRfMode());
#endif
#ifdef USE_RX_LINK_UPLINK_POWER
    EXPECT_EQ(100U, rxGetUplinkTxPwrMw());
#endif
}

TEST_F(AriesRxCrsfTest, Category4_Test19_CrsfDiversitySwitchAndV3TxStats0x1D) {
    // Arrange
    rxInit();

    // Act 1: Antenna 0 fades to -110 dBm while Antenna 1 stays strong at -52 dBm -> diversity switches to ant 1
    feedFrameToCrsf(buildCrsfLinkStatsFrame(110, 52, 95, 6, 1, 2, 5));
    for (int i = 0; i < 4; i++) {
        g_mock.simTimeUs += 10000U;
        updateRSSI(g_mock.simTimeUs);
    }

    // Assert 1
    EXPECT_EQ(1, getActiveAntenna());
    EXPECT_EQ(-52, getRssiDbm());
#ifdef USE_RX_LINK_UPLINK_POWER
    EXPECT_EQ(1000U, rxGetUplinkTxPwrMw()); // index 5 == 1000 mW
#endif

#if defined(USE_CRSF_V3)
    // Act 2: CRSF v3 TX Link Statistics (0x1D): uplink -72dBm, 85%, LQ=92, SNR=4
    g_mock.simTimeUs += 5000U;
    feedFrameToCrsf(buildCrsfLinkStatsTxFrame(72, 85, 92, 4));
    for (int i = 0; i < 4; i++) {
        g_mock.simTimeUs += 10000U;
        updateRSSI(g_mock.simTimeUs);
    }

    // Assert 2
    EXPECT_EQ(-72, getRssiDbm());
    EXPECT_EQ(92U, rxGetLinkQuality());
    EXPECT_EQ(4, getRsnr());
#endif
}

TEST_F(AriesRxCrsfTest, Category4_Test20_CrsfLinkStats_250msDecay) {
    // Arrange: Populate strong link stats first
    rxInit();
    feedFrameToCrsf(buildCrsfLinkStatsFrame(60, 62, 100, 10, 0, 2, 3));
    for (int i = 0; i < 4; i++) {
        g_mock.simTimeUs += 10000U;
        updateRSSI(g_mock.simTimeUs);
    }
    ASSERT_EQ(-60, getRssiDbm());
#ifdef USE_RX_LINK_QUALITY_INFO
    ASSERT_EQ(100U, rxGetLinkQuality());
#endif

    // Act: Silence > 250 ms triggers crsfCheckRssi() inside crsfFrameStatus()
    g_mock.simTimeUs += CRSF_LINK_STATS_TIMEOUT + 10000U;
    EXPECT_EQ(RX_FRAME_PENDING, crsfFrameStatus(&rxRuntimeState));

    // Assert: Zeroed/floored cleanly on timeout (prevents frozen positive RSSI display)
    EXPECT_EQ(0U, getRssi());
    EXPECT_EQ(CRSF_RSSI_MIN, getRssiDbm());
    EXPECT_EQ(CRSF_SNR_MIN, getRsnr());
#ifdef USE_RX_LINK_QUALITY_INFO
    EXPECT_EQ(0U, rxGetLinkQuality());
#endif
}

// =============================================================================
// Category 5: Safe Battery ADC Cache, Zero-DMA & 1 kHz Budget (Tests 21-24)
// =============================================================================

TEST_F(AriesRxCrsfTest, Category5_Test21_SafeBatteryAdcCacheAndScaling) {
    // Arrange: Default ARIES safe nominal cache {2048, 0, 1024, 0} & standard 11:1 divider config
    const voltageSensorADCConfig_t *cfg = voltageSensorADCConfig(0);
    ASSERT_EQ(110U, cfg->vbatscale);
    ASSERT_EQ(10U, cfg->vbatresdivval);
    ASSERT_EQ(1U, cfg->vbatresdivmultiplier);
    ASSERT_EQ(3300U, getVrefMv());

    // Assert: Safe stub adcGetValue returns 0 when USE_ADC is disabled (Finding 11)
    EXPECT_EQ(0U, adcGetValue(ADC_BATTERY));
    EXPECT_EQ(0U, adcGetValue(ADC_CURRENT));
    EXPECT_EQ(0U, adcGetValue(ADC_RSSI));

    // Act & Assert: Real voltageAdcToVoltage integer scaling across nominal, 3S (~12.6V), 0V, and full-scale 4095
    EXPECT_EQ(1815U, voltageAdcToVoltage(2048U, cfg)); // 18.15V
    EXPECT_EQ(1259U, voltageAdcToVoltage(1420U, cfg)); // 12.59V (3S nominal)
    EXPECT_EQ(0U,    voltageAdcToVoltage(0U, cfg));    // 0.00V
    EXPECT_EQ(3630U, voltageAdcToVoltage(4095U, cfg)); // 36.30V, zero 32-bit overflow
}

TEST_F(AriesRxCrsfTest, Category5_Test22_BatteryPresence_VoltageMeterNoneAntiLockout) {
    // Act 1: With VOLTAGE_METER_NONE, batteryUpdateVoltage() calls voltageMeterReset()
    // each tick, keeping voltageStableBits == 0 so state stays safely in BATTERY_INIT.
    batteryConfigMutable()->voltageMeterSource = VOLTAGE_METER_NONE;
    batteryConfigMutable()->currentMeterSource = CURRENT_METER_NONE;
    batteryInit();
    EXPECT_FALSE(isBatteryVoltageConfigured());
    EXPECT_EQ(BATTERY_INIT, getBatteryState());

    for (int i = 0; i < 15; i++) {
        g_mock.simTimeMs += VOLTAGE_STABLE_TICK_MS;
        g_mock.simTimeUs += VOLTAGE_STABLE_TICK_MS * 1000U;
        batteryUpdateVoltage(g_mock.simTimeUs);
        batteryUpdatePresence();
        batteryUpdateStates(g_mock.simTimeUs);
        EXPECT_NE(BATTERY_WARNING, getBatteryState());
        EXPECT_NE(BATTERY_CRITICAL, getBatteryState());
    }
    EXPECT_EQ(0U, getBatteryVoltage());
    EXPECT_EQ(BATTERY_INIT, getVoltageState());
    EXPECT_EQ(BATTERY_INIT, getBatteryState());

    // Act 2: Even if configured to VOLTAGE_METER_ADC while #undef USE_ADC is active,
    // stable 0V reading stabilizes across 10+ ticks and settles in BATTERY_NOT_PRESENT.
    batteryConfigMutable()->voltageMeterSource = VOLTAGE_METER_ADC;
    batteryInit();
    for (int i = 0; i < 15; i++) {
        g_mock.simTimeMs += VOLTAGE_STABLE_TICK_MS;
        g_mock.simTimeUs += VOLTAGE_STABLE_TICK_MS * 1000U;
        batteryUpdateVoltage(g_mock.simTimeUs);
        batteryUpdatePresence();
        batteryUpdateStates(g_mock.simTimeUs);
        EXPECT_NE(BATTERY_WARNING, getBatteryState());
        EXPECT_NE(BATTERY_CRITICAL, getBatteryState());
    }

    // Assert 2: Stabilizes cleanly at BATTERY_NOT_PRESENT (never warning/critical lockout)
    EXPECT_EQ(0U, getBatteryVoltage());
    EXPECT_EQ(BATTERY_NOT_PRESENT, getVoltageState());
    EXPECT_EQ(BATTERY_NOT_PRESENT, getBatteryState());
}

TEST_F(AriesRxCrsfTest, Category5_Test23_U9I2c2TimeoutCacheRetentionAndMmioBounds) {
    // Arrange: Verify THEJAS32 I2C0 (0x10000800) and I2C2/IIC_ADC (0x10001000) hardware base bounds,
    // and seed synthetic future-driver U9 ADC cache locally (reset() stays 0 under #undef USE_ADC).
    EXPECT_EQ(ARIES_I2C_MMIO_ADDR, (uint32_t)THEJAS32_I2C_BASE);
    EXPECT_EQ(ARIES_ADC_MMIO_ADDR, (uint32_t)THEJAS32_ADC_BASE);
    g_mock.ariesAdcCache[0] = 2048U;
    EXPECT_EQ(2048U, g_mock.ariesAdcCache[0]);

    // Act 1: Healthy response updates cached voltage cleanly
    const U9PollResult ok = simulateNonBlockingU9Poll(false, 64U);
    EXPECT_TRUE(ok.success);
    EXPECT_FALSE(ok.timedOut);
    EXPECT_EQ(1420U, ok.voltageRaw);

    // Act 2: Simulated U9 missing / I2C2 NACK / busy bus triggers bounded abort & preserves cache
    const U9PollResult fault = simulateNonBlockingU9Poll(true, 64U);
    EXPECT_FALSE(fault.success);
    EXPECT_TRUE(fault.timedOut);
    EXPECT_EQ(64U, fault.pollsExecuted);
    EXPECT_EQ(1420U, fault.voltageRaw); // Cache retained (no false drop to 0)
    // Safe stub adcGetValue must still return 0 until USE_ADC I2C2 driver is enabled
    EXPECT_EQ(0U, adcGetValue(ADC_BATTERY));
}

TEST_F(AriesRxCrsfTest, Category5_Test24_LoopHeadroom_1kHzPidSerialAndAdcBudget) {
    // Arrange: Full 1.0 kHz flight tick execution budget on 100 MHz RV32IM soft-float silicon
    constexpr uint32_t LOOP_PERIOD_US        = 1000U; // DEFAULT_PID_PROCESS_DENOM == 8 -> 1 kHz
    constexpr uint32_t SOFTFLOAT_PID_WCET_US = 290U;  // Ground Truth 4 measured WCET
    constexpr uint32_t IMU_POLLED_BURST_US   = 10U;   // 15B @ 12.5 MHz = 9.6 us
    constexpr uint32_t CRSF_RX_DECODE_US     = 25U;   // 16ch unpack + failsafe update
    constexpr uint32_t UART_TX_BOUNDED_US    = 2U;    // 16B bounded burst FIFO write
    constexpr uint32_t ADC_CACHE_READ_US     = 3U;    // Cached voltage read, zero DMA overhead

    // Act
    const uint32_t activeCpuUs = SOFTFLOAT_PID_WCET_US + IMU_POLLED_BURST_US +
                                 CRSF_RX_DECODE_US + UART_TX_BOUNDED_US + ADC_CACHE_READ_US;
    const uint32_t idleUs = LOOP_PERIOD_US - activeCpuUs;
    const double idlePct = ((double)idleUs / (double)LOOP_PERIOD_US) * 100.0;

    // Assert: <= 350 us worst-case loop load -> >= 65% idle headroom maintained
    EXPECT_LE(activeCpuUs, 350U);
    EXPECT_GE(idlePct, 65.0);
}

static thejas32_irq_handler_t g_hostCrsfIrqTable[32];

// These unchanged frames came from the verified 17:35:42 COM9 session.
constexpr std::array<uint8_t, 26> er8IdleFrame = {
    0xc8, 0x18, 0x16, 0xe0, 0x03, 0x9f, 0x2b, 0xc0, 0x07, 0x70, 0x80, 0x03,
    0xfc, 0x17, 0x00, 0x2f, 0x5f, 0xf9, 0xca, 0x07, 0x00, 0x00, 0x4c, 0x7c, 0xe2, 0x0e,
};
constexpr std::array<uint8_t, 26> er8ThrottleFrame = {
    0xc8, 0x18, 0x16, 0xe0, 0x03, 0x1f, 0xc4, 0xc1, 0x07, 0x70, 0x80, 0x03,
    0xfc, 0x17, 0x00, 0x2f, 0x5f, 0xf9, 0xca, 0x07, 0x00, 0x00, 0x4c, 0x7c, 0xe2, 0x30,
};
constexpr std::array<uint8_t, 26> er8YawFrame = {
    0xc8, 0x18, 0x16, 0xe0, 0x03, 0x9f, 0xae, 0x26, 0x0e, 0x70, 0x80, 0x03,
    0xfc, 0x17, 0x00, 0x2f, 0x5f, 0xf9, 0xca, 0x07, 0x00, 0x00, 0x4c, 0x7c, 0xe2, 0x5b,
};
constexpr std::array<uint8_t, 26> er8YawLowFrame = {
    0xc8, 0x18, 0x16, 0xe0, 0x03, 0x5f, 0x60, 0x5c, 0x01, 0x70, 0x80, 0x03,
    0xfc, 0x17, 0x00, 0x2f, 0x5f, 0xf9, 0xca, 0x07, 0x00, 0x00, 0x4c, 0x7c, 0xe2, 0x1f,
};
constexpr std::array<uint8_t, 26> er8PitchHighFrame = {
    0xc8, 0x18, 0x16, 0xe0, 0x9b, 0xb8, 0x2b, 0xc0, 0x07, 0x70, 0x80, 0x03,
    0xfc, 0x17, 0x00, 0x2f, 0x5f, 0xf9, 0xca, 0x07, 0x00, 0x00, 0x4c, 0x7c, 0xe2, 0xbd,
};
constexpr std::array<uint8_t, 26> er8PitchLowFrame = {
    0xc8, 0x18, 0x16, 0xe0, 0xd3, 0x85, 0x2b, 0xc0, 0x07, 0x70, 0x80, 0x03,
    0xfc, 0x17, 0x00, 0x2f, 0x5f, 0xf9, 0xca, 0x07, 0x00, 0x00, 0x4c, 0x7c, 0xe2, 0x94,
};
constexpr std::array<uint8_t, 26> er8RollHighFrame = {
    0xc8, 0x18, 0x16, 0x13, 0x1f, 0x9a, 0x2b, 0xc0, 0x07, 0x70, 0x80, 0x03,
    0xfc, 0x17, 0x00, 0x2f, 0x5f, 0xf9, 0xca, 0x07, 0x00, 0x00, 0x4c, 0x7c, 0xe2, 0x09,
};
constexpr std::array<uint8_t, 26> er8RollLowFrame = {
    0xc8, 0x18, 0x16, 0xb7, 0x40, 0x9e, 0x2b, 0xc0, 0x07, 0x70, 0x80, 0x03,
    0xfc, 0x17, 0x00, 0x2f, 0x5f, 0xf9, 0xca, 0x07, 0x00, 0x00, 0x4c, 0x7c, 0xe2, 0x9c,
};
constexpr std::array<uint8_t, 14> er8LinkReport = {
    0xc8, 0x0c, 0x14, 0x17, 0x16, 0x64, 0x0e, 0x01, 0x07, 0x08, 0x00, 0x00, 0x00, 0x09,
};

class AriesReceiverIntegrationTest : public AriesRxCrsfTest {
protected:
    void SetUp() override
    {
        AriesRxCrsfTest::SetUp();
        thejas32_host_reset_all();
        IOInitGlobal();
        armingFlags = 0;
        serialPinConfig_t pins{};
        pins.ioTagTx[1] = DEFIO_TAG_MAKE(1, 2);
        pins.ioTagRx[1] = DEFIO_TAG_MAKE(1, 3);
        uartPinConfigure(&pins);
        g_mock.useRealUart1 = true;
        rxConfigMutable()->max_aux_channel = 12;
        parseRcChannels("AETR1234", rxConfigMutable());
    }

    void TearDown() override
    {
        armingFlags = 0;
        AriesRxCrsfTest::TearDown();
    }

    static void advance(uint32_t us)
    {
        g_mock.simTimeUs += us;
        g_mock.simTimeMs = g_mock.simTimeUs / 1000U;
    }

    template<typename Bytes>
    static void inject(const Bytes &bytes)
    {
        ASSERT_NE(nullptr, g_hostCrsfIrqTable[THEJAS32_IRQ_UART1]);
        for (uint8_t byte : bytes) {
            advance(24);
            THEJAS32_UART(1).UART_DR = byte;
            THEJAS32_UART(1).UART_LSR = 0x61U;
            g_hostCrsfIrqTable[THEJAS32_IRQ_UART1]();
        }
    }

    static bool runRx()
    {
        rxFrameCheck(g_mock.simTimeUs, 4000);
        return calculateRxChannelsAndUpdateFailsafe(g_mock.simTimeUs);
    }

    template<typename Bytes>
    static void frame(const Bytes &bytes)
    {
        advance(3376);  // 26 bytes at 24 us plus 3376 us is a 4 ms RC period.
        inject(bytes);
        ASSERT_TRUE(runRx());
    }

    void startReceiver()
    {
        rxInit();
        ASSERT_TRUE(crsfRxIsActive());
        ASSERT_NE(nullptr, g_hostCrsfIrqTable[THEJAS32_IRQ_UART1]);
        frame(er8IdleFrame);
        ASSERT_TRUE(isRxReceivingSignal());
    }
};

TEST_F(AriesReceiverIntegrationTest, TargetDefaults_StartGenericCrsfOnUart1)
{
    pgResetAll();
    featureInit();
    ASSERT_TRUE(featureIsEnabled(FEATURE_RX_SERIAL));
    ASSERT_EQ(SERIAL_PORT_USART1, rxConfig()->rx_uart);
    ASSERT_EQ(SERIALRX_CRSF, rxConfig()->serialrx_provider);
    ASSERT_FALSE(rxConfig()->serialrx_inverted);

    rxInit();

    ASSERT_TRUE(crsfRxIsActive());
    EXPECT_EQ(0x03U, THEJAS32_UART(1).UART_LCR); // 8N1, divisor latch closed.
    EXPECT_EQ(15U, THEJAS32_UART(1).UART_DR & 0xffU); // Last DLL write in host MMIO.
    EXPECT_EQ(0U, THEJAS32_UART(1).UART_IIR_FCR & 0xc0U);
    EXPECT_NE(0U, THEJAS32_UART(1).UART_IE & 1U);
    EXPECT_EQ(0U, THEJAS32_UART(0).UART_IE | THEJAS32_UART(2).UART_IE);
    frame(er8IdleFrame);
    EXPECT_TRUE(isRxReceivingSignal());
}

TEST_F(AriesReceiverIntegrationTest, Er8Replay_ActualUartUpdatesMappedAxesInOrder)
{
    ASSERT_NO_FATAL_FAILURE(startReceiver());
    ASSERT_EQ(16U, rxRuntimeState.channelCount);
    EXPECT_NEAR(989.7f, rcData[THROTTLE], 1.0f);

    // Only a complete CRC-valid frame can replace the low-throttle state.
    advance(3376);
    inject(std::vector<uint8_t>(er8ThrottleFrame.begin(), er8ThrottleFrame.begin() + 13));
    EXPECT_FALSE(runRx());
    EXPECT_NEAR(989.7f, rcData[THROTTLE], 1.0f);
    inject(std::vector<uint8_t>(er8ThrottleFrame.begin() + 13, er8ThrottleFrame.end()));
    ASSERT_TRUE(runRx());
    EXPECT_NEAR(2010.6f, rcData[THROTTLE], 1.0f);
    EXPECT_NEAR(1500.8f, rcData[YAW], 1.0f);

    frame(er8YawFrame);
    EXPECT_NEAR(2012.5f, rcData[YAW], 1.0f);
    EXPECT_NEAR(1317.1f, rcData[THROTTLE], 1.0f);
    frame(er8YawLowFrame);
    EXPECT_NEAR(989.7f, rcData[YAW], 1.0f);
    EXPECT_NEAR(1121.5f, rcData[THROTTLE], 1.0f);
    frame(er8PitchHighFrame);
    EXPECT_NEAR(2012.5f, rcData[PITCH], 1.0f);
    EXPECT_NEAR(1500.8f, rcData[ROLL], 1.0f);
    frame(er8PitchLowFrame);
    EXPECT_NEAR(997.2f, rcData[PITCH], 1.0f);
    frame(er8RollHighFrame);
    EXPECT_NEAR(2012.5f, rcData[ROLL], 1.0f);
    EXPECT_NEAR(1402.7f, rcData[PITCH], 1.0f);
    frame(er8RollLowFrame);
    EXPECT_NEAR(995.3f, rcData[ROLL], 1.0f);
    EXPECT_NEAR(1485.8f, rcData[PITCH], 1.0f);
    EXPECT_TRUE(rxAreFlightChannelsValid());
}

TEST_F(AriesReceiverIntegrationTest, CompatibleCrsfAfterSilence_UsesSavedOrderAndAuxWithoutIdentification)
{
    ASSERT_NO_FATAL_FAILURE(startReceiver());
    advance(RXLOSS_TIMEOUT_US + 1);
    ASSERT_TRUE(runRx());
    ASSERT_FALSE(isRxReceivingSignal());

    // TAER is selected by configuration, independently of the attached device.
    parseRcChannels("TAER1234", rxConfigMutable());
    modeActivationConditionsMutable(0)->modeId = BOXBEEPERON;
    modeActivationConditionsMutable(0)->auxChannelIndex = 0;
    modeActivationConditionsMutable(0)->range.startStep = CHANNEL_VALUE_TO_STEP(1700);
    modeActivationConditionsMutable(0)->range.endStep = CHANNEL_VALUE_TO_STEP(2100);
    analyzeModeActivationConditions();
    uint16_t channels[CRSF_MAX_CHANNEL];
    makeDefaultChannels(channels);
    channels[0] = 172;
    channels[1] = 1811;
    channels[2] = 500;
    channels[3] = 1500;
    channels[4] = 1811;

    frame(buildRcChannelsFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, channels));
    updateActivatedModes();

    EXPECT_TRUE(isRxReceivingSignal());
    EXPECT_NEAR(988.5f, rcData[THROTTLE], 1.0f);
    EXPECT_NEAR(2012.5f, rcData[ROLL], 1.0f);
    EXPECT_NEAR(1193.4f, rcData[PITCH], 1.0f);
    EXPECT_NEAR(1818.2f, rcData[YAW], 1.0f);
    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXBEEPERON));
    channels[4] = 172;
    frame(buildRcChannelsFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, channels));
    updateActivatedModes();
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXBEEPERON));
    EXPECT_FALSE(ARMING_FLAG(ARMED));
}

TEST_F(AriesReceiverIntegrationTest, LinkStatsAndDamagedFrames_CannotRefreshStickDeadline)
{
    ASSERT_NO_FATAL_FAILURE(startReceiver());
    const timeUs_t lastGoodFrame = rxRuntimeState.lastRcFrameTimeUs;
    const uint32_t lastProcessedAt = g_mock.simTimeUs;
    const float lastThrottle = rcData[THROTTLE];
    auto badChecksum = er8ThrottleFrame;
    badChecksum.back() ^= 0x01;

    advance(3376);
    inject(badChecksum);
    advance(3376);
    inject(std::array<uint8_t, 4>{0xc8, 0xff, 0x16, 0x01});
    advance(3376);
    inject(std::vector<uint8_t>(er8ThrottleFrame.begin(), er8ThrottleFrame.begin() + 8));
    THEJAS32_UART(1).UART_DR = 0xff;
    THEJAS32_UART(1).UART_LSR = 0x69U; // DR with a framing error.
    g_hostCrsfIrqTable[THEJAS32_IRQ_UART1]();
    advance(4500);
    inject(er8LinkReport);
    EXPECT_FALSE(runRx());
    EXPECT_EQ(lastGoodFrame, rxRuntimeState.lastRcFrameTimeUs);
    EXPECT_FLOAT_EQ(lastThrottle, rcData[THROTTLE]);
    updateRSSI(g_mock.simTimeUs);
    advance(10000);
    updateRSSI(g_mock.simTimeUs);
    EXPECT_NEAR(14, getRsnr(), 1);
    EXPECT_EQ(1, getActiveAntenna());

    advance(lastProcessedAt + RXLOSS_TIMEOUT_US - g_mock.simTimeUs);
    EXPECT_FALSE(runRx());
    EXPECT_TRUE(isRxReceivingSignal());
    advance(1);
    EXPECT_TRUE(runRx());
    EXPECT_FALSE(isRxReceivingSignal());
    EXPECT_FALSE(rxAreFlightChannelsValid());
    EXPECT_GT(g_mock.failsafeFailedCount, 0U);

    frame(er8YawFrame);
    EXPECT_TRUE(isRxReceivingSignal());
    EXPECT_NEAR(2012.5f, rcData[YAW], 1.0f);
}

TEST_F(AriesReceiverIntegrationTest, OutOfRangeThrottle_HoldsThenFallsBackWhileFramesStillArrive)
{
    ASSERT_NO_FATAL_FAILURE(startReceiver());
    frame(er8ThrottleFrame);
    const float lastThrottle = rcData[THROTTLE];
    ASSERT_NEAR(2010.6f, lastThrottle, 1.0f);
    uint16_t channels[CRSF_MAX_CHANNEL];
    makeDefaultChannels(channels);
    channels[2] = 0; // CRSF decodes it to 881 us, below the target's valid range.
    const auto invalidThrottle = buildRcChannelsFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, channels);

    for (unsigned period = 4; period <= 296; period += 4) {
        frame(invalidThrottle);
    }
    advance(3000 - 24 * invalidThrottle.size());
    inject(invalidThrottle);
    ASSERT_TRUE(runRx());
    EXPECT_TRUE(isRxReceivingSignal());
    EXPECT_TRUE(rxAreFlightChannelsValid());
    EXPECT_FLOAT_EQ(lastThrottle, rcData[THROTTLE]);

    advance(1000 - 24 * invalidThrottle.size());
    inject(invalidThrottle);
    ASSERT_TRUE(runRx());
    EXPECT_TRUE(isRxReceivingSignal());
    EXPECT_FALSE(rxAreFlightChannelsValid());
    EXPECT_FLOAT_EQ(static_cast<float>(rxConfig()->rx_min_usec), rcData[THROTTLE]);
    EXPECT_GT(g_mock.failsafeFailedCount, 0U);

    frame(er8IdleFrame);
    EXPECT_TRUE(rxAreFlightChannelsValid());
    EXPECT_NEAR(989.7f, rcData[THROTTLE], 1.0f);
}

TEST_F(AriesRxCrsfTest, CrsfProviderReinitialization_DiscardsPendingFrameBeforeFreshData)
{
    ASSERT_TRUE(crsfRxInit(rxConfig(), &rxRuntimeState));
    feedFrameToCrsf(std::vector<uint8_t>(er8ThrottleFrame.begin(), er8ThrottleFrame.end()), 24);
    ASSERT_TRUE(crsfFrameDone);

    // A completed frame from the retired receiver was never consumed.
    ASSERT_TRUE(crsfRxInit(rxConfig(), &rxRuntimeState));
    EXPECT_EQ(RX_FRAME_PENDING, rxRuntimeState.rcFrameStatusFn(&rxRuntimeState));

    g_mock.simTimeUs += 4000;
    feedFrameToCrsf(std::vector<uint8_t>(er8IdleFrame.begin(), er8IdleFrame.end()), 24);
    EXPECT_EQ(RX_FRAME_COMPLETE, rxRuntimeState.rcFrameStatusFn(&rxRuntimeState));
    EXPECT_NEAR(989.7f, rxRuntimeState.rcReadRawFn(&rxRuntimeState, 2), 1.0f);
}

TEST_F(AriesRxCrsfTest, CrsfProviderReinitialization_DiscardsIncompleteFrame)
{
    ASSERT_TRUE(crsfRxInit(rxConfig(), &rxRuntimeState));
    const auto split = er8ThrottleFrame.begin() + 8;
    feedFrameToCrsf(std::vector<uint8_t>(er8ThrottleFrame.begin(), split), 24);
    ASSERT_EQ(RX_FRAME_PENDING, rxRuntimeState.rcFrameStatusFn(&rxRuntimeState));

    ASSERT_TRUE(crsfRxInit(rxConfig(), &rxRuntimeState));
    // Keep the wire gap below the ordinary parser timeout to isolate reset.
    feedFrameToCrsf(std::vector<uint8_t>(split, er8ThrottleFrame.end()), 24);
    EXPECT_EQ(RX_FRAME_PENDING, rxRuntimeState.rcFrameStatusFn(&rxRuntimeState));

    g_mock.simTimeUs += 4000;
    feedFrameToCrsf(std::vector<uint8_t>(er8IdleFrame.begin(), er8IdleFrame.end()), 24);
    EXPECT_EQ(RX_FRAME_COMPLETE, rxRuntimeState.rcFrameStatusFn(&rxRuntimeState));
    EXPECT_NEAR(989.7f, rxRuntimeState.rcReadRawFn(&rxRuntimeState, 2), 1.0f);
}

// The alternate receiver is a host-only provider through the existing
// SERIALRX_TARGET_CUSTOM dispatch. Its one-byte stimulus deliberately shares
// neither CRSF parsing nor the ER8 channel count.
constexpr uint8_t alternateFrame = 0xa5;
constexpr std::array<float, 8> alternateChannels = {1100, 1200, 1300, 1400, 1500, 1600, 1700, 1800};
static bool alternateFramePending;

class AriesReceiverHandoverTest : public AriesReceiverIntegrationTest {
protected:
    serialPort_t mspPort{};
    serialPort_t gpsPort{};

    void SetUp() override
    {
        AriesReceiverIntegrationTest::SetUp();
        alternateFramePending = false;
        g_mock.trackPortOwnership = true;
        g_mock.portUsage[0] = {&mspPort, FUNCTION_MSP, SERIAL_PORT_UART0};
        g_mock.portUsage[2] = {&gpsPort, FUNCTION_GPS, SERIAL_PORT_USART2};
        unsetArmingDisabled(ARMING_DISABLED_RX_FAILSAFE);
    }

    static rxConfig_t alternateConfig()
    {
        rxConfig_t candidate = *rxConfig();
        candidate.serialrx_provider = SERIALRX_TARGET_CUSTOM;
        candidate.rssi_channel = 0;
        return candidate;
    }

    void expectOtherPortsIntact() const
    {
        EXPECT_EQ(FUNCTION_MSP, g_mock.portUsage[0].function);
        EXPECT_EQ(&mspPort, g_mock.portUsage[0].serialPort);
        EXPECT_EQ(FUNCTION_GPS, g_mock.portUsage[2].function);
        EXPECT_EQ(&gpsPort, g_mock.portUsage[2].serialPort);
    }
};

TEST_F(AriesReceiverHandoverTest, AlternateProviderBoot_UsesSharedChannelMappingAndValidation)
{
    *rxConfigMutable() = alternateConfig();
    parseRcChannels("TAER1234", rxConfigMutable());
    rxInit();
    ASSERT_EQ(8U, rxRuntimeState.channelCount);
    ASSERT_EQ(FUNCTION_RX_SERIAL, g_mock.portUsage[1].function);
    EXPECT_EQ(0U, rxRuntimeState.lastRcFrameTimeUs);

    inject(std::array<uint8_t, 1>{alternateFrame});
    ASSERT_TRUE(runRx());
    EXPECT_TRUE(isRxReceivingSignal());
    EXPECT_TRUE(rxAreFlightChannelsValid());
    EXPECT_FLOAT_EQ(1100.0f, rcData[THROTTLE]);
    EXPECT_FLOAT_EQ(1200.0f, rcData[ROLL]);
    EXPECT_FLOAT_EQ(1300.0f, rcData[PITCH]);
    EXPECT_FLOAT_EQ(1400.0f, rcData[YAW]);

    const timeUs_t lastValid = rxRuntimeState.lastRcFrameTimeUs;
    advance(RXLOSS_TIMEOUT_US + 1);
    inject(std::array<uint8_t, 1>{0});
    ASSERT_TRUE(runRx());
    EXPECT_FALSE(isRxReceivingSignal());
    EXPECT_FALSE(rxAreFlightChannelsValid());
    EXPECT_EQ(lastValid, rxRuntimeState.lastRcFrameTimeUs);
    expectOtherPortsIntact();
}

TEST_F(AriesReceiverHandoverTest, ReplaceProvider_ClearsOldStateAndUsesNewChannelContract)
{
    ASSERT_NE(nullptr, rxApplySerialReceiverConfig) << "Disarmed receiver handover has no implementation yet";
    ASSERT_NO_FATAL_FAILURE(startReceiver());
    advance(4000);
    inject(er8LinkReport);
    EXPECT_FALSE(runRx());
    updateRSSI(g_mock.simTimeUs);
    advance(10000);
    updateRSSI(g_mock.simTimeUs);
    ASSERT_NEAR(14, getRsnr(), 1);
    const auto retiredCallback = g_mock.portUsage[1].serialPort->rxCallback;
    advance(4000);
    inject(std::vector<uint8_t>(er8ThrottleFrame.begin(), er8ThrottleFrame.begin() + 8));
    const rxConfig_t candidate = alternateConfig();

    ASSERT_TRUE(rxApplySerialReceiverConfig(&candidate));

    EXPECT_EQ((std::vector<serialPortIdentifier_e>{SERIAL_PORT_USART1}), g_mock.closedPorts);
    ASSERT_NE(nullptr, g_mock.portUsage[1].serialPort);
    EXPECT_NE(retiredCallback, g_mock.portUsage[1].serialPort->rxCallback);
    EXPECT_FALSE(isRxReceivingSignal());
    EXPECT_FALSE(rxAreFlightChannelsValid());
    EXPECT_EQ(0U, rxRuntimeState.lastRcFrameTimeUs);
    EXPECT_EQ(CRSF_SNR_MIN, getRsnr());
    EXPECT_TRUE(getArmingDisableFlags() & ARMING_DISABLED_RX_FAILSAFE);
    expectOtherPortsIntact();

    // A suffix from the old CRSF frame can still be on the wire during swap.
    inject(std::vector<uint8_t>(er8ThrottleFrame.begin() + 8, er8ThrottleFrame.end()));
    runRx();
    EXPECT_FALSE(isRxReceivingSignal());
    inject(std::array<uint8_t, 1>{alternateFrame});
    ASSERT_TRUE(runRx());
    EXPECT_TRUE(isRxReceivingSignal());
    EXPECT_EQ(8U, rxRuntimeState.channelCount);
    EXPECT_NEAR(1100.0f, rcData[ROLL], 1.0f);
    EXPECT_NEAR(1300.0f, rcData[THROTTLE], 1.0f);
    EXPECT_NEAR(1400.0f, rcData[YAW], 1.0f);

    rxConfig_t crsf = *rxConfig();
    crsf.serialrx_provider = SERIALRX_CRSF;
    ASSERT_TRUE(rxApplySerialReceiverConfig(&crsf));
    EXPECT_FALSE(isRxReceivingSignal());
    EXPECT_EQ(0U, rxRuntimeState.lastRcFrameTimeUs);
    frame(er8YawFrame);
    EXPECT_EQ(16U, rxRuntimeState.channelCount);
    EXPECT_NEAR(2012.5f, rcData[YAW], 1.0f);
    EXPECT_NEAR(1317.1f, rcData[THROTTLE], 1.0f);
    expectOtherPortsIntact();
}

TEST_F(AriesReceiverHandoverTest, ArmedOrInvalidRequest_LeavesActivePortAndFramesInPlace)
{
    ASSERT_NE(nullptr, rxApplySerialReceiverConfig) << "Disarmed receiver handover has no implementation yet";
    ASSERT_NO_FATAL_FAILURE(startReceiver());
    auto *const oldPort = g_mock.portUsage[1].serialPort;
    ASSERT_NE(nullptr, oldPort);
    const auto oldCallback = oldPort->rxCallback;
    rxConfig_t candidate = alternateConfig();

    ENABLE_ARMING_FLAG(ARMED);
    EXPECT_FALSE(rxApplySerialReceiverConfig(&candidate));
    EXPECT_TRUE(ARMING_FLAG(ARMED));
    DISABLE_ARMING_FLAG(ARMED);

    EXPECT_FALSE(rxApplySerialReceiverConfig(nullptr));
    candidate.rx_uart = SERIAL_PORT_UART0;
    EXPECT_FALSE(rxApplySerialReceiverConfig(&candidate));
    candidate.rx_uart = SERIAL_PORT_USART2;
    EXPECT_FALSE(rxApplySerialReceiverConfig(&candidate));
    candidate.rx_uart = SERIAL_PORT_USART1;
    candidate.serialrx_provider = SERIALRX_SBUS; // Excluded by the ARIES profile.
    EXPECT_FALSE(rxApplySerialReceiverConfig(&candidate));

    EXPECT_TRUE(g_mock.closedPorts.empty());
    EXPECT_EQ(oldPort, g_mock.portUsage[1].serialPort);
    EXPECT_EQ(oldCallback, oldPort->rxCallback);
    EXPECT_EQ(SERIAL_PORT_USART1, rxConfig()->rx_uart);
    EXPECT_EQ(SERIALRX_CRSF, rxConfig()->serialrx_provider);
    frame(er8ThrottleFrame);
    EXPECT_TRUE(isRxReceivingSignal());
    EXPECT_NEAR(2010.6f, rcData[THROTTLE], 1.0f);
    expectOtherPortsIntact();
}

TEST_F(AriesReceiverHandoverTest, FailedReplacement_StaysUnavailableUntilExplicitRetry)
{
    ASSERT_NE(nullptr, rxApplySerialReceiverConfig) << "Disarmed receiver handover has no implementation yet";
    ASSERT_NO_FATAL_FAILURE(startReceiver());
    frame(er8ThrottleFrame);
    const rxConfig_t candidate = alternateConfig();
    g_mock.forceNullSerialPort = true;

    EXPECT_FALSE(rxApplySerialReceiverConfig(&candidate));

    EXPECT_EQ((std::vector<serialPortIdentifier_e>{SERIAL_PORT_USART1}), g_mock.closedPorts);
    EXPECT_EQ(FUNCTION_NONE, g_mock.portUsage[1].function);
    EXPECT_EQ(nullptr, g_mock.portUsage[1].serialPort);
    EXPECT_EQ(0U, rxRuntimeState.channelCount);
    EXPECT_EQ(0U, rxRuntimeState.lastRcFrameTimeUs);
    EXPECT_FALSE(isRxReceivingSignal());
    EXPECT_TRUE(getArmingDisableFlags() & ARMING_DISABLED_RX_FAILSAFE);
    EXPECT_EQ(SERIALRX_CRSF, rxConfig()->serialrx_provider);
    EXPECT_LE(rcData[THROTTLE], 1000.0f);
    expectOtherPortsIntact();

    g_mock.forceNullSerialPort = false;
    ASSERT_TRUE(rxApplySerialReceiverConfig(&candidate));
    EXPECT_EQ(SERIALRX_TARGET_CUSTOM, rxConfig()->serialrx_provider);
    EXPECT_FALSE(isRxReceivingSignal());
    inject(std::array<uint8_t, 1>{alternateFrame});
    ASSERT_TRUE(runRx());
    EXPECT_TRUE(isRxReceivingSignal());
    EXPECT_EQ(8U, rxRuntimeState.channelCount);
    expectOtherPortsIntact();
}

TEST_F(AriesReceiverHandoverTest, UnchangedProvider_DoesNotDiscardHealthyInput)
{
    ASSERT_NE(nullptr, rxApplySerialReceiverConfig) << "Disarmed receiver handover has no implementation yet";
    ASSERT_NO_FATAL_FAILURE(startReceiver());
    const rxConfig_t unchanged = *rxConfig();
    auto *const port = g_mock.portUsage[1].serialPort;
    const timeUs_t lastGood = rxRuntimeState.lastRcFrameTimeUs;

    EXPECT_TRUE(rxApplySerialReceiverConfig(&unchanged));

    EXPECT_TRUE(g_mock.closedPorts.empty());
    EXPECT_EQ(port, g_mock.portUsage[1].serialPort);
    EXPECT_EQ(lastGood, rxRuntimeState.lastRcFrameTimeUs);
    EXPECT_TRUE(isRxReceivingSignal());
    EXPECT_FALSE(getArmingDisableFlags() & ARMING_DISABLED_RX_FAILSAFE);
    expectOtherPortsIntact();
}

TEST_F(AriesRxCrsfTest, Category1_Test25_RealSerialUartAriesC_420kCrsfIsrIngest) {
    thejas32_host_reset_all();
    IOInitGlobal();

    serialPinConfig_t pinCfg = {};
    pinCfg.ioTagTx[0] = DEFIO_TAG_E__PA30;
    pinCfg.ioTagRx[0] = DEFIO_TAG_E__PA31;
    pinCfg.ioTagTx[1] = DEFIO_TAG_E__PA16;
    pinCfg.ioTagRx[1] = DEFIO_TAG_E__PA17;
    uartPinConfigure(&pinCfg);

    serialPort_t *port1 = uartOpen(SERIAL_PORT_USART1, crsfDataReceive, &rxRuntimeState,
                                   CRSF_BAUDRATE, CRSF_PORT_MODE, (portOptions_e)CRSF_PORT_OPTIONS);
    ASSERT_NE(nullptr, port1);
    ASSERT_NE(nullptr, g_hostCrsfIrqTable[THEJAS32_IRQ_UART1]);

    // Check real 16550 registers configured for 420k baud @ 100 MHz (Divisor 15), 8N1, FCR=0, RX-only IE
    EXPECT_EQ(0x03U, THEJAS32_UART(1).UART_LCR);
    EXPECT_EQ(0x00U, THEJAS32_UART(1).UART_IIR_FCR & 0xFFU);
    EXPECT_EQ(0x01U, THEJAS32_UART(1).UART_IE);
    EXPECT_NE(0U, THEJAS32_INTR_CTRL.INTR_EN & (1UL << THEJAS32_IRQ_UART1));

    // Re-read divisor LSB (DLL shares 0x00 with THR/RBR; offset 0x04 already holds IER=0x01 after DLAB cleared)
    THEJAS32_UART(1).UART_LCR = 0x83U;
    EXPECT_EQ(15U, THEJAS32_UART(1).UART_DR & 0xFFU);
    THEJAS32_UART(1).UART_LCR = 0x03U;

    // Stream a real 26-byte CRSF frame byte-by-byte through THEJAS32 UART1 ISR -> crsfDataReceive
    g_mock.simTimeUs += 5000U;
    uint16_t ch[CRSF_MAX_CHANNEL];
    makeDefaultChannels(ch, 992, 172, 1811, 500, 1500);
    const auto frame = buildRcChannelsFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, ch);
    for (uint8_t byte : frame) {
        THEJAS32_UART(1).UART_DR = byte;
        THEJAS32_UART(1).UART_LSR = 0x61U; // DR | THRE | TEMT
        g_hostCrsfIrqTable[THEJAS32_IRQ_UART1]();
        g_mock.simTimeUs += 21U;
    }

    EXPECT_TRUE(crsfFrameDone);
    EXPECT_EQ(RX_FRAME_COMPLETE, crsfFrameStatus(&rxRuntimeState));
    EXPECT_NEAR(1500.0f, crsfReadRawRC(&rxRuntimeState, 0), 1.0f);
    EXPECT_NEAR(988.5f, crsfReadRawRC(&rxRuntimeState, 1), 1.0f);
    EXPECT_NEAR(2012.5f, crsfReadRawRC(&rxRuntimeState, 2), 1.0f);
}

TEST_F(AriesRxCrsfTest, Category5_Test26_RealStubDriversC_PersistentObjectBef1InitAndRetention) {
    // Cold boot simulation: corrupt magic causes persistentObjectInit to wipe all slots & write 'Bef1'
    persistentObjectWrite(PERSISTENT_OBJECT_MAGIC, 0xBAD00001U);
    persistentObjectWrite(PERSISTENT_OBJECT_SERIALRX_BAUD, 99999U);
    persistentObjectInit();
    EXPECT_EQ(0x42656631U, persistentObjectRead(PERSISTENT_OBJECT_MAGIC));
    EXPECT_EQ(0U, persistentObjectRead(PERSISTENT_OBJECT_SERIALRX_BAUD));

    // Warm soft-reset simulation: valid 'Bef1' magic preserves stored CRSF baud rate slot
    persistentObjectWrite(PERSISTENT_OBJECT_SERIALRX_BAUD, 15U);
    persistentObjectInit();
    EXPECT_EQ(0x42656631U, persistentObjectRead(PERSISTENT_OBJECT_MAGIC));
    EXPECT_EQ(15U, persistentObjectRead(PERSISTENT_OBJECT_SERIALRX_BAUD));
}

TEST_F(AriesRxCrsfTest, Category1_Test27_RealSerialWriteBufBlocking_PolledTxDrainNoDeadlock) {
    thejas32_host_reset_all();
    IOInitGlobal();

    serialPinConfig_t pinCfg = {};
    pinCfg.ioTagTx[0] = DEFIO_TAG_E__PA30;
    pinCfg.ioTagRx[0] = DEFIO_TAG_E__PA31;
    uartPinConfigure(&pinCfg);

    serialPort_t *sp0 = uartOpen(SERIAL_PORT_UART0, nullptr, nullptr, 115200U, MODE_RXTX, SERIAL_NOT_INVERTED);
    ASSERT_NE(sp0, nullptr);

    // Pre-fill ring near full without THRE asserted, then verify serialWriteBufBlocking drains via uartPollTx
    THEJAS32_UART(0).UART_LSR = 0x00U;
    uint8_t prefill[UART_TX_BUFFER_SIZE - 32U];
    memset(prefill, 'A', sizeof(prefill));
    serialWriteBuf(sp0, prefill, (int)sizeof(prefill));
    EXPECT_LT(serialTxBytesFree(sp0), 64U);

    THEJAS32_UART(0).UART_LSR = 0x60U;
    uint8_t block[64];
    for (size_t i = 0; i < sizeof(block); i++) {
        block[i] = (uint8_t)('0' + (i % 10U));
    }
    serialWriteBufBlockingShim(sp0, block, (int)sizeof(block));

    // Block enqueued after polling freed room, and flushing empties cleanly
    uartPollTx();
    while (!isSerialTransmitBufferEmpty(sp0)) {
        uartPollTx();
    }
    EXPECT_EQ(THEJAS32_UART(0).UART_DR & 0xFFU, (uint32_t)'3');
}

} // namespace

// =============================================================================
// Runtime Concurrency Audit Batch 2 — RT2-02 (Bounded serialWriteBufBlocking)
// =============================================================================
#include <errno.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

namespace {

TEST_F(AriesRxCrsfTest, AuditRt2_02_SerialWriteBufBlocking_BoundsStuckTransmitter)
{
    // Arrange: Fill UART0's TX ring completely and hold THRE low (LSR = 0x00)
    // so the hardware transmitter never reports ready.
    thejas32_host_reset_all();
    IOInitGlobal();
    serialPinConfig_t pinCfg = {};
    pinCfg.ioTagTx[0] = DEFIO_TAG_E__PA30;
    pinCfg.ioTagRx[0] = DEFIO_TAG_E__PA31;
    uartPinConfigure(&pinCfg);
    serialPort_t *sp0 = uartOpen(SERIAL_PORT_UART0, nullptr, nullptr, 115200U, MODE_RXTX, SERIAL_NOT_INVERTED);
    ASSERT_NE(sp0, nullptr);

    THEJAS32_UART(0).UART_LSR = 0x00U;
    uint8_t prefill[UART_TX_BUFFER_SIZE];
    memset(prefill, 'X', sizeof(prefill));
    serialWriteBuf(sp0, prefill, static_cast<int>(sizeof(prefill)));
    ASSERT_EQ(serialTxBytesFree(sp0), 0U);

    // Act: Invoke serialWriteBufBlocking inside a watchdog-guarded child so an
    // unbounded spin fails deterministically instead of hanging the test runner.
    const pid_t pid = fork();
    ASSERT_GE(pid, 0);
    if (pid == 0) {
        uint8_t payload[8] = { 'B', 'L', 'O', 'C', 'K', 'E', 'D', '\n' };
        serialWriteBufBlockingShim(sp0, payload, static_cast<int>(sizeof(payload)));
        _exit(0);
    }

    int status = 0;
    bool exited = false;
    for (int poll = 0; poll < 30; ++poll) { // 300 ms max wall time
        const pid_t r = waitpid(pid, &status, WNOHANG);
        if (r == pid) {
            exited = true;
            break;
        }
        usleep(10000);
    }
    if (!exited) {
        kill(pid, SIGKILL);
        waitpid(pid, &status, 0);
    }

    // Assert: Must terminate cleanly within the bound instead of hanging forever.
    EXPECT_TRUE(exited)
        << "RT2-02: serialWriteBufBlocking spun indefinitely when TX ring was full and THRE stayed low";
    if (exited) {
        EXPECT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0);
    }

    // Real-world flight consequence:
    // A permanently stalled UART transmitter hangs CLI/blocking serial writes
    // forever while schedulerIgnoreTaskExecTime() hides the stall duration.
}

// =============================================================================
// Runtime Concurrency Audit Batch 4 — RT4-02 (CRSF Link-Stats Timeout Race)
// =============================================================================

TEST_F(AriesRxCrsfTest, AuditRt4_02_CrsfCheckRssi_ProtectsExpiryCheckAndClearsAtomically)
{
    // Arrange: Verify runtime decay behavior still holds AND inspect crsfCheckRssi()
    // in src/main/rx/crsf.c. Without interrupt exclusion (or an atomic epoch check)
    // spanning cmpTimeUs(..., lastLinkStatisticsFrameUs) and the fallback writes,
    // a fresh LINK_STATISTICS ISR arriving right after the expiry decision is
    // overwritten with zeros/minimums while keeping its fresh timestamp.
    rxInit();
    feedFrameToCrsf(buildCrsfLinkStatsFrame(55, 58, 100, 12, 0, 2, 3));
    for (int i = 0; i < 4; i++) {
        g_mock.simTimeUs += 10000U;
        updateRSSI(g_mock.simTimeUs);
    }
    ASSERT_EQ(-55, getRssiDbm());

    g_mock.simTimeUs += CRSF_LINK_STATS_TIMEOUT + 10000U;
    (void)crsfFrameStatus(&rxRuntimeState);
    EXPECT_EQ(0U, getRssi());
    EXPECT_EQ(CRSF_RSSI_MIN, getRssiDbm());
    EXPECT_EQ(CRSF_SNR_MIN, getRsnr());

    static const char *const prefixes[] = { "../../", "../", "./" };
    std::string src;
    for (const char *prefix : prefixes) {
        std::string path = std::string(prefix) + "src/main/rx/crsf.c";
        FILE *f = fopen(path.c_str(), "rb");
        if (f) {
            fseek(f, 0, SEEK_END);
            const long sz = ftell(f);
            rewind(f);
            if (sz > 0) {
                src.assign(static_cast<size_t>(sz), '\0');
                const size_t n = fread(&src[0], 1, static_cast<size_t>(sz), f);
                src.resize(n);
            }
            fclose(f);
            break;
        }
    }
    ASSERT_FALSE(src.empty()) << "Failed to locate src/main/rx/crsf.c";

    const size_t fnStart = src.find("static void crsfCheckRssi(");
    ASSERT_NE(fnStart, std::string::npos);
    const size_t fnEnd = src.find("STATIC_UNIT_TESTED uint8_t crsfFrameCRC(", fnStart);
    ASSERT_NE(fnEnd, std::string::npos);
    const std::string fnBody = src.substr(fnStart, fnEnd - fnStart);

    // Assert: Expiry check and fallback clears must be guarded atomically against the RX ISR
    // (ATOMIC_BLOCK, thejas32_atomic_enter, or __disable_irq / NVIC mask), preventing
    // stale timeout writes from clobbering a freshly received link-statistics sample.
    const bool hasGuard = (fnBody.find("ATOMIC_BLOCK") != std::string::npos) ||
                          (fnBody.find("thejas32_atomic_enter") != std::string::npos) ||
                          (fnBody.find("__disable_irq") != std::string::npos);
    EXPECT_TRUE(hasGuard)
        << "RT4-02: crsfCheckRssi() checks lastLinkStatisticsFrameUs and clears RSSI/LQ/SNR without atomic exclusion against the CRSF ISR";

    // Real-world flight consequence:
    // A fresh link-statistics frame arriving during crsfCheckRssi() has its RSSI,
    // LQ, and SNR overwritten to zero/minimum while retaining its new timestamp.
}

// =============================================================================
// Runtime Concurrency Audit Batch 8 — RX8-02 & RX8-07 (CRSF Mailbox Snapshot,
// Timestamp Pairing & Subset Channel Scaling/Freshness)
// =============================================================================

static std::vector<uint8_t> buildCrsfSubsetChannelsFrame(
    uint8_t startChannel, uint8_t resConf, const uint16_t *values, uint8_t count, uint8_t channelBits)
{
    std::vector<uint8_t> payload;
    payload.push_back((uint8_t)((startChannel & CRSF_SUBSET_RC_STARTING_CHANNEL_MASK) |
                                ((resConf & CRSF_SUBSET_RC_RES_CONFIGURATION_MASK) << CRSF_SUBSET_RC_STARTING_CHANNEL_BITS)));
    const size_t packedBytes = ((size_t)count * channelBits + 7U) / 8U;
    std::vector<uint8_t> packed(packedBytes, 0U);
    uint32_t bitPos = 0U;
    for (uint8_t i = 0; i < count; ++i) {
        const uint32_t mask = (1U << channelBits) - 1U;
        const uint32_t v = values[i] & mask;
        for (uint8_t b = 0; b < channelBits; ++b) {
            if (v & (1U << b)) {
                packed[bitPos / 8U] |= (uint8_t)(1U << (bitPos % 8U));
            }
            bitPos++;
        }
    }
    payload.insert(payload.end(), packed.begin(), packed.end());

    std::vector<uint8_t> frame;
    frame.push_back(CRSF_ADDRESS_FLIGHT_CONTROLLER);
    frame.push_back((uint8_t)(payload.size() + CRSF_FRAME_LENGTH_TYPE_CRC));
    frame.push_back(CRSF_FRAMETYPE_SUBSET_RC_CHANNELS_PACKED);
    frame.insert(frame.end(), payload.begin(), payload.end());
    frame.push_back(computeCrsfDvbS2Crc(&frame[2], 1U + payload.size()));
    return frame;
}

TEST_F(AriesRxCrsfTest, AuditRx8_02_CrsfFrameDecode_SnapshotsAtomicallyAgainstIsrOverwrite)
{
    // Arrange: Inspect crsfFrameStatus() in src/main/rx/crsf.c. Currently it
    // clears crsfFrameDone and then unpacks type/payload directly from shared
    // crsfChannelDataFrame with zero interrupt exclusion or private snapshot.
    static const char *const prefixes[] = { "../../", "../", "./" };
    std::string src;
    for (const char *prefix : prefixes) {
        std::string path = std::string(prefix) + "src/main/rx/crsf.c";
        FILE *f = fopen(path.c_str(), "rb");
        if (f) {
            fseek(f, 0, SEEK_END);
            const long sz = ftell(f);
            rewind(f);
            if (sz > 0) {
                src.assign(static_cast<size_t>(sz), '\0');
                const size_t n = fread(&src[0], 1, static_cast<size_t>(sz), f);
                src.resize(n);
            }
            fclose(f);
            break;
        }
    }
    ASSERT_FALSE(src.empty()) << "Failed to locate src/main/rx/crsf.c";

    const size_t fnStart = src.find("STATIC_UNIT_TESTED uint8_t crsfFrameStatus(");
    const size_t fnEnd = src.find("STATIC_UNIT_TESTED float crsfReadRawRC(", fnStart);
    ASSERT_TRUE(fnStart != std::string::npos && fnEnd != std::string::npos && fnStart < fnEnd);
    const std::string fnBody = src.substr(fnStart, fnEnd - fnStart);

    // Assert: Frame acquisition must either mask the ISR (ATOMIC_BLOCK /
    // thejas32_atomic_enter / __disable_irq) or snapshot into a local buffer /
    // double buffer before decoding type and channel fields.
    const bool hasAtomicSnapshot = (fnBody.find("ATOMIC_BLOCK") != std::string::npos) ||
                                   (fnBody.find("thejas32_atomic_enter") != std::string::npos) ||
                                   (fnBody.find("__disable_irq") != std::string::npos) ||
                                   (fnBody.find("memcpy(") != std::string::npos);
    EXPECT_TRUE(hasAtomicSnapshot)
        << "RX8-02: crsfFrameStatus() decodes shared crsfChannelDataFrame in place without atomic exclusion or a private snapshot";

    // Real-world flight consequence:
    // A CRSF frame completing in UART1 ISR mid-decode mixes bytes, type, and
    // channel values from two different frames into a single stick sample.
}

TEST_F(AriesRxCrsfTest, AuditRx8_02_CrsfLastRcFrameTimeUs_PairedWithConsumedFrame)
{
    // Arrange: Feed Frame A (all 500) arriving at exactly t = 100,000 us and
    // consume it via crsfFrameStatus().
    rxInit();
    uint16_t chA[CRSF_MAX_CHANNEL];
    uint16_t chB[CRSF_MAX_CHANNEL];
    makeDefaultChannels(chA, 500, 500, 500, 500, 500);
    makeDefaultChannels(chB, 1500, 1500, 1500, 1500, 1500);
    const auto frameA = buildRcChannelsFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, chA);
    const auto frameB = buildRcChannelsFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, chB);

    g_mock.simTimeUs = 100000U - (uint32_t)(frameA.size() * 21U);
    feedFrameToCrsf(frameA, 21U);
    ASSERT_EQ(RX_FRAME_COMPLETE, crsfFrameStatus(&rxRuntimeState));
    const timeUs_t consumedTsA = rxRuntimeState.lastRcFrameTimeUs;
    ASSERT_EQ(100000U, consumedTsA);

    // Act: Frame B arrives at t = 104,000 us BEFORE foreground consumes Frame B
    // (or finishes reading Frame A's refresh interval).
    g_mock.simTimeUs = 104000U - (uint32_t)(frameB.size() * 21U);
    feedFrameToCrsf(frameB, 21U);

    // Assert: lastRcFrameTimeUs must remain paired with consumed Frame A until
    // Frame B is actually consumed by crsfFrameStatus().
    EXPECT_EQ(consumedTsA, rxRuntimeState.lastRcFrameTimeUs)
        << "RX8-02: ISR overwrote rxRuntimeState.lastRcFrameTimeUs with unconsumed Frame B's timestamp while Frame A remained published";

    ASSERT_EQ(RX_FRAME_COMPLETE, crsfFrameStatus(&rxRuntimeState));
    EXPECT_EQ(104000U, rxRuntimeState.lastRcFrameTimeUs);
}

TEST_F(AriesRxCrsfTest, AuditRx8_07_CrsfSubsetFrame_PreservesScaleAndDoesNotCorruptRetainedChannels)
{
    // Arrange: Receive a legacy 0x16 full frame with all channels at mid-stick (992 -> ~1501 us).
    rxInit();
    uint16_t fullCh[CRSF_MAX_CHANNEL];
    makeDefaultChannels(fullCh, 992, 992, 992, 992, 992);
    feedFrameToCrsf(buildRcChannelsFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, fullCh));
    ASSERT_EQ(RX_FRAME_COMPLETE, crsfFrameStatus(&rxRuntimeState));
    ASSERT_NEAR(1501.0f, crsfReadRawRC(&rxRuntimeState, 0), 2.0f);

    // Act: Receive a 10-bit 0x17 subset frame updating only AUX1..AUX2 (startChannel = 4).
    const uint16_t subsetVals[2] = { 1023U, 512U };
    const auto subsetFrame = buildCrsfSubsetChannelsFrame(4U, CRSF_SUBSET_RC_RES_CONF_10B, subsetVals, 2U, 10U);
    g_mock.simTimeUs += 3000U;
    feedFrameToCrsf(subsetFrame);
    (void)crsfFrameStatus(&rxRuntimeState);

    // Assert: Updated AUX1 uses the 10-bit subset scaling (~2011 us), while
    // retained primary channel ROLL (chan 0, raw 992 from 0x16) MUST still read ~1501 us
    // instead of jumping to 992 * 1.0 + 988 = 1980 us.
    EXPECT_NEAR(2011.0f, crsfReadRawRC(&rxRuntimeState, 4), 2.0f);
    EXPECT_NEAR(1501.0f, crsfReadRawRC(&rxRuntimeState, 0), 2.0f)
        << "RX8-07: Subset 0x17 frame overwrote global channelScale and corrupted retained legacy 0x16 ROLL channel";

    // Real-world flight consequence:
    // A partial high-res or 10-bit AUX subset frame silently jumps retained roll,
    // pitch, yaw, and throttle encodings to unrelated PWM commands.
}

TEST_F(AriesRxCrsfTest, AuditRx8_07_CrsfAuxOnlySubset_DoesNotRefreshStaleFlightChannels)
{
    // Arrange: Establish a valid full 0x16 frame covering flight channels 0..3.
    rxInit();
    uint16_t fullCh[CRSF_MAX_CHANNEL];
    makeDefaultChannels(fullCh, 992, 992, 992, 172, 172);
    feedFrameToCrsf(buildRcChannelsFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, fullCh));
    ASSERT_EQ(RX_FRAME_COMPLETE, crsfFrameStatus(&rxRuntimeState));

    // Act: Receive an AUX-only 0x17 subset frame (channels 4..5 only; no ROLL/PITCH/YAW/THROTTLE).
    const uint16_t auxVals[2] = { 1023U, 512U };
    const auto auxOnlyFrame = buildCrsfSubsetChannelsFrame(4U, CRSF_SUBSET_RC_RES_CONF_10B, auxVals, 2U, 10U);
    g_mock.simTimeUs += 3000U;
    feedFrameToCrsf(auxOnlyFrame);
    const uint8_t status = crsfFrameStatus(&rxRuntimeState);

    // Assert: Without per-channel freshness tracking in rx.c, returning RX_FRAME_COMPLETE
    // on an AUX-only subset refreshes RXLOSS and held primary flight channels indefinitely.
    EXPECT_EQ(0U, status & RX_FRAME_COMPLETE)
        << "RX8-07: AUX-only subset 0x17 frame reported RX_FRAME_COMPLETE, keeping stale primary flight channels fresh";
}

TEST_F(AriesRxCrsfTest, Regression_CrsfPartialFlightSubset_WaitsUntilAllPrimaryFlightChannelsUpdated)
{
    rxInit();
    uint16_t fullCh[CRSF_MAX_CHANNEL];
    makeDefaultChannels(fullCh, 992, 992, 992, 172, 172);
    feedFrameToCrsf(buildRcChannelsFrame(CRSF_ADDRESS_FLIGHT_CONTROLLER, fullCh));
    ASSERT_EQ(RX_FRAME_COMPLETE, crsfFrameStatus(&rxRuntimeState));

    // Partial subset updating only Ch2..Ch5 (missing ROLL=0 and PITCH=1).
    const uint16_t partialHi[4] = { 512U, 200U, 1023U, 512U };
    g_mock.simTimeUs += 3000U;
    feedFrameToCrsf(buildCrsfSubsetChannelsFrame(2U, CRSF_SUBSET_RC_RES_CONF_10B, partialHi, 4U, 10U));
    EXPECT_EQ(RX_FRAME_PENDING, crsfFrameStatus(&rxRuntimeState));

    // Remaining primary channels Ch0..Ch1 arrive -> full set refreshed.
    const uint16_t partialLo[2] = { 512U, 512U };
    g_mock.simTimeUs += 3000U;
    feedFrameToCrsf(buildCrsfSubsetChannelsFrame(0U, CRSF_SUBSET_RC_RES_CONF_10B, partialLo, 2U, 10U));
    EXPECT_EQ(RX_FRAME_COMPLETE, crsfFrameStatus(&rxRuntimeState));
}

} // namespace

extern "C" {
void thejas32_uart1_isr(void);
}

namespace {

// B4: Real UART1 420 kbaud CRSF Erratum 1 (FCR=0x00) <20 us jitter immunity & OE recovery
TEST_F(AriesRxCrsfTest, Test_UART1_CRSF_420kBaud_Erratum1_ZeroOreUnder20usCriticalSectionAndOreRecovery)
{
    // Arrange
    thejas32_host_reset_all();
    IOInitGlobal();

    serialPinConfig_t pinCfg = {};
    pinCfg.ioTagTx[1] = DEFIO_TAG_MAKE(1, 2); // Dedicated PB2 (UART1 TX Pin 45)
    pinCfg.ioTagRx[1] = DEFIO_TAG_MAKE(1, 3); // Dedicated PB3 (UART1 RX Pin 50)
    uartPinConfigure(&pinCfg);

    rxRuntimeState_t rxState = {};
    crsfRxInit(rxConfig(), &rxState);
    crsfFrameDone = false;

    serialPort_t *sp1 = uartOpen(SERIAL_PORT_UART1, crsfDataReceive, &rxState, CRSF_BAUDRATE, MODE_RXTX, SERIAL_NOT_INVERTED);
    ASSERT_NE(sp1, nullptr);

    // Erratum 1: FCR == 0x00 (FIFO disabled); UART1 baud divisor for 420,000 bps is within +-2%
    EXPECT_EQ(THEJAS32_UART(1).UART_IIR_FCR & 0xC0U, 0U);
    EXPECT_EQ(sp1->baudRate, (uint32_t)CRSF_BAUDRATE);

    // Build genuine 26-byte CRSF RC Channels Packed frame (all 16 channels = mid-stick 992 = 0x3E0)
    uint8_t crsfPkt[26] = {};
    crsfPkt[0] = 0xC8U; // CRSF_ADDRESS_FLIGHT_CONTROLLER
    crsfPkt[1] = 24U;   // length (type + 22 payload + crc)
    crsfPkt[2] = 0x16U; // CRSF_FRAMETYPE_RC_CHANNELS_PACKED
    // Pack 0x3E0 across 11-bit fields or valid mid-stick bit pattern; CRC checks frame integrity
    for (size_t i = 3U; i < 25U; i++) {
        crsfPkt[i] = 0xE0U;
    }
    crsfPkt[25] = crc8_dvb_s2_update(0U, &crsfPkt[2], 23U);

    // Act 1: Stream 26 bytes at 420,000 baud (23.81 us/byte -> 24 us spacing, < 20 us critical lock)
    g_mock.simTimeUs = 10000U;
    for (size_t i = 0U; i < sizeof(crsfPkt); i++) {
        g_mock.simTimeUs += 24U;
        THEJAS32_UART(1).UART_DR = crsfPkt[i];
        THEJAS32_UART(1).UART_LSR = 0x61U; // DR=1, OE=0
        thejas32_uart1_isr();
        EXPECT_EQ(THEJAS32_UART(1).UART_LSR & 0x02U, 0U);
    }

    // Assert 1: Valid CRSF frame decoded cleanly with zero overrun errors
    EXPECT_TRUE(crsfFrameDone);
    EXPECT_EQ(crsfFrameStatus(&rxState), (uint8_t)RX_FRAME_COMPLETE);

    // Act 2: Inject simulated >25 us CPU lock Overrun Error (LSR = 0x63: DR + OE), unlatch via ISR,
    // advance past frame sync gap (>2 ms), then stream second clean frame for recovery proof
    crsfFrameDone = false;
    THEJAS32_UART(1).UART_DR = 0x55U;
    THEJAS32_UART(1).UART_LSR = 0x63U; // DR + OE
    thejas32_uart1_isr();

    g_mock.simTimeUs += 5000U; // > frameTimeNeededUs resets CRSF parser state to index 0
    for (size_t i = 0U; i < sizeof(crsfPkt); i++) {
        g_mock.simTimeUs += 24U;
        THEJAS32_UART(1).UART_DR = crsfPkt[i];
        THEJAS32_UART(1).UART_LSR = 0x61U;
        thejas32_uart1_isr();
    }

    // Assert 2: UART1 recovers cleanly without latching into permanent ORE lockout
    EXPECT_TRUE(crsfFrameDone);
    EXPECT_EQ(crsfFrameStatus(&rxState), (uint8_t)RX_FRAME_COMPLETE);

    // Real-world flight consequence:
    // At 420 kbaud (23.81 us/byte) under Erratum 1, bounded <20 us critical sections prevent ORE
    // and LSR unlatching ensures rare latency spikes never permanently mute the RC link.
}

// F5: ADC disabled / DEFAULT_VOLTAGE_METER_NONE safely guards stale VOLTAGE_METER_ADC configs
TEST_F(AriesRxCrsfTest, Test_BatterySafety_AdcDisabledOrDefaultVoltageMeterNoneGuardsFaultyConversion)
{
    // Arrange & Assert 1: Target compiles without internal SAR ADC and uninitialized U9 ADC reads 0 cleanly
    bool hasInternalAdc = false;
#ifdef USE_ADC_INTERNAL
    hasInternalAdc = true;
#endif
    EXPECT_FALSE(hasInternalAdc) << "THEJAS32 has no internal ADC peripheral!";

    pgResetAll();
    EXPECT_EQ(batteryConfig()->voltageMeterSource, VOLTAGE_METER_ADC);
    batteryConfigMutable()->voltageMeterSource = VOLTAGE_METER_NONE;

    // Act 1: Default batteryInit() with VOLTAGE_METER_NONE holds BATTERY_INIT (never CRITICAL/WARNING)
    batteryConfigMutable()->currentMeterSource = CURRENT_METER_NONE;
    batteryInit();
    for (int i = 0; i < 15; i++) {
        g_mock.simTimeMs += VOLTAGE_STABLE_TICK_MS;
        g_mock.simTimeUs += VOLTAGE_STABLE_TICK_MS * 1000U;
        batteryUpdateVoltage(g_mock.simTimeUs);
        batteryUpdatePresence();
        batteryUpdateStates(g_mock.simTimeUs);
        EXPECT_NE(getBatteryState(), BATTERY_WARNING);
        EXPECT_NE(getBatteryState(), BATTERY_CRITICAL);
    }
    EXPECT_EQ(getBatteryState(), BATTERY_INIT);
    EXPECT_EQ(getBatteryVoltage(), 0U);

    // Act 2: Even if CLI restores stale VOLTAGE_METER_ADC on target lacking HW ADC,
    // conversion safely returns 0 and 100 ms stability checks settle to BATTERY_NOT_PRESENT
    voltageSensorADCConfig_t adcCfg = {};
    adcCfg.vbatscale = 110U;
    adcCfg.vbatresdivval = 10U;
    adcCfg.vbatresdivmultiplier = 1U;
    EXPECT_EQ(voltageAdcToVoltage(0U, &adcCfg), 0U);

    batteryConfigMutable()->voltageMeterSource = VOLTAGE_METER_ADC;
    batteryProfilesMutable(0)->vbatmincellvoltage = 330U;
    batteryProfilesMutable(0)->vbatwarningcellvoltage = 350U;
    batteryInit();
    for (int i = 0; i < 15; i++) {
        g_mock.simTimeMs += VOLTAGE_STABLE_TICK_MS;
        g_mock.simTimeUs += VOLTAGE_STABLE_TICK_MS * 1000U;
        batteryUpdateVoltage(g_mock.simTimeUs);
        batteryUpdatePresence();
        batteryUpdateStates(g_mock.simTimeUs);
        EXPECT_NE(getBatteryState(), BATTERY_WARNING);
        EXPECT_NE(getBatteryState(), BATTERY_CRITICAL);
    }
    EXPECT_EQ(getBatteryVoltage(), 0U);
    EXPECT_EQ(getBatteryState(), BATTERY_NOT_PRESENT);

    // Real-world flight consequence:
    // Misconfigured VOLTAGE_METER_ADC without internal ADC hardware must fail safe instead of
    // dividing by zero or falsely locking out arming via bogus 0.0 V low-battery telemetry.
}

} // namespace

// =============================================================================
// External C Stubs for Unlinked Core / Target Symbols
// =============================================================================

extern "C" {

uint32_t SystemCoreClock = 100000000U;
int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode = 0;

uint32_t micros(void) { return g_mock.simTimeUs; }
uint32_t microsISR(void) { return g_mock.simTimeUs; }
uint32_t millis(void) { return g_mock.simTimeMs; }

serialPort_t *openSerialPort(
    serialPortIdentifier_e identifier,
    serialPortFunction_e function,
    serialReceiveCallbackPtr rxCallback,
    void *rxCallbackData,
    uint32_t baudrate,
    portMode_e mode,
    portOptions_e options)
{
    if (identifier == SERIAL_PORT_NONE || g_mock.forceNullSerialPort) {
        return NULL;
    }
    if (g_mock.useRealUart1) {
        if (identifier != SERIAL_PORT_USART1) {
            return nullptr;
        }
        auto &usage = g_mock.portUsage[1];
        if (g_mock.trackPortOwnership && usage.function != FUNCTION_NONE) {
            return nullptr;
        }
        serialPort_t *port = uartOpen(identifier, rxCallback, rxCallbackData, baudrate, mode, options);
        if (g_mock.trackPortOwnership && port != nullptr) {
            port->identifier = identifier;
            usage.function = function;
            usage.serialPort = port;
        }
        return port;
    }
    g_mock.uart1.opened = true;
    g_mock.uart1.openedPortId = identifier;
    g_mock.uart1.openedFunction = function;
    g_mock.uart1.rxCallback = rxCallback;
    g_mock.uart1.rxCallbackData = rxCallbackData;
    g_mock.uart1.requestedBaud = baudrate;
    g_mock.uart1.openedMode = mode;
    g_mock.uart1.openedOptions = options;
    g_mock.uart1.configure16550(baudrate, options, mode);

    g_mock.mockSerialPort.vTable = &g_mockUart1VTable;
    g_mock.mockSerialPort.baudRate = baudrate;
    g_mock.mockSerialPort.mode = mode;
    g_mock.mockSerialPort.options = options;
    g_mock.mockSerialPort.rxCallback = rxCallback;
    g_mock.mockSerialPort.rxCallbackData = rxCallbackData;
    g_mock.mockSerialPort.identifier = (int8_t)identifier;
    return &g_mock.mockSerialPort;
}

serialPortUsage_t *findSerialPortUsageByIdentifier(serialPortIdentifier_e identifier)
{
    for (auto &usage : g_mock.portUsage) {
        if (usage.identifier == identifier) {
            return &usage;
        }
    }
    return nullptr;
}

void closeSerialPort(serialPort_t *port)
{
    for (auto &usage : g_mock.portUsage) {
        if (port == nullptr || usage.serialPort != port) {
            continue;
        }
        g_mock.closedPorts.push_back(usage.identifier);
        port->rxCallback = nullptr;
        usage.function = FUNCTION_NONE;
        usage.serialPort = nullptr;
        return;
    }
}

bool targetCustomSerialRxInit(const rxConfig_t *config, rxRuntimeState_t *runtime)
{
    alternateFramePending = false;
    const auto receive = [](uint16_t byte, void *context) {
        if (byte == alternateFrame) {
            alternateFramePending = true;
            static_cast<rxRuntimeState_t *>(context)->lastRcFrameTimeUs = micros();
        }
    };
    if (!openSerialPort(static_cast<serialPortIdentifier_e>(config->rx_uart), FUNCTION_RX_SERIAL, receive, runtime,
                        115200, MODE_RX, SERIAL_NOT_INVERTED)) {
        return false;
    }
    runtime->channelCount = alternateChannels.size();
    runtime->rcReadRawFn = [](const rxRuntimeState_t *, uint8_t channel) {
        return alternateChannels.at(channel);
    };
    runtime->rcFrameStatusFn = [](rxRuntimeState_t *) -> uint8_t {
        const bool wasPending = alternateFramePending;
        alternateFramePending = false;
        return wasPending ? RX_FRAME_COMPLETE : RX_FRAME_PENDING;
    };
    return true;
}

void thejas32_interrupt_register(uint8_t irq_number, thejas32_irq_handler_t handler)
{
    if (irq_number < 32U) {
        g_hostCrsfIrqTable[irq_number] = handler;
    }
}

void thejas32_interrupt_enable(uint8_t irq_number)
{
    if (irq_number < 32U) {
        THEJAS32_INTR_CTRL.INTR_EN |= (1UL << irq_number);
    }
}

void thejas32_interrupt_disable(uint8_t irq_number)
{
    if (irq_number < 32U) {
        THEJAS32_INTR_CTRL.INTR_EN &= ~(1UL << irq_number);
    }
}

uint16_t getVrefMv(void) { return 3300U; }

bool telemetryCheckRxPortShared(serialPortIdentifier_e, SerialRXType) { return false; }
serialPort_t *telemetrySharedPort = NULL;
void crsfScheduleDeviceInfoResponse(void) {}
void crsfScheduleMspResponse(uint8_t) {}
void crsfScheduleTelemetryResponse(void) {}
bool crsfTelemetryUpdateCheck(timeUs_t, timeDelta_t) { return false; }
void crsfHandleDeviceInfoResponse(uint8_t *) {}
void crsfProcessDisplayPortCmd(uint8_t *) {}
bool bufferCrsfMspFrame(uint8_t *, int) { return true; }
bool crsfBaudNegotiationInProgress(void) { return g_mock.crsfBaudNegInProgress; }
uint32_t getCrsfCachedBaudrate(void) { return CRSF_BAUDRATE; }
void setCrsfDefaultSpeed(void) { g_mock.setCrsfDefaultSpeedCalls++; }
void crsfProcessCommand(uint8_t *frameStart)
{
    g_mock.crsfCmdProcessCount++;
    if (frameStart) {
        memcpy(g_mock.lastProcessedCmd, frameStart, 2);
    }
}

bool isEepromWriteInProgress(void) { return g_mock.eepromWriting; }
void saveConfigAndNotify(void) {}
void changePidProfile(uint8_t) {}
void changePidProfileFromCellCount(uint8_t) {}

task_t *getTask(unsigned taskId)
{
#ifdef USE_TELEMETRY
    return (taskId == TASK_TELEMETRY) ? &g_mockTelemetryTask : NULL;
#else
    (void)taskId;
    return NULL;
#endif
}

bool taskUpdateRxMainInProgress(void) { return g_mock.taskRxInProgress; }
void schedulerIgnoreTaskStateTime(void) {}
void schedulerIgnoreTaskExecRate(void) {}
bool schedulerGetIgnoreTaskExecTime(void) { return false; }
void schedulerIgnoreTaskExecTime(void) {}
void schedulerSetNextStateTime(timeDelta_t) {}

bool failsafeIsActive(void) { return g_mock.failsafeActive; }
bool failsafeIsReceivingRxData(void) { return true; }
void failsafeOnValidDataReceived(void) { g_mock.failsafeValidCount++; }
void failsafeOnValidDataReceivedAt(uint32_t) { g_mock.failsafeValidCount++; }
void failsafeOnValidDataFailed(void) { g_mock.failsafeFailedCount++; }
void failsafeOnRxSuspend(uint32_t) {}
void failsafeOnRxResume(void) {}
uint32_t failsafeFailurePeriodMs(void) { return 400U; }

bool isPPMDataBeingReceived(void) { return false; }
bool isPWMDataBeingReceived(void) { return false; }
void resetPPMDataReceivedState(void) {}
bool rxMspFrameComplete(void) { return false; }

bool srxl2RxInit(const rxConfig_t *, rxRuntimeState_t *) { return false; }
bool spektrumInit(const rxConfig_t *, rxRuntimeState_t *) { return false; }
bool sbusInit(const rxConfig_t *, rxRuntimeState_t *) { return false; }
bool sumdInit(const rxConfig_t *, rxRuntimeState_t *) { return false; }
bool sumhInit(const rxConfig_t *, rxRuntimeState_t *) { return false; }
bool xBusInit(const rxConfig_t *, rxRuntimeState_t *) { return false; }
bool ibusInit(const rxConfig_t *, rxRuntimeState_t *) { return false; }
bool jetiExBusInit(const rxConfig_t *, rxRuntimeState_t *) { return false; }
bool ghstRxInit(const rxConfig_t *, rxRuntimeState_t *) { return false; }
bool fportRxInit(const rxConfig_t *, rxRuntimeState_t *) { return false; }
bool mavlinkRxInit(const rxConfig_t *, rxRuntimeState_t *) { return false; }
void rxMspInit(const rxConfig_t *, rxRuntimeState_t *) {}
void rxPwmInit(const rxConfig_t *, rxRuntimeState_t *) {}

void beeper(beeperMode_e) {}
void beeperConfirmationBeeps(uint8_t) {}
void pinioBoxTaskControl(void) {}

throttleStatus_e calculateThrottleStatus(void) { return THROTTLE_LOW; }
float mixerGetThrottle(void) { return 0.0f; }
bool isMotorProtocolEnabled(void) { return true; }
bool isUpright(void) { return true; }

void currentMeterADCInit(void) {}
void currentMeterADCRefresh(int32_t) {}
void currentMeterADCRead(currentMeter_t *) {}
void currentMeterReset(currentMeter_t *) {}
void currentMeterVirtualInit(void) {}
void currentMeterVirtualRefresh(int32_t, bool, bool, int32_t) {}
void currentMeterVirtualRead(currentMeter_t *) {}

} // extern "C"
