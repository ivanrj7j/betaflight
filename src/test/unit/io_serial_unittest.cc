/*
 * This file is part of Cleanflight.
 *
 * Cleanflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Cleanflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Cleanflight.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include <limits.h>

extern "C" {
    #include "platform.h"

    #include "drivers/serial.h"
    #include "drivers/serial_softserial.h"
    #include "drivers/serial_uart.h"

    #include "io/serial.h"

    #include "rx/rx.h"

    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "pg/rx.h"
    #include "pg/msp.h"

    void serialInit(bool softserialEnabled);

    PG_REGISTER(rxConfig_t, rxConfig, PG_RX_CONFIG, 0);
    PG_REGISTER(mspConfig_t, mspConfig, PG_MSP_CONFIG, 0);
    PG_REGISTER(serialPinConfig_t, serialPinConfig, PG_SERIAL_PIN_CONFIG, 0);
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

static uint32_t stubbedFunctionMask[SERIAL_PORT_COUNT];

static void setStubbedFunctionMask(serialPortIdentifier_e identifier, uint32_t mask)
{
    stubbedFunctionMask[findSerialPortIndexByIdentifier(identifier)] = mask;
}

TEST(IoSerialTest, TestPortSharing)
{
    // given
    memset(stubbedFunctionMask, 0, sizeof(stubbedFunctionMask));
    serialInit(false);

    // then nothing claims a port, so no function is in use
    EXPECT_EQ(PORTSHARING_UNUSED, determinePortSharing(SERIAL_PORT_UART1, FUNCTION_MSP));
    EXPECT_FALSE(isSerialPortShared(SERIAL_PORT_UART1, FUNCTION_MSP, FUNCTION_BLACKBOX));

    // when a single function claims the port
    setStubbedFunctionMask(SERIAL_PORT_UART1, FUNCTION_MSP);

    // then
    EXPECT_EQ(PORTSHARING_NOT_SHARED, determinePortSharing(SERIAL_PORT_UART1, FUNCTION_MSP));
    EXPECT_EQ(PORTSHARING_UNUSED, determinePortSharing(SERIAL_PORT_UART1, FUNCTION_BLACKBOX));
    EXPECT_EQ(PORTSHARING_UNUSED, determinePortSharing(SERIAL_PORT_UART2, FUNCTION_MSP));
    EXPECT_FALSE(isSerialPortShared(SERIAL_PORT_UART1, FUNCTION_MSP, FUNCTION_BLACKBOX));

    // when a second function joins it
    setStubbedFunctionMask(SERIAL_PORT_UART1, FUNCTION_MSP | FUNCTION_BLACKBOX);

    // then
    EXPECT_EQ(PORTSHARING_SHARED, determinePortSharing(SERIAL_PORT_UART1, FUNCTION_MSP));
    EXPECT_EQ(PORTSHARING_SHARED, determinePortSharing(SERIAL_PORT_UART1, FUNCTION_BLACKBOX));
    EXPECT_TRUE(isSerialPortShared(SERIAL_PORT_UART1, FUNCTION_MSP, FUNCTION_BLACKBOX));

    // and SERIAL_PORT_NONE is never in use
    EXPECT_EQ(PORTSHARING_UNUSED, determinePortSharing(SERIAL_PORT_NONE, FUNCTION_MSP));
    EXPECT_FALSE(isSerialPortShared(SERIAL_PORT_NONE, FUNCTION_MSP, FUNCTION_BLACKBOX));
}


struct ResetCalled {};
struct PassthroughSpinTimeout {};
struct WaitSpinTimeout {};
static const serialPort_t *hostPort = NULL;
static const serialPort_t *gpsPort = NULL;
static uint32_t fakeMillis = 0;
static int plusToSend = 0;
static int leftBytesToSend = 0;
static bool txEmptyOverride = true;
static int txFreeOverride = -1;
static unsigned txFreeZeroPolls = 0;
static unsigned txFreeSpinLimit = 0;
static unsigned delayCallCount = 0;
static unsigned delayThrowAfter = 0;
static bool advanceMillisOnDelay = false;

static void resetSerialTestStubs(void)
{
    hostPort = NULL;
    gpsPort = NULL;
    fakeMillis = 0;
    plusToSend = 0;
    leftBytesToSend = 0;
    txEmptyOverride = true;
    txFreeOverride = -1;
    txFreeZeroPolls = 0;
    txFreeSpinLimit = 0;
    delayCallCount = 0;
    delayThrowAfter = 0;
    advanceMillisOnDelay = false;
}

// STUBS
extern "C" {
    void delay(uint32_t ms)
    {
        if (advanceMillisOnDelay) {
            fakeMillis += ms;
        }
        if (delayThrowAfter > 0 && ++delayCallCount >= delayThrowAfter) {
            throw WaitSpinTimeout();
        }
    }

    bool isSerialTransmitBufferEmpty(const serialPort_t *) { return txEmptyOverride; }

    void systemResetToBootloader(void) {}

    bool telemetryCheckRxPortShared(serialPortIdentifier_e, SerialRXType) { return false; }

    uint32_t serialRxBytesWaiting(const serialPort_t *p)
    {
        if (p == hostPort) {
            return plusToSend;
        }
        if (p == gpsPort) {
            return leftBytesToSend;
        }
        return 0;
    }
    uint8_t serialRead(serialPort_t *p)
    {
        if (p == gpsPort && leftBytesToSend > 0) {
            leftBytesToSend--;
            return 'G';
        }
        plusToSend--;
        return '+';
    }
    void serialWrite(serialPort_t *, uint8_t) {}

    uint32_t millis(void)
    {
        return advanceMillisOnDelay ? fakeMillis : (fakeMillis += 1000);  // preserve "+++" idle guard in existing test
    }
    void systemReset(void) { throw ResetCalled(); }

    serialPort_t *usbVcpOpen(void) { return NULL; }

    serialPort_t *uartOpen(serialPortIdentifier_e, serialReceiveCallbackPtr, void *, uint32_t, portMode_e, portOptions_e) {
      return NULL;
    }

    serialPort_t *softSerialOpen(serialPortIdentifier_e, serialReceiveCallbackPtr, void *, uint32_t, portMode_e, portOptions_e) {
      return NULL;
    }

    void serialSetCtrlLineStateCb(serialPort_t *, void (*)(void *, uint16_t ), void *) {}
    void serialSetCtrlLineState(serialPort_t *, uint16_t ) {}
    uint32_t serialTxBytesFree(const serialPort_t *p)
    {
        if (p == hostPort && txFreeOverride >= 0) {
            if (txFreeOverride == 0 && txFreeSpinLimit > 0 && ++txFreeZeroPolls >= txFreeSpinLimit) {
                throw PassthroughSpinTimeout();
            }
            return static_cast<uint32_t>(txFreeOverride);
        }
        return 1;
    }

    void serialSetBaudRateCb(serialPort_t *, void (*)(serialPort_t *context, uint32_t baud), serialPort_t *) {}

    void pinioSet(int, bool) {}

    // serial_feature_map is exercised by its own unit test; stub here so
    // determinePortSharing/isSerialPortShared can be driven directly.
    uint32_t serialSynthesizeFunctionMask(serialPortIdentifier_e identifier) {
        const int index = findSerialPortIndexByIdentifier(identifier);
        return index < 0 ? 0 : stubbedFunctionMask[index];
    }
}

TEST(IoSerialTest, TestFunctionsConflict)
{
    memset(stubbedFunctionMask, 0, sizeof(stubbedFunctionMask));

    // a lone function never clashes with itself
    setStubbedFunctionMask(SERIAL_PORT_UART1, FUNCTION_MSP);
    EXPECT_FALSE(serialPortFunctionsConflict(SERIAL_PORT_UART1));

    // MSP sharing with what it is allowed to share with
    setStubbedFunctionMask(SERIAL_PORT_UART1, FUNCTION_MSP | FUNCTION_BLACKBOX);
    EXPECT_FALSE(serialPortFunctionsConflict(SERIAL_PORT_UART1));

    // an MT rangefinder is heard over MSP on the port it declares
    setStubbedFunctionMask(SERIAL_PORT_UART1, FUNCTION_MSP | FUNCTION_LIDAR);
    EXPECT_FALSE(serialPortFunctionsConflict(SERIAL_PORT_UART1));

    // MSP cannot share with serial RX
    setStubbedFunctionMask(SERIAL_PORT_UART1, FUNCTION_MSP | FUNCTION_RX_SERIAL);
    EXPECT_TRUE(serialPortFunctionsConflict(SERIAL_PORT_UART1));

    // nor does an allowed pairing excuse a function outside the set
    setStubbedFunctionMask(SERIAL_PORT_UART1, FUNCTION_MSP | FUNCTION_BLACKBOX | FUNCTION_RX_SERIAL);
    EXPECT_TRUE(serialPortFunctionsConflict(SERIAL_PORT_UART1));

    setStubbedFunctionMask(SERIAL_PORT_UART1, FUNCTION_MSP | FUNCTION_LIDAR | FUNCTION_GPS);
    EXPECT_TRUE(serialPortFunctionsConflict(SERIAL_PORT_UART1));

    memset(stubbedFunctionMask, 0, sizeof(stubbedFunctionMask));
}

TEST(IoSerialTest, TestPassthroughEscape)
{
    // given
    resetSerialTestStubs();
    serialPort_t left = {}, right = {};
    right.identifier = SERIAL_PORT_UART1;   // non-USB host -> "+++" escape enabled
    hostPort = &right;
    fakeMillis = 0;
    plusToSend = 3;
    // when "+++" arrives after an idle gap, then it must reboot out of passthrough
    EXPECT_THROW(serialPassthrough(&left, &right, NULL, NULL), ResetCalled);
    resetSerialTestStubs();
}

// =============================================================================
// Runtime Concurrency Audit Batch 2 — RT2-01 & RT2-02 (Serial Progress Bounds)
// =============================================================================

TEST(IoSerialTest, AuditRt2_01_Passthrough_FullHostTxStillProcessesReverseEscape)
{
    // Arrange: Simulate a busy GPS stream (left) feeding a host link (right)
    // whose TX ring is completely full, while the host sends "+++" to escape.
    resetSerialTestStubs();
    serialPort_t left = {}, right = {};
    left.identifier = SERIAL_PORT_UART2;
    right.identifier = SERIAL_PORT_UART1;   // non-USB host -> "+++" escape enabled
    gpsPort = &left;
    hostPort = &right;
    leftBytesToSend = 4;
    plusToSend = 3;
    txFreeOverride = 0;
    txFreeSpinLimit = 10000U;               // Escape harness if passthrough busy-spins

    // Act & Assert: Passthrough must NOT deadlock in while (!serialTxBytesFree(right));
    // it must still service the reverse direction so "+++" triggers ResetCalled.
    EXPECT_THROW(serialPassthrough(&left, &right, NULL, NULL), ResetCalled)
        << "RT2-01: serialPassthrough deadlocked on full destination TX and never serviced reverse '+++' escape";
    resetSerialTestStubs();
}

TEST(IoSerialTest, AuditRt2_02_WaitForSerialPortToFinishTransmitting_BoundsStuckTransmitter)
{
    // Arrange: Transmitter never drains (isSerialTransmitBufferEmpty stays false).
    // delay(ms) advances fakeMillis so either elapsed-time or retry-count bounds work.
    resetSerialTestStubs();
    serialPort_t port = {};
    txEmptyOverride = false;
    advanceMillisOnDelay = true;
    delayThrowAfter = 1000U;

    // Act & Assert: waitForSerialPortToFinishTransmitting must exit cleanly within
    // a finite timeout rather than monopolizing the cooperative foreground forever.
    EXPECT_NO_THROW(waitForSerialPortToFinishTransmitting(&port))
        << "RT2-02: waitForSerialPortToFinishTransmitting spun past 1000 delay intervals on a stuck TX";
    EXPECT_LE(fakeMillis, 10000U);
    resetSerialTestStubs();

    // Real-world flight consequence:
    // Both GPS passthrough and blocking TX drain helpers have no progress bound,
    // locking out CLI/MSP escape or freezing the cooperative foreground if TX stalls.
}
