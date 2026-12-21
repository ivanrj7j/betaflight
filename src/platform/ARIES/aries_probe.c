/*
 * This file is part of Betaflight.
 *
 * Thin Proxy-Backed Silicon Diagnostic Probe for C-DAC ARIES v3.0 (THEJAS32 / VEGA ET1031).
 * Tracks off-USB bus error counters, loop WCET, stack canary watermark, and Timer 2 Deadman
 * freeze diagnostics while offloading MSP CRC, stall detection, and ASCII formatting to com_proxy.py.
 */

#include "platform.h"
#include "platform/aries_probe.h"

#if defined(ARIES_PROBE_DEBUG) && (ARIES_PROBE_DEBUG > 0) && !defined(UNIT_TEST) || (defined(ARIES_PROBE_DEBUG) && (ARIES_PROBE_DEBUG > 0) && defined(ARIES_THIN_PROBE_HOST_TEST))

#include "build/debug.h"
#include "common/printf.h"
#include "drivers/io.h"
#include "drivers/serial_uart.h"
#include "drivers/serial_uart_impl.h"
#include "drivers/time.h"
#include "platform/bsp_thejas32.h"
#if defined(ARIES_INA219_VBAT) && ARIES_INA219_VBAT
#include "platform/ina219_aries.h"
#endif
#if defined(ARIES_GPS_PROBE_STATS) && (ARIES_GPS_PROBE_STATS > 0)
#include "fc/runtime_config.h"
#include "io/gps.h"
#endif

#ifndef PROBE_STACK_CANARY0
#define PROBE_STACK_CANARY0 0xA5A5A5A5U
#endif

extern uint32_t _sstack[];
extern uint32_t _estack[];

static thinProbe_t gThinProbe;
static volatile uint32_t gFreezeEpc;
static volatile uint32_t gFreezeRa;
static volatile uint32_t gFreezeSp;
static volatile bool gFreezePendingPrint;
#if defined(ARIES_INA219_VBAT) && ARIES_INA219_VBAT
static uint32_t lastIna219ReportMs;
#endif

#if defined(ARIES_I2C_DIAG_PROBE) && (ARIES_I2C_DIAG_PROBE > 0)
ariesI2c2Diag_t gAriesI2c2Diag;
#endif

static inline int16_t clampS16(uint32_t val)
{
    return (val > 32767U) ? (int16_t)32767 : (int16_t)val;
}

static void ariesProbeTimer2Isr(void)
{
    (void)THEJAS32_TIMER(2).EOI;
    uint32_t spNow = 0U;
#ifndef UNIT_TEST
    __asm__ volatile ("mv %0, sp" : "=r"(spNow));
#endif
    if (spNow != 0U && spNow < gThinProbe.minSpSeen) {
        gThinProbe.minSpSeen = spNow;
    }
    if (!gThinProbe.freezeDumped) {
        uint32_t epc = 0U;
#ifndef UNIT_TEST
        __asm__ volatile ("csrr %0, mepc" : "=r"(epc));
#endif
        ariesProbeDeadmanEval(epc, 0U, spNow);
    }
    if (gThinProbe.freezeDumped) {
        IOToggle(IOGetByTag(DEFIO_TAG(PA22)));
    }
}

void ariesProbeInit(void)
{
    uint8_t *p = (uint8_t *)&gThinProbe;
    for (uint32_t i = 0U; i < sizeof(gThinProbe); i++) {
        p[i] = 0U;
    }
    gFreezeEpc = 0U;
    gFreezeRa = 0U;
    gFreezeSp = 0U;
    gFreezePendingPrint = false;

    _sstack[0] = PROBE_STACK_CANARY0;
    gThinProbe.minSpSeen = (uint32_t)(uintptr_t)_estack;
    const uint32_t nowMs = millis();
    gThinProbe.lastMainMs = nowMs;
    gThinProbe.lastHbMs = nowMs;
#if defined(ARIES_INA219_VBAT) && ARIES_INA219_VBAT
    lastIna219ReportMs = nowMs;
#endif

    THEJAS32_TIMER(2).Control = 0U;
    (void)THEJAS32_TIMER(2).EOI;
    THEJAS32_TIMER(2).LoadCount = 25000000U; // 250 ms @ 100 MHz
    thejas32_interrupt_register(THEJAS32_IRQ_TIMER2, ariesProbeTimer2Isr);
    thejas32_interrupt_enable(THEJAS32_IRQ_TIMER2);
    THEJAS32_MEMORY_FENCE();
    THEJAS32_TIMER(2).Control = 0x03U;
    THEJAS32_MEMORY_FENCE();

    gThinProbe.armed = true;
}

void ariesProbeRecordBusErr(ariesProbeBusErr_e bus)
{
    uint16_t *cnt = NULL;
    switch (bus) {
    case PROBE_ERR_UART1: cnt = &gThinProbe.u1ErrCnt;   break;
    case PROBE_ERR_UART2: cnt = &gThinProbe.u2ErrCnt;   break;
    case PROBE_ERR_I2C0:  cnt = &gThinProbe.i2c0ErrCnt; break;
    case PROBE_ERR_I2C2:  cnt = &gThinProbe.i2c2ErrCnt; break;
    case PROBE_ERR_SPI3:  cnt = &gThinProbe.spi3ErrCnt; break;
    default:              return;
    }
    if (*cnt < 0xFFFFU) {
        (*cnt)++;
    }
}

void ariesProbeRecordUart1RxByte(void)
{
    gThinProbe.u1RxBytes++;
}

void ariesProbeRecordCrsfRcFrame(void)
{
    gThinProbe.crsfRcFrames++;
}

void ariesProbeRecordRxConsumed(void)
{
    gThinProbe.rxConsumedFrames++;
}

#if defined(ARIES_GPS_PROBE_STATS) && (ARIES_GPS_PROBE_STATS > 0)
void ariesProbeRecordGpsRxBytes(uint32_t count)
{
    gThinProbe.gpsRxBytes += count;
}

void ariesProbeRecordGpsNavFrame(void)
{
    gThinProbe.gpsNavFrames++;
}

static void ariesProbeFormatCoordinate(char *out, int32_t degreesE7)
{
    // Unsigned subtraction also handles INT32_MIN without signed overflow.
    const uint32_t magnitude = (degreesE7 < 0) ? (0U - (uint32_t)degreesE7) : (uint32_t)degreesE7;
    tfp_sprintf(out, "%s%u.%07u", (degreesE7 < 0) ? "-" : "",
        (unsigned)(magnitude / 10000000U), (unsigned)(magnitude % 10000000U));
}
#endif

static serialPort_t *ariesProbeUart0IdlePort(void)
{
#if defined(USE_UART) && defined(USE_UART0)
    serialPort_t *port = &uartDevice[UARTDEV_0].port.port;
    if ((THEJAS32_UART(0).UART_LSR & 0x60U) != 0x60U) {
        return NULL;
    }
    // Wait for a configured, idle port so a probe record cannot split a reply.
    if (!port->vTable || !port->txBuffer || !(port->mode & MODE_TX) || port->txBufferTail != port->txBufferHead) {
        return NULL;
    }
    return port;
#else
    return NULL;
#endif
}

static bool ariesProbeQueueHeartbeat(uint32_t nowMs, bool memOk)
{
#if defined(USE_UART) && defined(USE_UART0)
    serialPort_t *port = ariesProbeUart0IdlePort();
    if (!port) {
        return false;
    }

    // The entire record is queued only when UART0 is idle and has space.
#if defined(ARIES_I2C_DIAG_PROBE) && (ARIES_I2C_DIAG_PROBE > 0) && defined(ARIES_GPS_PROBE_STATS) && (ARIES_GPS_PROBE_STATS > 0)
    char message[448];
#elif defined(ARIES_I2C_DIAG_PROBE) && (ARIES_I2C_DIAG_PROBE > 0)
    char message[209];
#elif defined(ARIES_GPS_PROBE_STATS) && (ARIES_GPS_PROBE_STATS > 0)
    char message[256];
#else
    char message[68];
#endif
    int length = tfp_sprintf(message, "[HBHEX %u,%u,%08X,%u,%u,%u,%u,%u,%u]\r\n",
        (unsigned)nowMs, (unsigned)gThinProbe.maxLoopUs, (unsigned)gThinProbe.minSpSeen,
        (unsigned)gThinProbe.u1ErrCnt, (unsigned)gThinProbe.u2ErrCnt, (unsigned)gThinProbe.i2c0ErrCnt,
        (unsigned)gThinProbe.i2c2ErrCnt, (unsigned)gThinProbe.spi3ErrCnt, (unsigned)memOk);
#if defined(ARIES_I2C_DIAG_PROBE) && (ARIES_I2C_DIAG_PROBE > 0)
    const ariesI2c2Diag_t *diag = &gAriesI2c2Diag;
    length += tfp_sprintf(message + length, "[I2C2D %u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%08X,%08X]\r\n",
        (unsigned)diag->okTxns, (unsigned)diag->stepRdy, (unsigned)diag->stepHung,
        (unsigned)diag->txnRdy, (unsigned)diag->txnHung, (unsigned)diag->nack, (unsigned)diag->rxFfe,
        (unsigned)diag->maxPollGapUs, (unsigned)diag->maxPhaseDtUs, (unsigned)diag->maxTxnDtUs,
        (unsigned)diag->lastPhase, (unsigned)diag->lastSr0, (unsigned)diag->lastSr1);
#endif
#if defined(ARIES_GPS_PROBE_STATS) && (ARIES_GPS_PROBE_STATS > 0)
    char latText[20];
    char lonText[20];
    ariesProbeFormatCoordinate(latText, gpsSol.llh.lat);
    ariesProbeFormatCoordinate(lonText, gpsSol.llh.lon);
    const uint32_t ageMs = (gThinProbe.gpsNavFrames > 0U) ? (nowMs - gpsData.lastNavMessage) : 0U;
    length += tfp_sprintf(message + length,
        "[M10 rx=%u nav=%u fix=%u sats=%u lat=%s lon=%s age_ms=%u]\r\n"
        "[RX1 rx=%u crsf=%u task=%u]\r\n",
        (unsigned)gThinProbe.gpsRxBytes, (unsigned)gThinProbe.gpsNavFrames,
        (unsigned)(STATE(GPS_FIX) != 0), (unsigned)gpsSol.numSat,
        latText, lonText, (unsigned)ageMs,
        (unsigned)gThinProbe.u1RxBytes, (unsigned)gThinProbe.crsfRcFrames,
        (unsigned)gThinProbe.rxConsumedFrames);
#endif
    if (port->vTable->serialTotalTxFree(port) < (uint32_t)length) {
        return false;
    }

    // uartPollTx() drains the queue without waiting for UART wire time in this task.
    const uint32_t head = port->txBufferHead;
    port->vTable->writeBuf(port, message, length);
    return port->txBufferHead != head;
#else
    UNUSED(nowMs);
    UNUSED(memOk);
    return false;
#endif
}

#if defined(ARIES_INA219_VBAT) && ARIES_INA219_VBAT
static void ariesProbeQueueIna219(uint32_t nowMs, timeUs_t nowUs)
{
    if (nowMs - lastIna219ReportMs < 1000U) {
        return;
    }
    serialPort_t *port = ariesProbeUart0IdlePort();
    if (!port) {
        return;
    }

    const ariesIna219Sample_t sample = ariesIna219GetSample(nowUs);
    static const char * const names[] = {
        [ARIES_INA219_WAITING] = "WAITING",
        [ARIES_INA219_READY] = "OK",
        [ARIES_INA219_NOT_READY] = "CONVERSION_PENDING",
        [ARIES_INA219_I2C_ERROR] = "I2C_ERROR",
        [ARIES_INA219_INVALID] = "INVALID_SAMPLE",
        [ARIES_INA219_STALE] = "STALE",
    };

    // Use the standalone v3 probe's voltage scale and cell estimate on the bench.
    char line[160];
    int len = sample.configValid
        ? tfp_sprintf(line, "\r\n[INA219 config[0x00]=0x%04X", (unsigned)sample.configWord)
        : tfp_sprintf(line, "\r\n[INA219 config[0x00]=unavailable");
    switch (sample.status) {
    case ARIES_INA219_READY:
    case ARIES_INA219_NOT_READY:
    case ARIES_INA219_INVALID:
        len += tfp_sprintf(line + len, " bus[0x02]=0x%02X 0x%02X | ", (unsigned)(sample.raw >> 8), (unsigned)(sample.raw & 0xffU));
        if (sample.status == ARIES_INA219_READY) {
            const unsigned centivolts = (sample.millivolts + 5U) / 10U;
            const unsigned cells = sample.millivolts / 4300U + 1U;
            len += tfp_sprintf(line + len, "%u.%02u V | ", centivolts / 100U, centivolts % 100U);
            len += sample.millivolts >= 3000U && cells <= 6U
                ? tfp_sprintf(line + len, "%uS (estimated)", cells)
                : tfp_sprintf(line + len, "cell count unknown");
        } else {
            len += tfp_sprintf(line + len, "%s", sample.status == ARIES_INA219_NOT_READY
                ? "conversion pending" : "above INA219 input rating");
        }
        break;
    default:
        len += tfp_sprintf(line + len, " bus[0x02]=unavailable | voltage=unavailable");
        break;
    }
    len += tfp_sprintf(line + len, " | status=%s reads_ok=%u", names[sample.status], (unsigned)sample.reads);
    if (sample.reads) {
        len += tfp_sprintf(line + len, " age_ms=%u", (unsigned)((nowUs - sample.sampledAt) / 1000U));
    }
    len += tfp_sprintf(line + len, "]\r\n");

    if (port->vTable->serialTotalTxFree(port) >= (uint32_t)len) {
        port->vTable->writeBuf(port, line, len);
        lastIna219ReportMs = nowMs;
        ariesIna219RequestConfig();
    }
}
#endif

void ariesProbeTickMain(uint32_t currentTimeUs)
{
    const uint32_t nowMs = millis();
    gThinProbe.lastMainMs = nowMs;

    if (gThinProbe.lastLoopUs != 0U) {
        const uint32_t dtUs = currentTimeUs - gThinProbe.lastLoopUs;
        const uint16_t clamped = (dtUs > 0xFFFFU) ? 0xFFFFU : (uint16_t)dtUs;
        if (clamped > gThinProbe.maxLoopUs) {
            gThinProbe.maxLoopUs = clamped;
        }
    }
    gThinProbe.lastLoopUs = currentTimeUs;

    uint32_t spNow = (uint32_t)(uintptr_t)&spNow;
#ifndef UNIT_TEST
    __asm__ volatile ("mv %0, sp" : "=r"(spNow));
#endif
    if (spNow < gThinProbe.minSpSeen) {
        gThinProbe.minSpSeen = spNow;
    }

    const bool memOk = (_sstack[0] == PROBE_STACK_CANARY0);
    const uint32_t estackAddr = (uint32_t)(uintptr_t)_estack;
    const uint32_t stackUsed = (estackAddr >= gThinProbe.minSpSeen) ? (estackAddr - gThinProbe.minSpSeen) : 0U;

    debug[0] = clampS16(gThinProbe.maxLoopUs);
    debug[1] = clampS16(stackUsed);
    debug[2] = clampS16(gThinProbe.u1ErrCnt);
    debug[3] = clampS16(gThinProbe.u2ErrCnt);
    debug[4] = clampS16(gThinProbe.i2c0ErrCnt);
    debug[5] = clampS16(gThinProbe.i2c2ErrCnt);
    debug[6] = clampS16(gThinProbe.spi3ErrCnt);
    debug[7] = memOk ? 1 : 0;

#if defined(ARIES_GPS_PROBE_STATS) && (ARIES_GPS_PROBE_STATS > 0)
    const uint32_t reportIntervalMs = 2000U;
#else
    const uint32_t reportIntervalMs = 5000U;
#endif
    if ((uint32_t)(nowMs - gThinProbe.lastHbMs) >= reportIntervalMs && ariesProbeQueueHeartbeat(nowMs, memOk)) {
        gThinProbe.lastHbMs = nowMs;
    }
#if defined(USE_UART) && defined(USE_UART0)
    if (gFreezePendingPrint) {
        serialPort_t *port = ariesProbeUart0IdlePort();
        if (port) {
            char line[64];
            const int len = tfp_sprintf(line, "\r\n[T2FRZ epc=0x%08X ra=0x%08X sp=0x%08X]\r\n",
                (unsigned)gFreezeEpc, (unsigned)gFreezeRa, (unsigned)gFreezeSp);
            if (port->vTable->serialTotalTxFree(port) >= (uint32_t)len) {
                port->vTable->writeBuf(port, line, len);
                gFreezePendingPrint = false;
            }
        }
    }
#endif
#if defined(ARIES_INA219_VBAT) && ARIES_INA219_VBAT
    ariesProbeQueueIna219(nowMs, currentTimeUs);
#endif
}

void ariesProbeDeadmanEval(uint32_t epc, uint32_t ra, uint32_t sp)
{
    if (!gThinProbe.armed || gThinProbe.freezeDumped) {
        return;
    }
    const uint32_t nowMs = millis();
    if ((uint32_t)(nowMs - gThinProbe.lastMainMs) >= 1500U) {
        // Latch freeze snapshot only; defer UART0 output to foreground ring queue (RT1-03).
        gFreezeEpc = epc;
        gFreezeRa = ra;
        gFreezeSp = sp;
        gFreezePendingPrint = true;
        gThinProbe.freezeDumped = true;
    }
}

const thinProbe_t *ariesProbeGetState(void)
{
    return &gThinProbe;
}

#endif
