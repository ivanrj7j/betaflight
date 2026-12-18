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
#if defined(ARIES_M10_GPS_BENCH) && (ARIES_M10_GPS_BENCH > 0)
#include "fc/runtime_config.h"
#include "io/gps.h"
#endif

#ifndef PROBE_STACK_CANARY0
#define PROBE_STACK_CANARY0 0xA5A5A5A5U
#endif

extern uint32_t _sstack[];
extern uint32_t _estack[];

static thinProbe_t gThinProbe;
#if defined(ARIES_INA219_VBAT) && ARIES_INA219_VBAT
static uint32_t lastIna219ReportMs;
#endif

#if defined(ARIES_I2C_DIAG_PROBE) && (ARIES_I2C_DIAG_PROBE > 0)
ariesI2c2Diag_t gAriesI2c2Diag;
#endif

#if defined(ARIES_UART1_RAW_PROBE) && (ARIES_UART1_RAW_PROBE > 0)
#define ARIES_U1RAW_RING_SIZE  256U
#define ARIES_U1RAW_RING_MASK  (ARIES_U1RAW_RING_SIZE - 1U)
#define ARIES_U1RAW_ERR_SIZE   32U
#define ARIES_U1RAW_ERR_MASK   (ARIES_U1RAW_ERR_SIZE - 1U)
#define ARIES_U1RAW_TX_CHUNK   32U
#define ARIES_U1RAW_RX_CHUNK   32U
#define ARIES_U1RAW_ERR_CHUNK  8U
#define ARIES_U1RAW_MSP_RESERVE 512U

typedef struct {
    uint8_t txRing[ARIES_U1RAW_RING_SIZE];
    uint8_t rxRing[ARIES_U1RAW_RING_SIZE];
    uint8_t errByte[ARIES_U1RAW_ERR_SIZE];
    uint8_t errLsr[ARIES_U1RAW_ERR_SIZE];
    uint16_t txHead;
    uint16_t txTail;
    uint16_t txCount;
    uint16_t rxHead;
    uint16_t rxTail;
    uint16_t rxCount;
    uint8_t errHead;
    uint8_t errTail;
    uint8_t errCount;
    uint8_t lastTxLsr;
    uint8_t lastRxLsr;
    uint32_t txTotal;
    uint32_t txDrops;
    uint32_t rxTotal;
    uint32_t rxDrops;
    uint32_t errTotal;
    uint32_t errDrops;
    uint32_t lastEmitMs;
} ariesUart1Raw_t;

static ariesUart1Raw_t gU1Raw;
#endif

static inline int16_t clampS16(uint32_t val)
{
    return (val > 32767U) ? (int16_t)32767 : (int16_t)val;
}

static void ariesProbeTimer2Isr(void)
{
    (void)THEJAS32_TIMER(2).EOI;
    if (!gThinProbe.freezeDumped) {
        uint32_t epc = 0U;
        uint32_t spNow = 0U;
#ifndef UNIT_TEST
        __asm__ volatile ("csrr %0, mepc" : "=r"(epc));
        __asm__ volatile ("mv %0, sp" : "=r"(spNow));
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
#if defined(ARIES_UART1_RAW_PROBE) && (ARIES_UART1_RAW_PROBE > 0)
    uint8_t *rawPtr = (uint8_t *)&gU1Raw;
    for (uint32_t i = 0U; i < sizeof(gU1Raw); i++) {
        rawPtr[i] = 0U;
    }
#endif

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

#if defined(ARIES_UART1_RAW_PROBE) && (ARIES_UART1_RAW_PROBE > 0)
void ariesProbeRecordUart1RawTx(uint8_t byte, uint8_t lsr)
{
    const uint32_t tok = thejas32_atomic_enter();
    gU1Raw.txTotal++;
    gU1Raw.lastTxLsr = lsr;
    if (gU1Raw.txCount < ARIES_U1RAW_RING_SIZE) {
        gU1Raw.txRing[gU1Raw.txHead] = byte;
        gU1Raw.txHead = (uint16_t)((gU1Raw.txHead + 1U) & ARIES_U1RAW_RING_MASK);
        gU1Raw.txCount++;
    } else {
        gU1Raw.txDrops++;
    }
    thejas32_atomic_exit(tok);
}

void ariesProbeRecordUart1RawRx(uint8_t byte, uint8_t lsr)
{
    const uint32_t tok = thejas32_atomic_enter();
    gU1Raw.rxTotal++;
    gU1Raw.lastRxLsr = lsr;
    if (gU1Raw.rxCount < ARIES_U1RAW_RING_SIZE) {
        gU1Raw.rxRing[gU1Raw.rxHead] = byte;
        gU1Raw.rxHead = (uint16_t)((gU1Raw.rxHead + 1U) & ARIES_U1RAW_RING_MASK);
        gU1Raw.rxCount++;
    } else {
        gU1Raw.rxDrops++;
    }
    thejas32_atomic_exit(tok);
}

void ariesProbeRecordUart1RawRxErr(uint8_t byte, uint8_t lsr)
{
    const uint32_t tok = thejas32_atomic_enter();
    gU1Raw.errTotal++;
    gU1Raw.lastRxLsr = lsr;
    if (gU1Raw.errCount < ARIES_U1RAW_ERR_SIZE) {
        gU1Raw.errByte[gU1Raw.errHead] = byte;
        gU1Raw.errLsr[gU1Raw.errHead] = lsr;
        gU1Raw.errHead = (uint8_t)((gU1Raw.errHead + 1U) & ARIES_U1RAW_ERR_MASK);
        gU1Raw.errCount++;
    } else {
        gU1Raw.errDrops++;
    }
    thejas32_atomic_exit(tok);
}

static void ariesProbeAppendHexByte(char *dst, int *pos, uint8_t val)
{
    static const char hex[] = "0123456789ABCDEF";
    dst[(*pos)++] = hex[(val >> 4) & 0x0FU];
    dst[(*pos)++] = hex[val & 0x0FU];
}
#endif

#if defined(ARIES_M10_GPS_BENCH) && (ARIES_M10_GPS_BENCH > 0)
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
#if defined(ARIES_I2C_DIAG_PROBE) && (ARIES_I2C_DIAG_PROBE > 0) && defined(ARIES_M10_GPS_BENCH) && (ARIES_M10_GPS_BENCH > 0)
    char message[448];
#elif defined(ARIES_I2C_DIAG_PROBE) && (ARIES_I2C_DIAG_PROBE > 0)
    char message[209];
#elif defined(ARIES_M10_GPS_BENCH) && (ARIES_M10_GPS_BENCH > 0)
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
#if defined(ARIES_M10_GPS_BENCH) && (ARIES_M10_GPS_BENCH > 0)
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

#if defined(ARIES_UART1_RAW_PROBE) && (ARIES_UART1_RAW_PROBE > 0)
static void ariesProbeWriteReservedLine(serialPort_t *port, const char *buf, int len)
{
    if (len > 0 && port->vTable->serialTotalTxFree(port) >= (uint32_t)len + ARIES_U1RAW_MSP_RESERVE) {
        port->vTable->writeBuf(port, buf, len);
    }
}

static void ariesProbeEmitUart1HexLine(serialPort_t *port, const char *tag, const uint8_t *bytes, uint8_t count)
{
    char line[96];
    int len = tfp_sprintf(line, "[%s %u:", tag, (unsigned)count);
    for (uint8_t i = 0U; i < count; i++) {
        ariesProbeAppendHexByte(line, &len, bytes[i]);
    }
    line[len++] = ']';
    line[len++] = '\r';
    line[len++] = '\n';
    ariesProbeWriteReservedLine(port, line, len);
}

static void ariesProbeQueueUart1Raw(uint32_t nowMs)
{
#if defined(USE_UART) && defined(USE_UART0) && defined(USE_UART1)
    serialPort_t *port = ariesProbeUart0IdlePort();
    if (!port || port->vTable->serialTotalTxFree(port) < (256U + ARIES_U1RAW_MSP_RESERVE)) {
        return;
    }

    uint8_t txChunk[ARIES_U1RAW_TX_CHUNK];
    uint8_t rxChunk[ARIES_U1RAW_RX_CHUNK];
    uint8_t errBytes[ARIES_U1RAW_ERR_CHUNK];
    uint8_t errLsrs[ARIES_U1RAW_ERR_CHUNK];
    uint8_t txLen = 0U;
    uint8_t rxLen = 0U;
    uint8_t errLen = 0U;
    uint32_t txTotal = 0U;
    uint32_t txDrops = 0U;
    uint32_t rxTotal = 0U;
    uint32_t rxDrops = 0U;
    uint32_t errTotal = 0U;
    uint8_t lastTxLsr = 0U;
    uint8_t lastRxLsr = 0U;

    const uint32_t tok = thejas32_atomic_enter();
    const bool hasActivity = (gU1Raw.txCount > 0U) || (gU1Raw.rxCount > 0U) || (gU1Raw.errCount > 0U);
    const uint32_t elapsed = nowMs - gU1Raw.lastEmitMs;
    if ((!hasActivity && elapsed < 2000U) || (hasActivity && gU1Raw.lastEmitMs != 0U && elapsed < 250U)) {
        thejas32_atomic_exit(tok);
        return;
    }

    while (gU1Raw.txCount > 0U && txLen < ARIES_U1RAW_TX_CHUNK) {
        txChunk[txLen++] = gU1Raw.txRing[gU1Raw.txTail];
        gU1Raw.txTail = (uint16_t)((gU1Raw.txTail + 1U) & ARIES_U1RAW_RING_MASK);
        gU1Raw.txCount--;
    }
    while (gU1Raw.rxCount > 0U && rxLen < ARIES_U1RAW_RX_CHUNK) {
        rxChunk[rxLen++] = gU1Raw.rxRing[gU1Raw.rxTail];
        gU1Raw.rxTail = (uint16_t)((gU1Raw.rxTail + 1U) & ARIES_U1RAW_RING_MASK);
        gU1Raw.rxCount--;
    }
    while (gU1Raw.errCount > 0U && errLen < ARIES_U1RAW_ERR_CHUNK) {
        errBytes[errLen] = gU1Raw.errByte[gU1Raw.errTail];
        errLsrs[errLen] = gU1Raw.errLsr[gU1Raw.errTail];
        errLen++;
        gU1Raw.errTail = (uint8_t)((gU1Raw.errTail + 1U) & ARIES_U1RAW_ERR_MASK);
        gU1Raw.errCount--;
    }
    txTotal = gU1Raw.txTotal;
    txDrops = gU1Raw.txDrops;
    rxTotal = gU1Raw.rxTotal;
    rxDrops = gU1Raw.rxDrops;
    errTotal = gU1Raw.errTotal;
    lastTxLsr = gU1Raw.lastTxLsr;
    lastRxLsr = gU1Raw.lastRxLsr;
    gU1Raw.lastEmitMs = nowMs;
    thejas32_atomic_exit(tok);

    // Never read THEJAS32_UART(1).UART_LSR outside serial_uart_aries.c (single-read invariant).
    const uint32_t u1Baud = (uartDevice[UARTDEV_1].port.USARTx != NULL) ? uartDevice[UARTDEV_1].port.port.baudRate : 0U;
    const uint32_t u1Lcr = THEJAS32_UART(1).UART_LCR & 0xFFU;
    const uint32_t u1Ie = THEJAS32_UART(1).UART_IE & 0xFFU;

    char statLine[160];
    const int statLen = tfp_sprintf(statLine,
        "[U1STAT tx=%u dropTx=%u rx=%u err=%u dropRx=%u baud=%u lcr=%02X ie=%02X txLsr=%02X rxLsr=%02X]\r\n",
        (unsigned)txTotal, (unsigned)txDrops, (unsigned)rxTotal, (unsigned)errTotal, (unsigned)rxDrops,
        (unsigned)u1Baud, (unsigned)u1Lcr, (unsigned)u1Ie, (unsigned)lastTxLsr, (unsigned)lastRxLsr);
    ariesProbeWriteReservedLine(port, statLine, statLen);
    if (txLen > 0U) {
        ariesProbeEmitUart1HexLine(port, "U1TX", txChunk, txLen);
    }
    if (rxLen > 0U) {
        ariesProbeEmitUart1HexLine(port, "U1RX", rxChunk, rxLen);
    }
    if (errLen > 0U) {
        char errLine[80];
        int eLen = tfp_sprintf(errLine, "[U1ERR %u:", (unsigned)errLen);
        for (uint8_t i = 0U; i < errLen; i++) {
            if (i > 0U) {
                errLine[eLen++] = ',';
            }
            ariesProbeAppendHexByte(errLine, &eLen, errBytes[i]);
            errLine[eLen++] = ':';
            ariesProbeAppendHexByte(errLine, &eLen, errLsrs[i]);
        }
        errLine[eLen++] = ']';
        errLine[eLen++] = '\r';
        errLine[eLen++] = '\n';
        ariesProbeWriteReservedLine(port, errLine, eLen);
    }
#else
    UNUSED(nowMs);
#endif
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

#if defined(ARIES_M10_GPS_BENCH) && (ARIES_M10_GPS_BENCH > 0)
    const uint32_t reportIntervalMs = 2000U;
#else
    const uint32_t reportIntervalMs = 5000U;
#endif
    if ((uint32_t)(nowMs - gThinProbe.lastHbMs) >= reportIntervalMs && ariesProbeQueueHeartbeat(nowMs, memOk)) {
        gThinProbe.lastHbMs = nowMs;
    }
#if defined(ARIES_INA219_VBAT) && ARIES_INA219_VBAT
    ariesProbeQueueIna219(nowMs, currentTimeUs);
#endif
#if defined(ARIES_UART1_RAW_PROBE) && (ARIES_UART1_RAW_PROBE > 0)
    ariesProbeQueueUart1Raw(nowMs);
#endif
}

void ariesProbeDeadmanEval(uint32_t epc, uint32_t ra, uint32_t sp)
{
    if (!gThinProbe.armed || gThinProbe.freezeDumped) {
        return;
    }
    const uint32_t nowMs = millis();
    if ((uint32_t)(nowMs - gThinProbe.lastMainMs) >= 1500U) {
        gThinProbe.freezeDumped = true;
        thejas32_early_uart_puts("\r\n[T2FRZ epc=0x");
        thejas32_early_uart_print_hex(epc);
        thejas32_early_uart_puts(" ra=0x");
        thejas32_early_uart_print_hex(ra);
        thejas32_early_uart_puts(" sp=0x");
        thejas32_early_uart_print_hex(sp);
        thejas32_early_uart_puts("]\r\n");
    }
}

const thinProbe_t *ariesProbeGetState(void)
{
    return &gThinProbe;
}

#endif
