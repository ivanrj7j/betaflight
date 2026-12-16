/*
 * This file is part of Betaflight.
 *
 * Thin Proxy-Backed Silicon Diagnostic Probe for C-DAC ARIES v3.0 (THEJAS32 / VEGA ET1031).
 * Offloads wire framing, MSP CRC checks, stall detection, and ASCII formatting to scripts/com_proxy.py.
 * Compiles to 0 bytes whenever ARIES_PROBE_DEBUG == 0.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PROBE_STACK_CANARY0 0xA5A5A5A5U

typedef enum {
    PROBE_ERR_UART1 = 0,
    PROBE_ERR_UART2,
    PROBE_ERR_I2C0,
    PROBE_ERR_I2C2,
    PROBE_ERR_SPI3,
} ariesProbeBusErr_e;

typedef struct {
    volatile uint32_t lastMainMs;
    volatile uint32_t minSpSeen;
    uint32_t lastLoopUs;
    uint32_t lastHbMs;
    uint16_t maxLoopUs;
    uint16_t u1ErrCnt;
    uint16_t u2ErrCnt;
    uint16_t i2c0ErrCnt;
    uint16_t i2c2ErrCnt;
    uint16_t spi3ErrCnt;
#if defined(ARIES_M10_GPS_BENCH) && (ARIES_M10_GPS_BENCH > 0)
    uint32_t gpsRxBytes;
    uint32_t gpsNavFrames;
#endif
    uint32_t u1RxBytes;
    uint32_t crsfRcFrames;
    uint32_t rxConsumedFrames;
    volatile bool freezeDumped;
    volatile bool armed;
} thinProbe_t;

#if defined(ARIES_I2C_DIAG_PROBE) && (ARIES_I2C_DIAG_PROBE > 0) && defined(ARIES_PROBE_DEBUG) && (ARIES_PROBE_DEBUG > 0)
typedef struct {
    uint32_t okTxns;
    uint32_t stepRdy;
    uint32_t stepHung;
    uint32_t txnRdy;
    uint32_t txnHung;
    uint32_t nack;
    uint32_t rxFfe;
    uint32_t maxPollGapUs;
    uint32_t maxPhaseDtUs;
    uint32_t maxTxnDtUs;
    uint8_t lastPhase;
    uint8_t lastSr0;
    uint8_t lastSr1;
} ariesI2c2Diag_t;

extern ariesI2c2Diag_t gAriesI2c2Diag;
#endif

#if defined(ARIES_PROBE_DEBUG) && (ARIES_PROBE_DEBUG > 0) && !defined(UNIT_TEST) || (defined(ARIES_PROBE_DEBUG) && (ARIES_PROBE_DEBUG > 0) && defined(ARIES_THIN_PROBE_HOST_TEST))

void ariesProbeInit(void);
void ariesProbeRecordBusErr(ariesProbeBusErr_e bus);
void ariesProbeTickMain(uint32_t currentTimeUs);
void ariesProbeDeadmanEval(uint32_t epc, uint32_t ra, uint32_t sp);
const thinProbe_t *ariesProbeGetState(void);
void ariesProbeRecordUart1RxByte(void);
void ariesProbeRecordCrsfRcFrame(void);
void ariesProbeRecordRxConsumed(void);
#if defined(ARIES_M10_GPS_BENCH) && (ARIES_M10_GPS_BENCH > 0)
void ariesProbeRecordGpsRxBytes(uint32_t count);
void ariesProbeRecordGpsNavFrame(void);
#endif
#if defined(ARIES_UART1_RAW_PROBE) && (ARIES_UART1_RAW_PROBE > 0)
void ariesProbeRecordUart1RawTx(uint8_t byte, uint8_t lsr);
void ariesProbeRecordUart1RawRx(uint8_t byte, uint8_t lsr);
void ariesProbeRecordUart1RawRxErr(uint8_t byte, uint8_t lsr);
#else
#define ariesProbeRecordUart1RawTx(byte, lsr)    do { (void)(byte); (void)(lsr); } while (0)
#define ariesProbeRecordUart1RawRx(byte, lsr)    do { (void)(byte); (void)(lsr); } while (0)
#define ariesProbeRecordUart1RawRxErr(byte, lsr) do { (void)(byte); (void)(lsr); } while (0)
#endif

#else

#define ariesProbeInit()                     ((void)0)
#define ariesProbeRecordBusErr(bus)          ((void)(bus))
#define ariesProbeTickMain(currentTimeUs)    ((void)(currentTimeUs))
#define ariesProbeDeadmanEval(epc, ra, sp)   ((void)(epc), (void)(ra), (void)(sp))
#define ariesProbeGetState()                 ((const thinProbe_t *)0)
#define ariesProbeRecordUart1RxByte()        ((void)0)
#define ariesProbeRecordCrsfRcFrame()        ((void)0)
#define ariesProbeRecordRxConsumed()         ((void)0)
#if defined(ARIES_M10_GPS_BENCH) && (ARIES_M10_GPS_BENCH > 0)
#define ariesProbeRecordGpsRxBytes(count)   ((void)(count))
#define ariesProbeRecordGpsNavFrame()       ((void)0)
#endif
#define ariesProbeRecordUart1RawTx(byte, lsr)    do { (void)(byte); (void)(lsr); } while (0)
#define ariesProbeRecordUart1RawRx(byte, lsr)    do { (void)(byte); (void)(lsr); } while (0)
#define ariesProbeRecordUart1RawRxErr(byte, lsr) do { (void)(byte); (void)(lsr); } while (0)

#endif

#ifdef __cplusplus
}
#endif
