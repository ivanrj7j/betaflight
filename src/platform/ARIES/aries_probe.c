/*
 * This file is part of Betaflight.
 *
 * [HARDWARE-DEBUG-PROBE: DBG-01] (Temporary entire file - delete at Step D5 cleanup)
 * Silicon Diagnostic Probe (Hardware Debug Session 01: UART0/MSP RX Stall)
 * for C-DAC ARIES v3.0 (THEJAS32 / VEGA ET1031).
 * Records ISR/Poll/MSP flight-recorder rings in SRAM and emits ASCII report
 * over polled UART0 strictly outside active MSP replies (on stall / trap / storm).
 */

#include "platform.h"

#if defined(ARIES_PROBE_DEBUG) && (ARIES_PROBE_DEBUG > 0) && !defined(UNIT_TEST)

#include "drivers/io.h"
#include "drivers/light_led.h"
#include "drivers/serial.h"
#include "drivers/time.h"
#include "msp/msp_serial.h"
#include "platform/aries_probe.h"
#include "platform/bsp_thejas32.h"

// [HARDWARE-DEBUG-PROBE: DBG-04 / DBG-05] Referenced from startup.S trap_entry when ARIES_PROBE_DEBUG > 0
volatile uint8_t  probeTrapMode = 0U;
volatile uint32_t probeTrapEnterCnt = 0U;
volatile uint8_t  gProbeFastArmed = 0U;
volatile uint8_t  gProbeInTrap = 0U;
volatile uint8_t  gProbeLastOkSite = 0U;
volatile uint32_t gProbeLastOkCaller = 0U;

#define PROBE_ISR_RING_LEN  16U
#define PROBE_RX_RING_LEN   32U
#define PROBE_MSP_RING_LEN  16U
// [HARDWARE-DEBUG-PROBE: DBG-02 / DBG-06]
#define PROBE_TRAP_RING_LEN 16U
#define PROBE_BC_RING_LEN   12U
#define PROBE_ATOM_RING_LEN 8U
#define PROBE_BAD_RING_LEN  8U
// [/HARDWARE-DEBUG-PROBE: DBG-02 / DBG-06]

typedef struct {
    uint16_t ms16;
    uint8_t iir;
    uint8_t lsrBefore;
    uint8_t rxTaken;
} probeIsrRec_t;

typedef struct {
    uint16_t ms16;
    uint8_t srcTag; // 'I'=ISR, 'P'=100Hz poll, 'U'=uartPlatformPollRx
    uint8_t lsr;
    uint8_t byteVal;
} probeRxRec_t;

typedef struct {
    uint16_t ms16;
    uint8_t portState;
    uint8_t pktState;
    uint8_t rxChar;
    uint8_t offsetLo;
    uint8_t dataSizeLo;
    uint8_t cmdLo;
    uint8_t pending;
} probeMspRec_t;

// [HARDWARE-DEBUG-PROBE: DBG-02 / DBG-06]
typedef struct {
    uint16_t ms16;
    uint32_t mcause;
    uint32_t mepc;
    uint32_t mstatusIn;
    uint32_t mstatusOut;
} probeTrapRec_t;

typedef struct {
    uint32_t cyc;
    uint32_t arg;
    uint8_t  site;
} probeBcRec_t;

typedef struct {
    uint32_t cyc;
    uint32_t sitePc;
    uint32_t mstat;
    uint8_t  enter;
} probeAtomRec_t;

typedef struct {
    uint16_t ms16;
    uint8_t  inTrap;
    uint8_t  resv;
    uint32_t mcause;
    uint32_t mepc;
    uint32_t ra;
    uint32_t sp;
    uint32_t mstatusIn;
    uint32_t atomPc;
} probeBadRec_t;
// [/HARDWARE-DEBUG-PROBE: DBG-02 / DBG-06]

static struct {
    volatile uint32_t irqCnt[12];
    volatile uint32_t irqOtherCnt;
    volatile uint32_t taskMainCnt;
    volatile uint32_t taskSerialCnt;

    // Storm guard state
    volatile uint32_t lastSerialSeenInIrq;
    volatile uint32_t nonTimer0IrqStreak;
    volatile uint8_t  stormDumped;

    // UART0 counters
    volatile uint32_t u0IsrCnt;
    volatile uint32_t u0IsrNoDrCnt;
    volatile uint32_t u0IsrNoIrqCnt;
    volatile uint32_t u0IsrRxBytes;
    volatile uint32_t u0PollTicks;
    volatile uint32_t u0PollDrBytes;
    volatile uint32_t u0PlatPollTicks;
    volatile uint32_t u0PlatPollDrBytes;
    volatile uint32_t u0OeCnt;
    volatile uint32_t u0PeCnt;
    volatile uint32_t u0FeCnt;
    volatile uint32_t u0BiCnt;
    volatile uint32_t u0DropCnt;
    volatile uint32_t u0TxPollBytes;
    volatile uint32_t u0TxIsrBytes;

    // Reconfig history
    volatile uint32_t u0ReconfCnt;
    volatile uint32_t u0LastBaud;
    volatile uint8_t  u0LastMode;
    volatile uint8_t  u0LastIe;

    // UART1 counters
    volatile uint32_t u1IsrCnt;
    volatile uint32_t u1NoiseCnt;
    volatile uint32_t u1SuppressCnt;
    volatile uint32_t u1RearmCnt;

    // MSP counters & auto-stall detector
    volatile uint32_t mspCmdOkCnt;
    volatile uint32_t mspCrcErrCnt;
    volatile uint32_t mspRxBytes;
    volatile uint32_t mspCli02Cnt;
    volatile uint32_t mspCliIntCnt;
    volatile uint16_t mspLastCmd;
    volatile uint16_t mspLastCrcCmd;
    volatile uint8_t  mspLastCrcPktState;
    volatile timeMs_t lastRxMs;
    volatile timeMs_t lastReplyMs;
    volatile bool     sawTraffic;
    volatile bool     stallDumped;
    volatile bool     dumpInProgress;

    // Rings
    probeIsrRec_t isrRing[PROBE_ISR_RING_LEN];
    volatile uint32_t isrHead;

    probeRxRec_t  rxRing[PROBE_RX_RING_LEN];
    volatile uint32_t rxHead;

    probeMspRec_t mspRing[PROBE_MSP_RING_LEN];
    volatile uint32_t mspHead;

    // [HARDWARE-DEBUG-PROBE: DBG-02 / DBG-06] Trap, Breadcrumb, Atomic, PWM, Freeze Forensics
    probeTrapRec_t trapRing[PROBE_TRAP_RING_LEN];
    volatile uint32_t trapHead;
    probeTrapRec_t badTrap;
    volatile uint32_t badMpieTrapCnt;
    volatile uint32_t badTrapIdx;
    volatile uint32_t badTrapCsrPre;
    volatile uint32_t lastCsrPre;
    volatile uint32_t lastCsrPost;
    volatile uint16_t lastCsrMs16;
    volatile uint8_t  lastCsrSite;
    volatile uint8_t  badTrapCsrSite;
    volatile bool     badTrapCaptured;
    volatile bool     mieArmed;
    volatile bool     mieLostDumped;

    probeBcRec_t   bcRing[PROBE_BC_RING_LEN];
    volatile uint32_t bcHead;
    volatile uint32_t lastMainCyc;
    volatile uint32_t lastMainArg;
    volatile uint8_t  lastMainSite;

    probeAtomRec_t atomRing[PROBE_ATOM_RING_LEN];
    volatile uint32_t atomHead;
    volatile uint32_t lastAtomPc;

    probeBadRec_t  badRing[PROBE_BAD_RING_LEN];
    volatile uint32_t badPrintedCnt;

    // PWM Timer 1 runtime trace
    volatile uint32_t pwmStartCnt;
    volatile uint32_t pwmIsrCnt;
    volatile uint32_t pwmGroupCnt;
    volatile uint32_t pwmStopCnt;
    volatile uint32_t pwmLastFirstCyc;
    volatile uint32_t pwmLastDeltaCyc;
    volatile uint32_t pwmMinDeltaCyc;
    volatile uint32_t pwmLastFrameUs;
    volatile uint8_t  pwmCurIdx;

    // Freeze / Deadman (Timer 2 IRQ 9) & SRAM canary
    volatile uint32_t t2Ticks;
    volatile uint32_t frzMepc;
    volatile uint32_t frzRa;
    volatile uint32_t frzSp;
    volatile uint32_t frzRegs[6]; // s0, s1, a0, a1, a2, a3
    volatile uint32_t stextWord0;
    volatile bool     freezeDumped;

    // [HARDWARE-DEBUG-PROBE: DBG-05] Raw hardware CSR snapshot + timewarp telemetry
    volatile uint32_t trigCaller;
    volatile uint32_t trigHwMepc;
    volatile uint32_t trigHwMcause;
    volatile uint32_t trigHwMtval;
    volatile uint32_t trigHwStat;
    volatile uint32_t trigHwRaw;
    volatile uint32_t warpUsCnt;
    volatile uint32_t warpUsPrev;
    volatile uint32_t warpUsCur;
    volatile uint32_t warpMsCnt;
    volatile uint32_t warpMsPrev;
    volatile uint32_t warpMsCur;
    volatile uint32_t minSpSeen;
    volatile uint8_t  trigSite;
    // [/HARDWARE-DEBUG-PROBE: DBG-02]

    const serialPort_t *lastU0Port;
    const mspPort_t *lastMspPort;
} gProbe;

// [HARDWARE-DEBUG-PROBE: DBG-02 / DBG-05]
static inline uint32_t probeReadMtvec(void)
{
    uint32_t val = 0U;
    __asm__ volatile ("csrr %0, mtvec" : "=r"(val));
    return val;
}
static inline uint32_t probeReadMstatus(void)
{
    uint32_t val = 0U;
    __asm__ volatile ("csrr %0, mstatus" : "=r"(val));
    return val;
}

static inline uint32_t probeReadMepc(void)
{
    uint32_t val = 0U;
    __asm__ volatile ("csrr %0, mepc" : "=r"(val));
    return val;
}

static inline uint32_t probeReadMcause(void)
{
    uint32_t val = 0U;
    __asm__ volatile ("csrr %0, mcause" : "=r"(val));
    return val;
}

static inline uint32_t probeReadMtval(void)
{
    uint32_t val = 0U;
    __asm__ volatile ("csrr %0, mtval" : "=r"(val));
    return val;
}

static inline uint32_t probeReadMcycle(void)
{
    uint32_t val = 0U;
    __asm__ volatile ("csrr %0, mcycle" : "=r"(val));
    return val;
}

static inline uint32_t probeReadMie(void)
{
    uint32_t val = 0U;
    __asm__ volatile ("csrr %0, mie" : "=r"(val));
    return val;
}

extern uint32_t _stext[];
extern uint32_t _sstack[];
// Match USE_STACK_CHECK (0xA5A5A5A5) watermark so probe monitoring does not trip stackUsedSize()
#define PROBE_STACK_CANARY0 0xA5A5A5A5U
#define PROBE_STACK_CANARY1 0xA5A5A5A5U

static inline void probeMarkRxTraffic(timeMs_t now)
{
    if (!gProbe.sawTraffic) {
        gProbe.sawTraffic = true;
        gProbe.lastReplyMs = now;
    }
    gProbe.lastRxMs = now;
}
// [/HARDWARE-DEBUG-PROBE: DBG-02]

static void probePrintDec(uint32_t val)
{
    char buf[12];
    int i = 0;
    if (val == 0U) {
        thejas32_early_uart_putc('0');
        return;
    }
    while (val > 0U && i < 11) {
        buf[i++] = (char)('0' + (val % 10U));
        val /= 10U;
    }
    while (i > 0) {
        thejas32_early_uart_putc(buf[--i]);
    }
}

static void probePrintHex8(uint8_t val)
{
    static const char hex[] = "0123456789ABCDEF";
    thejas32_early_uart_putc(hex[(val >> 4) & 0x0FU]);
    thejas32_early_uart_putc(hex[val & 0x0FU]);
}

void ariesProbeRecordIrq(uint8_t irq, uint32_t intrStatus)
{
    if (irq < 12U) {
        gProbe.irqCnt[irq]++;
    } else {
        gProbe.irqOtherCnt++;
    }

    if (irq == THEJAS32_IRQ_TIMER0 || irq == THEJAS32_IRQ_TIMER2) {
        return;
    }

    if (gProbe.lastSerialSeenInIrq == gProbe.taskSerialCnt) {
        if (++gProbe.nonTimer0IrqStreak == 25000U && !gProbe.stormDumped) {
            gProbe.stormDumped = 1U;
            // Break storm on offending non-Timer0 bits before dumping so UART0 isn't re-entered
            uint32_t badMask = intrStatus & ~((1UL << THEJAS32_IRQ_TIMER0) | (1UL << THEJAS32_IRQ_TIMER2));
            THEJAS32_INTR_CTRL.INTR_EN &= ~badMask;
            if (badMask & (1UL << THEJAS32_IRQ_UART0)) {
                THEJAS32_UART(0).UART_IE = 0x00U;
            }
            if (badMask & (1UL << THEJAS32_IRQ_UART1)) {
                THEJAS32_UART(1).UART_IE = 0x00U;
            }
            THEJAS32_MEMORY_FENCE();
            ariesProbeDumpReport("IRQ_STORM", intrStatus);
        }
    } else {
        gProbe.lastSerialSeenInIrq = gProbe.taskSerialCnt;
        gProbe.nonTimer0IrqStreak = 0U;
    }
}

void ariesProbeResetStormGuard(void)
{
    gProbe.nonTimer0IrqStreak = 0U;
    gProbe.lastSerialSeenInIrq = gProbe.taskSerialCnt;
}

void ariesProbeRecordUartReconfig(uint8_t ch, uint32_t baud, uint8_t mode, uint8_t ie)
{
    if (ch == 0U) {
        gProbe.u0ReconfCnt++;
        gProbe.u0LastBaud = baud;
        gProbe.u0LastMode = mode;
        gProbe.u0LastIe = ie;
    }
}

void ariesProbeRecordUart0IsrEntry(uint8_t iir, uint8_t lsrBefore)
{
    gProbe.u0IsrCnt++;
    if (iir & 0x01U) {
        gProbe.u0IsrNoIrqCnt++;
    }
    if ((lsrBefore & 0x01U) == 0U) {
        gProbe.u0IsrNoDrCnt++;
    }
    if (gProbe.taskSerialCnt > 0U) {
        probeMarkRxTraffic(millis()); // [HARDWARE-DEBUG-PROBE: DBG-02]
    }
    uint32_t slot = gProbe.isrHead % PROBE_ISR_RING_LEN;
    gProbe.isrRing[slot].ms16 = (uint16_t)(millis() & 0xFFFFU);
    gProbe.isrRing[slot].iir = iir;
    gProbe.isrRing[slot].lsrBefore = lsrBefore;
    gProbe.isrRing[slot].rxTaken = 0U;
}

void ariesProbeRecordUart0IsrDone(uint8_t rxTaken)
{
    uint32_t slot = gProbe.isrHead % PROBE_ISR_RING_LEN;
    gProbe.isrRing[slot].rxTaken = rxTaken;
    gProbe.isrHead++;
}

void ariesProbeRecordUartPollTick(uint8_t srcTag)
{
    if (srcTag == 'P') {
        gProbe.u0PollTicks++;
    } else if (srcTag == 'U') {
        gProbe.u0PlatPollTicks++;
    }
}

void ariesProbeRecordUartRxByte(uint8_t ch, uint8_t srcTag, uint8_t lsr, uint8_t byteVal, bool dropped)
{
    if (ch != 0U) {
        return;
    }
    if (gProbe.taskSerialCnt > 0U) {
        probeMarkRxTraffic(millis()); // [HARDWARE-DEBUG-PROBE: DBG-02]
    }
    if (srcTag == 'I') {
        gProbe.u0IsrRxBytes++;
    } else if (srcTag == 'P') {
        gProbe.u0PollDrBytes++;
    } else if (srcTag == 'U') {
        gProbe.u0PlatPollDrBytes++;
    }
    if (lsr & 0x02U) gProbe.u0OeCnt++;
    if (lsr & 0x04U) gProbe.u0PeCnt++;
    if (lsr & 0x08U) gProbe.u0FeCnt++;
    if (lsr & 0x10U) gProbe.u0BiCnt++;
    if (dropped) gProbe.u0DropCnt++;

    uint32_t slot = gProbe.rxHead++ % PROBE_RX_RING_LEN;
    gProbe.rxRing[slot].ms16 = (uint16_t)(millis() & 0xFFFFU);
    gProbe.rxRing[slot].srcTag = srcTag;
    gProbe.rxRing[slot].lsr = lsr;
    gProbe.rxRing[slot].byteVal = byteVal;
}

void ariesProbeRecordUartTxBytes(uint8_t ch, uint8_t count, bool fromIsr)
{
    if (ch != 0U) {
        return;
    }
    if (fromIsr) {
        gProbe.u0TxIsrBytes += count;
    } else {
        gProbe.u0TxPollBytes += count;
    }
}

void ariesProbeRecordUart1Event(uint8_t kind)
{
    switch (kind) {
    case 0: gProbe.u1IsrCnt++; break;
    case 1: gProbe.u1NoiseCnt++; break;
    case 2: gProbe.u1SuppressCnt++; break;
    case 3: gProbe.u1RearmCnt++; break;
    default: break;
    }
}

void ariesProbeRecordMspByte(uint8_t portState, uint8_t pktState, uint8_t rxChar,
                             uint16_t offset, uint16_t dataSize, uint16_t cmd, uint8_t pending)
{
    gProbe.mspRxBytes++;
    probeMarkRxTraffic(millis()); // [HARDWARE-DEBUG-PROBE: DBG-02]

    uint32_t slot = gProbe.mspHead++ % PROBE_MSP_RING_LEN;
    gProbe.mspRing[slot].ms16 = (uint16_t)(gProbe.lastRxMs & 0xFFFFU);
    gProbe.mspRing[slot].portState = portState;
    gProbe.mspRing[slot].pktState = pktState;
    gProbe.mspRing[slot].rxChar = rxChar;
    gProbe.mspRing[slot].offsetLo = (uint8_t)(offset & 0xFFU);
    gProbe.mspRing[slot].dataSizeLo = (uint8_t)(dataSize & 0xFFU);
    gProbe.mspRing[slot].cmdLo = (uint8_t)(cmd & 0xFFU);
    gProbe.mspRing[slot].pending = pending;
}

void ariesProbeRecordMspCmdOk(uint16_t cmd)
{
    gProbe.mspCmdOkCnt++;
    gProbe.mspLastCmd = cmd;
    gProbe.sawTraffic = true;
    gProbe.lastReplyMs = millis();
    gProbe.stallDumped = false; // Arm auto-dump again if a later request stalls
}

void ariesProbeRecordMspCrcErr(uint16_t cmd, uint8_t pktState)
{
    gProbe.mspCrcErrCnt++;
    gProbe.mspLastCrcCmd = cmd;
    gProbe.mspLastCrcPktState = pktState;
}

void ariesProbeRecordCliEnter(bool interactive)
{
    probeMarkRxTraffic(millis()); // [HARDWARE-DEBUG-PROBE: DBG-02]
    if (interactive) {
        gProbe.mspCliIntCnt++;
    } else {
        gProbe.mspCli02Cnt++;
        gProbe.stallDumped = false;
    }
}

// [HARDWARE-DEBUG-PROBE: DBG-02 / DBG-06]
void ariesProbeBreadcrumb(uint8_t siteTag, uint32_t arg)
{
    if (!gProbeFastArmed || gProbeInTrap != 0U) {
        return;
    }
    const uint32_t cyc = probeReadMcycle();
    gProbe.lastMainCyc = cyc;
    gProbe.lastMainSite = siteTag;
    gProbe.lastMainArg = arg;
    const uint32_t slot = gProbe.bcHead++ % PROBE_BC_RING_LEN;
    gProbe.bcRing[slot].cyc = cyc;
    gProbe.bcRing[slot].arg = arg;
    gProbe.bcRing[slot].site = siteTag;
}

void ariesProbeNoteAtom(uint8_t enter, uint32_t mstat, uint32_t sitePc)
{
    if (!gProbeFastArmed) {
        return;
    }
    const uint32_t cyc = probeReadMcycle();
    gProbe.lastAtomPc = sitePc;
    const uint32_t slot = gProbe.atomHead++ % PROBE_ATOM_RING_LEN;
    gProbe.atomRing[slot].cyc = cyc;
    gProbe.atomRing[slot].sitePc = sitePc;
    gProbe.atomRing[slot].mstat = mstat;
    gProbe.atomRing[slot].enter = enter;
}

void ariesProbeRecordPwmEvent(uint8_t kind, uint32_t v0, uint32_t v1, uint8_t idx)
{
    if (!gProbeFastArmed) {
        return;
    }
    gProbe.pwmCurIdx = idx;
    if (kind == 0U) {
        gProbe.pwmStartCnt++;
        gProbe.pwmLastFirstCyc = v0;
        gProbe.pwmLastFrameUs = v1;
    } else if (kind == 1U) {
        gProbe.pwmIsrCnt++;
    } else if (kind == 2U) {
        gProbe.pwmLastDeltaCyc = v0;
        if (gProbe.pwmMinDeltaCyc == 0U || v0 < gProbe.pwmMinDeltaCyc) {
            gProbe.pwmMinDeltaCyc = v0;
        }
    } else if (kind == 3U) {
        gProbe.pwmGroupCnt++;
    } else if (kind == 4U) {
        gProbe.pwmStopCnt++;
    }
}

void ariesProbeRecordTrap(uint32_t mcause, uint32_t mepc, uint32_t mstatusIn, uint32_t mstatusOut, const uint32_t *frame)
{
    probeTrapEnterCnt++;
    uint32_t idx = gProbe.trapHead;
    uint32_t slot = idx % PROBE_TRAP_RING_LEN;
    probeTrapRec_t rec;
    uint32_t spApprox = (uint32_t)(uintptr_t)&rec;
    if (gProbe.minSpSeen == 0U || spApprox < gProbe.minSpSeen) {
        gProbe.minSpSeen = spApprox;
    }
    rec.ms16 = (uint16_t)(millis() & 0xFFFFU);
    rec.mcause = mcause;
    rec.mepc = mepc;
    rec.mstatusIn = mstatusIn;
    rec.mstatusOut = mstatusOut;
    gProbe.trapRing[slot] = rec;
    gProbe.trapHead = idx + 1U;

    if ((mcause & 0x80000000UL) != 0U && (mstatusIn & 0x80U) == 0U) {
        uint32_t bslot = gProbe.badMpieTrapCnt % PROBE_BAD_RING_LEN;
        gProbe.badMpieTrapCnt++;
        gProbe.badRing[bslot].ms16 = rec.ms16;
        gProbe.badRing[bslot].inTrap = gProbeInTrap;
        gProbe.badRing[bslot].mcause = mcause;
        gProbe.badRing[bslot].mepc = mepc;
        gProbe.badRing[bslot].ra = frame ? frame[1] : 0U;
        gProbe.badRing[bslot].sp = frame ? frame[2] : 0U;
        gProbe.badRing[bslot].mstatusIn = mstatusIn;
        gProbe.badRing[bslot].atomPc = gProbe.lastAtomPc;
        if (!gProbe.badTrapCaptured) {
            gProbe.badTrap = rec;
            gProbe.badTrapIdx = idx;
            gProbe.badTrapCsrSite = gProbe.lastCsrSite;
            gProbe.badTrapCsrPre = gProbe.lastCsrPre;
            gProbe.badTrapCaptured = true;
        }
    }

    // Dead-man freeze detector: if an interrupt hits main thread (gProbeInTrap == 1) and main
    // breadcrumbs have been stalled >= 1.50 s (150M cycles @ 100 MHz), capture frozen CPU context before WDT/ROM reset.
    if (gProbeFastArmed && ((mcause & 0x80000000UL) != 0U) && (gProbeInTrap == 1U) &&
        !gProbe.freezeDumped && (gProbe.lastMainCyc != 0U)) {
        uint32_t nowCyc = probeReadMcycle();
        if ((uint32_t)(nowCyc - gProbe.lastMainCyc) >= 150000000U) {
            gProbe.freezeDumped = true;
            gProbe.frzMepc = mepc;
            gProbe.frzRa = frame ? frame[1] : 0U;
            gProbe.frzSp = frame ? frame[2] : 0U;
            if (frame) {
                gProbe.frzRegs[0] = frame[8];  // s0
                gProbe.frzRegs[1] = frame[9];  // s1
                gProbe.frzRegs[2] = frame[10]; // a0
                gProbe.frzRegs[3] = frame[11]; // a1
                gProbe.frzRegs[4] = frame[12]; // a2
                gProbe.frzRegs[5] = frame[13]; // a3
            }
            ariesProbeDumpReport("MAIN_FREEZE", mepc);
        }
    }
}

static void ariesProbeTimer2Isr(void)
{
    (void)THEJAS32_TIMER(2).EOI;
    gProbe.t2Ticks++;
    if (gProbe.freezeDumped) {
        LED0_TOGGLE;
    }
}

void ariesProbeRecordTimeWarp(uint8_t isMs, uint32_t prevVal, uint32_t curVal)
{
    if (isMs) {
        if (gProbe.warpMsCnt == 0U) {
            gProbe.warpMsPrev = prevVal;
            gProbe.warpMsCur = curVal;
        }
        gProbe.warpMsCnt++;
    } else {
        if (gProbe.warpUsCnt == 0U) {
            gProbe.warpUsPrev = prevVal;
            gProbe.warpUsCur = curVal;
        }
        gProbe.warpUsCnt++;
    }
}

void ariesProbeOnMieLost(uint8_t siteTag, const void *caller, uint32_t mstatNow)
{
    (void)mstatNow;
    if (gProbe.dumpInProgress || gProbe.mieLostDumped || !gProbe.mieArmed) {
        return;
    }
    gProbeFastArmed = 0U;
    gProbe.mieLostDumped = true;
    gProbe.trigSite     = siteTag;
    gProbe.trigCaller   = (uint32_t)(uintptr_t)caller;
    gProbe.trigHwMepc   = probeReadMepc();
    gProbe.trigHwMcause = probeReadMcause();
    gProbe.trigHwMtval  = probeReadMtval();
    gProbe.trigHwStat   = THEJAS32_INTR_CTRL.INTR_STATUS;
    gProbe.trigHwRaw    = THEJAS32_INTR_CTRL.RAW_INTR;
    ariesProbeDumpReport("MIE_LOST", ((uint32_t)siteTag << 24) | (gProbe.trapHead & 0xFFFFFFU));
}

static void probeCheckMieCommon(uint8_t siteTag, uint32_t mstatNow, const void *caller)
{
    if ((mstatNow & 8U) != 0U) {
        gProbe.mieArmed = true;
        gProbeFastArmed = 1U;
        return;
    }
    if (gProbe.mieArmed && !gProbe.mieLostDumped) {
        ariesProbeOnMieLost(siteTag, caller, mstatNow);
    }
}

void ariesProbeRecordCsr(uint8_t siteTag, uint32_t prevMstatus)
{
    // [HARDWARE-DEBUG-PROBE: DBG-02] Record caller atomics from ARIES driver/IRQ sites cleanly without inline code bloat
    ariesProbeNoteAtom(0U, prevMstatus, ((uint32_t)siteTag << 24) | ((uint32_t)(uintptr_t)__builtin_return_address(0) & 0xFFFFFFU));
    uint32_t postMstatus = probeReadMstatus();
    gProbe.lastCsrSite = siteTag;
    gProbe.lastCsrPre = prevMstatus;
    gProbe.lastCsrPost = postMstatus;

    if ((prevMstatus & 8U) != 0U && (postMstatus & 8U) == 0U && !gProbe.mieLostDumped) {
        gProbeFastArmed = 0U;
        gProbe.mieLostDumped = true;
        gProbe.trigSite     = siteTag;
        gProbe.trigCaller   = (uint32_t)(uintptr_t)__builtin_return_address(0);
        gProbe.trigHwMepc   = probeReadMepc();
        gProbe.trigHwMcause = probeReadMcause();
        gProbe.trigHwMtval  = probeReadMtval();
        gProbe.trigHwStat   = THEJAS32_INTR_CTRL.INTR_STATUS;
        gProbe.trigHwRaw    = THEJAS32_INTR_CTRL.RAW_INTR;
        ariesProbeDumpReport("CSR_MIE_DROP", ((uint32_t)siteTag << 24) | (gProbe.trapHead & 0xFFFFFFU));
        return;
    }

    // Nested atomic sections (prevMstatus.MIE == 0, e.g. taskHandleSerial -> uartIrqHandler -> uartEnableTxInterrupt)
    // intentionally run millis() while outer MIE=0; suppress MIE_LOST alarm until the outer atomic exit.
    uint8_t savedFast = gProbeFastArmed;
    if ((prevMstatus & 8U) == 0U) {
        gProbeFastArmed = 0U;
    }
    gProbe.lastCsrMs16 = (uint16_t)(millis() & 0xFFFFU);
    if ((prevMstatus & 8U) == 0U) {
        gProbeFastArmed = savedFast;
    }
}
// [/HARDWARE-DEBUG-PROBE: DBG-02]

void ariesProbeTickMain(void)
{
    gProbe.taskMainCnt++;
    probeCheckMieCommon('M', probeReadMstatus(), __builtin_return_address(0)); // [HARDWARE-DEBUG-PROBE: DBG-02]
}

void ariesProbeTickSerial(const serialPort_t *u0Port, const mspPort_t *mspPort)
{
    gProbe.taskSerialCnt++;
    ariesProbeResetStormGuard();
    gProbe.lastU0Port = u0Port;
    gProbe.lastMspPort = mspPort;

    // 2.5 Hz physical probe heartbeat on LED0 (PA22) so silicon liveness is visible even if UART dies
    if ((gProbe.taskSerialCnt % 20U) == 0U) {
        LED0_TOGGLE;
    }

    probeCheckMieCommon('S', probeReadMstatus(), __builtin_return_address(0)); // [HARDWARE-DEBUG-PROBE: DBG-02]

    if (!gProbe.sawTraffic || gProbe.stallDumped) {
        return;
    }

    // Do not dump while interactive CLI is intentionally open unless 0x02 non-interactive hijack occurred
    if (mspPort && mspPort->portState == PORT_CLI_ACTIVE && gProbe.mspCli02Cnt == 0U) {
        return;
    }

    const timeMs_t now = millis();
    const bool memOk = (_sstack[0] == PROBE_STACK_CANARY0) && (_sstack[1] == PROBE_STACK_CANARY1) &&
                       (_stext[0] == gProbe.stextWord0);

    // [HARDWARE-DEBUG-PROBE: D3 / DBG-06] Emit wire-safe 1-line heartbeat every 5s or immediately when
    // badMpie/memOk triggers, strictly when UART0 TX ring & shift register (TEMT=0x40) are empty and MSP parser is idle.
    static timeMs_t lastHbMs = 0U;
    static uint32_t lastReportedBad = 0U;
    const bool uartIdle = u0Port && (u0Port->txBufferTail == u0Port->txBufferHead) &&
                          ((THEJAS32_UART(0).UART_LSR & 0x40U) != 0U) &&
                          (!mspPort || mspPort->packetState == MSP_IDLE) &&
                          (cmp32(now, gProbe.lastReplyMs) >= 15);
    if (uartIdle && ((gProbe.badMpieTrapCnt != lastReportedBad) || !memOk || (cmp32(now, lastHbMs) >= 5000))) {
        lastHbMs = now;
        lastReportedBad = gProbe.badMpieTrapCnt;
        thejas32_early_uart_puts("\r\n[HB ms="); probePrintDec(now);
        thejas32_early_uart_puts(" ent="); probePrintDec(probeTrapEnterCnt);
        thejas32_early_uart_puts(" bad="); probePrintDec(gProbe.badMpieTrapCnt);
        thejas32_early_uart_puts(" pc=0x"); thejas32_early_uart_print_hex(gProbe.badTrap.mepc);
        thejas32_early_uart_puts(" minSp=0x"); thejas32_early_uart_print_hex(gProbe.minSpSeen);
        thejas32_early_uart_puts(" bc=");
        thejas32_early_uart_putc((gProbe.lastMainSite >= 32U && gProbe.lastMainSite < 127U) ? (char)gProbe.lastMainSite : '?');
        thejas32_early_uart_puts("@0x"); thejas32_early_uart_print_hex(gProbe.lastMainArg);
        thejas32_early_uart_puts(" pwm="); probePrintDec(gProbe.pwmStartCnt);
        thejas32_early_uart_putc('/'); probePrintDec(gProbe.pwmIsrCnt);
        thejas32_early_uart_puts(" ok="); probePrintDec(memOk ? 1U : 0U);
        thejas32_early_uart_puts(" cmd="); probePrintDec(gProbe.mspLastCmd);
        thejas32_early_uart_puts("]\r\n");

        if (gProbe.badPrintedCnt < gProbe.badMpieTrapCnt) {
            uint32_t start = gProbe.badPrintedCnt;
            if ((gProbe.badMpieTrapCnt - start) > PROBE_BAD_RING_LEN) {
                start = gProbe.badMpieTrapCnt - PROBE_BAD_RING_LEN;
            }
            for (uint32_t k = start; k < gProbe.badMpieTrapCnt; k++) {
                const probeBadRec_t *b = &gProbe.badRing[k % PROBE_BAD_RING_LEN];
                thejas32_early_uart_puts("[BAD#"); probePrintDec(k + 1U);
                thejas32_early_uart_puts(" ms="); probePrintDec(b->ms16);
                thejas32_early_uart_puts(" c=0x"); thejas32_early_uart_print_hex(b->mcause);
                thejas32_early_uart_puts(" epc=0x"); thejas32_early_uart_print_hex(b->mepc);
                thejas32_early_uart_puts(" ra=0x"); thejas32_early_uart_print_hex(b->ra);
                thejas32_early_uart_puts(" sp=0x"); thejas32_early_uart_print_hex(b->sp);
                thejas32_early_uart_puts(" in=0x"); thejas32_early_uart_print_hex(b->mstatusIn);
                thejas32_early_uart_puts(" at=0x"); thejas32_early_uart_print_hex(b->atomPc);
                thejas32_early_uart_puts(" it="); probePrintDec(b->inTrap);
                thejas32_early_uart_puts("]\r\n");
            }
            gProbe.badPrintedCnt = gProbe.badMpieTrapCnt;
        }
    }

    const int32_t sinceRx = cmp32(now, gProbe.lastRxMs);
    const int32_t sinceReply = cmp32(now, gProbe.lastReplyMs);
    const int32_t rxAfterReply = cmp32(gProbe.lastRxMs, gProbe.lastReplyMs);

    // Dump cleanly when:
    //  (A) An inbound RX arrived after last valid MSP reply, stalled >= 2200 ms without reply,
    //      and wire has been quiet >= 1200 ms (Configurator stopped retrying or disconnected), OR
    //  (B) Continuous retries kept arriving with no valid reply for >= 8500 ms, OR
    //  (C) Non-interactive 0x02 CLI trap fired >= 1200 ms ago without valid MSP reply.
    const bool stalledWithQuiet = (rxAfterReply > 0) && (sinceReply >= 2200) && (sinceRx >= 1200);
    const bool stalledHard = (rxAfterReply > 0) && (sinceReply >= 8500);
    const bool cli02Trap = (gProbe.mspCli02Cnt > 0U) && (sinceReply >= 1200) && (sinceRx >= 800);

    if (stalledWithQuiet || stalledHard || cli02Trap) {
        gProbe.stallDumped = true;
        ariesProbeDumpReport(cli02Trap ? "CLI_0x02_TRAP" : "MSP_STALL",
                             (mspPort ? (uint32_t)mspPort->portState : 0xFFU));
    }
}

void ariesProbeDumpReport(const char *reason, uint32_t arg)
{
    if (gProbe.dumpInProgress) {
        return;
    }
    gProbe.dumpInProgress = true;

    uint32_t prevMstatus = thejas32_atomic_enter();
    uint32_t mieReg = 0U;
    __asm__ volatile ("csrr %0, mie" : "=r"(mieReg));

    // Read LSR before IIR so live LSR error/DR bits are preserved untouched first
    uint32_t u0_lsr = THEJAS32_UART(0).UART_LSR;
    uint32_t u0_ie  = THEJAS32_UART(0).UART_IE;
    uint32_t u0_lcr = THEJAS32_UART(0).UART_LCR;
    uint32_t u0_iir = THEJAS32_UART(0).UART_IIR_FCR;

    uint32_t u1_lsr = THEJAS32_UART(1).UART_LSR;
    uint32_t u1_ie  = THEJAS32_UART(1).UART_IE;

    uint32_t intr_en   = THEJAS32_INTR_CTRL.INTR_EN;
    uint32_t intr_raw  = THEJAS32_INTR_CTRL.RAW_INTR;
    uint32_t intr_stat = THEJAS32_INTR_CTRL.INTR_STATUS;

    thejas32_early_uart_puts("\r\n\r\n[PROBE DUMP] reason=");
    thejas32_early_uart_puts(reason ? reason : "?");
    thejas32_early_uart_puts(" ms=");
    probePrintDec(millis());
    thejas32_early_uart_puts(" arg=0x");
    thejas32_early_uart_print_hex(arg);

    thejas32_early_uart_puts("\r\n  HW   : U0(IE=0x"); probePrintHex8((uint8_t)u0_ie);
    thejas32_early_uart_puts(" LCR=0x"); probePrintHex8((uint8_t)u0_lcr);
    thejas32_early_uart_puts(" LSR=0x"); probePrintHex8((uint8_t)u0_lsr);
    thejas32_early_uart_puts(" IIR=0x"); probePrintHex8((uint8_t)u0_iir);
    thejas32_early_uart_puts(") U1(IE=0x"); probePrintHex8((uint8_t)u1_ie);
    thejas32_early_uart_puts(" LSR=0x"); probePrintHex8((uint8_t)u1_lsr);
    thejas32_early_uart_puts(")\r\n  CTRL : INTR_EN=0x"); thejas32_early_uart_print_hex(intr_en);
    thejas32_early_uart_puts(" RAW=0x"); thejas32_early_uart_print_hex(intr_raw);
    thejas32_early_uart_puts(" STAT=0x"); thejas32_early_uart_print_hex(intr_stat);
    thejas32_early_uart_puts(" mstatus=0x"); thejas32_early_uart_print_hex(prevMstatus);
    thejas32_early_uart_puts(" mie=0x"); thejas32_early_uart_print_hex(mieReg);

    thejas32_early_uart_puts("\r\n  SCHED: main="); probePrintDec(gProbe.taskMainCnt);
    thejas32_early_uart_puts(" serial="); probePrintDec(gProbe.taskSerialCnt);
    thejas32_early_uart_puts(" irq0="); probePrintDec(gProbe.irqCnt[0]);
    thejas32_early_uart_puts(" irq1="); probePrintDec(gProbe.irqCnt[1]);
    thejas32_early_uart_puts(" irq7="); probePrintDec(gProbe.irqCnt[7]);
    thejas32_early_uart_puts(" irq8="); probePrintDec(gProbe.irqCnt[8]);
    thejas32_early_uart_puts(" irq10="); probePrintDec(gProbe.irqCnt[10]);
    thejas32_early_uart_puts(" irq11="); probePrintDec(gProbe.irqCnt[11]);
    thejas32_early_uart_puts(" oth="); probePrintDec(gProbe.irqOtherCnt);

    thejas32_early_uart_puts("\r\n  U0RX : isr="); probePrintDec(gProbe.u0IsrCnt);
    thejas32_early_uart_puts(" isrDR="); probePrintDec(gProbe.u0IsrRxBytes);
    thejas32_early_uart_puts(" isrNoDR="); probePrintDec(gProbe.u0IsrNoDrCnt);
    thejas32_early_uart_puts(" isrNoIRQ="); probePrintDec(gProbe.u0IsrNoIrqCnt);
    thejas32_early_uart_puts(" pollT="); probePrintDec(gProbe.u0PollTicks);
    thejas32_early_uart_puts(" pollDR="); probePrintDec(gProbe.u0PollDrBytes);
    thejas32_early_uart_puts(" platDR="); probePrintDec(gProbe.u0PlatPollDrBytes);

    thejas32_early_uart_puts("\r\n  U0ERR: OE="); probePrintDec(gProbe.u0OeCnt);
    thejas32_early_uart_puts(" PE="); probePrintDec(gProbe.u0PeCnt);
    thejas32_early_uart_puts(" FE="); probePrintDec(gProbe.u0FeCnt);
    thejas32_early_uart_puts(" BI="); probePrintDec(gProbe.u0BiCnt);
    thejas32_early_uart_puts(" drop="); probePrintDec(gProbe.u0DropCnt);
    thejas32_early_uart_puts(" txPoll="); probePrintDec(gProbe.u0TxPollBytes);
    thejas32_early_uart_puts(" txIsr="); probePrintDec(gProbe.u0TxIsrBytes);
    thejas32_early_uart_puts(" reconf="); probePrintDec(gProbe.u0ReconfCnt);

    if (gProbe.lastU0Port) {
        const serialPort_t *p = gProbe.lastU0Port;
        thejas32_early_uart_puts("\r\n  RING : rxH="); probePrintDec(p->rxBufferHead);
        thejas32_early_uart_puts(" rxT="); probePrintDec(p->rxBufferTail);
        thejas32_early_uart_puts(" txH="); probePrintDec(p->txBufferHead);
        thejas32_early_uart_puts(" txT="); probePrintDec(p->txBufferTail);
        thejas32_early_uart_puts(" cb=0x"); thejas32_early_uart_print_hex((uint32_t)(uintptr_t)p->rxCallback);
    }

    thejas32_early_uart_puts("\r\n  U1   : isr="); probePrintDec(gProbe.u1IsrCnt);
    thejas32_early_uart_puts(" noise="); probePrintDec(gProbe.u1NoiseCnt);
    thejas32_early_uart_puts(" supp="); probePrintDec(gProbe.u1SuppressCnt);
    thejas32_early_uart_puts(" rearm="); probePrintDec(gProbe.u1RearmCnt);

    thejas32_early_uart_puts("\r\n  MSP  : ok="); probePrintDec(gProbe.mspCmdOkCnt);
    thejas32_early_uart_puts(" lastCmd="); probePrintDec(gProbe.mspLastCmd);
    thejas32_early_uart_puts(" rx="); probePrintDec(gProbe.mspRxBytes);
    thejas32_early_uart_puts(" crcErr="); probePrintDec(gProbe.mspCrcErrCnt);
    thejas32_early_uart_puts(" cli02="); probePrintDec(gProbe.mspCli02Cnt);
    thejas32_early_uart_puts(" cliInt="); probePrintDec(gProbe.mspCliIntCnt);
    if (gProbe.lastMspPort) {
        const mspPort_t *m = gProbe.lastMspPort;
        thejas32_early_uart_puts(" | ps="); probePrintDec((uint32_t)m->portState);
        thejas32_early_uart_puts(" pks="); probePrintDec((uint32_t)m->packetState);
        thejas32_early_uart_puts(" off="); probePrintDec((uint32_t)m->offset);
        thejas32_early_uart_puts(" dSz="); probePrintDec((uint32_t)m->dataSize);
        thejas32_early_uart_puts(" cmd="); probePrintDec((uint32_t)m->cmdMSP);
        thejas32_early_uart_puts(" pend="); probePrintDec((uint32_t)m->pendingRequest);
    }

    thejas32_early_uart_puts("\r\n  ISR_H:");
    uint32_t totalIsr = gProbe.isrHead;
    uint32_t showIsr = (totalIsr < PROBE_ISR_RING_LEN) ? totalIsr : PROBE_ISR_RING_LEN;
    for (uint32_t i = totalIsr - showIsr; i < totalIsr; i++) {
        const probeIsrRec_t *r = &gProbe.isrRing[i % PROBE_ISR_RING_LEN];
        thejas32_early_uart_puts(" [");
        probePrintDec(r->ms16);
        thejas32_early_uart_puts(" i="); probePrintHex8(r->iir);
        thejas32_early_uart_puts(" l="); probePrintHex8(r->lsrBefore);
        thejas32_early_uart_puts(" n="); probePrintDec(r->rxTaken);
        thejas32_early_uart_putc(']');
    }

    thejas32_early_uart_puts("\r\n  RX_H :");
    uint32_t totalRx = gProbe.rxHead;
    uint32_t showRx = (totalRx < PROBE_RX_RING_LEN) ? totalRx : PROBE_RX_RING_LEN;
    for (uint32_t i = totalRx - showRx; i < totalRx; i++) {
        const probeRxRec_t *r = &gProbe.rxRing[i % PROBE_RX_RING_LEN];
        thejas32_early_uart_puts(" ");
        thejas32_early_uart_putc((char)r->srcTag);
        thejas32_early_uart_putc(':');
        probePrintHex8(r->byteVal);
        thejas32_early_uart_putc('(');
        probePrintHex8(r->lsr);
        thejas32_early_uart_putc(')');
    }

    thejas32_early_uart_puts("\r\n  MSP_H:");
    uint32_t totalMsp = gProbe.mspHead;
    uint32_t showMsp = (totalMsp < PROBE_MSP_RING_LEN) ? totalMsp : PROBE_MSP_RING_LEN;
    for (uint32_t i = totalMsp - showMsp; i < totalMsp; i++) {
        const probeMspRec_t *r = &gProbe.mspRing[i % PROBE_MSP_RING_LEN];
        thejas32_early_uart_puts(" [");
        probePrintDec(r->portState);
        thejas32_early_uart_putc('/');
        probePrintDec(r->pktState);
        thejas32_early_uart_putc(':');
        probePrintHex8(r->rxChar);
        thejas32_early_uart_putc('(');
        probePrintDec(r->offsetLo);
        thejas32_early_uart_putc('/');
        probePrintDec(r->dataSizeLo);
        thejas32_early_uart_putc(')');
        thejas32_early_uart_putc(']');
    }

    // [HARDWARE-DEBUG-PROBE: DBG-02] Dump trap & CSR telemetry
    thejas32_early_uart_puts("\r\n  TRAP : cnt="); probePrintDec(gProbe.trapHead);
    thejas32_early_uart_puts(" ent="); probePrintDec(probeTrapEnterCnt);
    thejas32_early_uart_puts(" badMpie="); probePrintDec(gProbe.badMpieTrapCnt);
    thejas32_early_uart_puts(" csr=");
    thejas32_early_uart_putc((gProbe.lastCsrSite >= 32U && gProbe.lastCsrSite < 127U) ? (char)gProbe.lastCsrSite : '?');
    thejas32_early_uart_putc('@'); probePrintDec(gProbe.lastCsrMs16);
    thejas32_early_uart_puts(" 0x"); thejas32_early_uart_print_hex(gProbe.lastCsrPre);
    thejas32_early_uart_puts("->0x"); thejas32_early_uart_print_hex(gProbe.lastCsrPost);

    if (gProbe.trigSite != 0U) {
        thejas32_early_uart_puts("\r\n  TRIG : site=");
        thejas32_early_uart_putc((gProbe.trigSite >= 32U && gProbe.trigSite < 127U) ? (char)gProbe.trigSite : '?');
        thejas32_early_uart_puts(" caller=0x"); thejas32_early_uart_print_hex(gProbe.trigCaller);
        thejas32_early_uart_puts(" lastOk=");
        thejas32_early_uart_putc((gProbeLastOkSite >= 32U && gProbeLastOkSite < 127U) ? (char)gProbeLastOkSite : '?');
        thejas32_early_uart_puts("@0x"); thejas32_early_uart_print_hex(gProbeLastOkCaller);
        thejas32_early_uart_puts(" hwMepc=0x"); thejas32_early_uart_print_hex(gProbe.trigHwMepc);
        thejas32_early_uart_puts(" hwMcause=0x"); thejas32_early_uart_print_hex(gProbe.trigHwMcause);
        thejas32_early_uart_puts(" hwMtval=0x"); thejas32_early_uart_print_hex(gProbe.trigHwMtval);
        thejas32_early_uart_puts(" hwStat=0x"); thejas32_early_uart_print_hex(gProbe.trigHwStat);
        thejas32_early_uart_puts(" hwRaw=0x"); thejas32_early_uart_print_hex(gProbe.trigHwRaw);
    }

    if (gProbe.warpUsCnt > 0U || gProbe.warpMsCnt > 0U) {
        thejas32_early_uart_puts("\r\n  WARP : u="); probePrintDec(gProbe.warpUsCnt);
        thejas32_early_uart_puts("(0x"); thejas32_early_uart_print_hex(gProbe.warpUsPrev);
        thejas32_early_uart_puts("->0x"); thejas32_early_uart_print_hex(gProbe.warpUsCur);
        thejas32_early_uart_puts(") m="); probePrintDec(gProbe.warpMsCnt);
        thejas32_early_uart_puts("(0x"); thejas32_early_uart_print_hex(gProbe.warpMsPrev);
        thejas32_early_uart_puts("->0x"); thejas32_early_uart_print_hex(gProbe.warpMsCur);
        thejas32_early_uart_putc(')');
    }

    if (gProbe.badTrapCaptured) {
        thejas32_early_uart_puts("\r\n  BAD_T: idx="); probePrintDec(gProbe.badTrapIdx);
        thejas32_early_uart_puts(" ms="); probePrintDec(gProbe.badTrap.ms16);
        thejas32_early_uart_puts(" c=0x"); thejas32_early_uart_print_hex(gProbe.badTrap.mcause);
        thejas32_early_uart_puts(" epc=0x"); thejas32_early_uart_print_hex(gProbe.badTrap.mepc);
        thejas32_early_uart_puts(" in=0x"); thejas32_early_uart_print_hex(gProbe.badTrap.mstatusIn);
        thejas32_early_uart_puts(" out=0x"); thejas32_early_uart_print_hex(gProbe.badTrap.mstatusOut);
        thejas32_early_uart_puts(" csr=");
        thejas32_early_uart_putc((gProbe.badTrapCsrSite >= 32U && gProbe.badTrapCsrSite < 127U) ? (char)gProbe.badTrapCsrSite : '?');
        thejas32_early_uart_puts(":0x"); thejas32_early_uart_print_hex(gProbe.badTrapCsrPre);
    }

    thejas32_early_uart_puts("\r\n  TR_H :");
    uint32_t totalTr = gProbe.trapHead;
    uint32_t showTr = (totalTr < PROBE_TRAP_RING_LEN) ? totalTr : PROBE_TRAP_RING_LEN;
    for (uint32_t i = totalTr - showTr; i < totalTr; i++) {
        const probeTrapRec_t *r = &gProbe.trapRing[i % PROBE_TRAP_RING_LEN];
        thejas32_early_uart_puts(" [");
        probePrintDec(r->ms16);
        thejas32_early_uart_putc(':');
        thejas32_early_uart_putc((r->mcause & 0x80000000UL) ? 'I' : 'E');
        probePrintHex8((uint8_t)(r->mcause & 0xFFU));
        thejas32_early_uart_putc('@');
        thejas32_early_uart_print_hex(r->mepc);
        thejas32_early_uart_putc(':');
        thejas32_early_uart_print_hex(r->mstatusIn);
        thejas32_early_uart_puts("->");
        thejas32_early_uart_print_hex(r->mstatusOut);
        thejas32_early_uart_putc(']');
    }

    // [HARDWARE-DEBUG-PROBE: DBG-06] Dump memory canary, Timer/PWM registers, freeze frame, breadcrumbs, atomics, badMpie ring
    thejas32_early_uart_puts("\r\n  MEM  : st0=0x"); thejas32_early_uart_print_hex(_stext[0]);
    thejas32_early_uart_puts("(exp=0x"); thejas32_early_uart_print_hex(gProbe.stextWord0);
    thejas32_early_uart_puts(") stk=0x"); thejas32_early_uart_print_hex(_sstack[0]);
    thejas32_early_uart_putc('/'); thejas32_early_uart_print_hex(_sstack[1]);
    thejas32_early_uart_puts(" mtv=0x"); thejas32_early_uart_print_hex(probeReadMtvec());
    thejas32_early_uart_puts(" minSp=0x"); thejas32_early_uart_print_hex(gProbe.minSpSeen);

    thejas32_early_uart_puts("\r\n  TMR  : T0(c=0x"); thejas32_early_uart_print_hex(THEJAS32_TIMER(0).Control);
    thejas32_early_uart_puts(",v=0x"); thejas32_early_uart_print_hex(THEJAS32_TIMER(0).CurrentValue);
    thejas32_early_uart_puts(") T1(c=0x"); thejas32_early_uart_print_hex(THEJAS32_TIMER(1).Control);
    thejas32_early_uart_puts(",l="); probePrintDec(THEJAS32_TIMER(1).LoadCount);
    thejas32_early_uart_puts(",v="); probePrintDec(THEJAS32_TIMER(1).CurrentValue);
    thejas32_early_uart_puts(",s=0x"); probePrintHex8((uint8_t)THEJAS32_TIMER(1).IntrStatus);
    thejas32_early_uart_puts(") T2(tk="); probePrintDec(gProbe.t2Ticks);
    thejas32_early_uart_puts(",v="); probePrintDec(THEJAS32_TIMER(2).CurrentValue);
    thejas32_early_uart_puts(") TRW=0x"); probePrintHex8((uint8_t)*(volatile uint32_t *)THEJAS32_TIMER_RAW_INTR);

    thejas32_early_uart_puts("\r\n  PWM  : st="); probePrintDec(gProbe.pwmStartCnt);
    thejas32_early_uart_puts(" isr="); probePrintDec(gProbe.pwmIsrCnt);
    thejas32_early_uart_puts(" grp="); probePrintDec(gProbe.pwmGroupCnt);
    thejas32_early_uart_puts(" stp="); probePrintDec(gProbe.pwmStopCnt);
    thejas32_early_uart_puts(" idx="); probePrintDec(gProbe.pwmCurIdx);
    thejas32_early_uart_puts(" fC="); probePrintDec(gProbe.pwmLastFirstCyc);
    thejas32_early_uart_puts(" dC="); probePrintDec(gProbe.pwmLastDeltaCyc);
    thejas32_early_uart_puts(" minD="); probePrintDec(gProbe.pwmMinDeltaCyc);
    thejas32_early_uart_puts(" fUs="); probePrintDec(gProbe.pwmLastFrameUs);

    if (gProbe.freezeDumped) {
        thejas32_early_uart_puts("\r\n  FRZ  : epc=0x"); thejas32_early_uart_print_hex(gProbe.frzMepc);
        thejas32_early_uart_puts(" ra=0x"); thejas32_early_uart_print_hex(gProbe.frzRa);
        thejas32_early_uart_puts(" sp=0x"); thejas32_early_uart_print_hex(gProbe.frzSp);
        thejas32_early_uart_puts(" s0=0x"); thejas32_early_uart_print_hex(gProbe.frzRegs[0]);
        thejas32_early_uart_puts(" s1=0x"); thejas32_early_uart_print_hex(gProbe.frzRegs[1]);
        thejas32_early_uart_puts(" a0=0x"); thejas32_early_uart_print_hex(gProbe.frzRegs[2]);
        thejas32_early_uart_puts(" a1=0x"); thejas32_early_uart_print_hex(gProbe.frzRegs[3]);
        thejas32_early_uart_puts(" a2=0x"); thejas32_early_uart_print_hex(gProbe.frzRegs[4]);
        thejas32_early_uart_puts(" a3=0x"); thejas32_early_uart_print_hex(gProbe.frzRegs[5]);
        thejas32_early_uart_puts(" stallCyc="); probePrintDec((uint32_t)(probeReadMcycle() - gProbe.lastMainCyc));
    }

    thejas32_early_uart_puts("\r\n  BC_H :");
    uint32_t totalBc = gProbe.bcHead;
    uint32_t showBc = (totalBc < PROBE_BC_RING_LEN) ? totalBc : PROBE_BC_RING_LEN;
    for (uint32_t i = totalBc - showBc; i < totalBc; i++) {
        const probeBcRec_t *b = &gProbe.bcRing[i % PROBE_BC_RING_LEN];
        thejas32_early_uart_puts(" [");
        thejas32_early_uart_putc((b->site >= 32U && b->site < 127U) ? (char)b->site : '?');
        thejas32_early_uart_putc(':');
        thejas32_early_uart_print_hex(b->arg);
        thejas32_early_uart_putc('@');
        thejas32_early_uart_print_hex(b->cyc);
        thejas32_early_uart_putc(']');
    }

    thejas32_early_uart_puts("\r\n  AT_H :");
    uint32_t totalAt = gProbe.atomHead;
    uint32_t showAt = (totalAt < PROBE_ATOM_RING_LEN) ? totalAt : PROBE_ATOM_RING_LEN;
    for (uint32_t i = totalAt - showAt; i < totalAt; i++) {
        const probeAtomRec_t *a = &gProbe.atomRing[i % PROBE_ATOM_RING_LEN];
        thejas32_early_uart_puts(" [");
        thejas32_early_uart_putc(a->enter ? 'E' : 'X');
        thejas32_early_uart_putc('@');
        thejas32_early_uart_print_hex(a->sitePc);
        thejas32_early_uart_putc(':');
        thejas32_early_uart_print_hex(a->mstat);
        thejas32_early_uart_putc(']');
    }

    if (gProbe.badMpieTrapCnt > 0U) {
        thejas32_early_uart_puts("\r\n  BAD_H:");
        uint32_t totalBd = gProbe.badMpieTrapCnt;
        uint32_t showBd = (totalBd < PROBE_BAD_RING_LEN) ? totalBd : PROBE_BAD_RING_LEN;
        for (uint32_t i = totalBd - showBd; i < totalBd; i++) {
            const probeBadRec_t *b = &gProbe.badRing[i % PROBE_BAD_RING_LEN];
            thejas32_early_uart_puts(" [#"); probePrintDec(i + 1U);
            thejas32_early_uart_puts(" ms="); probePrintDec(b->ms16);
            thejas32_early_uart_puts(" epc="); thejas32_early_uart_print_hex(b->mepc);
            thejas32_early_uart_puts(" ra="); thejas32_early_uart_print_hex(b->ra);
            thejas32_early_uart_puts(" at="); thejas32_early_uart_print_hex(b->atomPc);
            thejas32_early_uart_putc(']');
        }
    }
    // [/HARDWARE-DEBUG-PROBE: DBG-02 / DBG-06]

    thejas32_early_uart_puts("\r\n[PROBE END]\r\n");

    thejas32_atomic_exit(prevMstatus);
    gProbe.dumpInProgress = false;
}

void ariesProbeRunSiliconLab(void)
{
    uint32_t mvendor = 0U, marchid = 0U, mimpid = 0U, misa = 0U, mtvec = 0U, mstat0 = 0U, mie0 = 0U;
    __asm__ volatile ("csrr %0, mvendorid" : "=r"(mvendor));
    __asm__ volatile ("csrr %0, marchid"   : "=r"(marchid));
    __asm__ volatile ("csrr %0, mimpid"    : "=r"(mimpid));
    __asm__ volatile ("csrr %0, misa"      : "=r"(misa));
    __asm__ volatile ("csrr %0, mtvec"     : "=r"(mtvec));
    mstat0 = probeReadMstatus();
    __asm__ volatile ("csrr %0, mie"       : "=r"(mie0));

    thejas32_early_uart_puts("[SILICON LAB] CPU vid=0x"); thejas32_early_uart_print_hex(mvendor);
    thejas32_early_uart_puts(" aid=0x"); thejas32_early_uart_print_hex(marchid);
    thejas32_early_uart_puts(" imp=0x"); thejas32_early_uart_print_hex(mimpid);
    thejas32_early_uart_puts(" misa=0x"); thejas32_early_uart_print_hex(misa);
    thejas32_early_uart_puts(" mtvec=0x"); thejas32_early_uart_print_hex(mtvec);
    thejas32_early_uart_puts(" m=0x"); thejas32_early_uart_print_hex(mstat0);
    thejas32_early_uart_puts(" mie=0x"); thejas32_early_uart_print_hex(mie0);
    thejas32_early_uart_puts("\r\n");

    gProbeFastArmed = 0U;

    // Restore Timer 1 and run Betaflight runtime under Timer 2 (IRQ 9) 250 ms Deadman Monitor
    THEJAS32_TIMER(1).Control = 0U;
    THEJAS32_TIMER(1).LoadCount = 0U;
    (void)THEJAS32_TIMER(1).EOI;
    thejas32_interrupt_disable(THEJAS32_IRQ_TIMER1);
    thejas32_interrupt_register(THEJAS32_IRQ_TIMER1, NULL);
    THEJAS32_MEMORY_FENCE();
    probeTrapMode = 15U; // Fixed tm=15 epilogue in startup.S
    gProbeInTrap = 0U;
    gProbeLastOkSite = 0U;
    gProbeLastOkCaller = 0U;

    volatile uint8_t *p = (volatile uint8_t *)&gProbe;
    for (uint32_t i = 0U; i < sizeof(gProbe); i++) {
        p[i] = 0U;
    }

    _sstack[0] = PROBE_STACK_CANARY0;
    _sstack[1] = PROBE_STACK_CANARY1;
    gProbe.stextWord0 = _stext[0];
    gProbe.lastMainCyc = probeReadMcycle();

    THEJAS32_TIMER(2).Control = 0U;
    (void)THEJAS32_TIMER(2).EOI;
    THEJAS32_TIMER(2).LoadCount = 25000000U; // 250 ms @ 100 MHz
    thejas32_interrupt_register(THEJAS32_IRQ_TIMER2, ariesProbeTimer2Isr);
    thejas32_interrupt_enable(THEJAS32_IRQ_TIMER2);
    THEJAS32_MEMORY_FENCE();
    THEJAS32_TIMER(2).Control = 0x03U;
    THEJAS32_MEMORY_FENCE();

    // targetPreInit() already armed global mstatus.MIE=1 once at cold boot; avoid redundant csrs mstatus, 8
    gProbe.mieArmed = true;
    gProbeFastArmed = 1U;
    thejas32_early_uart_puts("[SILICON LAB] Done. Runtime tm=15 T2-Deadman=1.5s mstatus=0x");
    thejas32_early_uart_print_hex(probeReadMstatus());
    thejas32_early_uart_puts("\r\n");
}
// [/HARDWARE-DEBUG-PROBE: DBG-05]

#endif // ARIES_PROBE_DEBUG && !UNIT_TEST
