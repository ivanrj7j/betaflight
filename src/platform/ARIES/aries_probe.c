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
#define PROBE_STACK_CANARY0 0xCAFEBABEU
#define PROBE_STACK_CANARY1 0xDEADBEEFU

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

// [HARDWARE-DEBUG-PROBE: DBG-05] Boot-time Silicon Lab: full root-cause isolation matrix
static volatile uint32_t gLabIrqCnt = 0U;
static volatile uint32_t gLabSink = 0U;

enum {
    LAB_MODE_MCYCLE_DIV_CHK  = 3U,
    LAB_MODE_MCYCLE_MUL_CHK  = 7U,
    LAB_MODE_MCYCLE_DIV_ATOM = 9U,
    LAB_MODE_MMIO_POLL       = 11U,
    LAB_MODE_DIV_ATOM_FENCE  = 16U,
    LAB_MODE_DIV_ATOM_MEIE   = 17U,
    LAB_MODE_DIV_ATOM_NOAT   = 18U,
    LAB_MODE_DIV_ATOM_INTR   = 19U,
    LAB_MODE_MUL_ATOM_NODIV  = 20U,
    LAB_MODE_NOP_ATOM        = 21U,
};

static inline uint32_t labReadMcycle(void)
{
    uint32_t c = 0U;
    __asm__ volatile ("csrr %0, mcycle" : "=r"(c));
    return c;
}

static void labTimer1Isr(void)
{
    (void)THEJAS32_TIMER(1).EOI;
    gLabIrqCnt++;
}

static void labRunTimer1Case(const char *tag, uint8_t mode, uint8_t trapMode, uint32_t durationMs)
{
    probeTrapMode = trapMode;
    gLabIrqCnt = 0U;

    THEJAS32_TIMER(1).Control = 0U;
    (void)THEJAS32_TIMER(1).EOI;
    THEJAS32_TIMER(1).LoadCount = 4000U; // 40 us (25 kHz @ 100 MHz)
    THEJAS32_MEMORY_FENCE();

    uint32_t drops = 0U;
    uint32_t noEntDrops = 0U;
    uint32_t statPendDrops = 0U;
    uint32_t prevDrops = 0U;
    uint32_t arithErr = 0U;
    uint32_t errKind = 0U;
    uint32_t msJumps = 0U;
    uint32_t firstIter = 0U;
    uint32_t firstMstat = 0U;
    uint32_t firstIrq = 0U;
    uint32_t firstEnt = 0U;
    uint32_t firstTr = 0U;
    uint32_t firstHwMepc = 0U;
    uint32_t firstHwMcause = 0U;
    uint32_t firstHwMtval = 0U;
    uint32_t firstStat = 0U;
    uint32_t firstRaw = 0U;
    uint32_t badA = 0U, badD = 0U, badQ = 0U, badR = 0U, badSq = 0U, errEpc = 0U;
    uint32_t errIter = 0U, errRawQ = 0U, errRawR = 0U, errTrCnt = 0U;
    probeTrapRec_t errTr[4];
    for (uint32_t i = 0U; i < 4U; i++) {
        errTr[i].ms16 = 0U; errTr[i].mcause = 0U; errTr[i].mepc = 0U; errTr[i].mstatusIn = 0U; errTr[i].mstatusOut = 0U;
    }
    uint32_t badMsPrev = 0U, badMsCur = 0U;
    uint32_t d2It = 0U, d2Ent = 0U, d2Stat = 0U, d2Mepc = 0U, diffEpcCnt = 0U, diffCauseCnt = 0U;
    uint32_t iter = 0U;

    const uint32_t ent0 = probeTrapEnterCnt;
    const uint32_t tr0 = gProbe.trapHead;
    const uint32_t badMpie0 = gProbe.badMpieTrapCnt;
    uint32_t lastEntSeen = 0U;

    thejas32_interrupt_register(THEJAS32_IRQ_TIMER1, labTimer1Isr);
    thejas32_interrupt_enable(THEJAS32_IRQ_TIMER1);
    __enable_irq();
    THEJAS32_TIMER(1).Control = 0x03U;
    THEJAS32_MEMORY_FENCE();

    const uint32_t targetCyc = durationMs * 100000U;
    const uint32_t c0 = labReadMcycle();

    while ((uint32_t)(labReadMcycle() - c0) < targetCyc) {
        iter++;
        if (mode == LAB_MODE_MCYCLE_DIV_CHK) {
            uint32_t a = 0x12345670U + (iter & 0xFFU);
            uint32_t d = 97U + (iter & 7U);
            __asm__ volatile ("" : "+r"(a), "+r"(d));
            uint32_t q = a / d;
            uint32_t r = a % d;
            int32_t sa = (int32_t)a;
            int32_t sd = -(int32_t)d;
            int32_t sq = sa / sd;
            uint32_t qBad = ((uint32_t)(q * d) > a) ? 1U : 0U;
            uint32_t rBad = (r >= d || (q * d + r) != a) ? 2U : 0U;
            uint32_t sqBad = ((uint32_t)(sq * sd) != (a - r)) ? 4U : 0U;
            uint32_t kMask = qBad | rBad | sqBad;
            if (kMask != 0U) {
                if (arithErr == 0U) {
                    badA = a; badD = d; badQ = q; badR = r; badSq = (uint32_t)sq;
                }
                arithErr++;
                errKind |= kMask;
            }
            gLabSink ^= q ^ r ^ (uint32_t)sq;
        } else if (mode == LAB_MODE_MCYCLE_MUL_CHK) {
            uint32_t a = 0x12345670U + (iter & 0xFFU);
            uint32_t k = 0x80000001U;
            __asm__ volatile ("" : "+r"(a), "+r"(k));
            uint64_t p = (uint64_t)a * (uint64_t)k;
            uint64_t ref = ((uint64_t)a << 31) + (uint64_t)a;
            if (p != ref) {
                if (arithErr == 0U) {
                    badA = a; badQ = (uint32_t)(p >> 32); badR = (uint32_t)p;
                }
                arithErr++;
                errKind |= 8U;
            }
            gLabSink ^= (uint32_t)(p ^ (p >> 32));
        } else if (mode == LAB_MODE_MCYCLE_DIV_ATOM || mode == LAB_MODE_DIV_ATOM_FENCE ||
                   mode == LAB_MODE_DIV_ATOM_MEIE || mode == LAB_MODE_DIV_ATOM_NOAT ||
                   mode == LAB_MODE_DIV_ATOM_INTR) {
            uint32_t a = 0x12345670U + (iter & 0xFFU);
            uint32_t d = 97U + (iter & 7U);
            __asm__ volatile ("" : "+r"(a), "+r"(d));
            uint32_t prev = 0U;
            if (mode == LAB_MODE_MCYCLE_DIV_ATOM) {
                prev = thejas32_atomic_enter();
                if ((prev & 8U) == 0U) {
                    prevDrops++;
                }
            } else if (mode == LAB_MODE_DIV_ATOM_FENCE) {
                __asm__ volatile ("csrr %0, mstatus" : "=r"(prev) :: "memory");
                if ((prev & 8U) != 0U) {
                    __asm__ volatile ("csrc mstatus, 8\n\tfence\n\tnop\n\tnop\n\tnop\n\tnop" ::: "memory");
                } else {
                    prevDrops++;
                }
            } else if (mode == LAB_MODE_DIV_ATOM_MEIE) {
                const uint32_t meieBit = 0x800U;
                __asm__ volatile ("csrr %0, mie" : "=r"(prev) :: "memory");
                if ((prev & meieBit) != 0U) {
                    __asm__ volatile ("csrc mie, %0\n\tfence\n\tnop\n\tnop\n\tnop\n\tnop" :: "r"(meieBit) : "memory");
                } else {
                    prevDrops++;
                }
            } else if (mode == LAB_MODE_DIV_ATOM_INTR) {
                prev = THEJAS32_INTR_CTRL.INTR_EN;
                if ((prev & (1UL << THEJAS32_IRQ_TIMER1)) == 0U) {
                    prevDrops++;
                }
                THEJAS32_INTR_CTRL.INTR_EN = 0U;
                THEJAS32_MEMORY_FENCE();
                (void)THEJAS32_INTR_CTRL.INTR_EN;
            }
            uint32_t q = a / d;
            uint32_t r = a % d;
            int32_t sa = (int32_t)a;
            int32_t sd = -(int32_t)d;
            int32_t sq = sa / sd;
            if (mode == LAB_MODE_MCYCLE_DIV_ATOM) {
                thejas32_atomic_exit(prev);
            } else if (mode == LAB_MODE_DIV_ATOM_FENCE) {
                if ((prev & 8U) != 0U) {
                    __asm__ volatile ("fence\n\tcsrs mstatus, 8\n\tnop\n\tnop\n\tnop\n\tnop\n\tfence" ::: "memory");
                }
            } else if (mode == LAB_MODE_DIV_ATOM_MEIE) {
                const uint32_t meieBit = 0x800U;
                if ((prev & meieBit) != 0U) {
                    __asm__ volatile ("fence\n\tcsrs mie, %0\n\tfence\n\tnop\n\tnop\n\tnop\n\tnop" :: "r"(meieBit) : "memory");
                }
            } else if (mode == LAB_MODE_DIV_ATOM_INTR) {
                THEJAS32_INTR_CTRL.INTR_EN = prev;
                THEJAS32_MEMORY_FENCE();
            }
            // Prevent GCC VRP from folding away (q * d + r) != a check
            __asm__ volatile ("" : "+r"(q), "+r"(r), "+r"(sq) :: "memory");
            uint32_t chkSum = (uint32_t)(q * d + r);
            uint32_t prod = (uint32_t)(sq * sd);
            uint32_t exp = (uint32_t)(a - r);
            uint32_t kMask = ((chkSum != a) ? 16U : 0U) | ((prod != exp) ? 32U : 0U);
            if (kMask != 0U) {
                if (arithErr == 0U) {
                    errIter = iter; errRawQ = q; errRawR = r;
                    badA = a; badD = d; badQ = prod; badR = exp; badSq = (uint32_t)sq;
                    uint32_t th = gProbe.trapHead;
                    errEpc = (th > 0U) ? gProbe.trapRing[(th - 1U) % PROBE_TRAP_RING_LEN].mepc : 0U;
                    uint32_t show = (th < 4U) ? th : 4U;
                    errTrCnt = show;
                    for (uint32_t i = 0U; i < show; i++) {
                        errTr[i] = gProbe.trapRing[(th - show + i) % PROBE_TRAP_RING_LEN];
                    }
                }
                arithErr++;
                errKind |= kMask;
            }
            gLabSink ^= q ^ (uint32_t)sq;
        } else if (mode == LAB_MODE_MUL_ATOM_NODIV) {
            uint32_t x = 0x123400U + (iter & 0xFFU);
            uint32_t d = 97U + (iter & 7U);
            __asm__ volatile ("" : "+r"(x), "+r"(d));
            uint32_t prev = 0U;
            __asm__ volatile ("csrr %0, mstatus" : "=r"(prev) :: "memory");
            if ((prev & 8U) != 0U) {
                __asm__ volatile ("csrc mstatus, 8\n\tfence\n\tnop\n\tnop\n\tnop\n\tnop" ::: "memory");
            } else {
                prevDrops++;
            }
            int32_t sx = -(int32_t)x;
            int32_t sd = -(int32_t)d;
            __asm__ volatile ("" : "+r"(sx), "+r"(sd) :: "memory");
            if ((prev & 8U) != 0U) {
                __asm__ volatile ("fence\n\tcsrs mstatus, 8\n\tnop\n\tnop\n\tnop\n\tnop\n\tfence" ::: "memory");
            }
            uint32_t prod = (uint32_t)(sx * sd);
            uint32_t k = iter & 7U;
            uint32_t ref = (x << 6) + (x << 5) + x + ((k & 1U) ? x : 0U) + ((k & 2U) ? (x << 1) : 0U) + ((k & 4U) ? (x << 2) : 0U);
            if (prod != ref) {
                if (arithErr == 0U) {
                    errIter = iter; badA = x; badD = d; badQ = prod; badR = ref; badSq = (uint32_t)sx;
                    uint32_t th = gProbe.trapHead;
                    errEpc = (th > 0U) ? gProbe.trapRing[(th - 1U) % PROBE_TRAP_RING_LEN].mepc : 0U;
                }
                arithErr++;
                errKind |= 128U;
            }
            gLabSink ^= prod;
        } else if (mode == LAB_MODE_NOP_ATOM) {
            uint32_t prev = 0U;
            __asm__ volatile ("csrr %0, mstatus" : "=r"(prev) :: "memory");
            if ((prev & 8U) != 0U) {
                __asm__ volatile ("csrc mstatus, 8\n\tfence\n\tnop\n\tnop\n\tnop\n\tnop" ::: "memory");
            } else {
                prevDrops++;
            }
            __asm__ volatile (".rept 16\n\tnop\n\t.endr" ::: "memory");
            if ((prev & 8U) != 0U) {
                __asm__ volatile ("fence\n\tcsrs mstatus, 8\n\tnop\n\tnop\n\tnop\n\tnop\n\tfence" ::: "memory");
            }
        } else if (mode == LAB_MODE_MMIO_POLL) {
            uint32_t t0v = THEJAS32_TIMER(0).CurrentValue;
            uint32_t u0l = THEJAS32_UART(0).UART_LSR;
            uint32_t rwi = THEJAS32_INTR_CTRL.RAW_INTR;
            gLabSink ^= t0v ^ u0l ^ rwi;
        }

        // Snapshot raw CSRs & controller state BEFORE calling __enable_irq()
        uint32_t m = probeReadMstatus();
        if ((m & 8U) == 0U) {
            uint32_t hwMepc   = probeReadMepc();
            uint32_t hwMcause = probeReadMcause();
            uint32_t hwMtval  = probeReadMtval();
            uint32_t intrStat = THEJAS32_INTR_CTRL.INTR_STATUS;
            uint32_t intrRaw  = THEJAS32_INTR_CTRL.RAW_INTR;
            uint32_t curEnt   = probeTrapEnterCnt - ent0;
            uint32_t curTr    = gProbe.trapHead - tr0;

            if (curEnt == lastEntSeen) {
                noEntDrops++;
            }
            if ((intrStat & (1UL << THEJAS32_IRQ_TIMER1)) != 0U) {
                statPendDrops++;
            }
            if (drops == 0U) {
                firstIter = iter;
                firstMstat = m;
                firstIrq = gLabIrqCnt;
                firstEnt = curEnt;
                firstTr = curTr;
                firstHwMepc = hwMepc;
                firstHwMcause = hwMcause;
                firstHwMtval = hwMtval;
                firstStat = intrStat;
                firstRaw = intrRaw;
            } else {
                if (drops == 1U) {
                    d2It = iter;
                    d2Ent = curEnt;
                    d2Stat = intrStat;
                    d2Mepc = hwMepc;
                }
                if (hwMepc != firstHwMepc) {
                    diffEpcCnt++;
                }
                if (hwMcause != firstHwMcause) {
                    diffCauseCnt++;
                }
            }
            lastEntSeen = curEnt;
            drops++;
            __enable_irq();
        } else {
            lastEntSeen = probeTrapEnterCnt - ent0;
        }
    }

    const uint32_t elapCyc = (uint32_t)(labReadMcycle() - c0);
    const uint32_t elapEnt = probeTrapEnterCnt - ent0;
    const uint32_t elapTr = gProbe.trapHead - tr0;

    THEJAS32_TIMER(1).Control = 0U;
    (void)THEJAS32_TIMER(1).EOI;
    thejas32_interrupt_disable(THEJAS32_IRQ_TIMER1);
    THEJAS32_MEMORY_FENCE();
    probeTrapMode = 0U;

    thejas32_early_uart_puts("[SILICON LAB] ");
    thejas32_early_uart_puts(tag);
    thejas32_early_uart_puts(" tm="); probePrintDec(trapMode);
    thejas32_early_uart_puts(" cyc="); probePrintDec(elapCyc);
    thejas32_early_uart_puts(" it="); probePrintDec(iter);
    thejas32_early_uart_puts(" ent="); probePrintDec(elapEnt);
    thejas32_early_uart_puts(" tr="); probePrintDec(elapTr);
    thejas32_early_uart_puts(" irqs="); probePrintDec(gLabIrqCnt);
    thejas32_early_uart_puts(" drops="); probePrintDec(drops);
    if (drops > 0U) {
        thejas32_early_uart_puts("(noE="); probePrintDec(noEntDrops);
        thejas32_early_uart_puts(",pend="); probePrintDec(statPendDrops);
        thejas32_early_uart_putc(')');
    }
    if (mode == LAB_MODE_MCYCLE_DIV_ATOM || mode == LAB_MODE_DIV_ATOM_FENCE ||
        mode == LAB_MODE_DIV_ATOM_MEIE || mode == LAB_MODE_DIV_ATOM_NOAT ||
        mode == LAB_MODE_DIV_ATOM_INTR || mode == LAB_MODE_MUL_ATOM_NODIV ||
        mode == LAB_MODE_NOP_ATOM) {
        thejas32_early_uart_puts(" pre0="); probePrintDec(prevDrops);
        thejas32_early_uart_puts(" badM="); probePrintDec(gProbe.badMpieTrapCnt - badMpie0);
    }
    if (arithErr > 0U) {
        thejas32_early_uart_puts(" err="); probePrintDec(arithErr);
        thejas32_early_uart_puts("(k=0x"); thejas32_early_uart_print_hex(errKind);
        thejas32_early_uart_puts(" a=0x"); thejas32_early_uart_print_hex(badA);
        thejas32_early_uart_puts(" d="); probePrintDec(badD);
        thejas32_early_uart_puts(" q=0x"); thejas32_early_uart_print_hex(badQ);
        thejas32_early_uart_puts(" r=0x"); thejas32_early_uart_print_hex(badR);
        thejas32_early_uart_puts(" sq=0x"); thejas32_early_uart_print_hex(badSq);
        thejas32_early_uart_puts(" epc=0x"); thejas32_early_uart_print_hex(errEpc);
        thejas32_early_uart_putc(')');
    }
    if (msJumps > 0U) {
        thejas32_early_uart_puts(" msJ="); probePrintDec(msJumps);
        thejas32_early_uart_puts("(0x"); thejas32_early_uart_print_hex(badMsPrev);
        thejas32_early_uart_puts("->0x"); thejas32_early_uart_print_hex(badMsCur);
        thejas32_early_uart_putc(')');
    }
    if (drops > 0U) {
        thejas32_early_uart_puts(" it0="); probePrintDec(firstIter);
        thejas32_early_uart_puts(" f(e="); probePrintDec(firstEnt);
        thejas32_early_uart_puts(",t="); probePrintDec(firstTr);
        thejas32_early_uart_puts(",i="); probePrintDec(firstIrq);
        thejas32_early_uart_puts(") m=0x"); thejas32_early_uart_print_hex(firstMstat);
        thejas32_early_uart_puts(" hw(c=0x"); thejas32_early_uart_print_hex(firstHwMcause);
        thejas32_early_uart_puts(",epc=0x"); thejas32_early_uart_print_hex(firstHwMepc);
        thejas32_early_uart_puts(",tv=0x"); thejas32_early_uart_print_hex(firstHwMtval);
        thejas32_early_uart_puts(",st=0x"); thejas32_early_uart_print_hex(firstStat);
        thejas32_early_uart_puts(",rw=0x"); thejas32_early_uart_print_hex(firstRaw);
        thejas32_early_uart_putc(')');
        if (drops > 1U) {
            thejas32_early_uart_puts(" d2(it="); probePrintDec(d2It);
            thejas32_early_uart_puts(",e="); probePrintDec(d2Ent);
            thejas32_early_uart_puts(",epc=0x"); thejas32_early_uart_print_hex(d2Mepc);
            thejas32_early_uart_puts(",st=0x"); thejas32_early_uart_print_hex(d2Stat);
            thejas32_early_uart_puts(",dE="); probePrintDec(diffEpcCnt);
            thejas32_early_uart_puts(",dC="); probePrintDec(diffCauseCnt);
            thejas32_early_uart_putc(')');
        }
    }
    thejas32_early_uart_puts("\r\n");
    if (arithErr > 0U) {
        thejas32_early_uart_puts("[LAB ERR] ");
        thejas32_early_uart_puts(tag);
        thejas32_early_uart_puts(" it="); probePrintDec(errIter);
        thejas32_early_uart_puts(" rawQ=0x"); thejas32_early_uart_print_hex(errRawQ);
        thejas32_early_uart_puts(" rawR="); probePrintDec(errRawR);
        thejas32_early_uart_puts(" tr:");
        for (uint32_t i = 0U; i < errTrCnt; i++) {
            thejas32_early_uart_puts(" [0x"); thejas32_early_uart_print_hex(errTr[i].mepc);
            thejas32_early_uart_putc(':'); thejas32_early_uart_print_hex(errTr[i].mstatusIn);
            thejas32_early_uart_puts("->"); thejas32_early_uart_print_hex(errTr[i].mstatusOut);
            thejas32_early_uart_putc(']');
        }
        thejas32_early_uart_puts("\r\n");
    }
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
    probeTrapEnterCnt = 0U;

    // DBG-05 / DBG-06 Matrix: core controls + full isolation for csrc/csrs mstatus vs csrw mepc vs MMIO INTR_EN
    labRunTimer1Case("B5_DIV_T5   ", LAB_MODE_MCYCLE_DIV_CHK,  5U, 20U);
    labRunTimer1Case("F5_MUL_T5   ", LAB_MODE_MCYCLE_MUL_CHK,  5U, 20U);
    labRunTimer1Case("J5_MMIO_T5  ", LAB_MODE_MMIO_POLL,       5U, 20U);
    labRunTimer1Case("H1_DIV_ATOM ", LAB_MODE_MCYCLE_DIV_ATOM, 1U, 100U);
    labRunTimer1Case("H5_DIV_ATOM ", LAB_MODE_MCYCLE_DIV_ATOM, 5U, 50U);
    labRunTimer1Case("H15_DIV_ATOM", LAB_MODE_MCYCLE_DIV_ATOM, 15U, 50U);
    labRunTimer1Case("H16_FEN_ATOM", LAB_MODE_DIV_ATOM_FENCE,  15U, 50U);
    labRunTimer1Case("H16_TM1_100M", LAB_MODE_DIV_ATOM_FENCE,  1U, 100U);
    labRunTimer1Case("H17_MIE_ATOM", LAB_MODE_DIV_ATOM_MEIE,   15U, 50U);
    labRunTimer1Case("H18_NO_ATOM ", LAB_MODE_DIV_ATOM_NOAT,   15U, 50U);
    labRunTimer1Case("H19_INTR_AT ", LAB_MODE_DIV_ATOM_INTR,   15U, 100U);
    labRunTimer1Case("H19_TM1     ", LAB_MODE_DIV_ATOM_INTR,   1U, 50U);
    labRunTimer1Case("H20_NODIV   ", LAB_MODE_MUL_ATOM_NODIV,  15U, 50U);
    labRunTimer1Case("H21_NOP_AT  ", LAB_MODE_NOP_ATOM,        15U, 50U);

    // Restore Timer 1 and run Betaflight runtime under tm=15 + Timer 2 (IRQ 9) 250 ms Deadman Monitor
    THEJAS32_TIMER(1).Control = 0U;
    THEJAS32_TIMER(1).LoadCount = 0U;
    (void)THEJAS32_TIMER(1).EOI;
    thejas32_interrupt_disable(THEJAS32_IRQ_TIMER1);
    thejas32_interrupt_register(THEJAS32_IRQ_TIMER1, NULL);
    THEJAS32_MEMORY_FENCE();
    probeTrapMode = 15U; // tm=13 + bit 1 (0x02): fence + 4x nop before mret
    probeTrapEnterCnt = 0U;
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

    __enable_irq();
    gProbe.mieArmed = true;
    gProbeFastArmed = 1U;
    thejas32_early_uart_puts("[SILICON LAB] Done. Runtime tm=15 T2-Deadman=1.5s mstatus=0x");
    thejas32_early_uart_print_hex(probeReadMstatus());
    thejas32_early_uart_puts("\r\n");
}
// [/HARDWARE-DEBUG-PROBE: DBG-05]

#endif // ARIES_PROBE_DEBUG && !UNIT_TEST
