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
#include "drivers/io.h"
#include "drivers/serial_uart.h"
#include "drivers/serial_uart_impl.h"
#include "drivers/time.h"
#include "platform/bsp_thejas32.h"

#ifndef PROBE_STACK_CANARY0
#define PROBE_STACK_CANARY0 0xA5A5A5A5U
#endif

extern uint32_t _sstack[];
extern uint32_t _estack[];

static thinProbe_t gThinProbe;

static void probePutDec(uint32_t val)
{
    char buf[10];
    uint8_t idx = 0U;
    if (val == 0U) {
        thejas32_early_uart_putc('0');
        return;
    }
    while ((val > 0U) && (idx < sizeof(buf))) {
        buf[idx++] = (char)('0' + (val % 10U));
        val /= 10U;
    }
    while (idx > 0U) {
        thejas32_early_uart_putc(buf[--idx]);
    }
}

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

    _sstack[0] = PROBE_STACK_CANARY0;
    gThinProbe.minSpSeen = (uint32_t)(uintptr_t)_estack;
    const uint32_t nowMs = millis();
    gThinProbe.lastMainMs = nowMs;
    gThinProbe.lastHbMs = nowMs;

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

static inline bool ariesProbeUart0Idle(void)
{
    if ((THEJAS32_UART(0).UART_LSR & 0x60U) != 0x60U) {
        return false;
    }
#if defined(USE_UART) && defined(USE_UART0)
    // Never splice [HBHEX] into an in-flight MSP/CLI reply still queued in the UART0 TX ring.
    const serialPort_t *uart0 = &uartDevice[UARTDEV_0].port.port;
    if ((uart0->txBuffer != NULL) && (uart0->txBufferTail != uart0->txBufferHead)) {
        return false;
    }
#endif
    return true;
}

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

    // Emit compact hex heartbeat every 5 s strictly when UART0 SW ring & HW TX/shift reg are idle
    const bool uartIdle = ariesProbeUart0Idle();
    if (uartIdle && ((uint32_t)(nowMs - gThinProbe.lastHbMs) >= 5000U)) {
        gThinProbe.lastHbMs = nowMs;
        thejas32_early_uart_puts("[HBHEX ");
        probePutDec(nowMs);
        thejas32_early_uart_putc(',');
        probePutDec(gThinProbe.maxLoopUs);
        thejas32_early_uart_putc(',');
        thejas32_early_uart_print_hex(gThinProbe.minSpSeen);
        thejas32_early_uart_putc(',');
        probePutDec(gThinProbe.u1ErrCnt);
        thejas32_early_uart_putc(',');
        probePutDec(gThinProbe.u2ErrCnt);
        thejas32_early_uart_putc(',');
        probePutDec(gThinProbe.i2c0ErrCnt);
        thejas32_early_uart_putc(',');
        probePutDec(gThinProbe.i2c2ErrCnt);
        thejas32_early_uart_putc(',');
        probePutDec(gThinProbe.spi3ErrCnt);
        thejas32_early_uart_puts(memOk ? ",1]\r\n" : ",0]\r\n");
    }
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
