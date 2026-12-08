/*
 * Host unit-test MMIO and RISC-V CSR backing storage for ARIES / THEJAS32 drivers.
 */

#pragma once

#include <stdint.h>
#include "platform/ARIES/include/platform/bsp_thejas32.h"

#ifdef __cplusplus
extern "C" {
#endif

extern uint32_t thejas32_host_mstatus;
extern uint32_t thejas32_host_mie;
extern uint32_t thejas32_host_mcycle_hi;
extern uint32_t thejas32_host_mcycle_lo;
extern uint32_t thejas32_host_panic_count;
extern uint32_t thejas32_host_reset_count;
extern char     thejas32_host_early_uart_log[4096];
extern uint32_t thejas32_host_early_uart_len;
extern void (*thejas32_host_fence_observer)(void);

void thejas32_host_reset_all(void);
void thejas32_host_mcycle_set(uint64_t cycles);
void thejas32_host_mcycle_advance(uint64_t delta);
void thejas32_host_mcycle_read(uint32_t *hi_out, uint32_t *lo_out);
void thejas32_host_set_i2c_hook(thejas32_i2c_mmio_hook_t hook);
void thejas32_host_invoke_i2c_hook(uint8_t busIdx, uint8_t regOffset, uint8_t value, bool isWrite);

#ifdef __cplusplus
}
#endif
