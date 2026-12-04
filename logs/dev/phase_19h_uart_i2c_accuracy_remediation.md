# Phase 19H: Audit 3 Remediation — TX / RX (UART) & SCL / SDA (I2C) Accuracy Hardening

## 1. Header & Traceability

- **Phase / Track:** Phase 19H — Audit 3 TX/RX (UART) & SCL/SDA (I2C) Accuracy Remediation
- **Date / Timestamp:** 2026-12-04T19:36:29+05:30
- **Git Branch & Base Commit:** `rebuild-after` (base `181a60d08`, preceding Audit 2 commit `181a60d08`)
- **Target Silicon:** C-DAC ARIES v3.0 — VEGA ET1031 (`THEJAS32`, `-march=rv32i_zicsr -mstrict-align` soft-float @ 100 MHz, in-SRAM execution `0x00202000..0x0023E7FF`)
- **Source Audit & Companion Specs:**
  - Read-Only Audit Report: [`knowledgebase/code_audit/18_TX_RX_I2C_ACCURACY_AUDIT.md`](../../knowledgebase/code_audit/18_TX_RX_I2C_ACCURACY_AUDIT.md)
  - Companion Audit Log: [`logs/dev/audit_tx_rx_scl_sda_accuracy.md`](audit_tx_rx_scl_sda_accuracy.md)
  - Prior Remediation Logs: [`logs/dev/phase_19f_audit1_memory_atomics_remediation.md`](phase_19f_audit1_memory_atomics_remediation.md), [`logs/dev/phase_19g_audit2_debug_cleanup_remediation.md`](phase_19g_audit2_debug_cleanup_remediation.md)
  - Errata Register: [`knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md) (`Erratum 21`, `Gap 4`)
  - Index & Graph: [`knowledgebase/INDEX.md`](../../knowledgebase/INDEX.md), [`knowledgebase/PORTING_KNOWLEDGE_GRAPH.md`](../../knowledgebase/PORTING_KNOWLEDGE_GRAPH.md)

---

## 2. High-Level Executive Overview

Audit 3 ([`18_TX_RX_I2C_ACCURACY_AUDIT.md`](../../knowledgebase/code_audit/18_TX_RX_I2C_ACCURACY_AUDIT.md)) audited all serial UART TX/RX and I2C SCL/SDA interfaces on `rebuild-after` (`181a60d08`) against the VEGA SDK/BSP (`platform.h`, `i2c.h`, `adc.h`, `Wire8.h`), STM32 LL/HAL drivers, ESP32 RISC-V drivers, and Betaflight core serial/MSP layers, uncovering **3 Critical**, **3 High**, **1 Medium**, and **2 Low** defects.

Following the approved 5-step TDD workflow ([`DEVELOPMENT_GUIDE.md`](../../DEVELOPMENT_GUIDE.md)), Phase 19H remediated all software, pin-mapping, MMIO-definition, open-drain, and build-pruning findings while explicitly keeping `USE_I2C` and `USE_ADC` disabled pending `[PENDING TEAM CONFIRMATION]` on `U9` power gating and external `SCL`/`SDA` pull-ups:

1. **CRITICAL-1 (Bitmask Collision):** Removed the local `#define SERIAL_PARITY_ODD (2 << 2)` (`0x08`) collision against [`serial.h`](../../src/main/drivers/serial.h#L44) `SERIAL_BIDIR` (`0x08`) in [`serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c), preserving clean `SERIAL_PARITY_EVEN` (`0x04`) and `SERIAL_STOPBITS_2` (`0x02`) without corrupting half-duplex links into 8O1 odd parity.
2. **CRITICAL-2 (Dedicated Non-GPIO Pin Tags `PB0..PB5`):** Defined dedicated SoC peripheral pin tags `PB0..PB5` (`gpioid = 1`, `DEFIO_TAG_MAKE(1, 0..5)`) in [`io_def_generated.h`](../../src/platform/ARIES/io_def_generated.h) with `NULL` GPIO records so `UART0` (`PB0/PB1`), `UART1` (`PB2/PB3`), and `UART2` (`PB4/PB5`) in [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h) and `serial_uart_aries.c` satisfy `uartSanitizeMode()` while leaving all 32 physical GPIOs (`PA0..PA31`, including `PA16/17/30/31`) as `OWNER_FREE` (safely parked High-Z by `unusedPinsInit()`).
3. **CRITICAL-3 (TX Full-Frame Fit, Chunked Blocking TX & RVWMO Fence):** Added `THEJAS32_MEMORY_FENCE()` before `txBufferHead` updates in `uartWrite()` and `uartWriteBuf()` ([`serial_uart.c`](../../src/main/drivers/serial_uart.c)), enforced full-frame fit (`serialTxBytesFree(msp->port) < totalFrameLength`) under `USE_UART_POLLED_DRAIN` in [`msp_serial.c`](../../src/main/msp/msp_serial.c), and chunked `serialWriteBufBlocking()` by `serialTxBytesFree()` in [`serial.c`](../../src/main/drivers/serial.c) so multi-kilobyte bursts never hang waiting for free space larger than the ring buffer. *(Hardware silicon verification of the `UART0` `# ` CLI RX freeze remains pending host flash.)*
4. **HIGH-1 (I2C0..2 Register Map & `I2CDEV_COUNT 3`):** Added byte-wide (`_REG8`) `thejas32_i2c_t`, `THEJAS32_I2C0_BASE` (`0x10000800UL`), `THEJAS32_I2C1_BASE` (`0x10000900UL`), and `THEJAS32_I2C2_BASE` (`0x10001000UL`) plus `THEJAS32_I2C(n)` in [`bsp_thejas32.h`](../../src/platform/ARIES/include/platform/bsp_thejas32.h) and bumped `I2CDEV_COUNT` to `3` in [`platform.h`](../../src/platform/ARIES/include/platform/platform.h), while keeping `USE_I2C` and `USE_ADC` disabled.
5. **HIGH-2 (Single-Read `LSR` Noise Tracking & Complete `UART2` Support):** Eliminated the duplicate `UART_LSR` read in `thejas32_uart_poll_rx()` by tracking per-port noise flags (`uartLineNoiseSeen[3]`) inside `uartIrqHandler()`, and wired full `UART2` support (`0x10000300`, `THEJAS32_IRQ_UART2`, `USE_UART2`, `thejas32_uart2_isr`, shared `thejas32_uart_isr_common()`, and `THEJAS32_UART(2).UART_IE = 0U` reset disarm in [`system.c`](../../src/platform/ARIES/system.c)).
6. **HIGH-3 (Glitch-Free Open-Drain `IOLo()` / `IOCFG_OUT_OD`):** Updated [`io_aries.c`](../../src/platform/ARIES/io_aries.c) so `IOConfigGPIO(..., IOCFG_OUT_OD)` and `IOLo()` clear `*reg = 0;` with `THEJAS32_MEMORY_FENCE()` **strictly before** driving `*dir |= (1U << pin_in_bank)`.
7. **MEDIUM & LOW Hardening:** Clamped baud rates `>= 460800U` (`-3.12%` error) down to `420000U`, replaced `/`+`%` in TX/RX hot loops with conditional wrap-around, aligned unit-test mocks (`FCR = 0x00`, `PB0..PB5`, `ariesAdcCache = 0`), and excluded unused `bus_i2c_*.c` and `serial_softserial.c` objects in [`target.mk`](../../src/platform/ARIES/target/ARIESV3/target.mk).

All **32 host unit suites**, **10/10 ELF invariants**, and **10/10 build audits** pass cleanly (`195,108 B` `.bin`, `229,500 B` total SRAM, `18,308 B` headroom below `0x0023E7FF`, `0` RVC).

---

## 3. Unit Test Design Rationales (Living Documentation)

Every test addition and mock alignment was planned first (`TDD Step 1` -> approved by user) and verified against physical failure modes:

| Test Suite | Authored / Updated Test Cases | Condition Under Test & AAA Layout | Real-World Flight & Silicon Failure Consequence Prevented |
| :--- | :--- | :--- | :--- |
| [`aries_uart_hw_unittest.cc`](../../src/test/unit/aries_uart_hw_unittest.cc) | Tests `01`, `02`, `04` (`FCR=0x00`), `06` (`PB0..PB5` vs `PA16/17/30/31`), `10` (`SERIAL_BIDIR` keeps `LCR=0x03`), `18` (`PA16/17/30/31` `OWNER_FREE`), plus new Tests `19` (`>= 460800 -> 420000` & zero `%` in hot loops) and `20` (`UART2` `0x10000300` / `IRQ 2` / `thejas32_uart2_isr` / TX) | **Arrange:** Reset MMIO/IO, configure `PB0..PB5`, inspect source strings for `%` in `uartEnableTxInterrupt`/`uartIngestRxByte`. **Act:** Open UART0/1/2 with normal, `SERIAL_BIDIR`, `420000`, `460800`, and `921600` bauds; fire `thejas32_uart2_isr()`. **Assert:** `LCR == 0x03` under `SERIAL_BIDIR`, `IOGetOwner(PA*) == OWNER_FREE`, `460800` clamps to `420000`, `UART2` RX/TX drains cleanly. | Prevents half-duplex Telemetry/SmartPort links from corrupting into 8O1 parity (`CRITICAL-1`), stops stealing physical Header `J9`/`J10` GPIOs (`CRITICAL-2`), unlocks `UART2` (`HIGH-2`), and eliminates `-3.12%` framing drops + `__umodsi3` stalls at 420k CRSF. |
| [`aries_uart_rx_unittest.cc`](../../src/test/unit/aries_uart_rx_unittest.cc) | `Test_UART1_PollRx_SingleLsrReadNoiseTrackingWithoutDoubleClear` (Test `25`) | **Arrange:** Preload `UART1` noise condition and verify `thejas32_uart_poll_rx()` source excludes `UART_LSR` reads. **Act:** Poll `UART1` via `thejas32_uart_poll_rx()` over clean idle ticks vs active noise. **Assert:** `uartLineNoiseSeen[1]` suppresses/rearms without re-reading `UART_LSR`. | Prevents polled `UART1` error checks from silently clearing sticky `LSR` error flags (`OE`/`PE`/`FE`/`BI`) out from under RX ISR diagnostics (`HIGH-2`). |
| [`aries_uart_tx_drain_unittest.cc`](../../src/test/unit/aries_uart_tx_drain_unittest.cc) | Updated `Test_UART_IrqHandler_OmitsPolledIirReadAndDrainsPendingTxSafely` & `Test_UART_HwIsrAcknowledgesIirOnlyInIsrAndDlabWaitsTemt` + added `B14` (`Test_UARTTX_WriteAndWriteBuf_MemoryFenceBeforeHeadAdvance`) | **Arrange/Assert:** Scan `uartIrqHandler()` up to `thejas32_uart_isr_common()` (ensuring zero polled `IIR` read), confirm `thejas32_uart_isr_common()` acknowledges `UART_IIR_FCR` for UART0/1/2 ISRs, and verify `THEJAS32_MEMORY_FENCE()` precedes `txBufferHead` updates in `uartWrite()`/`uartWriteBuf()`. | Reconciles DRY shared ISR `IIR` ack with Phase 13.4 polled `IIR` ban and prevents RISC-V store reordering where an RX ISR drains uninitialized TX ring slots (`MEDIUM`). |
| [`aries_preflight_uart_msp_unittest.cc`](../../src/test/unit/aries_preflight_uart_msp_unittest.cc) | Updated `openUart0()` (`PB0..PB3`), `Preflight_05`, `Preflight_15`, plus added `Preflight_21` (`serialWriteBufBlocking()` chunking & `mspSerialSendFrame()` `USE_UART_POLLED_DRAIN` full-fit) | **Arrange:** Drain TX buffer partially below `totalFrameLength` and test oversized blocking buffer `> txBufferSize - 1`. **Act:** Call `mspSerialSendFrame()` and `serialWriteBufBlocking()`. **Assert:** `mspSerialSendFrame()` defers frame until full fit; `serialWriteBufBlocking()` chunks cleanly without deadlock. | Prevents truncated/garbled MSP responses (`CRITICAL-3`) and infinite TX stalls when CLI/MSP callers pass buffers larger than `txBufferSize - 1`. |
| [`aries_bus_gpio_trap_edge_unittest.cc`](../../src/test/unit/aries_bus_gpio_trap_edge_unittest.cc) | Updated `Edge06_Baud460800BoundaryVsGreaterThan460800ClampTo420000` | Verify `420000U` stays `420000U` while `460800U` and `460801U` both clamp to `420000U` under `PB0/PB1`. | Enforces strict `+-2.5%` RS-232 divisor tolerance at 100 MHz (`MEDIUM`). |
| [`aries_io_unittest.cc`](../../src/test/unit/aries_io_unittest.cc) | Updated `E7` (`PA16/17/30/31` free) & added `E9` (`Test_GPIO_OpenDrain_LoAndConfigClearDataBeforeDirForI2cUnstick`) | **Arrange:** Pre-drive pin output HIGH. **Act:** Call `IOConfigGPIO(..., IOCFG_OUT_OD)` and `IOLo()`. **Assert:** `*reg = 0` write strictly precedes `*dir |= bit` in MMIO trace & source. | Eliminates push-pull HIGH contention spikes against a slave-held `SDA`/`SCL` LOW during `i2cUnstick()` (`HIGH-3`). |
| [`aries_adc_i2c_battery_unittest.cc`](../../src/test/unit/aries_adc_i2c_battery_unittest.cc) | Added Test `07` (`Test_BspThejas32_I2c012BaseAddressesAndReg8StructMatchVegaBsp`) | Assert `THEJAS32_I2C0/1/2_BASE` (`0x10000800/0x10000900/0x10001000`), `sizeof(thejas32_i2c_t)`, byte-offset registers (`CR..TXCLR`), `I2CDEV_COUNT == 3`, and `#undef USE_I2C` / `#undef USE_ADC`. | Prevents `0x10001000` (`IIC2` / `IIC_ADC`) address collision/32-bit stride bugs while blocking unconfirmed I2C/ADC bus probing (`HIGH-1`). |
| [`aries_target_config_unittest.cc`](../../src/test/unit/aries_target_config_unittest.cc) | Updated `PinMatrix` (`16` entries: `PA` + `PB0..PB5`) & added `F11` (`USE_UART2`, `target.mk` excludes, no `PA32`) | Verify all 16 allocated `PA` + `PB` pins are distinct, `USE_UART2` is defined, `PA32` never appears, and `target.mk` excludes `bus_i2c_*.c` + `serial_softserial.c`. | Catches accidental pin aliasing, `PA32` off-by-one regressions, or reintroduction of excluded soft-I2C/softserial sources (`CRITICAL-2`, `LOW`). |
| [`aries_rx_crsf_unittest.cc`](../../src/test/unit/aries_rx_crsf_unittest.cc), [`aries_atomics_unittest.cc`](../../src/test/unit/aries_atomics_unittest.cc), [`aries_msp_cli_*_unittest.cc`](../../src/test/unit/aries_msp_cli_full_protocol_unittest.cc) | Updated `ariesAdcCache = 0` default (`Category5_Test23` seeds `2048U` locally), `PB2/PB3`, `THEJAS32_UART(2).UART_IE == 0U`, `SERIAL_PORT_USART2` array entry | Synchronized multi-suite integration harnesses with `USE_UART2`, `PB` tags, and fail-safe `0` ADC mock default. | Keeps 32-suite regression checks aligned with silicon truth (`LOW`). |
| [`aries_elf_invariants_unittest.py`](../../src/test/unit/aries_elf_invariants_unittest.py) | Updated `test_06` | Allow GCC `-Os` LTO tail-call delegation from `<thejas32_interrupt_enable>` to `<thejas32_interrupt_update_bit.part.0>` while verifying `0 mstatus` ops and full `H19` compliance in `<thejas32_interrupt_update_bit.part.0>`. | Preserves `-Os` size savings without relaxing `Erratum 15` / `H19` MMIO verification (`0` runtime CSR toggles). |

---

## 4. Code Implementation Rationales

| Target File | Change Summary & Technical Rationale | Silicon Ground Truth / Audit Trace |
| :--- | :--- | :--- |
| [`src/platform/ARIES/io_def_generated.h`](../../src/platform/ARIES/io_def_generated.h) | Added virtual Port B (`gpioid = 1`) non-GPIO tags `PB0..PB5` (`DEFIO_TAG_MAKE(1, 0..5)`) with `DEFIO_REC__PB* NULL` and preserved `DEFIO_PORT_PINS 64`. `IOGetByTag(PBx)` safely returns `NULL` so `ioRecs[32]` (`PA0..PA31`) stays dedicated strictly to physical GPIO pins. | Ground Truth #8, `CRITICAL-2` |
| [`src/platform/ARIES/target/ARIESV3/target.h`](../../src/platform/ARIES/target/ARIESV3/target.h) | Mapped `UART0`=`PB0/PB1`, `UART1`=`PB2/PB3`, and enabled `#define USE_UART2` mapped to `PB4/PB5` (matching board pins `108/107`, `45/50` on `J2_13/J2_15`, and `106/105` on `J5_2/J5_1`). Kept `USE_I2C` and `USE_ADC` undefined pending hardware confirmation. | Ground Truth #8, `CRITICAL-2`, `HIGH-2` |
| [`src/platform/ARIES/serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c) | (1) Removed colliding `#define SERIAL_PARITY_ODD` (`0x08`) (`CRITICAL-1`). (2) Updated `uartHardware[3]` to `PB0..PB5` and added `UART2` (`0x10000300`, `THEJAS32_IRQ_UART2`, `thejas32_uart_isr_common()`, `thejas32_uart2_isr()`). (3) Tracked `uartLineNoiseSeen[3]` inside single `uartIrqHandler()` `LSR` read so `thejas32_uart_poll_rx()` never clears `LSR` twice. (4) Clamped `baudRate >= 460800U` -> `420000U`. (5) Replaced `%` in `uartEnableTxInterrupt()` and `uartIngestRxByte()` with single compare/wrap branches (`0` `__umodsi3` calls on hot path). | Ground Truth #1, #4, #5, #8, `CRITICAL-1/2`, `HIGH-2`, `MEDIUM` |
| [`src/platform/ARIES/system.c`](../../src/platform/ARIES/system.c) | Added `THEJAS32_UART(2).UART_IE = 0U;` inside `thejas32_disarm_peripherals_for_reset()` alongside `UART0`, `UART1`, and `TIMER(0..2)` so warm reboot via soft jump to `_start` never inherits live `UART2` IRQs. | Ground Truth #2, #5, `HIGH-2` |
| [`src/platform/ARIES/include/platform/bsp_thejas32.h`](../../src/platform/ARIES/include/platform/bsp_thejas32.h) & [`platform.h`](../../src/platform/ARIES/include/platform/platform.h) | Added `THEJAS32_I2C0_BASE` (`0x10000800UL`), `THEJAS32_I2C1_BASE` (`0x10000900UL`), `THEJAS32_I2C2_BASE` (`0x10001000UL`), `_REG8`-aligned `thejas32_i2c_t` (`CR..TXCLR`), and `THEJAS32_I2C(n)` macro matching VEGA BSP `Wire8.h` / `i2c.h`; set `I2CDEV_COUNT 3`. | `HIGH-1` |
| [`src/platform/ARIES/io_aries.c`](../../src/platform/ARIES/io_aries.c) | In `IOConfigGPIO(..., IOCFG_OUT_OD)` and `IOLo()`, cleared `*reg = 0; THEJAS32_MEMORY_FENCE();` **before** `*dir |= (1U << pin_in_bank)`, preventing momentary HIGH drive glitches on open-drain pins. | Ground Truth #5, `HIGH-3` |
| [`src/main/drivers/serial_uart.c`](../../src/main/drivers/serial_uart.c), [`serial.c`](../../src/main/drivers/serial.c), [`msp_serial.c`](../../src/main/msp/msp_serial.c) | Added `#ifdef THEJAS32_MEMORY_FENCE THEJAS32_MEMORY_FENCE(); #endif` before `txBufferHead` updates in `uartWrite()`/`uartWriteBuf()`; required full-frame space `serialTxBytesFree(msp->port) < totalFrameLength` under `USE_UART_POLLED_DRAIN` in `mspSerialSendFrame()`; chunked `serialWriteBufBlocking()` by `serialTxBytesFree()`. | `CRITICAL-3`, `MEDIUM` |
| [`src/platform/ARIES/target/ARIESV3/target.mk`](../../src/platform/ARIES/target/ARIESV3/target.mk) | Added `drivers/bus_i2c_busdev.c`, `drivers/bus_i2c_soft.c`, `drivers/bus_i2c_utils.c`, and `drivers/serial_softserial.c` to `MCU_EXCLUDES`. | Ground Truth #2, `LOW` |

---

## 5. Expected vs. Actual Outputs

| Verification Check | Command | Expected Output | Actual Captured Output | Variance / Notes |
| :--- | :--- | :--- | :--- | :--- |
| **All 32 Host Unit Suites** | `make -C src/test -j4 test_aries_* test_scheduler_unittest` | **32/32 PASS** (`0` failed, `0` skipped). | **32/32 SUITES PASSED (`0` failed, `0` disabled, `0` skipped)** across `31` ARIES C++ suites + `scheduler_unittest`. | `100%` clean pass after all test and driver edits. |
| **RISC-V Target Cross-Compile** | `make TARGET=ARIESV3 clean && make TARGET=ARIESV3 -j4` | Clean compile + `<= 242 KB` SRAM + `0` RVC. | **PASS (`0` errors):** `text = 194,540 B`, `data = 568 B`, `bss = 34,392 B`, `dec = 229,500 B` (`0x3807c`), `.bin = 195,108 B`. | `+328 B` text (`UART2` tables/ISR) and `+1,424 B` bss (256 B `UART2` RX + 1024 B TX rings + state), leaving `18,308 B` headroom; SHA-256 `7b9d3f6d01330fe056c964ca0f1c30ce3b228358393696efcf006daf1044d3cc` staged at [`tempfiles/betaflight_ARIESV3.bin`](../../tempfiles/betaflight_ARIESV3.bin). |
| **ELF Invariants Audit (`Python`)** | `python3 src/test/unit/aries_elf_invariants_unittest.py -v` | **10/10 OK** (`0` RVC, `H19` MMIO, stack guard, zero probe symbols). | **Ran 10 tests in 0.561s — OK** (`test_01`..`test_10` all `ok`). | Verified `<thejas32_interrupt_update_bit.part.0>` + `<thejas32_interrupt_enable>` satisfy `H19` with zero CSR `mstatus` toggles. |
| **10-Point Build Verify Audit** | `./src/test/unit/aries/build_verify.sh` | **10/10 PASS**. | **10/10 PASS** (`rebuild-after`, `229,500 / 247,808 B`, headroom `18,308 B`, `0x00202000`, `0` RVC, `0` double float, `0x00202140` 64B-aligned, `PG = 1,092 B`, `_end = 0x0023a080 <= 0x0023E7FF`, `.bin = 195,108 B`). | Net diff vs `181a60d08`: `24 files changed, +766 / -261 lines`. |
| **RVC Opcode & Excluded Objects Audit** | `riscv32-esp-elf-objdump -d obj/main/betaflight_ARIESV3.elf` + `grep` [`betaflight_ARIESV3.elf.args`](../../obj/main/betaflight_ARIESV3.elf.args) | `0` 16-bit RVC opcodes and `0` excluded I2C/softserial objects. | **`RVC_COUNT=0`**; `0` matches for `bus_i2c_*` or `serial_softserial` in `betaflight_ARIESV3.elf.args`. | Both hardware safety and build pruning verified at ELF link inputs. |

---

## 6. 10-Point Silicon Invariant Audit Results

| Audit # | Invariant Check | Verified Result | Status |
| :---: | :--- | :--- | :---: |
| **1** | Active Git Branch | `rebuild-after` (base `181a60d08`) | **PASS** |
| **2** | Target ELF Presence & Integrity | `obj/main/betaflight_ARIESV3.elf` (`339,096 B`) | **PASS** |
| **3** | Total Binary Footprint (`<= 242 KB` = `247,808 B`) | `229,500 B` (Headroom: `18,308 B`) | **PASS** |
| **4** | In-SRAM Execution Origin | `_start = 0x00202000` (No external XIP) | **PASS** |
| **5** | Strictly 0 Compressed Opcodes (RV32IM / no 'C' ext) | `riscv32-esp-elf-objdump -d` 16-bit opcode grep `= 0` | **PASS** |
| **6** | Soft-Float Discipline (0 double-precision helpers) | `0` `__df*` / double float helpers | **PASS** |
| **7** | Trap Vector Alignment (`mtvec` 64-byte aligned) | `0x00202140` (`trap_entry` 64-byte aligned) | **PASS** |
| **8** | Parameter Group Registry Bounds (`<= 8192 B` RAM EEPROM) | `.pg_registry = 1,092 B` (`EEPROM_SIZE = 8192`) | **PASS** |
| **9** | Bootloader Safe SRAM Ceiling (`<= 0x0023E7FF`) | `_end = 0x0023a080` (`18,308 B` below `0x0023E800`) | **PASS** |
| **10** | Staged Binary Ready for Host Upload (`tempfiles/`) | `195,108 B` `.bin` in [`tempfiles/betaflight_ARIESV3.bin`](../../tempfiles/betaflight_ARIESV3.bin) | **PASS** |

---

## 7. Retrospective & 0 to 10 Decision Scoring Rubric

| Decision / Action | Score (0–10) | Technical Rationale |
| :--- | :---: | :--- |
| **1. Virtual `PB0..PB5` Non-GPIO Tags Over Special-Case Bypass** | **9.5/10** | Satisfies Betaflight core `uartSanitizeMode()` pin-existence checks without consuming any `ioRecs[32]` slot on physical `PA0..PA31`, keeping `PA16/17/30/31` genuinely `OWNER_FREE` for `unusedPinsInit()`. |
| **2. Removing `SERIAL_PARITY_ODD` Collision (`0x08`)** | **10/10** | Eliminated a silent bug where `SERIAL_BIDIR` half-duplex frames turned into 8O1 parity frames on 16550 hardware; clean bitmask hygiene against `serial.h`. |
| **3. Keeping `USE_I2C` & `USE_ADC` Disabled Until Confirmation** | **9.5/10** | Added exact byte-wide `THEJAS32_I2C(0..2)` hardware definitions matching VEGA BSP while obeying the Anti-Assumption Directive (`U9` & external pull-ups still `[PENDING TEAM CONFIRMATION]`). |
| **4. Full-Frame Fit (`msp_serial.c`) + Chunked Blocking TX (`serial.c`) + `fence`** | **9.5/10** | Eliminates partial MSP frame drops under polled TX (`CRITICAL-3`), avoids deadlock on `> 1023 B` blocking writes, and enforces store ordering before RX ISRs observe `txBufferHead`. |
| **5. Enabling `UART2` + Shared `thejas32_uart_isr_common()` + Single-Read `LSR`** | **9.5/10** | Closes the gap on physical `J5` (`UART2`), avoids duplicating ISR `IIR` ack code across 3 UART channels, and preserves `UART1`/`UART2` sticky `LSR` error flags cleanly. |
| **6. Glitch-Free Open-Drain `IOLo()` Ordering (`*reg = 0` + `fence` Before `*dir`)** | **9.5/10** | Prevents sub-microsecond push-pull HIGH contention spikes during open-drain switching / future `i2cUnstick()`. |

### Deep-Dive Critique
- **What Went Wrong Previously:** Placeholder GPIO tags (`PA16/17/30/31`) overlapped physical headers `J9`/`J10`, `SERIAL_PARITY_ODD` silently aliased `SERIAL_BIDIR`, `0x10001000` (`IIC_ADC` / `I2C2`) was misattributed or omitted alongside `I2C1` in platform headers, `thejas32_uart_poll_rx()` re-read `LSR` after `uartIrqHandler()`, and `open-drain` `IOLo()` updated direction before clearing data.
- **What Could Have Been Done Better:** Initial GCC `-Os` LTO outlining of `<thejas32_interrupt_update_bit.part.0>` broke `aries_elf_invariants_unittest.py` `test_06`, and two older source-text tests in `aries_uart_tx_drain_unittest.cc`/`aries_preflight_uart_msp_unittest.cc` assumed pre-refactor `thejas32_uart0_isr` inline layout and `PA30/31` defaults; catching LTO tail-call delegation patterns in `test_06` makes ELF audits resilient to future size optimizations.
- **Brilliant Engineering Insights:** Virtual `PB0..PB5` tags (`DEFIO_REC__PB* NULL`) cleanly decouple SoC dedicated peripheral allocation from the 32-pin physical `PA` GPIO matrix in only ~23 lines, and consolidating `UART0/1/2` into `thejas32_uart_isr_common()` kept total `.bin` growth for full 3-UART support down to just `+328 B` code while passing all 32 host suites and 10/10 ELF/build checks.
