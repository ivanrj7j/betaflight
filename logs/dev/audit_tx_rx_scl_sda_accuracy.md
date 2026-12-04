# TX / RX (UART) & SCL / SDA (I2C) Read-Only Accuracy Audit Log (`rebuild-after` / Post-`19G`)

- **Log ID**: `Audit-TX-RX-I2C-2026-12-04` (`Code Audit Node 18`)
- **Date / Timestamp**: `2026-12-04 18:58 IST`
- **Active Branch / Commit**: `rebuild-after` @ `181a60d08` (`audit fixes`, `2026-12-04 18:45:07 +0530`; zero code modified during audit)
- **Target Silicon**: C-DAC ARIES v3.0 — THEJAS32 SoC / VEGA ET1031 (`RV32I` + `Zicsr`, `100 MHz` APB, `242K` bootloader-safe SRAM ceiling `0x00202000..0x0023E7FF`)
- **Related Knowledgebase Nodes**: [`18_TX_RX_I2C_ACCURACY_AUDIT.md`](../../knowledgebase/code_audit/18_TX_RX_I2C_ACCURACY_AUDIT.md), [`CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md) (`Gap 2`, `Gap 4`, `Errata 1, 2, 11, 21`), [`ARIES_V3_DATASHEET_ANALYSIS.md`](../../knowledgebase/ARIES_V3_DATASHEET_ANALYSIS.md), [`07_BUS_SPI_AND_I2C.md`](../../knowledgebase/components/07_BUS_SPI_AND_I2C.md), [`03_SERIAL_UART_AND_MSP.md`](../../knowledgebase/components/03_SERIAL_UART_AND_MSP.md), [`04_GPIO_AND_PIN_IO.md`](../../knowledgebase/components/04_GPIO_AND_PIN_IO.md)
- **Previous Audit / Dev Logs**: [`phase_19g_audit2_debug_cleanup_remediation.md`](phase_19g_audit2_debug_cleanup_remediation.md), [`audit_phase2_debug_cleanup.md`](audit_phase2_debug_cleanup.md), [`audit_phase1_memory_management.md`](audit_phase1_memory_management.md)
- **Audited Artifacts**: [`obj/main/betaflight_ARIESV3.elf`](../../obj/main/betaflight_ARIESV3.elf) (`338,576 B`, `18:42:49`), [`obj/main/betaflight_ARIESV3.bin`](../../obj/main/betaflight_ARIESV3.bin) (`194,788 B`, `18:42:56`), [`obj/main/betaflight_ARIESV3.map`](../../obj/main/betaflight_ARIESV3.map) (`588,589 B`, `18:42:49`), [`obj/main/betaflight_ARIESV3.elf.args`](../../obj/main/betaflight_ARIESV3.elf.args)

---

## 1. High-Level Executive Overview

This 6-stage strictly read-only audit verified every `tx`/`rx` (UART/Serial) and `scl`/`sda` (I2C) code path, peripheral address map, GPIO open-drain primitive, STM32/ESP32 architectural contract, knowledgebase node, unit test suite, and linked firmware artifact on `rebuild-after` (`HEAD = 181a60d08`), cross-referenced directly against C-DAC VEGA SDK ([`lib/vega-sdk/`](../../lib/vega-sdk/)), VEGA Arduino BSP ([`lib/vega-bsp/`](../../lib/vega-bsp/)), [`src/platform/STM32/`](../../src/platform/STM32/), [`src/platform/ESP32/`](../../src/platform/ESP32/), and [`logs/hardware_inspection/`](../../logs/hardware_inspection/).

Across these subsystems, the audit identified **9 concrete defects (`3` Critical, `3` High, `1` Medium, `2` Low)** while preserving all recent `69bfc63f7` (`19F`) / `181a60d08` (`19G`) hardening:
- **Critical:** `SERIAL_PARITY_ODD` (`0x08`) collides with `SERIAL_BIDIR` (`0x08`) in [`serial.h`](../../src/main/drivers/serial.h#L44); dedicated UART/I2C package pins are aliased onto Header `J9`/`J10` GPIOs (`PA16/17/30/31`) plus a non-existent `PA32` typo in [`CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md#L89); and `uartWriteBuf()` silently truncates TX payloads $> 1023\text{ B}$ while the silicon `UART0` CLI RX drop/`# ` freeze (`b236a26f2`) remains open.
- **High:** `0x10001000` is confirmed in VEGA BSP ([`platform.h`](../../lib/vega-bsp/thejas32/include/platform.h#L17,L71) & [`Wire8.cpp`](../../lib/vega-bsp/cores/arduino/Wire8.cpp#L139-L301)) as **`IIC_ADC_ADDR` (`I2C2` byte-wide `_REG8` master for external `U9`)** vs. VEGA SDK `adc.h`'s 32-bit `ADCReg_type` and [`07_BUS_SPI_AND_I2C.md`](../../knowledgebase/components/07_BUS_SPI_AND_I2C.md#L33-L40)'s incorrect `0x10000400`/`0x10001000` SPI/I2C bases; `thejas32_uart_poll_rx()` double-reads `UART1` `UART_LSR` right after `uartIrqHandler()`; `UART2` (`0x10000300`) is unimplemented; and [`io_aries.c`](../../src/platform/ARIES/io_aries.c#L131-L139) open-drain `IOLo()` asserts `*dir` before clearing `*reg = 0`.
- **Medium & Low:** `460,800` baud (`-3.12%` error) bypasses `> 460800U` clamping; `%` software division remains inside TX/RX hot paths; `uartWriteBuf()` writes `txBufferHead` with no RVWMO release fence; early mock unit tests conflict with `FCR = 0x00` and pin assignments; and unused `bus_i2c_*.o`/`serial_softserial.o` objects still compile into `obj/main/ARIESV3/`.

---

## 2. Test Coverage & Verification Gap Rationales

| Audited Gap | Condition / Mechanism Examined | Expected Protection vs. Current Gap | Real-World Flight / Silicon Consequence |
|---|---|---|---|
| **Option Bitmask Collision Mock** | Calling `uartReconfigure()` with `SERIAL_BIDIR` (`1 << 3 = 0x08`) on half-duplex MSP/telemetry. | `aries_uart_hw_unittest.cc:356-375` should include [`serial.h`](../../src/main/drivers/serial.h#L44) `portOptions_e` rather than hardcoding local `options_odd = 0x08`. | Enabling half-duplex switches UART LCR to odd parity (`0x0B`), scrambling every MSP/telemetry byte. |
| **FCR & Divisor Mock Drift** | 16550 TX/RX configuration assertions in [`aries_uart_hw_unittest.cc#L122,L191-L201`](../../src/test/unit/aries_uart_hw_unittest.cc#L122). | Mock tests should match silicon `Erratum 1` (`FCR = 0x00`) and rounded divisor `(Clock + Baud*8)/(Baud*16)`. | Tests pass assertions directly contradicting physical `DW_apb_uart` behavior and real `serial_uart_aries.c`. |
| **Pin Tag vs. Dedicated Pad Model** | [`aries_uart_hw_unittest.cc#L742-L766`](../../src/test/unit/aries_uart_hw_unittest.cc#L742-L766) & [`aries_rx_crsf_unittest.cc#L1316-L1317`](../../src/test/unit/aries_rx_crsf_unittest.cc#L1316-L1317). | Tests must distinguish placeholder `ioTag_t` ownership (`PA16/17`, `PA30/31`) from dedicated TX/RX silicon pins (`108/107`, `45/50`). | Toggling GPIO `PA30`/`PA16` touches Header `J9`/`J10`, masking real electrical fault analysis on `UART0`/`UART1`. |
| **Open-Drain Glitch & I2C Bus Recovery** | [`i2cUnstick()`](../../src/main/drivers/bus_i2c_utils.c#L50-L89) calling `IOHi` then `IOConfigGPIO(..., IOCFG_OUT_OD)` then `IOLo()`. | [`aries_io_unittest.cc`](../../src/test/unit/aries_io_unittest.cc#L505-L515) should assert `*reg == 0` **before** `*dir |= bit` during `IOLo()`. | Setting `*dir` before `*reg = 0` when prior `GPIO_DATA == 1` creates a short HIGH push-pull fight against a slave holding SDA low. |
| **`I2C2` / `0x10001000` Hardware Truth** | [`aries_adc_i2c_battery_unittest.cc#L120-L139`](../../src/test/unit/aries_adc_i2c_battery_unittest.cc#L120-L139) checks SDK `I2CReg(2) == 0x10000A00`. | Should also cite VEGA BSP `IIC_ADC_ADDR = 0x10001000` (`IIC8_REG`, byte-wide `_REG8`) vs. SDK `adc.h`. | Prevents future ADC/I2C drivers from mis-accessing `0x10001000` as 32-bit `ADCReg_type` or `0x10000400`. |

---

## 3. Audit Inspection & Hardware Reconciliation Rationales

1. **VEGA SDK vs. VEGA BSP vs. ARIES Datasheet Cross-Check:**
   - **UART0/1/2:** Confirmed 32-bit `UI` register layout at `0x10000100` / `+0x100` / `+0x200` (`lib/vega-sdk/vega-sdk/bsp/include/uart.h`, `lib/vega-bsp/thejas32/include/platform.h:21,93`), IRQs `0/1/2` (`HardwareSerial.cpp:548,554,560`), `FCR = 0x00`, and dedicated SoC pins `108/107`, `45/50`, `106/105`.
   - **I2C0/1/2:** Confirmed byte-wide `UC` / `_REG8` register offsets `0x00..0x0A` (`CR`, `SR0`, `SR1`, `IER`, `TxFF`, `RxFF`, `CHL`, `CHH`, `CHHL`, `CHHH`, `TXCLR`, max FIFO `16`) at `0x10000800` (`IIC0`), `0x10000900` (`IIC1`), and **`0x10001000` (`IIC_ADC_ADDR` / `IIC8_REG`)** feeding `U9` on pins `32/31` (`lib/vega-bsp/thejas32/include/platform.h:17,71`, `Wire8.cpp`, `Wire8.h`). Reconciled VEGA SDK [`i2c.h`](../../lib/vega-sdk/vega-sdk/bsp/include/i2c.h) Timer 0 collision (`I2CReg(2) = 0x10000A00`), `i2c.c:55` print typo, and `adc.h` conflicting `0x10001000` struct.
2. **ARIES & Upstream Serial Path Walk:**
   - Verified `serialUART()`, `uartPinConfigure()`, `uartReconfigure()`, `uartEnableTxInterrupt()`, `thejas32_uart_poll_rx()`, `uartIrqHandler()`, `uartPlatformPollRx()`, `uartWrite()`, `uartWriteBuf()`, `mspSerialPortOptions()`, `mspSerialSendFrame()`, and `crsfRxInit()`.
   - Isolated `SERIAL_PARITY_ODD` (`0x08`) collision (`serial_uart_aries.c:124,178` vs `serial.h:44`), `uartWriteBuf()` clamping truncation (`serial_uart.c:543-566`), `LSR` double-read at `serial_uart_aries.c:303`, unimplemented `UART2`, unclamped `460,800` baud (`divisor = 14`, `-3.12%`), `%` modulo calls (`L269,L337`), and missing RVWMO release barrier in `uartWriteBuf()`.
3. **STM32 & ESP32 Reference Comparison:**
   - Checked [`serial_uart_ll.c`](../../src/platform/STM32/serial_uart_ll.c), [`serial_uart_stm32f4xx.c`](../../src/platform/STM32/serial_uart_stm32f4xx.c), [`serial_uart_esp32.c`](../../src/platform/ESP32/serial_uart_esp32.c), [`bus_i2c_ll_init.c`](../../src/platform/STM32/bus_i2c_ll_init.c), and [`bus_i2c_esp32.c`](../../src/platform/ESP32/bus_i2c_esp32.c): unlike ESP32's flexible GPIO matrix or STM32's multi-AF table + external inverter / HW TX/RX invert bits, ARIES uses fixed dedicated pins (non-inverted TTL only) where placeholder GPIO tags create pin-ownership distortion, and STM32/ESP32 both configure true open-drain + pull-up AF/pad modes alongside multi-byte I2C state/FIFO recovery (`i2cUnstick`/`i2cRecover`).

---

## 4. Expected vs. Actual Outputs

| Check Command / Artifact Inspected | Expected Result | Actual Observed Output | Verdict / Variance |
|---|---|---|---|
| `git log -n 4` & `stat obj/main/betaflight_ARIESV3.*` | Build artifacts synchronized with `HEAD` (`181a60d08`) | `HEAD = 181a60d08` (`2026-12-04 18:45:07`); `.elf` (`338,576 B`) / `.bin` (`194,788 B`) / `.map` (`588,589 B`) timestamped `18:42:49..56` (after `serial_uart_aries.c` `18:41`) | **INFO**: C code built before docs commit; clean rebuild + `build_verify.sh` advisable before flashing. |
| `serial.h` vs `serial_uart_aries.c` option masks | Disjoint framing & mode bits | Both define bit `3` (`0x08`): `SERIAL_BIDIR` (`serial.h:44`) vs `SERIAL_PARITY_ODD` (`serial_uart_aries.c:124`) | **CRITICAL-1**: Half-duplex `SERIAL_BIDIR` injects odd parity. |
| `ARIES_V3_DATASHEET_ANALYSIS.md` vs `target.h` / `CRITICAL_KNOWLEDGE_GAPS` | Pin macros match datasheet SoC pins or remain explicitly virtual | `PA30/31` (`J9`), `PA16/17` (`J10`), and KB `PA32/PA31` (`PA32` non-existent in `io_def_generated.h`) | **CRITICAL-2**: GPIO pin aliasing & doc error. |
| `vega-bsp/thejas32/include/platform.h` & `Wire8.cpp` vs `bsp_thejas32.h` & `07_BUS_SPI_AND_I2C.md` | Consistent `I2C0/1/2` bases and `U9` ADC register layout | Real HW: `I2C0=0x10000800`, `I2C1=0x10000900`, `IIC_ADC=0x10001000` (`_REG8`); `bsp_thejas32.h` omits `I2C1/2` & labels `0x10001000` `ADC_BASE`; `07_BUS` states `0x10000400`/`0x10001000`/`0x10001300` | **HIGH-1**: Register & KB discrepancies resolved against BSP. |
| `serial_uart_aries.c:301-315` `UART1` `LSR` & baud check (`100 MHz`) | Single-read `LSR`; baud errors within `+-2.5%` | Re-reads `UART_LSR & 0x1DU` at `L303`; allows `460,800` baud (`div 14` = `446,428.57`, `-3.12%` err) | **HIGH-2 & MEDIUM**: `LSR` error-clear race + out-of-spec `460.8k` baud. |
| `io_aries.c:131-139` open-drain `IOLo()` | Clear output data (`*reg = 0`) before driving `DIR = 1` | Executes `*dir |= bit` (`L136`) before `*reg = 0` (`L137`) | **HIGH-3**: Contention spike hazard for open-drain I2C/unstick. |
| `betaflight_ARIESV3.elf.args` & `.map` | Only active drivers compiled | Links `serial_uart_aries.o`/`serial_uart.o`/`thejas32_uart_poll_rx` (`0x00205e58..`), also compiles unused `bus_i2c_busdev.o`, `bus_i2c_utils.o`, `bus_i2c_soft.o`, `pg/bus_i2c.o`, `serial_softserial.o` (GC'd) | **LOW**: Unnecessary build objects + stale mock unit tests (`FCR=0x07`, `PA28/29`). |

---

## 5. 10-Point Silicon Invariant & Accuracy Audit Snapshot (`rebuild-after` @ `181a60d08`)

| # | Audit Dimension | Status | Notes |
| :---: | :--- | :--- | :--- |
| 1 | Active branch & clean state | **PASS** | `rebuild-after` @ `181a60d08`, read-only audit, `.bin = 194,788 B <= 247,808 B`. |
| 2 | `UART0`/`UART1` 16550 base & IRQ mapping | **PASS** | `0x10000100` (IRQ `0`), `0x10000200` (IRQ `1`), `FCR = 0x00`, `ETBEI = 0`, HW-ISR-only `IIR` ack. |
| 3 | `UART2` completeness (`0x10000300`, IRQ `2`) | **FAIL (Unimplemented)** | Defined in `bsp_thejas32.h:61`, unsupported across `serial_uart_aries.c` & `system.c`. |
| 4 | Pin / GPIO accuracy (`tx`/`rx`/`scl`/`sda`) | **FAIL (Critical-2)** | `PA16/17/30/31` alias `J10`/`J9` GPIOs; `PA32` typo in `CRITICAL_KNOWLEDGE_GAPS`; `PA28/29` in `aries_rx_crsf_unittest.cc`. |
| 5 | `portOptions_e` framing accuracy | **FAIL (Critical-1)** | `SERIAL_PARITY_ODD` (`0x08`) collides with `SERIAL_BIDIR` (`0x08`). |
| 6 | TX/RX ring safety, baud clamp & `LSR` discipline | **PARTIAL (Critical-3 / High-2 / Medium)** | TX wrap-overwrite fixed (`69bfc63f7`), but silent TX truncation $> 1023\text{ B}$, open `UART0` CLI freeze, `LSR` double-read at `L303`, unclamped `460.8k` (`-3.12%`), `%` in ISR/TX loop, missing RVWMO TX barrier. |
| 7 | `I2C0`/`I2C1`/`I2C2` base & register accuracy | **FAIL (High-1)** | `0x10001000` is `IIC_ADC_ADDR` (`_REG8`), `0x10000900` missing in `bsp_thejas32.h`; `07_BUS_SPI_AND_I2C.md` cites wrong addresses. |
| 8 | Open-drain GPIO suitability for SCL/SDA | **PARTIAL (High-3)** | `io_aries.c:136-137` drives `*dir` before `*reg = 0`; no internal pull-ups on silicon. |
| 9 | Knowledgebase & unit-test alignment | **PARTIAL (Low)** | Early KB blueprints & `aries_uart_hw_unittest.cc` mock assertions contradict current driver & HW truth. |
| 10 | Artifact freshness & unused object pruning | **PARTIAL (Low)** | `.elf`/`.bin` (`18:42`) predates `181a60d08` commit (`18:45`); unused I2C/softserial `.o` files built cleanly GC'd at link. |

---

## 6. Retrospective & 0 to 10 Decision Scoring Rubric

| Audited Area / Finding | Score (0–10) | Rationale |
| :--- | :---: | :--- |
| **Bitmask & Option Hygiene (`serial_uart_aries.c` vs `serial.h`)** | **2.0 / 10** | Reusing bit 3 (`0x08`) locally via `#ifndef SERIAL_PARITY_ODD` directly collided with upstream `SERIAL_BIDIR` (`1 << 3`), creating a silent 8O1 corruption hazard whenever half-duplex MSP is selected. |
| **Physical Pin vs. Betaflight GPIO Tag Modeling** | **3.0 / 10** | Binding `PA16/17/30/31` satisfied `uartSanitizeMode()`, but treating those header GPIOs as the electrical UART lines across code, comments, KB (`PA32` typo), and tests obscures real silicon pinouts. |
| **I2C Register Reconciliation & KB Documentation** | **4.0 / 10** | Reconciling VEGA BSP (`0x10000800`/`0x10000900`/`0x10001000` `_REG8`) resolved conflicting SDK headers, yet platform headers and `07_BUS_SPI_AND_I2C.md` remained outdated. |
| **TX/RX Flow Control, `LSR` Handling & Open-Drain GPIO** | **4.5 / 10** | `69bfc63f7` eliminated ring-head collision overwrites, while leaving non-blocking truncation, `thejas32_uart_poll_rx()` `LSR` double-read, `460.8k` `-3.12%` baud, `%` division, and open-drain `IOLo()` ordering unresolved. |
| **Triple-Reference Audit Coverage** | **9.5 / 10** | Auditing across VEGA SDK, VEGA BSP (`Wire8`, `HardwareSerial`), STM32/ESP32 contracts, `.map`/`.elf.args`, and unit test source isolated real hardware/enum defects without touching source code. |

### 3-Part Critique
- **What Went Wrong Previously:** Early porting docs guessed APB addresses (`0x10000400`, `0x10001000` SPI0, `0x10000000` GPIO), placeholder UART pin tags (`PA16/17/30/31`) became conflated with Header `J9`/`J10` GPIOs, and local extensions/mocks (`SERIAL_PARITY_ODD = 0x08`, `FCR = 0x07`) diverged from shared Betaflight headers (`serial.h`) and physical THEJAS32 registers.
- **What Could Have Been Done Better:** Cross-checking both `lib/vega-sdk/` and `lib/vega-bsp/` during Phase 09–19, checking [`serial.h`](../../src/main/drivers/serial.h) before defining local `portOptions_e` bits, and deprecating/updating mocked assertions once `Erratum 1` (`FCR=0x00`) was discovered would have avoided all schema/doc drift.
- **What Were the Good / Brilliant Parts:** Enforcing `FCR = 0x00`, `ETBEI = 0`, HW-ISR-only `UART_IIR_FCR` acknowledgment, bounded 16-byte polled TX burst drain, `1024 B` TX ring capacity (`69bfc63f7`), and zero debug-probe bloat (`181a60d08`) keeps the core UART path lean (`194,788 B` `.bin`) and immune to prior THRE/CSR trap lockups.
