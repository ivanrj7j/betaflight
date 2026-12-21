# Betaflight Porting Knowledge Graph: ARIES v3.0 (THEJAS32 / VEGA ET1031)

This document synthesizes findings across all 25 hardware inspection logs, **14 retrospective logs from the previous porting attempt plus the M10 bench retrospective**, and **17 deep codebase evaluation nodes** into a unified, component-by-component architectural blueprint for porting Betaflight to the **ARIES v3.0** board powered by the **THEJAS32 SoC (VEGA ET1031 RISC-V RV32IM)**.

> **Current Project Status (`2026-12-21`):** **Phases 01–20 COMPLETE** (`rebuild-after`). Optimization branch **`optimization/hardware-decoupling`** completes **hardware decoupling Batches 1–4** (`38` commits, `31` files, **`72/72` C++ host green / `960/960` tests**, `47/47` Python decoupling/build-gate/bench, **bare-board silicon PASS** across all 4 batches, `175,732 B` `.bin` / `0` RVC / `+500 B` vs. baseline; Batch 5 frozen; external sensors/ESCs pending HW) — see [`07_DECOUPLING_CHANGES_AND_ASSUMPTIONS.md`](code_audit/21_ARIES_HARDWARE_DECOUPLING_AUDIT/07_DECOUPLING_CHANGES_AND_ASSUMPTIONS.md). Prior branch `optimization/nidar-v2-2-footprint-and-nav` tracked Phases 01–10 ([`optimization/README.md`](optimization/README.md)).

It directly rectifies the historical planning and practical implementation mistakes documented in:
* [PLANNING_MISTAKES_ANALYSIS.md](PLANNING_MISTAKES_ANALYSIS.md)
* [HISTORICAL_PLANNING_MISTAKES_GRAPH.md](HISTORICAL_PLANNING_MISTAKES_GRAPH.md)
* [HISTORICAL_RETROSPECTIVE_GRAPH.md](HISTORICAL_RETROSPECTIVE_GRAPH.md)
* [Retrospective Logs 01–14 Catalog](retrospective_logs)
* [Codebase Evaluations 01–17 Catalog](codebase_evaluations)
* [Code Audit Catalog](code_audit)
* [Integration Testing Reports Catalog](integration_testing)
* [M10 GNSS Bench Testing](#4a-m10-gnss-bench-testing-temporary-sku12040)
* [Critical Knowledge Gaps & Assumptions Register](CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md)
* [NIDAR 2026-27 Rulebook Ver 2.2 Analysis](NIDAR_26_27_RULEBOOK_VER_2_2_ANALYSIS.md)
* [Optimization & NIDAR Architecture Hub (`knowledgebase/optimization/`)](optimization/README.md)
* [Exhaustive Micro-Planning Document Suite (`PLAN/`)](../PLAN/00_MASTER_PLAN_OVERVIEW.md)

---

## 1. Architectural System Graph

The diagram below maps the hardware execution flow, hardware abstractions, and interaction pathways between the Betaflight core engine, peripheral drivers, and physical THEJAS32 hardware.

```mermaid
graph TD
    subgraph Configurator ["Host PC / Betaflight Configurator"]
        GUI["Betaflight Configurator UI"]
        MSP_LAYER["MSP Protocol Engine (v1 / v2)"]
        GUI <--> MSP_LAYER
    end

    subgraph Physical_Link ["Physical Interface"]
        CP2102N["Silicon Labs CP2102N USB-UART Bridge"]
        MSP_LAYER <== USB Cable ==> CP2102N
    end

    subgraph Hardware_Layer ["ARIES v3.0 (THEJAS32 SoC)"]
        CP2102N <== Pins 107/108 (PA30/PA31) ==> UART0["UART0 (16550 IP @ 0x10000100)"]
        CLINT["64-bit mcycle/mcycleh CSR Counter @ 100 MHz"]
        TIMER0["Hardware Timer 0 (EOI Ack @ 0x10000A0C)"]
        INTR_CTRL["THEJAS32 Interrupt Controller (0x20010000)"]
        GPIO["Flat 32-bit GPIO (Bank 0: 0x10080000, Bank 1: 0x10180000)"]
        PWM_T1["Hardware Timer 1 Non-Blocking Soft PWM (IRQ 8 @ 0x10000A14)"]
        SPI0["Polled SPI0 (Header J1: Bits.CSAAT CS Retention)"]
        SPI3["Offline Winbond SPI Flash (0x10200200 - NO XIP!)"]
        SRAM["Internal SRAM: 0x00202000 - 0x0023FFFF (248 KB Limit)"]
    end

    subgraph Drivers ["Betaflight Driver Layer (src/platform/ARIES/)"]
        UART_DRV["serial_uart_aries.c (RX-only IRQ, Bounded Sync TX Drain)"]
        TIME_DRV["system.c (getCycleCounter64, 100ULL Reciprocal micros leaf)"]
        INTR_DRV["system.c / platform.h (Cold-Boot mstatus/mie + H19 MMIO INTR_EN Atomics)"]
        IO_DRV["io_aries.c (Address-Decoded Bank 0/1)"]
        PWM_DRV["pwm_motor_aries.c (Timer 1 Delta Deadline Queue)"]
        BUS_DRV["bus_spi_aries.c (Bits.CSAAT Burst CS Hold)"]
        CFG_DRV["CONFIG_IN_RAM (8192 B in .bss @ 0x0023B640)"]

        UART0 <--> UART_DRV
        CLINT <--> TIME_DRV
        TIMER0 <--> TIME_DRV
        INTR_CTRL <--> INTR_DRV
        GPIO <--> IO_DRV
        PWM_T1 <--> PWM_DRV
        SPI0 <--> BUS_DRV
    end

    subgraph Core ["Betaflight Core (src/main/)"]
        SCHED["Cooperative Scheduler (scheduler.c @ 1.0 kHz Locked)"]
        MSP_SRV["MSP Serial Parser (msp_serial.c - Heapless)"]
        PG["Parameter Groups (pg.c - In-RAM Registry)"]
        MOTOR["Motor Output Stub / Mixer (motor.c)"]

        UART_DRV <--> MSP_SRV
        TIME_DRV <--> SCHED
        INTR_DRV --> SCHED
        SCHED --> MSP_SRV
        SCHED --> MOTOR
        MOTOR --> PWM_DRV
        PG --> SCHED
    end

    classDef core fill:#1f2937,stroke:#3b82f6,stroke-width:2px,color:#fff;
    classDef drv fill:#111827,stroke:#10b981,stroke-width:2px,color:#fff;
    classDef hw fill:#312e81,stroke:#818cf8,stroke-width:2px,color:#fff;
    classDef host fill:#064e3b,stroke:#34d399,stroke-width:2px,color:#fff;

    class GUI,MSP_LAYER host;
    class CP2102N,UART0,CLINT,TIMER0,INTR_CTRL,GPIO,PWM_T1,SPI0,SPI3,SRAM hw;
    class UART_DRV,TIME_DRV,INTR_DRV,IO_DRV,PWM_DRV,BUS_DRV,CFG_DRV drv;
    class SCHED,MSP_SRV,PG,MOTOR core;
```

---

## 2. Component-by-Component Porting Blueprint

### Module 1: Toolchain, Target Flags & Memory Layout
* **Dedicated Component Node**: [09_BUILD_LINKER_AND_MEMORY.md](components/09_BUILD_LINKER_AND_MEMORY.md)
* **Retrospective Post-Mortem**: [`02_RETROSPECTIVE_HAL_PROGRESS.md`](retrospective_logs/02_RETROSPECTIVE_HAL_PROGRESS.md) (H1, H2, H13) & [`10_RETROSPECTIVE_RENODE_CHANGES.md`](retrospective_logs/10_RETROSPECTIVE_RENODE_CHANGES.md)
* **Target Architecture**: RISC-V RV32IM (Integer + Hardware Multiply & Divide, soft-float, 32 general-purpose registers `x0`–`x31`). **Strictly zero compressed ('C') instructions in silicon!**
* **Toolchain & Multilib Directive**:
  * Toolchain: `riscv32-esp-elf-gcc` v13.2.0.
  * Direct Linker Path: Force `-L$(TOOLCHAIN_DIR)/rv32i_zicsr_zifencei/ilp32` to link pure 32-bit `libc.a`, `libm.a`, and `libgcc.a`. This prevents the Espressif GCC root multilib `.` from injecting 16-bit compressed RVC instructions that crash ET1031 silicon.
  * Compilation Flags:
    ```makefile
    ARCH_FLAGS = -march=rv32im_zicsr -mabi=ilp32 -mcmodel=medany
    DEVICE_FLAGS += -ffast-math -fno-math-errno -fno-builtin-memset -fno-builtin-memcpy
    CFLAGS += -Os -flto -ffunction-sections -fdata-sections -fno-common
    ```
* **Memory Map (In-SRAM Boot Mode — Empirical Silicon Reality)**:
  * Total Internal SRAM: **256 KB** (`0x00200000` to `0x0023FFFF`).
  * Bootloader Scratchpad (Reserved): `0x00200000` to `0x00201FFF` (8 KB used by C-DAC ROM bootloader).
  * Usable Application Memory: `0x00202000` to `0x0023FFFF` (**248 KB maximum application limit**).
  * **Linker Script Configuration (`aries_v3.ld`)**:
    ```ld
    MEMORY
    {
        RAM (wxa!ri) : ORIGIN = 0x00202000, LENGTH = 248K  /* Full 248 KB In-SRAM Execution Budget */
    }
    ```
  * Section Ordering: `KEEP(*(.text.startup*))` anchored first in `.text` before `KEEP(*(SORT_NONE(.init)))`, guaranteeing `_start` is placed at `0x00202000`. Dedicated `.rodata` section.
  * Configuration Registry: Preserves `__pg_registry_*` and `__pg_resetdata_*` with `KEEP()` and 4-byte alignment.
  * Stack Headroom: Dedicated 8 KB stack (`.stack (NOLOAD)`) with 16-byte alignment (`_sstack`, `_estack`).
  * Safety Guardrail: Compile-time assertion `ASSERT(_end <= (ORIGIN(RAM) + LENGTH(RAM)), ...)` prevents silent memory overflow.
  * Stack Alignment: `_estack` (16-byte aligned, 8 KB dedicated depth).
  * Peripheral Register Space: Base `0x10000000` is **peripheral APB/MMIO**, NOT SRAM!
  * External SPI Flash: Offline storage only; **NO Execute-In-Place (XIP)**.
  * Flashing Delivery: Strictly raw binary **`.bin`** (`betaflight_ARIESV3.bin`) streamed via XMODEM `flasher.bat`. (Passing `.hex` flashes ASCII text `:1000...` causing immediate crashes).
* **Verification Status (Phase 03)**:
  * [`logs/dev/phase_03_sram_linker_layout.md`](../logs/dev/phase_03_sram_linker_layout.md): **PASS** (6/6 TDD tests, 10-point audit passed, compile-time assertion verified).
* **Consulted Logs**:
  * [12_STM32_LINKER_AND_SECTIONS.md](../logs/hardware_inspection/12_STM32_LINKER_AND_SECTIONS.md)
  * [13_STM32_BUILD_MAKEFILE.md](../logs/hardware_inspection/13_STM32_BUILD_MAKEFILE.md)
  * [25_ESP32_BUILD_AND_LINKER.md](../logs/hardware_inspection/25_ESP32_BUILD_AND_LINKER.md)
  * [`02_RETROSPECTIVE_HAL_PROGRESS.md`](retrospective_logs/02_RETROSPECTIVE_HAL_PROGRESS.md)
  * [`10_RETROSPECTIVE_RENODE_CHANGES.md`](retrospective_logs/10_RETROSPECTIVE_RENODE_CHANGES.md)

---

### Module 2: System Boot, Startup Assembly & Exception Traps
* **Dedicated Component Node**: [02_STARTUP_BOOT_AND_EXCEPTIONS.md](components/02_STARTUP_BOOT_AND_EXCEPTIONS.md)
* **Retrospective Post-Mortem**: [`01_RETROSPECTIVE_DEBUG_SESSION.md`](retrospective_logs/01_RETROSPECTIVE_DEBUG_SESSION.md), [`02_RETROSPECTIVE_HAL_PROGRESS.md`](retrospective_logs/02_RETROSPECTIVE_HAL_PROGRESS.md), [`13_RETROSPECTIVE_STARTUP_AGENT_SPEC.md`](retrospective_logs/13_RETROSPECTIVE_STARTUP_AGENT_SPEC.md)
* **Startup Assembly (`startup.S`)**:
  * Initializes all 31 GPRs (`x1`–`x31`) to zero to prevent uninitialized register leaks.
  * Sets stack pointer `sp` to `_estack` (within valid internal SRAM).
  * Sets global pointer `gp` to `__global_pointer$`.
  * Bypasses flash-to-RAM copy loop when `LMA == VMA` (`beq t0, t1, copy_done`).
  * Wipes `.bss` segment to `0x00`.
  * Sets `mtvec` to `trap_entry` at `0x002020F0` in direct mode (bits `[1:0] = 00`).
  * Branches into `main()`.
* **Trap Dispatcher (`trap_entry`)**:
  * Saves all 32 integer registers to a 16-byte aligned, 128-byte stack frame (`addi sp, sp, -128`).
  * Evaluates bit 31 of `mcause`:
    * Synchronous Faults (`mcause & 0x80000000 == 0`) $\rightarrow$ dumps diagnostic telemetry (`[TRAP PANIC] mcause=0x... mepc=0x... sp=0x...`) over UART0 and halts.
    * Machine External Interrupts (`cause 11`) $\rightarrow$ queries interrupt controller status at `0x20010010` and executes registered ISR.
* **Global Interrupt Enablement & State-Preserving `H19` MMIO Atomics (Phase 19E Verified)**:
  * Unlike ARM Cortex-M, RISC-V resets with interrupts disabled (`mstatus.MIE = 0`, `mie.MEIE = 0`).
  * **Mandatory Cold-Boot Action:** `__enable_irq()` in `targetPreInit()` checks `(mstatus & 8U) == 0U` and enables `mie.MEIE` (`0x800`) + `mstatus.MIE` (`8`) strictly **once** at cold boot; ET1031 Erratum 15/16 prohibits runtime `csrc/csrs mstatus` toggles.
  * **Critical Sections (`thejas32_atomic_enter/exit`, `PLATFORM_CUSTOM_BASEPRI_NB`, `stub_drivers.c`):** Mask peripheral IRQs atomically via **`H19` MMIO `THEJAS32_INTR_CTRL.INTR_EN = 0U` + `fence` + readback**, backed by `thejas32_intr_lock_state_t` (`lock_depth`, `saved_en`, `mirror_en`, `seq`, `global_disabled`) so nested `EXTI`/`UART1` enable-disable, `handle_trap()`, and `BASEPRI` compose cleanly with **0** runtime CSR mutations (`503/503` host PASS across `31` C++ suites + `6/6` ELF PASS, `197,280 B` `.bin`).
* **Early Boot Telemetry & Panic Telemetry**:
  * Initialize UART0 at 115200 baud immediately in `systemInit()`.
  * Output sequenced boot milestones: `[INIT] 1. EEPROM... [INIT] 2. Config...`.
  * Early UART driver must use a 50,000-cycle bounded timeout and register-based ALU nibble math to prevent CPU freezes and stack `memcpy` bloat.
* **Consulted Logs**:
  * [02_STM32_SYSTEM_INIT.md](../logs/hardware_inspection/02_STM32_SYSTEM_INIT.md)
  * [03_STM32_STARTUP_ASSEMBLY.md](../logs/hardware_inspection/03_STM32_STARTUP_ASSEMBLY.md)
  * [04_STM32_FAULT_HANDLERS.md](../logs/hardware_inspection/04_STM32_FAULT_HANDLERS.md)
  * [`01_RETROSPECTIVE_DEBUG_SESSION.md`](retrospective_logs/01_RETROSPECTIVE_DEBUG_SESSION.md)
  * [`02_RETROSPECTIVE_HAL_PROGRESS.md`](retrospective_logs/02_RETROSPECTIVE_HAL_PROGRESS.md)

---

### Module 3: Timebase & Monotonic Clocks
* **Dedicated Component Node**: [01_SYSTEM_AND_CLOCKS.md](components/01_SYSTEM_AND_CLOCKS.md)
* **Retrospective Post-Mortem**: [`02_RETROSPECTIVE_HAL_PROGRESS.md`](retrospective_logs/02_RETROSPECTIVE_HAL_PROGRESS.md) (H hurdle), [`04_RETROSPECTIVE_TEST_LOGS.md`](retrospective_logs/04_RETROSPECTIVE_TEST_LOGS.md) (BUILD-07)
* **Atomic Monotonic Timebase (Eliminating 42.95s Rollover)**:
  * At 100 MHz, the 32-bit `mcycle` CSR overflows every 42.949 seconds, inducing massive delta-time panics.
  * Solution: Atomic double-read loop combining `mcycleh` and `mcycle`:
    ```c
    static inline uint64_t getCycleCounter64(void) {
        uint32_t hi, lo, hi2;
        do {
            __asm__ __volatile__("csrr %0, mcycleh" : "=r"(hi));
            __asm__ __volatile__("csrr %0, mcycle"  : "=r"(lo));
            __asm__ __volatile__("csrr %0, mcycleh" : "=r"(hi2));
        } while (hi != hi2);
        return (((uint64_t)hi) << 32) | lo;
    }
    ```
* **Verification Status (Phase 05 - Milestone 1 Complete)**:
  * [`logs/dev/phase_05_system_timebase.md`](../logs/dev/phase_05_system_timebase.md): **PASS** (9/9 TDD tests, 10-point audit passed, 3064-byte `betaflight_bootstrap.bin` generated, 0 RVC opcodes).
* **Hardware Timer 0 (Synopsys DW_apb_timers @ 0x10000A00)**:
  * Periodic reload mode; unmasked level-triggered IRQ 7.
  * Explicit reading of `EOI` register (`0x10000A0C`) in `thejas32_timer0_isr()` clears the active hardware latch.
* **Vector-Jump Soft Reset (`systemReset()`)**:
  * Resolves historical `while(1);` freeze. Disables IRQ, restores `_estack`, branches to `_start` (`0x00202000`).
* **External Interrupt CTZ Fast-Path**:
  * Replaces linear 32-bit loop with inline binary-search CTZ (`thejas32_ctz()`), executing in $< 10$ cycles.
* **Hardware Timer 0 EOI Interrupt Acknowledgment**:
  * Hardware Timer 0 (`0x10000A00`) on IRQ 7 (`THEJAS32_IRQ_TIMER0`).
  * Synopsys DW_apb_timers IP requires reading the End-of-Interrupt (`EOI`) register (`0x10000A0C`) upon ISR entry: `(void)THEJAS32_TIMER(0).EOI;` to clear the latch and prevent infinite trap re-entry.
* **Consulted Logs**:
  * [01_STM32_COMMON_SYSTEM.md](../logs/hardware_inspection/01_STM32_COMMON_SYSTEM.md)
  * [17_ESP32_SYSTEM_AND_TIMER.md](../logs/hardware_inspection/17_ESP32_SYSTEM_AND_TIMER.md)
  * [`04_RETROSPECTIVE_TEST_LOGS.md`](retrospective_logs/04_RETROSPECTIVE_TEST_LOGS.md)

---

### Module 4: Serial Communication & MSP Handshake
* **Dedicated Component Node**: [03_SERIAL_UART_AND_MSP.md](components/03_SERIAL_UART_AND_MSP.md)
* **Retrospective Post-Mortem**: [`01_RETROSPECTIVE_DEBUG_SESSION.md`](retrospective_logs/01_RETROSPECTIVE_DEBUG_SESSION.md), [`02_RETROSPECTIVE_HAL_PROGRESS.md`](retrospective_logs/02_RETROSPECTIVE_HAL_PROGRESS.md) (H14–H22)
* **Hardware IP & Clock Divisor**:
  * Synopsys 16550 UART0 at `0x10000100`, hardwired to Silicon Labs CP2102N USB-UART bridge.
  * Divisor @ 100 MHz APB: $\text{Divisor} = \frac{100,000,000}{16 \times 115200} = 54$ (`0x36`). Line control: 8-N-1 (`0x03`).
* **Temporary UART2 M10 bench evidence:** [The 2026-12-12 test log](../logs/dev/gnss_testing_m10_2026_12_12.md) used GPS TX to ARIES J5_1 RX2 and UART2 divisor `27` to decode checksum-valid UBX from the tested Holybro SKU12040. This does not change UART0's 115200 monitor setting or establish production `USE_GPS` integration.
* **Mandatory Dedicated Pin Tags**:
  * Betaflight's serial driver strips `MODE_RX` and `MODE_TX` and drops writes if pin tags are `0` (`NONE`).
  * Placeholder GPIO tags (`UART0_RX_PIN = PA31`, `UART0_TX_PIN = PA30`, `UART1_RX_PIN = PA17`, `UART1_TX_PIN = PA16`) are configured in `target.h` / `serial_uart_aries.c` to satisfy `uartSanitizeMode()`, while physical ET1031 `UART0`/`1`/`2` signals sit on dedicated SoC pins (`108/107`, `45/50`, `106/105`) separate from `GPIO0..31` ([`code_audit/18_TX_RX_I2C_ACCURACY_AUDIT.md`](code_audit/18_TX_RX_I2C_ACCURACY_AUDIT.md)).
* **Synchronous Bounded TX Architecture (Matching C-DAC BSP)**:
  * Reading `IIR` clears the DW_apb_uart 16550 THRE interrupt latch in hardware.
  * Enabling TX interrupts (`UART_IE |= 0x02`) causes race conditions with `IIR` RX checks, triggering massive interrupt storms and scheduler lockups.
  * **Solution:** Permanently disable TX interrupts (`UART_IE = 0x01` RX only or `0x00`), matching official C-DAC BSP `HardwareSerial.cpp`.
  * Synchronously drain pending bytes in `uartEnableTxInterrupt()` with a 50,000-cycle bounded timeout while `LSR & 0x20` is set.
* **Strict Telemetry Wire Hygiene (Zero ASCII Pollution)**:
  * **NEVER emit unpacketized ASCII strings (`[SERIAL ALIVE]`, `[MSP RX]`) onto UART0.**
  * ASCII text corrupts binary MSP frames, causing framing/CRC errors and Configurator 10-second timeouts.
* **Receiver bench reference**:
  * [RadioMaster ER8 2.4 GHz ExpressLRS](datasheets/radiomaster-er8/README.md) is the current bench receiver choice for CRSF on UART1.
  * The [standalone ER8 capture image](../logs/dev/phase_10_er8_uart1_bench.md) receives CRSF on UART1 `J2_15` at nominal 420000 baud. Four physical COM9 captures at 576000 baud yielded 17,009 RC frames and 692 link-statistics frames with zero observed UART losses or CRC errors. The [latest capture](../logs/dev/phase_10_er8_uart1_bench.md#10-timestamped-follow-up-capture) recorded a timestamped throttle, yaw, pitch, and roll sequence.
  * The [receiver-only Betaflight trial](../logs/dev/phase_10_er8_receiver_only_scheduler_handoff.md) returned 1,145 static `MSP_RC` replies. The build skipped `rxFrameCheck()` with no gyro detected. Its UART0 proxy log leaves UART1 ingress unverified for that run.
  * [RadioLink R12DS 2.4 GHz](datasheets/radiolink-r12ds/README.md) is the earlier receiver reference. Its manufacturer manual and product photo document the SBUS/PWM outputs.
* **Verification Status (Phases 09–12 Hardware Verified)**:
  * [`logs/dev/phase_09_uart0_hardware_driver.md`](../logs/dev/phase_09_uart0_hardware_driver.md): **PASS (Hardware Verified)**: 11/11 TDD tests; Divisor 54 (+0.47% error @ 115200 baud); 16-byte FIFOs; permanent TX IRQ suppression (0 THRE storms); bounded burst drain (< 2.0 us); verified on physical silicon (`phase9.1.txt`).
  * [`logs/dev/phase_10_rx_ring_buffer.md`](../logs/dev/phase_10_rx_ring_buffer.md): **PASS (Hardware Verified)**: 18/18 TDD tests; zero-allocation 256-byte circular ring buffer in `.bss` with collision guard ($N-1$ capacity); automatic LSR error unlatching (ORE/PE/FE/BI); multi-byte FIFO burst drain; 100 Hz polled fallback in `taskHandleSerial()`; verified on physical silicon (`phase10.txt`).
  * [`logs/dev/phase_11_bounded_tx_burst_drain.md`](../logs/dev/phase_11_bounded_tx_burst_drain.md): **PASS (Hardware Verified)**: 14/14 TDD tests; synchronous TX drain clamped to 16 bytes (measured 73 cycles / 0.73 us MMIO latency on hardware); permanent THRE interrupt suppression (`IER = 0x01`); 100 Hz background evacuation via `thejas32_uart_poll_tx()`; verified on physical silicon (`phase11.txt`).
  * [`logs/dev/phase_12_msp_handshake.md`](../logs/dev/phase_12_msp_handshake.md): **PASS (Hardware Verified)**: 16/16 TDD tests; minimal 7-step Configurator handshake engine (API 1.45, BTFL, 4.5.0, ARV3/ARIESV3, build info, 12B UID, status cycleTime=1000 us); zero heap allocations; CRC8-DVB polynomial 0xD5 engine check; verified on physical silicon (`phase12.txt`).
  * [`logs/dev/phase_13_cli_entry.md`](../logs/dev/phase_13_cli_entry.md): **PASS (Hardware Verified & Audit Hardened)**: 17/17 TDD tests; cumulative 146/146 tests across 13 suites; immediate Enter (`\r`/`\n`) and `#` serial CLI entry (0 ms guard delay); incoming `$` Configurator frame priority; `Ctrl+C`/`Ctrl+D` instant exit signals; 1-byte register mode (`FCR = 0x00`, official VEGA SDK standard eliminating FIFO errata & scrambled keystrokes); 256-byte line buffer; exit newline drain & 1000ms cooldown resolving exit bounce; dynamic LCR parity/stop-bit framing (SBUS 8E2 & 8N1); unhandled IRQ trap storm protection; soft reset interrupt cleanup; monotonic delay; 10/10 Silicon Audit pass; 20,716 B binary; strictly 0 RVC opcodes; staged to `tempfiles/betaflight_bootstrap.bin`.
* **Verification Status (Phase 19)**:
  * [`logs/dev/phase_19_crsf_rx_battery.md`](../logs/dev/phase_19_crsf_rx_battery.md): **PASS (Hardware Verified)**: `UART1` (`PA16`/`PA17`) @ 420,000 baud (Divisor 15, $-0.79\%$ err), `#undef USE_ADC` + `aries_adc_raw` safe battery fallback (`2048 -> 1815 cV`), `1,335/1,335` runnable host tests PASS across 97 targets (`78` non-ARIES + `19` ARIES), verified on physical silicon (`phase19.1.txt`, `21/21` PASS).
* **Consulted Logs**:
  * [05_STM32_SERIAL_UART_HW.md](../logs/hardware_inspection/05_STM32_SERIAL_UART_HW.md)
  * [06_STM32_SERIAL_UART_DRIVER.md](../logs/hardware_inspection/06_STM32_SERIAL_UART_DRIVER.md)
  * [15_MSP_SERIAL_PARSER.md](../logs/hardware_inspection/15_MSP_SERIAL_PARSER.md)
  * [`01_RETROSPECTIVE_DEBUG_SESSION.md`](retrospective_logs/01_RETROSPECTIVE_DEBUG_SESSION.md)
  * [`02_RETROSPECTIVE_HAL_PROGRESS.md`](retrospective_logs/02_RETROSPECTIVE_HAL_PROGRESS.md)

---

### Module 5: Non-Volatile Configuration Persistence (`CONFIG_IN_RAM`)
* **Optimization Phase 7 save trace & resolution.** Initial capture forensics identified 9 valid proxy ACKs to `MSP_SET_FEATURE_CONFIG` without progression to `MSP2_SET_TEXT`/`MSP_EEPROM_WRITE` and independently caught `[HBHEX]` splicing UART0 MSP frames whenever hardware LSR was idle while software TX bytes remained queued ([forensics log](../logs/dev/opt_phase_07_configurator_save_forensics.md)). Checking `(uart0->txBuffer == NULL || uart0->txBufferTail == uart0->txBufferHead)` alongside `UART_LSR & 0x60` in `ariesProbeUart0Idle()` ([`aries_probe.c`](../src/platform/ARIES/aries_probe.c)) eliminated `[BAD CRC]` (`0` across `45,642` lines in [`phase7.1.log`](../tempfiles/phase7.1.log)) and verified first-attempt `MSP_SET_FEATURE_CONFIG (37)` -> `MSP2_SET_TEXT (12295)` -> `MSP_EEPROM_WRITE (250)` -> `MSP_REBOOT` persistence (`Aircraft name: Hello`) ([Phase 07 dev log](../logs/dev/opt_phase_07_gnss_ppm_pwm_and_probe_fix.md)).
* **Retrospective Post-Mortem**: [`02_RETROSPECTIVE_HAL_PROGRESS.md`](retrospective_logs/02_RETROSPECTIVE_HAL_PROGRESS.md) (H6, H9)
* **The Unmapped Flash Trap**:
  * External SPI flash is connected to SPI3 (`0x10200200`) and has no memory-mapped XIP controller.
  * Accessing `0x201F8000` (`CONFIG_IN_FLASH`) executes a synchronous load fault (`mcause = 5`), permanently hanging the core in `while(1);`.
* **The 4 KB Overflow Trap**:
  * Default compiled Parameter Groups exceed 4,096 bytes. Sizing `EEPROM_SIZE` at 4 KB causes `resetEEPROM()` to corrupt headers and invoke `failureMode(FAILURE_CONFIG_STORE_FAILURE)`.
* **The Solution**:
  * Enable `#define CONFIG_IN_RAM`.
  * Size `#define EEPROM_SIZE 8192` (`8 KiB` in SRAM `.noinit` at `0x00235e10..0x00237e10` directly beneath `.stack`, verified in `betaflight_ARIESV3.elf`; warm-reboot retention verified in `19B`/`19E`).
  * Undefining `USE_MSP_DISPLAYPORT` shrinks `UART_TX_BUFFER_SIZE` to 256 bytes, which wraps `>= 256 B` MSP frames (`MSP_PORT_OUTBUF_SIZE` = 512 B); `UART_TX_BUFFER_SIZE` is now `512` (`511 B` ring capacity, though `518–521 B` max MSP frames can still wrap `uartWriteBuf()` per Audit `A16`).
  * Cold power-off persistence still awaits `MDP_SPI_3`, and Audit `A16` flagged unbounded `write_word()` (`config_streamer.c`) plus `isEEPROMStructureValid()` `+2 B` (`sizeof(storedCrc)` pointer) adjacent to `_sstack` (`0x00237e10`).


---

### Module 6: Interrupts & EXTI Subsystem
* **Dedicated Component Node**: [06_INTERRUPTS_AND_EXTI.md](components/06_INTERRUPTS_AND_EXTI.md)
* **Hardware Architecture**: Platform-Level Interrupt Controller (`PLIC` at base `0x0C000000`).
* **Pin Interrupt Routing**:
  * Pins `GPIO0`–`GPIO31` route external edge triggers to the PLIC.
  * Dispatched via the single-ISR compiler intrinsic pattern proven in [24_ESP32_DMA_AND_EXTI.md](../logs/hardware_inspection/24_ESP32_DMA_AND_EXTI.md):
    ```c
    void GPIO_PLIC_IRQHandler(void) {
        uint32_t status = THEJAS32_GPIO->INT_STATUS;
        while (status) {
            uint32_t pin = __builtin_ctz(status);
            status &= ~(1U << pin);
            THEJAS32_GPIO->INT_CLEAR = (1U << pin);
            if (extiChannelRecs[pin].handler && extiChannelRecs[pin].handler->fn) {
                extiChannelRecs[pin].handler->fn(extiChannelRecs[pin].handler);
            }
        }
    }
    ```
* **Verification Status (Phase 15)**:
  * [`logs/dev/phase_15_exti_controller.md`](../logs/dev/phase_15_exti_controller.md): **PASS (Hardware Verified)**: 15/15 TDD tests pass (1 ms); cumulative 176/176 tests pass across 15 suites; Bank 0 (`THEJAS32_IRQ_GPIO0`, PA0–PA15) and Bank 1 (`THEJAS32_IRQ_GPIO1`, PA16–PA31) registered in interrupt table; $O(1)$ `__builtin_ctz` single-cycle dispatching; active bitmask tracking; dynamic controller IRQ unmasking/masking; 32 channel descriptors in SRAM (256 B); 10/10 Silicon Audit pass; 23,788 B binary; strictly 0 RVC opcodes; verified on physical silicon (`phase15.txt`, 17/17 tests pass, interactive CLI verified, LED0 toggling at 1.0 Hz).
* **Consulted Logs**:
  * [03_STM32_STARTUP_ASSEMBLY.md](../logs/hardware_inspection/03_STM32_STARTUP_ASSEMBLY.md)
  * [04_STM32_FAULT_HANDLERS.md](../logs/hardware_inspection/04_STM32_FAULT_HANDLERS.md)
  * [20_ESP32_INTERRUPT_MODEL.md](../logs/hardware_inspection/20_ESP32_INTERRUPT_MODEL.md)
  * [24_ESP32_DMA_AND_EXTI.md](../logs/hardware_inspection/24_ESP32_DMA_AND_EXTI.md)

---

### Module 7: Motor Output Subsystem (PWM / OneShot)
* **Dedicated Component Node**: [05_TIMER_AND_MOTOR_PWM.md](components/05_TIMER_AND_MOTOR_PWM.md)
* **Hardware Engine**: Dedicated 8-Channel PWM controller (`PWM[0..7]` at base `0x10000600`).
* **Architectural Advantage Over STM32**:
  * STM32 timers suffer from asymmetric APB1/APB2 bus multipliers and severe DMA stream collisions (analyzed in [09_STM32_TIMER_PWM_HW.md](../logs/hardware_inspection/09_STM32_TIMER_PWM_HW.md)).
  * THEJAS32 runs all 8 PWM channels off the same 100 MHz clock, eliminating timer clock doublers and DMA collisions entirely.
* **Pin Assignments on ARIES v3.0 Headers**:
  * Motors 1–3: `PWM[0..2]` on Header `J2` (Pins 86, 85, 82)
  * Motor 4 & Servo: `PWM[3..4]` on Header `J1` (Pins 81, 80)
  * Aux / Beeper: `PWM[5..7]` on Header `J3` (Pins 77, 76, 75)
* **VTable Non-Null Safety**:
  * Must implement `convertExternalToMotor` and `convertMotorToExternal` to prevent NULL-pointer panics when Configurator's Motor sliders are engaged ([22_ESP32_PWM_DSHOT.md](../logs/hardware_inspection/22_ESP32_PWM_DSHOT.md)).
* **Verification Status (Phase 16)**:
  * [`logs/dev/phase_16_pwm_motor.md`](../logs/dev/phase_16_pwm_motor.md): **PASS (Host & Audit Staged)**: 16/16 TDD tests pass (3 ms); cumulative 192/192 tests pass across 16 suites; Timer 1 (`0x10000A14`, IRQ 8) ascending deadline event scheduling (< 3.0 us CPU overhead, > 99.8% idle headroom); Motors 1–4 on `PA1`–`PA4`; preemptive Timer 1 disable eliminating historical race condition; 100-cycle threshold grouping preventing timer reload underflow; hardware EOI clearing; safe non-null `motorVTable_t` passthrough preventing Configurator slider panics; 10/10 Silicon Audit pass; 29,184 B binary; strictly 0 RVC opcodes; staged to `tempfiles/betaflight_bootstrap.bin`.
* **Consulted Logs**:
  * [09_STM32_TIMER_PWM_HW.md](../logs/hardware_inspection/09_STM32_TIMER_PWM_HW.md)
  * [22_ESP32_PWM_DSHOT.md](../logs/hardware_inspection/22_ESP32_PWM_DSHOT.md)

---

### Module 8: Bus Peripherals (SPI & I2C)
* **Dedicated Component Node**: [07_BUS_SPI_AND_I2C.md](components/07_BUS_SPI_AND_I2C.md)
* **SPI Driver Architecture**:
  * THEJAS32 provides Header J1 SPI0 (`0x10000600`, mapped as `SPIDEV_1`), SPI1, SPI2, SPI3.
  * Header J1 pinout: `PA5` (SCK), `PA6` (MISO), `PA7` (MOSI), `PA8` (dedicated software CS for ICM-42688P).
  * **Strict 12.5 MHz SCK Clamping (Ground Truth 7)**: On 100 MHz APB, Divisor 0 ($25.0\,\text{MHz}$) violates the ICM-42688P 24.0 MHz absolute maximum rating. Divisor 1 ($12.5\,\text{MHz}$) is the mandatory hardware ceiling clamp.
  * **Polled Transfer Engine (Zero DMA Complexity)**: Sub-microsecond synchronous transfers ($9.6\,\mu\text{s}$ per 14-byte gyro burst); zero L1 D-Cache invalidation issues; zero DMA memory bounce overhead; saves $> 6\,\text{KB}$ SRAM.
  * **Bounded Timeout Auto-Recovery**: 50,000-cycle bounded polling prevents deadlock if sensor is detached or line glitched; triggers controller reset & error counter increment.
* **Verification Status (Phase 17 & 18)**:
  * [`logs/dev/phase_17_spi_bus.md`](../logs/dev/phase_17_spi_bus.md): **PASS (Hardware Verified)**: 24/24 TDD tests pass (14 ms); cumulative 222/222 tests pass across 17 suites; Header J1 SPI0 (`0x10000600`) initialized on `PA5`–`PA8`; strictly clamped to Divisor 1 (12.5 MHz); bounded 50,000-cycle timeout auto-recovery eliminating CPU deadlocks; deterministic polled transfer engine (< 10 us WCET per 14B gyro burst); Mode 0 & Mode 3 support; software CS control on `PA8`; 10/10 Silicon Audit pass; 32,976 B binary; strictly 0 RVC opcodes; verified on physical silicon (`phase 17.txt`, 19/19 tests pass, interactive CLI verified, LED0 toggling at 1.0 Hz).
  * [`logs/dev/phase_18_icm42688p_imu.md`](../logs/dev/phase_18_icm42688p_imu.md): **PASS (Hardware Verified)**: 22/22 TDD tests pass (3 ms); cumulative 244/244 tests pass across 18 suites; Header J1 SPI0 (`0x10000600`) at 12.5 MHz SCK; `WHO_AM_I` (`0x75 == 0x47`) probing with unattached fallback; 1.0 kHz ODR clamping (`DEFAULT_PID_PROCESS_DENOM 8`); Low-Noise mode (`0x0F`); Anti-Alias Filter (258 Hz cutoff) & low-latency UI filter; PA0 EXTI DRDY interrupt routing; deterministic 14-byte contiguous polled telemetry burst (`0x1D`..`0x2A`, Temp 2B + Accel 6B + Gyro 6B); orientation alignment matrix; 10/10 Silicon Audit pass; 35,608 B binary; strictly 0 RVC opcodes; verified on physical silicon (`phase 18.txt`, 20/20 tests pass, 14-byte telemetry burst in 18 us, unattached fallback graceful, interactive CLI verified, LED0 toggling at 1.0 Hz).
* **I2C Driver**:
  * `I2C0` (`0x10000800`, Pins `33`/`34`), `I2C1` (`0x10000900`, Pins `96`/`95`), and `IIC_ADC` (`0x10001000` byte-wide `_REG8` in VEGA BSP `Wire8.cpp` / Pins `32`/`31` to onboard 4-channel ADC `U9`, conflicting with SDK `adc.h` / `I2CReg(2)` `0x10000A00`).
  * Currently unimplemented in `src/platform/ARIES/` (`USE_I2C` disabled; `bus_i2c_soft.c` blocked by `io_aries.c` open-drain `IOLo()` push-pull contention glitch and no internal GPIO pull-ups per [`code_audit/18_TX_RX_I2C_ACCURACY_AUDIT.md`](code_audit/18_TX_RX_I2C_ACCURACY_AUDIT.md)).
* **Consulted Logs**:
  * [10_STM32_BUS_SPI_HW.md](../logs/hardware_inspection/10_STM32_BUS_SPI_HW.md)
  * [21_ESP32_BUS_SPI_I2C.md](../logs/hardware_inspection/21_ESP32_BUS_SPI_I2C.md)

---

### Module 9: Sensor Sampling & ADC Subsystem
* **Dedicated Component Node**: [08_ANALOG_ADC_SUBSYSTEM.md](components/08_ANALOG_ADC_SUBSYSTEM.md)
* **Physical Hardware Topology**:
  * THEJAS32 SoC has **no internal SAR ADC**.
  * Analog input pins `ADC_CH0`–`ADC_CH3` on Header `J10` connect to an external 4-channel I2C ADC chip (`U9`) on `I2C2`.
* **Software Model**:
  * Both STM32 and ESP32 inspections prove that **DMA is completely unnecessary for ADC**:
    * Battery voltage and current draw update at ~10 Hz (human scale).
    * `TASK_BATTERY` reads cached values from `aries_adc_raw[4]`.
  * For initial MSP handshake, battery monitoring can return static nominal values (e.g. 12.6V), enabling instant Configurator telemetry without waiting for `I2C2` bus bringup.
* **Verification Status (Phase 19)**:
  * [`logs/dev/phase_19_crsf_rx_battery.md`](../logs/dev/phase_19_crsf_rx_battery.md): **PASS (Hardware Verified)**: `UART1` (`PA16`/`PA17`) @ 420,000 baud (Divisor 15, $-0.79\%$ err), `#undef USE_ADC` + `aries_adc_raw` safe battery fallback (`2048 -> 1815 cV`), `1,335/1,335` runnable host tests PASS across 97 targets (`78` non-ARIES + `19` ARIES), verified on physical silicon (`phase19.1.txt`, `21/21` PASS).
* **Consulted Logs**:
  * [11_STM32_ADC_IMPL.md](../logs/hardware_inspection/11_STM32_ADC_IMPL.md)
  * [23_ESP32_ADC.md](../logs/hardware_inspection/23_ESP32_ADC.md)

---

### Module 10: Size Budget & Modular Stripping (<128 KB Target)
* **Dedicated Component Nodes**: [10_SCHEDULER_AND_TASK_ARCHITECTURE.md](components/10_SCHEDULER_AND_TASK_ARCHITECTURE.md) & [11_TARGET_OPTIMIZATION_BUDGET.md](components/11_TARGET_OPTIMIZATION_BUDGET.md)
To ensure the firmware compiles under **128 KB** and executes within the **250 KB SRAM** boundary, the following modules are excluded from the target build:
* **Excluded**:
  1. ST Native USB Middleware (`-DUSE_VCP` omitted $\rightarrow$ saves ~30 KB). Handled by hardware CP2102N.
  2. Accelerometer / Gyro complex calibration math and secondary filters (omitted for initial MSP bringup).
  3. Blackbox SDCard / FATFS filesystem (saves ~22 KB).
  4. MAX7456 / FrSky / MSP OSD Rendering Engine (saves ~28 KB).
  5. GPS / Return-to-Home navigation (saves ~35 KB).
  6. DMA Engine machinery (`#ifndef USE_DMA` with `dma_stub` $\rightarrow$ saves ~6 KB).
* **Included**:
  1. Cooperative Task Scheduler (`src/main/scheduler/scheduler.c`).
  2. Parameter Group Engine (`src/main/pg/pg.c`).
  3. MSP v1/v2 Serial Protocol Handshake Parser (`src/main/msp/msp_serial.c`).
  4. Minimal Motor Mixer & CLI VTable.
  5. THEJAS32 UART0, GPIO, and Timer Drivers.
* **Estimated Binary Size**: **~68 KB to 85 KB**, easily fitting within the 128 KB limit!
* **Consulted Logs**:
  * [13_STM32_BUILD_MAKEFILE.md](../logs/hardware_inspection/13_STM32_BUILD_MAKEFILE.md)
  * [14_MAIN_STARTUP_FLOW.md](../logs/hardware_inspection/14_MAIN_STARTUP_FLOW.md)
  * [15_MSP_SERIAL_PARSER.md](../logs/hardware_inspection/15_MSP_SERIAL_PARSER.md)
  * [16_SCHEDULER_CORE.md](../logs/hardware_inspection/16_SCHEDULER_CORE.md)
  * [25_ESP32_BUILD_AND_LINKER.md](../logs/hardware_inspection/25_ESP32_BUILD_AND_LINKER.md)

---

## 3. Knowledge Base & Log Cross-Reference Graph

```mermaid
graph LR
    subgraph STMLogs ["STM32 Hardware Inspection Logs (01 - 16)"]
        L01["01_System_Clock"]
        L02["02_System_Init"]
        L03["03_Startup_Asm"]
        L04["04_Fault_Handlers"]
        L05["05_UART_HW"]
        L06["06_UART_Driver"]
        L07["07_UART_PinConfig"]
        L08["08_IO_Impl"]
        L09["09_Timer_PWM"]
        L10["10_Bus_SPI"]
        L11["11_ADC_Impl"]
        L12["12_Linker_Sections"]
        L13["13_Build_Makefile"]
        L14["14_Main_Flow"]
        L15["15_MSP_Parser"]
        L16["16_Scheduler"]
    end

    subgraph ESPLogs ["ESP32 Hardware Inspection Logs (17 - 25)"]
        L17["17_ESP32_System_Timer"]
        L18["18_ESP32_UART"]
        L19["19_ESP32_IO"]
        L20["20_ESP32_Interrupt"]
        L21["21_ESP32_SPI_I2C"]
        L22["22_ESP32_PWM_DShot"]
        L23["23_ESP32_ADC"]
        L24["24_ESP32_DMA_EXTI"]
        L25["25_ESP32_Linker_RISCV"]
    end

    subgraph RetroLogs ["Retrospective Audit Logs (01 - 16)"]
        R01["01_Debug_Session (THRE Storm, Wire Pollution)"]
        R02["02_HAL_Progress (Hurdles H1-H22, No-XIP SRAM)"]
        R04["04_Test_Logs (0-RVC Audit, micros Reciprocal)"]
        R05["05_Test_Phases (build_verify Fallacies)"]
        R06["06_SW_Test_Plan (MSP Frame Stress, Arming)"]
        R07["07_Test_Plan (Safety, 5V BEC, 3.3V Limit)"]
        R09["09_Compilation_Guide (zicsr Flags)"]
        R10["10_Renode_Changes (Simulation Trap)"]
        R12["12_Run_Simulation (Fallback Falsification)"]
        R15["15_M10_GNSS_Bench (UART2 Divisor 27, Indoor/Outdoor, LED Assumption)"]
        R16["16_INA219_Battery_Bench (Vin- vs GND Reference, 3.3V Test, Scaling)"]
    end

    subgraph BenchRecords ["Temporary Hardware Bench Records"]
        B_M10["M10 SKU12040 on UART2: 198/211 Valid 3D Outdoors"]
        B_M10_PROFILE["M10 Configurator Bench: UART2 UBX to MSP + Readable Probe; Physical Bench Pass"]
        B_M10_MAG["M10 SKU12040 IST8310: ELF and Physical MAG Pass; GPS RX Dropout Open"]
        B_M10_SIZE["M10 size follow-up: 184464 B BIN, 8 KiB config and stack"]
        B_M10_VBAT["M10 battery bench: U9 ADS1015 divider open; standalone INA219 I2C0 working"]
        B_ER8["ER8 receiver bench: UART1 CRSF; 17,009 RC frames verified on silicon"]
        B_MAV_USB["USB MAVLink: Mission Planner telemetry verified, parameter download unresolved"]
        B_M10_MAV_USB["Combined USB MAVLink and M10: verified build, board capture pending"]
        B_M10_MSP_CLI["Combined USB MSP: Configurator-only and Configurator plus CLI"]
    end

    subgraph EvalNodes ["Ported Codebase Evaluations (01 - 23)"]
        E01["01_Startup_S (Trap x2 Stack & Reset)"]
        E02["02_Linker_Script (0x00202000 248KB Limit)"]
        E03["03_BSP_Header (APB Peripherals & 100MHz)"]
        E04["04_Platform_H (BASEPRI Bug & ATOMIC)"]
        E05["05_System_C (64-bit mcycle & Non-RVC Mem)"]
        E06["06_Serial_UART (Bounded Drain & RX Ring)"]
        E07["07_IO_Driver (Flat 32-bit & I2C Unstick)"]
        E08["08_EXTI_Driver (Bank 0/1 CTZ Dispatch)"]
        E09["09_SPI_Driver (Mode 0/3 & 25MHz Clamp)"]
        E10["10_Flash_Config (No-XIP CONFIG_IN_RAM)"]
        E11["11_PWM_Motor (Deadline Event Scheduler)"]
        E12["12_Stub_Drivers (RV32IM Atomic & ADC Guard)"]
        E13["13_Makefiles (Multilib RVC & MCU_EXCLUDES)"]
        E14["14_Target_Config (1kHz Clamping & 8KB EEPROM)"]
        E15["15_Core_Diffs (CLI Enter & Repository Isolation)"]
        E16["16_IMU_ICM42688P (14B Burst & 1kHz ODR)"]
        E17["17_RX_CRSF_ADC (UART1 420k & ADC==0 Guard)"]
        E18["18_ARIES_Flight_And_Runtime_Audit (Gyro Validity, Rescue, PID Rate and Release Checks)"]
        E19["19_ARIES_Drivers_Telemetry_Storage_Audit (Sensor Validity, IO Ownership, MSP and SPI3 Logs)"]
        E20["20_ARIES_Size_Opportunities (M10 BENCH linked-symbol inventory)"]
        E21["21_CRSF receiver restart (resolved: crsfRxDeinit + disarmed handover)"]
        E22["22_Receiver-only boot (5m12s silicon NO_GYRO PASS: 76557 CRSF / 1659 MSP_RC)"]
        E23["23_INA219_Shared_I2C0_Starvation (host and ELF pass, user-confirmed hardware bench pass)"]
        E24["24_MAVLink_Nav_And_SRAM_Trims (ARIES_NAV=1 MAVLINK_ONLY 224.8 KB, -9.6 KB zero-code trim, 19-24 KB roadmap)"]
        E25["25_Dual_Protocol_Nav_SRAM (Configurator and MAVLink, 18,096 B over with existing hardware)"]
        E26["26_Dual_Protocol_Nav_Scenarios (strict holds-only fits at 241,600 B on full bench)"]
        E27["27_Competition_Footprint_Followup (1,744 B flag saving, 4,688 B catalog pool)"]
        E28["28_ARIES_Linked_Hardware_Drivers (1,568 B ADC consumer delta)"]
        E29["29_ARIES_Object_Removal (185 relinks, 56 unchanged, 480 B recovered)"]
        B_CUTDOWN["Combined navigation cutdown (246,656 B SRAM, 1,152 B free, bench pending)"]
        B_CUTDOWN_NO_LOGS["Cutdown no-logs bench comparison (15,264 B SRAM saved)"]
        B_GROUND_LOG["MAVLink ground logger (232,320 B SRAM, concurrent clients and MP Fast Write verified on bench)"]
        B_CLI_OFF["CLI and Blackbox build verification (43,216 B CLI delta, 12/12 ELF pass)"]
        B_I2C0_TDD["Phase 10 combined INA219, IST8310 and ER8 bench, user-confirmed pass"]
    end

    subgraph PortingPlan ["Target Architecture: ARIES v3.0 (THEJAS32)"]
        M1["Module 1: RV32IM Linker & SRAM Layout (0x00202000)"]
        M2["Module 2: Machine Boot & Trap Vector (__enable_irq)"]
        M3["Module 3: Monotonic mcycle/mcycleh Timebase (No udiv)"]
        M4["Module 4: 16550 Serial (UART0 USB; UART2 Bench RX)"]
        M5["Module 5: CONFIG_IN_RAM (8KB .bss @ 0x0023B640)"]
        M6["Module 6: PLIC & EXTI Single-ISR CTZ Dispatch"]
        M7["Module 7: Soft PWM via Timer 1 Non-Blocking Queue"]
        M8["Module 8: Polled SPI0 (Bits.CSAAT Burst CS Hold)"]
        M9["Module 9: Off-Chip I2C ADC (U9)"]
        M10["Module 10: <128KB Minimal Modular Stripping"]
    end

    subgraph AuditNodes ["Code Audit & Technical Debt Nodes (01 - 20)"]
        A01["01_Active_Rebuild_Audit (11 Findings Resolved)"]
        A02["02_Working_Tree_Review (10 Debts Managed)"]
        A03["03_Whole_Repo_Audit (8 Findings Hardened)"]
        A04["04_Phases_14_to_16_Audit (13 Debts Cataloged)"]
        A05["05_Phases_17_to_18_Audit (4 Findings Remediated)"]
        A06["06_Phase19_Audit_And_Debt (15/15 Remediated, 11 Inline Shortcuts)"]
        A07["07_Post_Phase19_Deep_Audit (13 Open Findings, Composite 4.2/10)"]
        A08["08_Width_Depth_Post_Phase19 (18 Open Findings, Erratum 1 Reconciled, 3.6/10)"]
        A09["09_Phase19B_Erratum11_Purple_LED (LD1 & .noinit Fixed on Silicon)"]
        A10["10_Phase19C_UART_CLI_Freeze (334/334 Host PASS; Silicon Freeze Still Open)"]
        A11["11_ET1031_IRQ_Mstatus_Errata (RV32I Verified; csrc MPIE Guard Staged)"]
        A12["12_RebuildAfter_PostDebug_Audit (14 Open Findings, -2969 Lean Lines, 6.8/10)"]
        A13["13_Timer1_PWM_mret_MPIE_Hurdle (Erratum 14 Resolved by tm=15)"]
        A14["14_Atomic_Csrc_Pipeline_Erratum15 (H16_FEN_ATOM Proven; ~10s Reset Open)"]
        A15["15_ET1031_CSR_GPR_Leak_And_H19_MMIO_Proof (H19 Verified: 18m36s, 36465/36465 MSP, 0 Errors)"]
        A16["16_Phase1_Memory_Audit (9/9 Remediated in Phase 19F)"]
        A17["17_Phase2_Cleanup_Audit (Remediated in Phase 19G: -3,583 Lines)"]
        A18["18_TX_RX_I2C_Accuracy_Audit (3 Crit, 3 High, 1 Med, 2 Low)"]
        A19["19_Audit2_I2C2_Silicon_Debug (D4 Confirmed -> D5 Remediated)"]
        A20["20 ARIES runtime concurrency audit (interrupts, timing, progress, shared state, ordering, GPIO, buses, reset, stack, and receiver)"]
        A21["21 ARIES hardware decoupling audit (five completed peripheral batches)"]
        N22["NIDAR_26_27_Rulebook_Ver2_2 (BOM, Holds/5-WP/RTL, MAVLink/Blackbox Gaps)"]
        OPT["optimization/ (RF-01..07, YF-01..08, GF-01..07, SRAM/BOM/Bus Dossiers)"]
        OP1["Opt_Phase01 (SPI3 0x10200200, build_verify, com_proxy.py, 17m24s Soak)"]
        OP3["Opt_Phase03 (-Os -msave-restore, 16 #undefs, 32-bit millis, 189.5 KB / 6m19s Soak)"]
        OP4["Opt_Phase04 (EEPROM 4096, 1/1/1 Profiles, rc_adjustments off, Quad-X mixTable, 168.3 KB / 4m45s)"]
        OP5["Opt_Phase05 (BENCH|LEAN_MSP|MAVLINK_ONLY, 121.7 KB / 93.7 KB, 8 KB Stack, 5m29s Soak)"]
        OP6["Opt_Phase06 (I2C0/2 _REG8, ADS1015 U9 Live, Provisional BMP388/LIS3MDL, 240s Soak)"]
        OP7["Opt_Phase07 (UBX-NAV-PVT, PPM/PWM/UART Contracts, UART0 TX-Ring Probe Fix, phase7.1.log)"]
        OP8["Opt_Phase08 (Lean MAVLink v2, 0 __df*, 512B TX Queue, Staged Missions, UART0 Temp & .noinit Fix)"]
        OP9["Opt_Phase09 (50 Hz Nav/Holds, onWaypointReached Abort Guard, 205.5 KB Combined Dry-Run)"]
        OP10["Opt_Phase10 (SPI3 Logger, MAVLink LOG_*, Batches 1–4 + I2C2 D5 Fix, 4-Pair Manifest, NOGYRO Gate)"]
        USB_BENCH["Phase 10 bench (Configurator MSP and MAVLink on one USB UART)"]
    end

    L01 & L17 & R04 & E05 --> M3
    L02 & L03 & L04 & L20 & R01 & R02 & E01 & E04 --> M2
    L05 & L06 & L07 & L15 & L18 & R01 & R02 & R06 & E06 & E15 --> M4
    L08 & L19 & E07 --> M5
    L09 & L22 & R02 & E11 --> M7
    L10 & L21 & R02 & E09 & E16 --> M8
    L11 & L23 & E12 & E17 --> M9
    E17 --> M4
    USB_BENCH --> M4
    L12 & L13 & L25 & R02 & R10 & E02 & E13 --> M1
    L14 & L16 & L13 & L25 & R02 & R07 & E10 & E14 --> M10
    R02 & R05 & E10 & E14 --> M5
    L08 & L24 & E08 --> M6
    A01 & A02 & A03 --> M4
    A04 --> M6 & M7
    A05 --> M5 & M7 & M8
    A06 --> M1 & M2 & M4 & M6 & M9 & M10
    A07 --> M1 & M2 & M3 & M4 & M5 & M7 & M8
    A08 --> M1 & M2 & M4 & M5 & M6 & M7 & M8 & M9 & M10
    A09 --> M2 & M4 & M5 & M10
    A10 --> M2 & M4 & M5
    A11 --> M1 & M2 & M4
    A12 --> M1 & M2 & M3 & M4 & M7
    A13 --> M2 & M4 & M7
    A14 --> M1 & M2 & M4 & M7
    A15 --> M1 & M2 & M4 & M7
    A16 --> M1 & M2 & M4 & M5 & M7 & M10
    A17 --> M1 & M2 & M4 & M7 & M10
    A18 --> M4 & M5 & M8 & M9 & M10
    N22 --> M4 & M5 & M7 & M9 & M10
    OPT --> M1 & M3 & M4 & M5 & M6 & M7 & M9 & M10
    OP1 --> M1 & M4 & M5 & M8
    OP3 --> M1 & M3 & M4 & M5 & M10
    OP4 --> M4 & M5 & M7 & M10
    OP5 --> M1 & M3 & M4 & M5 & M10
    OP6 --> M1 & M3 & M6 & M8 & M10
    OP7 --> M1 & M3 & M4 & M5 & M7 & M10
    OP8 --> M1 & M4 & M5 & M10
    OP8 --> OP9
    OP9 --> M3 & M4 & M5 & M10
    OP9 --> OP10
    OP10 --> M4 & M5 & M8 & M10
    E18 --> M1 & M2 & M3 & M6 & M7 & M8
    E18 --> OP9 & OP10
    E19 --> M4 & M5 & M6 & M7 & M8 & M9
    E19 --> OP8 & OP10
    E20 --> M1 & M4 & M5 & M10
    E20 --> B_M10_MAG
    A19 --> M3 & M4 & M5 & M9
    A19 --> OP10 & E19
    A20 --> M2 & M4 & M6 & M7 & OP10
    A20 --> E23 & OP8
    A20 --> E21 & E22
    A20 --> E06 & M9
    A20 --> M1 & M5 & M8 & B_M10_MAG
    A21 --> M4 & M9 & B_M10_PROFILE & B_M10_MAG & B_M10_MAV_USB
    A21 --> M6 & M8 & B_I2C0_TDD
    A21 --> E06 & E21
    A21 --> E11 & E23 & M7 & B_M10_VBAT
    A21 --> A09 & OP1 & OP10
    R15 --> B_M10
    B_M10 --> M4
    B_M10 --> B_M10_PROFILE
    B_M10_PROFILE --> M4
    B_M10_PROFILE --> B_M10_MAG
    B_M10_MAG --> M4
    B_M10_MAG --> B_M10_SIZE
    B_M10_MAG --> B_M10_VBAT
    R16 --> B_M10_VBAT
    R16 --> M9
    B_M10_VBAT --> M4 & M7 & M9
    E20 --> B_M10_SIZE
    B_M10_SIZE --> M1 & M4 & M5
    B_ER8 --> M4
    B_MAV_USB --> M4
    B_M10_MAV_USB --> M4
    B_M10_MAV_USB --> B_M10_PROFILE
    B_M10_MSP_CLI --> B_M10_PROFILE
    B_ER8 --> E21
    E21 --> M4 & M5
    B_ER8 --> E22
    E22 --> M4
    B_M10_VBAT --> E23
    B_M10_MAG --> E23
    E23 --> M9 & OP6
    E23 --> B_I2C0_TDD
    E20 --> E24
    E24 --> M1 & M4 & M10
    E24 --> E25
    E25 --> M1 & M4 & M8 & M9 & M10
    E25 --> E26
    E26 --> M4 & M9 & M10
    E26 --> E27
    E27 --> M1 & M4 & M8 & M9 & M10
    E27 --> B_CLI_OFF
    E27 --> E28
    E28 --> M7 & M8 & M9 & M10
    E28 --> E29
    E29 --> M1 & M2 & M5 & M10
    E29 --> B_CUTDOWN
    B_CUTDOWN --> B_CUTDOWN_NO_LOGS
    B_CUTDOWN_NO_LOGS --> B_GROUND_LOG
    B_GROUND_LOG --> M10
    B_M10 -. separate bench context .-> OP7
```

---

## 4. Ported Codebase Evaluation Matrix & Critical Scoring

The following matrix synthesizes the line-by-line technical audits conducted on the actual ported C and assembly implementation in `src/platform/ARIES/` and core diffs in `src/main/`:

| Node ID | Target File Evaluated | Key Architectural Decisions Scored | What Went Wrong (Vulnerabilities Found) | What Could Have Been Done Better | Brilliant Engineering Insights |
| :---: | :--- | :---: | :--- | :--- | :--- |
| **[E01](codebase_evaluations/01_EVAL_STARTUP_S.md)** | `startup.S` | 5 Scored | Trap frame omitted `x2` (`sp`) save; single `sp` for machine/trap handler risking stack smash. | Separate trap handler stack (`mscratch`); explicit GPR clear on reset. | Zeroed registers `x1..x31` prevent cold boot register leakage; 256-byte trap vector alignment. |
| **[E02](codebase_evaluations/02_EVAL_LINKER_ARIES_V3_LD.md)** | `aries_v3.ld` | 5 Scored | Unchecked stack growth colliding with `.bss` boundary; absent flash XIP section awareness. | Compile-time stack assertion: `ASSERT(_stack_size <= (ORIGIN(RAM) + LENGTH(RAM) - .), "SRAM overflow")`. | Accurately mapped SRAM execution base `0x00202000` to `0x0023FFFF` (248 KB); clean `.pg_registry` anchoring. |
| **[E03](codebase_evaluations/03_EVAL_BSP_THEJAS32_H.md)** | `bsp_thejas32.h` | 5 Scored | Hardcoded crystal frequency macro without dynamic PLL detection. | Guarding with `#ifndef SYSTEM_CLOCK_HZ`; documenting APB bus divisor topology. | Bit-exact memory map for 16550 UART, Synopsys APB Timers, SPI, and dual-bank GPIO controllers. |
| **[E04](codebase_evaluations/04_EVAL_PLATFORM_H.md)** | `platform.h` | 5 Scored | **Critical Bug:** `__get_BASEPRI()` and `__set_BASEPRI()` were empty stubs, rendering `ATOMIC_BLOCK` completely ineffective! | Map atomic sections directly to RISC-V `csrrci %0, mstatus, 8` / `csrs mstatus, 8`. | Clean mapping of ARM CMSIS intrinsics (`__REV`, `__REV16`, `__NOP`, `__WFI`) to RISC-V instructions. |
| **[E05](codebase_evaluations/05_EVAL_SYSTEM_C.md)** | `system.c` | 6 Scored | Soft reboot invoked an infinite loop `while(1);` rather than jumping to `_start` or issuing software reset. | Soft jump to `_start` with trap unmasking; cycle counter overflow test harness. | Pure 32-bit `memset`/`memcpy` routines prevent multilib RVC traps; high-precision 64-bit `mcycle` timebase. |
| **[E06](codebase_evaluations/06_EVAL_SERIAL_UART_ARIES_C.md)** | `serial_uart_aries.c` | 6 Scored + Phase 19–19C Addendum | Historical Phase 09 assumed `FCR=0x07` FIFO and 256 B polled TX; real `DW_apb_uart` silicon requires `Erratum 1` `FCR=0x00` and still shows intermittent `# ` RX freeze (`A10`). | Upgraded to `FCR=0x00`, `512 B` TX ring + `1 kHz` `uartPollTx()` (`H22`), Phase 13.3 `UART0 LSR&0x01`, `PA17` `IRQ 1` storm guard, HW-ISR `IIR` ack, and bounded `TEMT`+RX flush. | RX-only interrupt handling (`ETBEI=0`) with dedicated ring buffers, 100 MHz divisors, and clean ISR/polled separation across `UART0` CLI and `420 kbaud` `UART1` CRSF. |
| **[E07](codebase_evaluations/07_EVAL_IO_ARIES_C_AND_DEF.md)** | `io_aries.c` | 5 Scored | Missing open-drain emulation bitmask in standard output write API; linear $O(N)$ tag scan. | Atomic address-decoded stores (`Base + ((1 << pin) << 2)`); open-drain emulation via DIR register; $O(1)$ tag resolution. | **Phase 14 Completed**: Flat dual-bank address-decoded atomic GPIO driver; Bank 0 (`0x10080000`) & Bank 1 (`0x10180000`); Direction offset `+0x40000`; single-instruction atomic stores (< 10 ns) with zero interrupt masking; active open-drain emulation; $O(1)$ constant-time tag indexing (`DEFIO_PORT_PINS 64`); 32 `ioRec_t` records in SRAM (256 B); LED0 on PA22; 15/15 unit tests pass. |
| **[E08](codebase_evaluations/08_EVAL_EXTI_ARIES_C.md)** | `exti_aries.c` | 5 Scored | Linear 16-pin scanning in IRQ 10/11 ISR introduces latency on high-frequency (1 kHz) Gyro DRDY interrupts. | Track active EXTI pins in a 32-bit bitmask and dispatch using `__builtin_ctz()`. | **Phase 15 Completed**: External Interrupt Controller & $O(1)$ `__builtin_ctz` Fast-Path; IRQ 10 (`THEJAS32_IRQ_GPIO0`, PA0-PA15) and IRQ 11 (`THEJAS32_IRQ_GPIO1`, PA16-PA31); 0-overhead PA0 Gyro DRDY resolution (< 10 ns); active channel bitmasks (`exti_bank0/1_active_mask`); dynamic central controller IRQ masking/unmasking; 32 channel records in SRAM (.bss, 256 B); 15/15 unit tests pass (176/176 cumulative). |
| **[E09](codebase_evaluations/09_EVAL_BUS_SPI_ARIES_C.md)** | `bus_spi_aries.c` | 6 Scored | Divisor 0 generates 25 MHz SCK, exceeding the 24.0 MHz maximum specification of the ICM-42688P IMU by 4.1%. | Clamp sensor SPI frequency to Divisor 1 (12.5 MHz), costing $< 9\,\mu\text{s}$ per gyro read. | Bit-exact shift-by-4 divisor mapping (`bBaudCFD << 4`); seamless Mode 0 and Mode 3 polarity control. |
| **[E10](codebase_evaluations/10_EVAL_CONFIG_FLASH_ARIES_C.md)** | `config_flash_aries.c` | 5 Scored | **Critical Bug:** Dereferencing memory-mapped SPI flash `0x20000000` triggers Store Access Fault (`mcause = 7`) on real silicon. | Adopt `#define CONFIG_IN_RAM` (`EEPROM_SIZE 8192`) in internal SRAM, completely avoiding external flash XIP. | Clean JEDEC 4 KB sector erase (`0x20`) and page program (`0x02`) command sequencing. |
| **[E11](codebase_evaluations/11_EVAL_PWM_MOTOR_ARIES_C.md)** | `pwm_motor_aries.c` | 6 Scored + Phase 19D Addendum | Race condition in `pwmCompleteMotorUpdate` left Timer 1 active; `ariesPwmMotorWrite()` lacked non-finite `NaN`/`±Inf` protection under `-ffast-math`. | Disable Timer 1 first; group deadlines $< 100$ cycles; guard `0x7F800000` exponent via union type-pun to clamp `NaN`/`±Inf` safely to `1000.0f` (`19D`). | **Ascending deadline event scheduler:** Non-blocking Timer 1 sequencing consumes $< 3\,\mu\text{s}$ CPU total with `-ffast-math`-immune non-finite protection! |
| **[E12](codebase_evaluations/12_EVAL_STUB_DRIVERS_C.md)** | `stub_drivers.c` | 5 Scored | ADC stub returning `0` triggers false 0.0V battery failsafe lock; atomic fallback clobbers nested interrupt state. | State-preserving `csrrci mstatus, 8` sequence; explicit `#undef USE_ADC` in `target.h`. | Implemented `__atomic_fetch_add_4` for RV32IM, resolving libatomic missing symbols on non-atomic silicon. |
| **[E13](codebase_evaluations/13_EVAL_MAKEFILES_ARIES_MK_TARGET_MK.md)** | `ARIES.mk`, `target.mk` | 5 Scored | Hardcoded host toolchain path `/home/ivan/...` breaks cross-platform builds; unpruned 850 KB image overflows SRAM. | Dynamic toolchain resolution; directory-level `MCU_EXCLUDES` pruning > 250 KB bloat; `LD_SCRIPT` binding. | **Multilib RVC override & MCU pruning:** Pure RV32IM multilibs + pruned tree enforces $\le 248\text{ KB}$ SRAM budget. |
| **[E14](codebase_evaluations/14_EVAL_TARGET_H_AND_CONFIG.md)** | `target.h`, `config.h` | 5 Scored | Reducing `EEPROM_SIZE` from 8192 to 4096 triggers boot panic because Betaflight PGs exceed 4.8 KB. | Static compile-time assertion guarding `EEPROM_SIZE >= 8192` and `DEFAULT_PID_PROCESS_DENOM >= 8`. | Locked 1.0 kHz flight loop (`DEFAULT_PID_PROCESS_DENOM 8`) leaves $> 65\%$ CPU headroom; 12-pin matrix zero collisions. |
| **[E15](codebase_evaluations/15_EVAL_CORE_DIFFS_MAIN_CONFIG_PG_MSP.md)** | `src/main/` | 5 Scored | Injected `#ifdef THEJAS32` and `THEJAS_LOG` debug strings directly into 9 core files, violating platform isolation. | Encapsulate target diagnostics in weak platform hooks; gate logs behind `#if defined(THEJAS32_DEBUG_LOG)`. | **Instant CLI activation:** Pressing Enter (`\r`) or `#` eliminates the 100ms guard-time barrier for serial monitors. |
| **[E16](codebase_evaluations/16_EVAL_ACCGYRO_SPI_ICM42688P.md)** | `accgyro_spi_icm42688p.c`, `bootstrap_diag.c` | 9 Scored | Overclocking sensor to 25 MHz on APB bus; infinite hangs on unattached slave; silkscreen orientation assumptions. | Clamp SPI0 to 12.5 MHz (Divisor 1); add bounded timeout recovery with unattached fallback; runtime orientation matrix. | **Contiguous 14-byte burst read pipeline:** Reads Temp, Accel, and Gyro in $18\,\mu\text{s}$ total on silicon ($< 1.8\%$ loop CPU); zero DMA descriptors; hardware AAF 258 Hz filter; verified on silicon (`phase 18.txt`). |
| **[E17](codebase_evaluations/17_EVAL_RX_CRSF_AND_ADC_ARIES.md)** | `serial_uart_aries.c`, `crsf.c`, `stub_drivers.c` | 6 Scored | `IIR` vs `FCR` readback (`phase19.txt`); `LSR` double-read in `poll_rx()`, IRQ before `rxCallback`, `uartGetIndex(NULL)` aliasing, spoofed `aries_adc_raw[]`, `crsfRxInit()` stale `serialPort`, and blocking-TX deadlock under suppressed TX IRQ. | Assert `(IIR & 0xC0) == 0`; single-read `LSR`; defer `UART_IE` to `uartReconfigure()`; `int8_t` `-1` NULL guard; `uartPollTx()` in blocking waits; `adcGetValue()==0` under `#undef USE_ADC`; reset `serialPort = NULL`. | **Non-Inverted CRSF & Dual Silicon Verified**: `UART1` @ 420k baud (Divisor 15, $-0.79\%$ error) + `adcGetValue()==0` (`NOGYRO BOOTGRACE CLI`, zero false battery lockout); `1,347/1,347` host tests + physical `phase19.4.txt` (`21/21`) & `phase19.5.txt` (`ARIESV3` live). |
| **[E20](codebase_evaluations/20_EVAL_ARIES_SIZE_OPPORTUNITIES.md)** | M10 BENCH ELF/map; `target.h`, `ARIES.mk`, CLI, MSP, GPS, logger, and math | 8 Scored | The current 188,724 B probe binary still links large CLI/MSP handlers, 64-bit CLI parsers, libm `powf`, and sizeable diagnostic/IO buffers; exact savings remain unmeasured. Existing 4 KiB EEPROM setting conflicts with the workspace 8 KiB ground truth. | Measure paired same-profile builds, starting with CLI parsing/text and MSP command scope; retain the diagnostic image while GPS RX dropout is unresolved. Resolve the EEPROM discrepancy before using configuration storage in a size budget. | Existing source pruning, LTO/size flags, single RC rate, and quad mixer keep the probe build 29,606 B below the 242 KiB safe SRAM ceiling. |
| **[E21](codebase_evaluations/21_EVAL_CRSF_RECEIVER_RESTART.md)** | CRSF provider, shared RX runtime, `UART1` quiesce & handover | 3 baseline + 5 impl scored (**Host, ELF & `NO_GYRO` Silicon PASS**) | Baseline: completed/partial CRSF frames survived re-init; `closeSerialPort()` left RX IRQ active; `isRangeActive()` lacked active channel bound (`rc_modes.c`); direct `rxRuntimeState` ref broke standalone mode tests (`aries_phase4_opt`). | Implemented `crsfRxDeinit()`, `uartReconfigure(mode=0)` sibling-safe quiesce, `rxApplySerialReceiverConfig()` pre-teardown guard, `failsafeOnRxHandover()`, `MSP_SET_RX_CONFIG` apply, and `rxChannelIsAvailable()` (`UNIT_TEST` weak fallback). [Log](../logs/dev/phase_10_er8_betaflight_integration.md) · [Guide](../logs/dev/phase_10_er8_betaflight_integration_guide.md) | **26/26 C++ (`287/287`) + 24/24 Python + 12/12 ELF + 10/10 `build_verify.sh` + `5m12.8s` Silicon PASS** (`1,659` live `MSP_RC` replies on **gyro-disabled** bench; attached-IMU 1 kHz soak & M10 GNSS coexistence remain open). |
| **[E22](codebase_evaluations/22_EVAL_RECEIVER_WITHOUT_GYRO.md)** | Scheduler (`scheduler.c`), RX frame dispatch, & Thin-Probe (`[RX1]`) | 3 baseline + 2 fix scored (**`NO_GYRO` SILICON VERIFIED**) | Prior `scheduler()` called `rxFrameCheck()` + periodic failsafe only inside `if (gyroEnabled)` (`0x00203608` skipped it on no-gyro boot, returning `1,145` static `MSP_RC` replies in [`com9_20261215_183707_proxy.log`](../tempfiles/com9_20261215_183707_proxy.log)). | Extracted `schedulerServiceRxAndFailsafe()` (`2000 us` `!gyroEnabled` cadence + `PERIOD_RXDATA_FAILURE`), verified dual callers (`0x203724`, `0x203890`), added `aries_rx_no_gyro_scheduler_unittest` (`4/4`) + `[RX1]` probe (`PROBE=1`). **Bench note:** gyro disabled/absent (`sensors=0x0000`, `ARMING_DISABLED_NO_GYRO`) during capture; `USE_GYRO` stays enabled in `target.h`. [Capture](../tempfiles/com9_20261215_191402_proxy.log) · [Log](../logs/dev/phase_10_er8_betaflight_integration.md) | **[`com9_20261215_191402_proxy.log`](../tempfiles/com9_20261215_191402_proxy.log) (`5m12.8s`, `Dec 15 2026 19:09:11`)**: `rx=2,034,036 B`, `crsf=76,557`, `task=76,399`, `u1Err=0`, `1,659` live `MSP_RC` replies (`CH1..4` `989..2012 us`, `CH5..8` AUX live), `0` CRC/traps. Attached-IMU 1 kHz PID soak, TX-off failsafe, and outdoor M10 coexistence remain pending. |
| **[E23](codebase_evaluations/23_EVAL_INA219_SHARED_I2C0_STARVATION.md)** | `ina219_aries.c`, `bus_i2c_aries.c`, `compass.c`, `compass_ist8310.c`, `aries_ina219_battery_unittest.cc` | **Host and ELF pass, user-confirmed hardware bench pass** | `confirmed.bin` ([`193855`](../tempfiles/com10_20261218_193855_proxy.log)) succeeded once (`reads_ok=1`) then went permanently `status=STALE` (`age_ms=354..492091`, `0.00 V`): `compassUpdate()` (`~7.5 ms`) calls `busBusy()` and immediately restarts `IST8310`, holding `I2CDEV_0.state.busy == true` while `ariesIna219Update()` calls `i2cReadBuffer()` without `i2cBusy(I2CDEV_0, NULL)`. Also logged `cmd=32` `voltageMeterSource=0x01` (`VOLTAGE_METER_ADC`). | Added `i2cBusy(I2CDEV_0, NULL)` before `i2cReadBuffer()` in [`ina219_aries.c`](../src/platform/ARIES/ina219_aries.c) (preserving `i2cReadBuffer()` busy-reject contract in [`aries_phase6_i2c_sensors_unittest.cc`](../src/test/unit/aries_phase6_i2c_sensors_unittest.cc)), with the expected `VOLTAGE_METER_ADC` routing for the INA219 bench profile. [Shared I2C0 TDD plan](../logs/dev/phase_10_ina219_shared_i2c0_test_plan.md) | Four RED cases turned GREEN, 793 ARIES and scheduler tests pass, and `combined_fixed.bin` passes 10 build and 12 ELF checks. The user confirmed the combined INA219, IST8310, and ER8 bench pass on 18 December 2026. [Fix verification](../logs/dev/phase_10_ina219_shared_i2c0.md) |
| **[E24](codebase_evaluations/24_EVAL_MAVLINK_NAV_AND_SRAM_TRIMS.md)** | `mavlink.c`, `ARIES.mk`, `target.h`, `target.mk`, `msp.c`, `barometer*.c`, `autopilot_multirotor.c`, `flight_plan_nav.c`, `gps_rescue_multirotor.c` | 7 Scored (**Host & ELF pass; unflashed**) | `MAV_CMD_DO_MOTOR_TEST` unsupported; non-nav builds still advertise/accept `AltHold`/`PosHold`/`Autopilot`/`RTL`; `BENCH_DUAL_USB + ARIES_NAV=1` overflows `242 KB` SRAM by `26,192 B`; 6 nav/baro sites pull `~10.6 KB` IEEE-754 `libm` + `.rodata` tables; `mavlink_message_crcs.1` = `2,748 B`. | Opt-in `ARIES_NAV ?= 0` + `ARIES_SIZE_TRIM ?= 0` + `ARIES_LTO_TIGHT ?= 0` keep defaults green; NIDAR 4D awards `320–360` pts to nav vs `50` AltHold (auto-derived). Zero-code trim recovers `-9,600 B` (`16,592 B` still over on `BENCH_DUAL_USB+NAV`; `ARIES_LTO_TIGHT=1` = `0 B`). Code-edit trims (`~19–24 KB`) close the gap. | `MAVLINK_ONLY + ARIES_NAV=1` fits at **`228,282 B`** (**`224,842 B`** trimmed, **`22,966 B` headroom**, `0` RVC/M-ext/FPU/double-float, **`build_verify` 10/10, ELF 12/12 PASS**), covering full `600`-pt mission + `SPI3` logger (`§8.39`). |
| **[E25](codebase_evaluations/25_EVAL_DUAL_PROTOCOL_NAV_SRAM.md)** | Combined MSP, MAVLink, navigation, device registry, logger and memory budget | 109 host cases pass, combined link above cap | Whole-image flag links isolate port, waypoint, lean MSP and device deltas. Real Configurator captures request disabled-feature replies. | Audit ranks MSP compatibility, libm dependencies, mission specialization and protocol buffers. | 8,096 B recovered with current hardware selection, 18,096 B still over. Best USB experiment with RC remains 16,880 B over. |
| **[E26](codebase_evaluations/26_EVAL_DUAL_PROTOCOL_NAV_SCENARIOS.md)** | Dual-protocol holds, waypoint mission, and RTL dependencies | Three diagnostic cross-links pass, unflashed | Holds plus legacy GPS Rescue use 242,128 B against 265,904 B for the full profile. | Waypoint navigation reuses both hold tasks, so hiding pilot modes provides no equivalent controller cut. | Holds variant has 5,680 B free and retains MSP and MAVLink. Full feature set needs 18,096 B more savings on the same component choices. |
| **[E27](codebase_evaluations/27_EVAL_COMPETITION_FOOTPRINT_FOLLOWUP.md)** | Competition profile, MSP catalog, inlining, waypoint feedback and telemetry transport | Source attribution and isolated linker comparisons | MSP enum validation retains a 4,688 B CLI catalog. RC waypoint capture retains a formatter with OSD disabled. | Keep protocol and mission contracts while splitting data and testing the linked code size of each change. | Flag-only result saves 1,744 B and remains 16,352 B over. Source opportunities remain unimplemented. |
| **[E28](codebase_evaluations/28_EVAL_ARIES_LINKED_HARDWARE_DRIVERS.md)** | Device registry, ADC voltage/current, I2C descriptors, SPI IMU and PWM driver attribution | Whole-image linker and DWARF evidence | Active sensors are single-selected. ADS1015 remains with INA219 because ADC consumers are still enabled. | Resolve battery ownership, preserve required current/RSSI paths, and specialize fixed hardware only after confirming interfaces. | Removing the ADC path for INA219-only saves 1,568 B. The result still exceeds the combined navigation SRAM limit. |
| **[E29](codebase_evaluations/29_EVAL_ARIES_OBJECT_REMOVAL.md)** | Every explicit object in the combined navigation link, toolchain archive members and registration data | 185 individual omission trials and three combined relinks | 56 objects can go with byte-identical allocated output. 123 omissions lose required dependencies, including startup. | Exclude four target-specific dead or unused configuration objects after validating trap routing and retained configuration. | Four together recover 480 B. Diagnostic placement remains 265,424 B, 17,616 B above the cap. |
| **[Ground logger](../logs/dev/phase_10_mavlink_ground_logger.md)** | COM proxy journal and cutdown MAVLink streams | 9/10 for bounded passive capture and reuse of the scheduler | Logging off frees 15,264 B of SRAM and leaves telemetry coverage gaps. | Capture both directions and add sampled IMU, PWM commands, and numeric failsafe phase. | Ground profile saves 14,336 B SRAM versus SPI3. Windows bench captures confirm concurrent clients and exact read-back of three and five absolute-altitude mission items. Flight verification pending. |
| **[A01](code_audit/01_ACTIVE_REBUILD_BRANCH_AUDIT.md)** | `src/platform/ARIES/` | 8 Scored | Background transmit hook `thejas32_uart_poll_tx` uncalled; mutable VTable in `.bss`; 921.6k baud clock divisor error (3.12%). | Call `thejas32_uart_poll_tx` from serial task; move VTable to `const` in `.rodata`; clamp logging baud rates. | **Quality Audit Complete**: All 11 findings resolved (pins, 32-bit memory copy, CTZ, parity, VTable in `.rodata`, poll hook, baud docs, Makefile fallback); 72/72 tests passing. |
| **[A02](code_audit/02_WORKING_TREE_REVIEW_AND_TECHNICAL_DEBT.md)** | Working Tree Integration & Debt Ledger | 7 Scored | Non-atomic `uartIrqHandler` call in generic `serial_uart.c` races with hardware ISR; unneeded `IIR` read in polled reception. | Wrap in `ATOMIC_BLOCK`; actively clamp 921.6k baud; map `persistentObjects` to `.noinit` section. | **All 7 Findings & 3 Rot-Risk Debts Resolved**: Wrapped `uartIrqHandler` in `ATOMIC_BLOCK(NVIC_PRIO_MAX)`; purged redundant `IIR` read; clamped baud rates $> 460.8\text{k}$ to $420\text{k}$; mapped `persistentObjects` to `.noinit` (NOLOAD); unified `__ctzsi2` in `system.c`; 10/10 debts managed; 138/138 tests pass across 13 suites. |
| **[A03](code_audit/03_WHOLE_REPO_SENIOR_DEV_AUDIT.md)** | Whole-Repository Quality Audit & Architecture Hardening | 7 Scored | Hardcoded 8N1 in `serial_uart_aries.c` ignores `options` parameter; unhandled IRQs in `handle_trap` risk infinite trap storms. | Dynamically configure LCR parity/stop bits; mask unhandled IRQs with `INTR_EN &= ~(1UL << i)`; add 1000ms CLI exit cooldown. | **Senior Developer Audit Complete**: 8 actionable findings cataloged; single-heartbeat bounce resolved on hardware (`phase13.5.txt`); 139/139 unit tests pass across 13 suites. |
| **[A04](code_audit/04_PHASES_14_TO_16_AUDIT_AND_DEBT.md)** | Actuator Control, EXTI & Atomic GPIO (Phases 14–16) | 7 Scored | Missing MMIO memory fence in Timer 1 register reload (`TD-13`); Bank-wide EXTI ISR loops all active pins (`TD-12`); direct `#ifdef THEJAS32` hook in upstream `serial_uart.c`. | Insert `__asm__ volatile ("fence" : : : "memory")` after `LoadCount`; enforce 1 active pin limit on Bank 0; extract weak platform hook `uartPlatformPollRx()`. | **Ascending Deadline Soft-PWM Innovation**: Non-blocking Timer 1 IRQ 8 event scheduling (< 3.0 µs CPU overhead, > 99.7% idle headroom); single-instruction address-decoded atomic GPIO stores (< 10 ns); single-cycle $O(1)$ `__builtin_ctz` EXTI dispatch; safe non-null `motorVTable_t` passthrough; 192/192 tests pass across 16 suites. |
| **[A05](code_audit/05_PHASES_17_TO_18_AUDIT_AND_DEBT.md)** | Actuator Control, Direction RMW, Timer 1 Latch, SPI Timeout & Error Isolation (Phases 17–18) | 8 Scored | Direction register RMW race condition in `io_aries.c`; missing Timer 1 EOI clear causing 0 µs pulse termination; 50,000-cycle SPI timeout overrunning loop; hardcoded `SPIDEV_1` error count. | Wrap open-drain direction register in `thejas32_atomic_enter/exit`; clear EOI latch in `ariesPwmMotorUpdateComplete`; clamp SPI timeout to 1,000 cycles (10 µs); isolate error counts via `thejas32_spi_device_from_hw(hw)`. | **Cross-Module Integration Hardened**: Real-time bounded timeout (< 140 µs worst-case 14B burst failure, < 14% loop budget); race-free open-drain direction toggling; 0-dropout motor PWM; 248/248 unit and integration tests pass across 18 suites. |
| **[A06](code_audit/06_PHASE_19_AUDIT_AND_DEBT.md)** | Phase 19 Whole-Repo Audit & Technical Debt Ledger (`config.h`, `ARIES.mk`, `serial_uart_aries.c`, `system.c`, `bootstrap_diag.c`, `build_verify.sh`, `src/test/Makefile`) | 7 Scored (`4.6 -> 9.9 / 10`) | `USE_CONFIG` + `config.h` early `target.h` include cancelled `#undef`s; `MCU_EXCLUDES =` wiped `target.mk` + `olc.c` post-filter; `poll_rx` wiped `LSR`; RX IRQ before `rxCallback`; `uartGetIndex(NULL)` aliased `UART0`; `0/19` ARIES tests linked `.c` drivers; `build_verify.sh` skipped `trap_entry`/`.stack`; unconditional `ALL 21 PASSED`; Bank 0 EXTI fan-out; fake `18.15 V` ADC; cold `.noinit`; silicon `phase19.2/.3` caught Test 18 UART/Timer1 race, missing `__enable_irq()`, and blocking-TX deadlock. | Fixed `config.h` include order, `ENABLE_OSD_CUSTOM_TEXT 0`, `MCU_EXCLUDES +=`, `HSE_VALUE := 100000000`, `clockMicrosToCycles()`, `__ctzsi2`, `_Min_Stack_Size = 0x2000`; fixed UART/EXTI/ADC/`.noinit`/`__enable_irq()`/polled-TX guards; checked `trap_entry` & `_end`; linked `10` real ARIES `.c` suites; fixed Test 18 `LoadCount` race; added `11` inline `// shortcut:` markers. | **All 15 Audit Findings & Silicon Verification Complete**: Full `TARGET=ARIESV3` (`222,208 B` SRAM, `191,224 B` `.bin`, `0` RVC) verified in `phase19.5.txt` (`MSP API: 1.49`, CLI + warm reboot) + `bootstrap` (`45,132 B`) `21/21` in `phase19.4.txt`; `1,347/1,347` runnable host tests pass. |
| **[A07](code_audit/07_POST_PHASE_19_DEEP_AUDIT_AND_DEBT.md)** | Post-Phase 19 Deep Audit (Configurator MSP Handshake, Boot, Memory, PWM, SPI0, Timebase & Tests) | 6 Scored (`4.2 / 10`) | **13 Open Bugs/Gaps**: `FCR=0x00` + `100 Hz` `uartPollTx()` chokes UART0 TX (`~100 B/s`); `UART_TX_BUFFER_SIZE=256` wraps `>=256 B` MSP replies; `uartEnableTxInterrupt()` thread/ISR race; boot banners + `-DARIES_DEV_LOGGING=1` + `USE_IMMEDIATE_CLI` hijack COM handshake; missing `PERSISTENT`/`USE_PERSISTENT_OBJECTS` puts `eepromData` in `.bss` (`0 B` `.noinit`, wiped on warm reboot); `useContinuousUpdate=true` runs `400 Hz` PWM at `1 kHz` (latching `>1,000 us` HIGH); traps/resets omit motor shutdown; SPI0 locks in Mode 0; `248K` linker overshoots `0x0023E800`; missing `-mstrict-align`; `millis()` 31.7d wrap; mocked MSP/`millis()` host tests (`1` `no-trigger` debt at `system.c:416`). | Raise `UART_TX_BUFFER_SIZE` to 512, check free TX space when empty, lock `uartEnableTxInterrupt()`, poll TX at 1 kHz; remove `-DARIES_DEV_LOGGING=1` & boot ASCII pollution; define `PERSISTENT` + `USE_PERSISTENT_OBJECTS` + `SPI3` flash; rate-gate Timer 1 PWM + kill motors in traps/resets; sync SPI0 initial Mode 3/0 state; add `-mstrict-align`; test real `msp.c` + `system.c`. | Upstream diffs tiny (`9` files, `+65/-10`); full `ARIESV3` fits SRAM (`191,224 B` `.bin`, `_end=0x00238400`); `19/19` ARIES host suites (`285/285`) pass fast with MMIO mocks (`aries_host_mmio.c`). |
| **[A08](code_audit/08_WIDTH_AND_DEPTH_AUDIT_POST_PHASE_19.md)** | Width + Depth Post-Phase 19 Audit (`msp.c`, `crsf.c`, `exti_aries.c`, `pid.c`, `imu.c`, `battery.c`, `bootstrap_diag.c`, `spi_write_read_pgm`) | 8 Scored (`3.6 / 10 -> Remediated Pre-Phase 20`) | **Pre-Phase 20 Software Items Remediated (Host 326/326 PASS); Bench Hardware & Phase 20 Open**: Fixed `ariesPwmEmergencyStop()` on trap/reset/failure, `400 Hz` PWM active/period gate, `UART_TX_BUFFER_SIZE=512` (`MSP_ADJUSTMENT_RANGES`), atomic `uartEnableTxInterrupt()` + `ETBEI` disarm, `ARIES_DEV_LOGGING ?= 0` + removed `USE_IMMEDIATE_CLI`, `PERSISTENT` (`.noinit = 8,192 B`) + safe `BOOTLOADER_REQUEST_ROM` halt, SPI0 Mode 3 (`0x30`), real `unusedPinsInit()`, `-mstrict-align` + `DMA_DATA`, `242K` (`0x0023E7FF`) ceiling + stack assert, and `bootstrap_diag.c` truthfulness; **Pending silicon flash**: live `PA0` IRQ 10 + ICM-42688P 1 kHz WCET (`#8`, `#13`); **Deferred to Phase 20**: `MDP_SPI_3` non-blocking flash erase (`#17`). | Build & test verification complete (`ARIESV3` `191,364 B`, `bootstrap` `44,788 B`, `0` RVC, `10/10` audit). | Clean, minimal fixes kept `ARIESV3` binary footprint (`222,864 B` SRAM) well inside the tightened `242K` bootloader-safe ceiling with `24,944 B` headroom. |
| **[A09](code_audit/09_PHASE_19B_SILICON_PURPLE_LED_REGRESSION.md)** | Phase 19B Silicon Bench Fixes: `Erratum 11`, `.noinit` & Polled `IIR` Desync (`stub_drivers.c`, `light_led.c`, `serial_uart_aries.c`, `ARIES.mk`, `target.h`, `audit19b.1..2.txt`) | 5 Scored (`3.0 / 10` -> Fixed in `19B`) | **`Erratum 11` & `.noinit` Verified Fixed on Silicon (`330/330` Host PASS)**: High-Z `unusedPinsInit()` cleared `LD1` Purple (`LD4` yellow blink) and `audit19b.2.txt` confirmed warm `.noinit` `save` retention (`battery_profile 1`); `audit19b.1.txt` caught re-added polled `UART_IIR_FCR` desync in `uartIrqHandler()`, which was removed alongside `IOInit()` UART claiming and `ARIES_DEV_LOGGING ?= 1`. | `ARIESV3` (`191,828 B` `.bin`, `223,392 B` SRAM, `_end=0x002388a0`, `0` RVC, `10/10` audit) + non-blocking [`read_com9.py`](../tempfiles/read_com9.py) staged to `tempfiles/`. | Physical silicon (`audit19b.2.txt`) validated `LD1` polarity & `.noinit` persistence, handing off remaining back-to-back CLI drops to Node `A10`. |
| **[A10](code_audit/10_PHASE_19C_UART_CLI_RX_FREEZE.md)** | Phase 19C Intermittent `UART0` CLI Drop & `# ` RX Freeze (`serial_uart_aries.c`, `aries_uart_rx_unittest.cc`, `aries_uart_tx_drain_unittest.cc`, `aries_uart_hw_unittest.cc`, `audit19b.3.txt`) | 5 Scored (`4.0 / 10` Silicon Outcome) | **`334/334` Host PASS & `10/10` Audit (`b236a26f2`) — Intermittent CLI Freeze STILL OPEN ON SILICON**: Phase 19C restored `UART0` `LSR & 0x01` acceptance (Phase 13.3), added `16`-error floating `PA17` `IRQ 1` auto-suppression + `50 ms` idle re-arm, bounded `TEMT` (`0x40`) + `32 B` stale `FLASHER` flush around `DLAB`, and HW-ISR-only `UART_IIR_FCR` ack; **flashing `192,380 B` still reproduced the CLI drop / `# ` freeze** (deferred by user to advance to Phase 20 `MDP_SPI_3`). | `ARIESV3` (`192,380 B` `.bin`, `223,964 / 247,808 B` SRAM, `_end=0x00238ae0 <= 0x0023E7FF`, `0` RVC, `10/10` audit) committed at `b236a26f2`. | Eliminated `read_com9.py`, stack overflow, `PE\|FE` gating, `PA17` break storms, `TEMT`, and `IIR` split alone; test pure polled `UART_IE=0` vs `IRQ 0` and `LD4` liveness before flight. |
| **[A11](code_audit/11_VEGA_ET1031_SILICON_IRQ_AND_MSTATUS_ERRATA.md)** | VEGA ET1031 Silicon IRQ Errata (`ARIES.mk`, `startup.S`, `platform.h`, `serial_uart_aries.c`, `aries_probe.c`, [`com9_proxy_20261128_155027.txt`](../tempfiles/com9_proxy_20261128_155027.txt)) | 6 Scored (`9.5 / 10` Silicon Verified) | **Root Causes of `A10` & 5s Disconnect Isolated & Resolved**: (1) ET1031 `M`-ext IRQ corruption (`-march=rv32im_zicsr` + `startup.S` `x5` clobber); (2) `csrrci`/`csrc mstatus, 8` when `MIE==0` wipes `MPIE` (`0x1880->0x1800`) on `txIsr=1` inside `uartIrqHandler->uartEnableTxInterrupt`; (3) `ariesProbeRecordCsr` `millis()` false `MIE_LOST` on `cmd=3`; (4) `H1/H5_DIV_ATOM` drop at `csrs + 8` (`0x00224298`). | Pure `-march=rv32i_zicsr` + `startup.S` `x5` + unified `platform.h` `csrc` `(prev_mstatus & 8U)` guard + `4x nop` after `csrs mstatus, 8` (`59/59` host & ELF PASS, `194,932 B` `.bin`). | **Verified `5m49s` on Physical Silicon (`com9_proxy_20261128_155027.txt`)**: Run 1 CLI (`help`, `get`, `exit` reboot; `2,585` TX / `1,987` RX MSP) + Run 2 `5m49s` Configurator soak (`10,743` TX / `7,115` RX MSP) ran cleanly with zero drops until manually closed. |
| **[A12](code_audit/12_REBUILD_AFTER_POST_DEBUG_AUDIT.md)** | Post-Debug Whole-Repo Audit on `rebuild-after` (`system.c`, `aries_probe.c`, `bootstrap_diag.c`, `serial_uart_aries.c`, `serial_uart.c`, `pwm_motor_aries.c`, `ARIES.mk`, `build_verify.sh`, `test_toolchain_flags.py`) | 5 Scored (`6.8 / 10`, `-2,969` Lean Lines) | **14 Open Findings (`5` Must Fix, `9` Should Fix)**: `millis()` 32-bit `carry * 67296U + lo_sum` wrap (`-42.95 s`); `lastUs`/`lastMs` ISR race; `build_verify.sh` `rebuild` lock; `ARIES_DEV_LOGGING ?= 1` default; `ariesProbeDumpReport()` `100 ms` MIE lock; `1,394`-line `aries_probe.{c,h}` + 7-file hooks; orphaned `1,495`-line `bootstrap_diag.c`; missing `4x nop` ELF check & `H1/H5_DIV_ATOM` re-test; `thejas32_uart_poll_rx()` `UART1` CRSF MIE lock + duplicate TX drain; non-volatile ring reads in `serial_uart.c`; `systemReset()` `Timer 0`/`UART_IE` cleanup; `400 Hz -> 333.3 Hz` PWM; sparse `aries_motors[i]`; `test_toolchain_flags.py` crash when compiler absent. | Fix `millis()` carry check, accept `rebuild-after` in `build_verify.sh`, run `H1/H5_DIV_ATOM` silicon check then execute Step D5 cleanup (`-2,969` lines), flip `ARIES_DEV_LOGGING ?= 0` for flight, and tighten UART/PWM/reset edges. | `rebuild` preserved cleanly at `06a8ff354`; `4/4` ELF invariants (`194,932 B`, `0` RVC, `0` M-ext) & `22/22` `uart_rx` tests verified; clean remediation path ready before Phase 20. |
| **[A13](code_audit/13_TIMER1_PWM_MRET_MPIE_SILICON_HURDLE.md)** | Staggered Timer 1 Soft-PWM + `mret` Boundary `MPIE=0` Silicon Trap Latch (`startup.S`, `system.c`, `pwm_motor_aries.c`, `serial_uart_aries.c`, `aries_probe.c`, `tasks.c`, [`com9_proxy_20261203_102129.txt`](../tempfiles/com9_proxy_20261203_102129.txt)) | 5 Scored (`Erratum 14` Resolved -> `A14`) | **`Erratum 14` (`badMpie=1` across `mret`) & `3.9–4.9 s` Non-Probe Freeze**: Bare-board `102129.txt` caught Trap `#175960` preempting `0x00203F00` immediately after Trap `#175959` (`0x00203F00`) with `mstatusIn=0x00001800` (`MPIE=0`) during 4-edge staggered sliders (`1770/1320/1970/1340`), locking `MIE=0` (`STAT=0x00000100`, `pollDR=102`); `H1_DIV_ATOM` (`tm=1`) still failed at `0x00223C68`; `thejas32_uart_poll_rx()` masked `MIE_LOST` via false dump at `ms=81,205`; non-probe `100907`/`101058`/`101350` stopped TX mid-packet in `3.9–4.9 s`. | Repair `mstatus.MPIE = 1` in `startup.S` on async `mcause < 0` traps (`tm=15`), make `thejas32_interrupt_enable`/`disable` atomic on `INTR_EN`, suppress `gProbeFastArmed` across `thejas32_uart_poll_rx()`, and re-verify non-probe soak stability. | `TR_H`/`BAD_T` ring + bare-board test proved the 5m09s crash is pure ET1031 silicon/IRQ overlap (`0` ESC noise/brownout) and confirmed `H5_DIV_ATOM` (`tm=5`) passes `0` drops under `4x nop`. |
| **[A14](code_audit/14_ATOMIC_CSRC_MSTATUS_PIPELINE_ERRATUM.md)** | Atomic `csrc mstatus, 8` Pipeline Hazard (`Erratum 15 Stage 2`) & `~10 s` Auto-Reset (`platform.h`, `startup.S`, `system.c`, `111003`–`121200`) | 5 Scored | Stage 1 solved (`bad=0`), `121200` `IRQ 7` 1:1 drain captured; `H16_FEN_ATOM` passed `50 ms` check without anti-VRP barrier and was promoted to `platform.h` (`507/507` PASS). | **SUPERSEDED BY `A15`**: `H16_FEN_ATOM` subsequently failed under `100 ms` + anti-VRP stress in `135814.txt`. | `tm=15` + `[HB]` permanently cleared Stage 1 (`bad=0`) & ruled out stack/ROM-vector guesses. |
| **[A15](code_audit/15_ET1031_CSR_GPR_CORRUPTION_AND_H19_MMIO_FIX.md)** | ET1031 CSR-to-GPR Leak (`H20`/`H21`), `MAIN_FREEZE` (`PC=T_now`) & `H19` Fix ([`19E`](../logs/dev/phase_19e_h19_mmio_intr_en_atomics.md), `platform.h`, `system.c`, [`135814`](../tempfiles/com9_proxy_20261203_135814.txt), [`163049`](../tempfiles/com6_proxy_20261203_163049.txt)) | 5 Scored (`H19` Silicon + Soak PASS) | `H15/H16/H16_TM1_100M` (`epc=0x207B64`), `H17_MIE_ATOM` (`badM=0, err=1` @ `0x207D10`), `H20_NODIV` (`mul`, `q=0x00001808` literal `mstatus` leak), & `H21_NOP_AT` (`badM=31`) all failed; Freezes 1–3 jumped with `FRZ.ra == BC_H.T` (`currentTimeUs`), walking `382.6–399.4 MB/s` to ROM (`+9.25–9.59 s` `TRAP`); `Boot 5 BAD#1` hit at `502199FC`. | Replaced runtime `csrc/csrs mstatus`/`mie` atomic toggles in `platform.h`/`system.c` with composable `thejas32_intr_lock_state_t` (`lock_depth`, `saved_en`, `mirror_en`, `seq`, `global_disabled`) on **`H19` MMIO `THEJAS32_INTR_CTRL.INTR_EN`** + one-shot guarded `__enable_irq()` + synchronized `handle_trap()` (`503/503` C++ + `6/6` ELF PASS, `197,280 B` `.bin`, `0` RVC). | **Physical Soak Verified (`com6_proxy_20261203_163049.txt`)**: `18m36s` continuous session (`0` crashes, `0` resets), **`36,465 / 36,465` MSP frames (`0` CRC errors, `0` diffs, `572` `MSP_SET_MOTOR` / `345` staggered slider commands)** across 2 Configurator connects until manual close. |
| **[A16](code_audit/16_PHASE1_MEMORY_MANAGEMENT_AUDIT.md)** | Phase 1 Memory Management, Newlib `errno`, `H19` `BASEPRI` & Buffer Bounds ([`phase_19f`](../logs/dev/phase_19f_audit1_memory_atomics_remediation.md), [`audit_phase1_memory_management.md`](../logs/dev/audit_phase1_memory_management.md)) | 5 Scored (**9/9 Remediated in `19F`**) | `libnosys.a(__getreent)` (`0x0022a7d8`) returns `NULL` -> `0x00000000` store traps (`mcause = 7`); `ATOMIC_BLOCK` inside `__disable_irq()` leaks `lock_depth = 1U`; post-unlock `fence`; unbounded `write_word()` + `isEEPROMStructureValid()` `+6` (`sizeof(storedCrc)` pointer) adjacent to `.stack`; `uartWriteBuf()`/`uartWrite()` wrap `518–521 B` MSP frames on `512 B` ring; `scheduler.c` missing `readSchedulerLocals()`; `TIMER(2)` reset leak. | **Implemented in Phase `19F` (Host + ELF Verified, Pending Flash):** Linked `.bss` `thejas32_reent` (`__getreent`/`__errno`), guarded `global_disabled` in `BASEPRI` + pre-unlock `fence` + `ARIES_HOST_REAL_BASEPRI`, bounded `write_word()` + fixed `sizeof(*storedCrc)`, bumped `UART_TX_BUFFER_SIZE=1024` + ring guards, disarmed `TIMER(2)` on reset, packed `aries_motors[]`, centered `gp` (`_sbss+0x400`), added `32 B` stack guard + `0xA5A5A5A5` startup fill + `USE_STACK_CHECK`, restored `readSchedulerLocals()`, updated `build_verify.sh`. | **32/32 host suites + 9/9 ELF invariants + 10/10 build audit PASS**: `195,212 B` `.bin` (`228,172 B` SRAM, `_end = 0x00239b50`, `19,636 B` headroom below `0x0023E800`, `0` RVC); binary ELF assertions mechanically ban `getreent.o`, post-unlock `fence`, GP overflow, and unguarded stack overlap. |
| **[A17](code_audit/17_PHASE2_DEBUG_CLEANUP_AUDIT.md)** | Phase 2 Debug-Session Cleanup & Bloat Audit ([`phase_19g`](../logs/dev/phase_19g_audit2_debug_cleanup_remediation.md), [`audit_phase2_debug_cleanup.md`](../logs/dev/audit_phase2_debug_cleanup.md)) | 6 Scored (**Remediated in `19G`**) | `3,183` standalone (`aries_probe.{c,h}`, `bootstrap_diag.c`) + `~375` hook lines across `10` active files (`5` upstream `src/main/`, `5` platform incl. 41-line `.L_probe_restore_fence:` duplicate); `scheduler.c:848` dropped `readSchedulerLocals()` (`-Werror` & `scheduler_unittest` failure); `4` unit tests (`aries_startup`, `aries_silicon_runtime_edge`, `aries_uart_rx`, `aries_target_config`) coupled to probe labels/files; duplicate `-DARIES_PROBE_DEBUG` + `ARIES_DEV_LOGGING ?= 1`; committed `26,893 B` `.pyc`; `Flash_GUIDE.md:64` linked gitignored `tempfiles/`. | **Implemented in Phase `19G` (Host + ELF Verified, Pending Flash):** Restored `readSchedulerLocals()` (`19F`), decoupled all `5` test suites (`aries_startup`, `aries_silicon_runtime_edge`, `aries_uart_rx`, `aries_target_config`, `aries_elf_invariants`), stripped all probe hooks (`+14/-3,583` diff, restoring 2-arg `uartIngestRxByte()`), deleted `aries_probe.{c,h}` + `bootstrap_diag.c` (keeping `timer_def.h` & `writeDisarmedMotors()`), set `ARIES_DEV_LOGGING ?= 0`, deleted `26,893 B` `.pyc` + updated `.gitignore` (`__pycache__/`, `*.pyc`), and fixed `Flash_GUIDE.md` link. | **32/32 host suites + 10/10 ELF invariants + 10/10 build audit PASS**: `194,788 B` `.bin` (`227,756 B` SRAM, `_end = 0x002399b0`, `20,052 B` headroom below `0x0023E800`, `0` RVC); anti-probe tests guard permanently against debug-hook regressions. |
| **[A18](code_audit/18_TX_RX_I2C_ACCURACY_AUDIT.md)** | TX / RX (UART) & SCL / SDA (I2C) Audit & Fix ([`phase_19h`](../logs/dev/phase_19h_uart_i2c_accuracy_remediation.md), [`audit_tx_rx_scl_sda_accuracy.md`](../logs/dev/audit_tx_rx_scl_sda_accuracy.md)) | 6 Scored (**9/9 Remediated in `19H`**) | `SERIAL_PARITY_ODD` (`0x08`) collided with `SERIAL_BIDIR`; `PA16/17/30/31` aliased dedicated UART/I2C pads (`PA32` typo, `PA28/29` test drift); `uartWriteBuf()` truncated $> 1023\text{ B}$; `0x10001000` `IIC_ADC_ADDR` (`_REG8`) & `I2C1/2` missing; `poll_rx()` double-read `LSR`; `UART2` unimplemented; `IOLo()` drove `*dir` before `*reg = 0`; `460.8k` unclamped, `%` in loops, `FCR=0x07` mocks & unused I2C `.o` builds. | **Implemented in Phase `19H` (Host + ELF Verified, Pending Flash):** Dropped `SERIAL_PARITY_ODD`, mapped `UART0/1/2` to non-GPIO `PB0..PB5` (`PA16/17/30/31` `OWNER_FREE`), added `USE_UART2` + `thejas32_uart_isr_common()` + single-read `LSR`, added `THEJAS32_I2C(0..2)` (`_REG8`) keeping `USE_I2C`/`USE_ADC` disabled, cleared `*reg = 0; fence;` before `*dir` in `IOLo()`, enforced `msp_serial.c` full-fit + chunked `serialWriteBufBlocking()` + RVWMO `fence`, clamped `>=460.8k`, pruned `%` and unused `.c`. | **32/32 host suites + 10/10 ELF invariants + 10/10 build audit PASS**: `195,108 B` `.bin` (`229,500 B` SRAM, `_end = 0x0023a080`, `18,308 B` headroom below `0x0023E7FF`, `0` RVC); staged at `tempfiles/betaflight_ARIESV3.bin`. |
| **[A19](code_audit/19_PHASE10_AUDIT2_I2C2_SILICON_REGRESSION_DEBUG.md)** | [Probe capture](../tempfiles/i2c_betaflight.log) · [D4 report and test guide](../logs/dev/phase_10_i2c2_probe_regression_report.md) · [Step D5 signoff](../logs/dev/opt_phase_10_audit_batches_2_4_remediation.md) | Ready-phase timeout confirmed & Step D5 fixed | 33 reconstructed snapshots attributed all 344 captured I²C2 errors to pre-step phase timeouts with `hw->SR0` already ready (`0` NACK/hung/`rxE`). | Separated `10 ms` total deadline from post-step `2,500 us` phase guard in `bus_i2c_aries.c` and unthrottled active `WAIT_CFG_WRITE`/`WAIT_DATA_READ` service (`adcLastPollValid`) in `adc_aries.c`. | **Step D5 (`59/62 -> 62/62`, `74/74` C++ / `1,264`, `54/54` Python, `6/6` builds PASS)**: Updated 4-pair manifest (`8/8` `SHA256SUMS`) + `tempfiles/phase_10_debug/betaflight_ARIESV3_bench_i2c_probe.bin`; the synchronous follow-up cleared ready-phase aborts and recorded 17 total-deadline aborts. The queued build recorded 67,947 completions and zero I²C2 aborts by 140.036 s uptime. [Queued probe report](../logs/dev/phase_10_i2c2_probe_uart_queue.md) · [Bench capture](../tempfiles/i2c3.log) |
| **[19I (Probe Branch)](../logs/dev/temp_debug_probe_restore_log.md)** | Isolated Opt-In Runtime Probe Branch `temp/debug-probe-restore` (`edbaa843b` -> `8acd7d4bd` off `fb0c10dd4`) | 5 Scored (**Dual-Mode Host + Audit PASS**) | Full `69bfc63f7` probe (`+3,539`) overflowed `242 KB` SRAM by `816 B` with `UART2`, overwrote `0xA5A5A5A5` `_sstack` watermark (`0xCAFEBABE`), duplicated `__enable_irq()`, had `micros()`/`millis()` `lastUs`/`lastMs` race, and kept `1,495`-line orphaned `bootstrap_diag.c` + `labRunTimer1Case()`. | **Gracefully Pruned to `11` Files (`+1,508 / -37`)**: Dropped `bootstrap_diag.c`, `labRunTimer1Case()`, `startup.S`/`pwm_motor_aries.c`/`scheduler.c`/`io/serial.c`, and `lastUs`/`lastMs`/`NoteAtom`/`RecordCsr`; aligned `PROBE_STACK_CANARY = 0xA5A5A5A5U`; kept `ARIES_PROBE_DEBUG ?= 0` + `ifeq ($(ARIES_PROBE_DEBUG),1)` in `ARIES.mk`. | **Both Modes PASS (`rebuild-after` untouched at `fb0c10dd4`):** Default `probe=0` matches `195,108 B` (`32/32` + `10/10` ELF + `10/10` audit); `PROBE=1, LOG=1` builds `205,908 B` (`5,750 B` headroom, `0` RVC, `0` `csrc mstatus`, `10/10` audit). |
| **[N22 (Rulebook Ver 2.2)](NIDAR_26_27_RULEBOOK_VER_2_2_ANALYSIS.md)** | [`NIDAR-26-27-Rulebook-Ver_2_2.pdf`](NIDAR-26-27-Rulebook-Ver_2_2.pdf) (`§8.32–8.46`, `PS 3 Brief` PDF pp. 38–43, `Annexure 7` PDF p. 50) | 5 Scored (**Major Nav/GCS/BOM Gaps Identified**) | [`target.h#L95-L99`](../src/platform/ARIES/target/ARIESV3/target.h#L95-L99) strips `GPS`/`AltHold`/`PosHold`/`BARO`/`MAG` (`420/600` marks), `MAVLink`/telemetry/`ADC` (`100/600` marks), and `Blackbox` (`§8.39`) with only `18,308 B` SRAM left; KB lacked Annexure 7 BOM (`TARANG-RC`/`REC BT-101`, `BotNavigator`/`Orbit Sam`, `RD S-Series ESC 25A`) & `PDF pp. 40–41` no-coprocessor rules. | Confirm whitelisted RC/GNSS/ESC interfaces, budget `242 KB` SRAM (`247,808 B`) for nav/telemetry/logging, and document 100% non-Chinese BOM (`§8.42–8.43`). | [`target.h`](../src/platform/ARIES/target/ARIESV3/target.h) / [`target.mk`](../src/platform/ARIES/target/ARIESV3/target.mk) gates + [`aries_v3.ld`](../src/platform/ARIES/link/aries_v3.ld) audits give exact SRAM visibility before GNSS/nav bring-up. |
| **[OPT (Optimization Section)](optimization/README.md)** | [`optimization/01..06`](optimization/README.md) ([`betaflight_ARIESV3.elf`](../obj/main/betaflight_ARIESV3.elf), DS, BSP/SDK, Vendor Specs) | 20 Scored (**`7` Red, `8` Yellow, `7` Green Flags**) | Exposed **3-UART pinch** (`UART0` USB-only vs `UART1/2`), `REC BT-101` `SBUS/PPM/PWM` (no CRSF) vs uninverted `16550`, `MSP_WP` stubs ([`msp_protocol.h#L186`](../src/main/msp/msp_protocol.h#L186)), [`mavlink.c#L412`](../src/main/telemetry/mavlink.c#L412) `double` soft-float, [`system.c#L169`](../src/platform/ARIES/system.c#L169) `__udivdi3`, dead `__atomic_*_4`, `SPI3` `0x10200200` vs `0x10200100`, `RD ESC 25A` `50 Hz`/no-BEC, `FxMesh` `902–928 MHz`, missing Baro, and `+12.9 KB` `aries_probe.c` bloat. | 10-Phase Plan ([`06`](optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md)): Phases 1–2 (BOM/bench/`com9_betaflight_proxy.py`/Thin Probe), Phases 3–5 (`94.7–122.2 KB` flight / `89.5–117.0 KB` Lean-MSP cuts via `-msave-restore`, `common_pre.h`, `EEPROM 4096`, `mixTable`, `CLI/MSP`), Phases 6–10 (`I2C`/`ADS1015`/Baro/Compass/`PPM`/`UBX`/MAVLink/`Holds`/`5-WP`/`RTL`/`SPI3` §8.39 logger). | `save-restore.o` (`0` RVC/M-ext) + `target.h` `#undef`s save `-10,896 B` on 18 kept core files (`-748 B` on `aries_probe.c`), `.pg_registry` = `2,511 B` (`2,749 B` live in [`phase19.5.txt`](../tempfiles/olderfiles/phase19.5.txt)), reaching **`129.0–169.5 KB`** clean (**`130.2–171.7 KB` w/ Thin Probe**)! |
| **[OP1 (Opt Phase 01)](../logs/dev/opt_phase_01_setup_spi3_proxy.md)** | [`bsp_thejas32.h`](../src/platform/ARIES/include/platform/bsp_thejas32.h), [`build_verify.sh`](../src/test/unit/aries/build_verify.sh), [`scripts/com_proxy.py`](../scripts/com_proxy.py), [`com6_proxy_20261205_114405.txt`](../tempfiles/com6_proxy_20261205_114405.txt) | 4 Scored (**Code/Proxy/`17m24s` Soak PASS**) | `bsp_thejas32.h` lacked explicit `THEJAS32_SPI3_BASE` (`0x10200200UL`); `build_verify.sh` rejected `optimization/nidar-v2-2-footprint-and-nav`; `com9_betaflight_proxy.py` missed MSP frames split across 64 B USB/TEXT chunks (`cmd=116`); `[PENDING CONFIRMATION 1..5]` BOM/ESC bench runs still pending. | Added `THEJAS32_SPI0..3_BASE` (`0x10200200UL`), allowed optimization branch in `build_verify.sh`, and delivered [`scripts/com_proxy.py`](../scripts/com_proxy.py) (`proxy_logs/` per-run folders, stateful MSPv1/v2 CRC + `>2.2 s` stall `deque(maxlen=64)`, `MSP_DEBUG`/`[HBHEX]`/`[T2FRZ]`/`mcause`/MAVLink decoders, `--quiet-hex`). | **32/32 C++ + 4/4 `build_verify` + 7/7 `com_proxy` + 10/10 ELF + 10/10 audit PASS** (`229,500 B` ELF / `195,108 B` `.bin`, `0 B` delta); **`17m24s` silicon soak** (`36,038 / 36,038` MSP, `0` CRC errs, `230/230` `MSP_SET_MOTOR`, `U5` `1f:86:01`). |
| **[OP3 (Opt Phase 03)](../logs/dev/opt_phase_03_compiler_and_pruning.md)** | [`ARIES.mk`](../src/platform/ARIES/mk/ARIES.mk), [`target.h`](../src/platform/ARIES/target/ARIESV3/target.h), [`target.mk`](../src/platform/ARIES/target/ARIESV3/target.mk), [`system.c`](../src/platform/ARIES/system.c), [`rc.c`](../src/main/fc/rc.c), [`serial_uart_impl.h`](../src/main/drivers/serial_uart_impl.h), [`stub_drivers.c`](../src/platform/ARIES/stub_drivers.c) | 6 Scored (**`-40,118 B` SRAM + `6m19s` Silicon PASS**) | `common_pre.h` kept 16 unused racing/UI macros; `millis()` pulled `1,476 B` `__udivdi3`; `UART1/2` allocated `1024 B` TX rings; `__atomic_*_4` shims stayed linked; Configurator binary CLI queries (`\x02...\n\x03`) caused `50–55 ms` `maxLoopUs` spikes. | `-Os -msave-restore -fno-jump-tables` + `-flto-partition=one` (ISR `-mno-save-restore`), 16 `#undef`s + `#ifdef` guards, `USE_SINGLE_RC_RATE_ACTUAL`, pure 32-bit `millis()`, `1024/128/128` TX rings, gated `__atomic_*_4`, excluded 4 dead files. | **36/36 C++ + 11/11 Python + 10/10 ELF + 10/10 `build_verify.sh` PASS** (`189,466 B` clean / `157,760 B` `.bin`, `58,342 B` headroom); **`6m19s` soak ([`phase3.log`](../tempfiles/phase3.log))**: `54` `[HBHEX]`, `0` traps/stalls/CRC errs, `336` `MSP_SET_MOTOR`, `MSP_REBOOT` `.noinit` persistence verified. |
| **[OP4 (Opt Phase 04)](../logs/dev/opt_phase_04_pg_eeproms_profiles_quad_mixer.md)** | [`common_pre.h`](../src/main/target/common_pre.h), [`rc_modes.h`](../src/main/fc/rc_modes.h), [`target.h`](../src/platform/ARIES/target/ARIESV3/target.h), [`config.h`](../src/platform/ARIES/target/ARIESV3/config.h), [`target.mk`](../src/platform/ARIES/target/ARIESV3/target.mk), [`mixer.c`](../src/main/flight/mixer.c), [`mixer_init.c`](../src/main/flight/mixer_init.c) | 5 Scored (**`-21,164 B` SRAM + `4m45s` Silicon PASS**) | `common_pre.h`/`rc_modes.h` hardcoded `3/6/3` profiles + `20` aux slots without `#ifndef`, forcing `EEPROM_SIZE 8192`; `rc_adjustments.c` & generic multi-rotor/servo mixer bloated `.text`/`.rodata`. | `#ifndef` guards + `1/1/1` profiles + `10` aux slots + `EEPROM_SIZE 4096` (`1,235 B` serialized), `#undef USE_RC_ADJUSTMENTS` + guarded callers, `#define USE_QUAD_MIXER_ONLY` direct `M0..M3` `mixTable()`. | **38/38 C++ (`432`-pt Quad-X oracle) + 11/11 Python + 10/10 ELF + 10/10 `build_verify.sh` PASS** (`168,302 B` clean / `144,212 B` `.bin`, `79,506 B` headroom); **`285.4 s` soak ([`phase4.log`](../tempfiles/phase4.log))**: `42` `[HBHEX]`, `0` traps/stalls/CRC errs, `1/1/1` in `MSP_STATUS_EX`, `116` `MSP_SET_MOTOR` / `1,864` Quad-X echoes. |
| **[OP5 (Opt Phase 05)](../logs/dev/opt_phase_05_flight_mode_cli_msp_split.md)** | [`ARIES.mk`](../src/platform/ARIES/mk/ARIES.mk), [`target.h`](../src/platform/ARIES/target/ARIESV3/target.h), [`target.mk`](../src/platform/ARIES/target/ARIESV3/target.mk), [`common_pre.h`](../src/main/target/common_pre.h), [`msp.c`](../src/main/msp/msp.c), [`msp.h`](../src/main/msp/msp.h), [`msp_serial.h`](../src/main/msp/msp_serial.h), [`msp_box.h`](../src/main/msp/msp_box.h) | 5 Scored (**`121.7 KB` / `93.7 KB` + `5m29s` Silicon PASS**) | `unit/platform.h` lacked `USE_MSP`; `USE_CLI` + `MSP` consumed `74.6 KB` and Configurator `\x02` CLI probes spiked `maxLoopUs` to `54 ms`. | `ARIES_FLIGHT_MODE` (`BENCH \| LEAN_MSP \| MAVLINK_ONLY`), `USE_MSP_LEAN` 17-handler trim, `#ifndef USE_MSP` inline stubs, 8 KB `.stack` kept, `has_strtoll` audit guard. | **39/39 C++ + 11/11 Python + 10/10 ELF + 10/10 `build_verify.sh` PASS** (`121,738 B` `LEAN_MSP` / `93,658 B` `MAVLINK_ONLY`, `154,150 B` free); **`329.1 s` soak ([`phase5.log`](../tempfiles/phase5.log))**: `47` `[HBHEX]`, `0` faults, **`maxLoopUs <= 3,694 us`**, `109` motor sweeps. |
| **[OP6 (Opt Phase 06)](../logs/dev/opt_phase_06_i2c_sensors_and_ads1015.md)** | [`bus_i2c_aries.c`](../src/platform/ARIES/bus_i2c_aries.c), [`adc_aries.c`](../src/platform/ARIES/adc_aries.c), [`compass_lis3mdl.c`](../src/main/drivers/compass/compass_lis3mdl.c), [`compass.c`](../src/main/sensors/compass.c), [`common_post.h`](../src/main/target/common_post.h), [`target.h`](../src/platform/ARIES/target/ARIESV3/target.h) | 5 Scored (**`I2C2 ADS1015` Live + `240 s` Silicon PASS; Flags Logged**) | `LIS3MDL` lacked `\| 0x80`; `compass.c` missed `LIS3MDL` PG & arg type; `aries_probe.c` `uartIdle` missed TX ring (`29x` `[BAD CRC MSP1]`); Configurator Pilot Name missing & Frequency note flagged. | Check TX ring emptiness in `aries_probe.c`; lock provisional `BMP388`, `LIS3MDL`, and PDB scaling (`110`/`400`) on physical external hardware. | **9/9 Phase 6 C++ + 37/37 GTest + 11/11 Python + 10/10 ELF + 10/10 `build_verify.sh` PASS** (`186,790 B` `BENCH` / `139,678 B` `LEAN_MSP` / `110,346 B` `MAVLINK_ONLY`); **`240 s` silicon ([`phase6.log`](../tempfiles/phase6.log))**: `0` traps, **`i2c2Err=0`** (`ADS1015` live), **`i2c0Err=2`** (boot NACK-safe). |
| **[OP7 (Opt Phase 07)](../logs/dev/opt_phase_07_gnss_ppm_pwm_and_probe_fix.md)** · [Test Plan](../logs/dev/opt_phase_07_unit_test_plan.md) · [Forensics](../logs/dev/opt_phase_07_configurator_save_forensics.md) | [`gps.c`](../src/main/io/gps.c), [`aries_probe.c`](../src/platform/ARIES/aries_probe.c) | 3 Scored (**Host, ELF & `phase7.1.log` PASS; Wiring `[PENDING CONFIRMATION 1..3]`**) | `UBLOX_parse_gps()` UBX bounds + `gpsUnixSecondsToDateTime()` `0` `__divdi3`/`__moddi3`; `ariesProbeUart0Idle()` TX-ring guard eliminated `[HBHEX]` MSP splicing (`0` `BAD CRC`, save/reboot PASS on 1st try); `12` `[STRAY 0x02]` CLI probes latched `maxLoopUs` (`48240`/`65535`) & transient `10 ms` `i2c2Err` bursts in `BENCH`. | Confirm `[PENDING CONFIRMATION 1..3]` (`USE_GPS`, `USE_RX_PPM`, `RX_PPM_PIN`, `DEFAULT_MOTOR_PWM_RATE`, GNSS baud, Bank 1 EXTI-to-PPM adapter) before wiring `target.h` / `target.mk`. | **42/42 C++ (`6/6` `aries_phase7_nav_pvt`, `5/5` `aries_phase7_ppm`, `28/28` `aries_pwm_motor`, `21/21` `aries_uart_hw`, `8/8` `aries_msp_cli_full_protocol`, `7/7` `aries_thin_probe`, `14/14` `aries_target_config`) + 11/11 Python + 10/10 ELF + 10/10 `build_verify.sh` PASS** (`186,790 B` `BENCH` clean / `161,388 B` `.bin`, `187,930 B` / `162,504 B` probe); **`phase7.1.log` (`45,642` lines)**: **`0` `BAD CRC`**, `0` `[T2FRZ]`, `37` `[HBHEX]` (`ok=1`, `minSp=0x0022FD50`), `Aircraft name: Hello` persisted on 1st try. |
| **[OP8 (Opt Phase 08)](../logs/dev/opt_phase_08_mavlink_and_mission_staging.md)** · [Test Plan](../logs/dev/opt_phase_08_unit_test_plan.md) · [Bench Fix Plan](../logs/dev/opt_phase_08_bench_fix_plan.md) · [Wire Script](../scripts/phase8_mavlink_test.py) | [`mavlink.c`](../src/main/telemetry/mavlink.c), [`mavlink_mission.c`](../src/main/telemetry/mavlink_mission.c), [`telemetry.c`](../src/main/telemetry/telemetry.c), [`pg/msp.c`](../src/main/pg/msp.c), [`config.c`](../src/main/config/config.c), [`tasks.c`](../src/main/fc/tasks.c), [`target.h`](../src/platform/ARIES/target/ARIESV3/target.h), [`target.mk`](../src/platform/ARIES/target/ARIESV3/target.mk) | 6 Scored (**Host, Real PG/`.noinit` Boot & Temp `UART0` MAVLink Build PASS; Live Flash Pending**) | `cmdParamToUint32()` `(double)` pulled `__df*`; `mavlinkSerialWrite()` fragmented frames; `target.h` unconditionally set `MSP_UART`, `pg/msp.c:60` claimed port 0 without `USE_MSP`, and `.noinit` `BENCH` retention hid `FEATURE_TELEMETRY`/`UART0`; **IMPORTANT (TEMPORARY BENCH PORT):** `MAVLINK_ONLY` temporarily routes MAVLink v2 over **`UART0` (`115200`)** (`USE_GPS`/`USE_FLIGHT_PLAN` absent; `MAX_WAYPOINTS=30` vs 5-WP fixture). | **Revert temporary `UART0` MAVLink override + `.noinit` recovery helper** once `[PENDING CONFIRMATION 1..3]` locks airborne `TARANG` (`UART1`/`UART2`) + `USE_GPS` + `USE_FLIGHT_PLAN`. | **9/9 C++ targets (`3/3` `aries_phase8_mavlink_boot`, `17/17` `aries_phase8_mavlink`, `29/29` `telemetry_mavlink_mission`, `14/14` `aries_target_config`, `6/6` `aries_phase5_opt`, `42/42` `serial_feature_map`) + 29/29 Python (`18/18` `aries_phase8_bench`, `7/7` `aries_com_proxy`, `4/4` `aries_build_verify_script`) + `10/10` ELF + `build_verify.sh` PASS** (`MAVLINK_ONLY` `UART0` Temp `130,026 B` SRAM / `104,004 B` `.bin`, SHA-256 `39e8a97c...ed3f`, `0` MSP/CLI/`__df*`/`c.`; `LEAN_MSP` `139,678 B`; Clean `BENCH` `186,790 B`). |
| **[OP9 (Opt Phase 09)](../logs/dev/opt_phase_09_nav_estimator_holds_and_failsafe.md)** · [Guide](../logs/dev/opt_phase_09_implementation_guide.md) | [`flight_plan_nav.c`](../src/main/flight/flight_plan_nav.c), [`position.h`](../src/main/flight/position.h), [`alt_hold_multirotor.h`](../src/main/flight/alt_hold_multirotor.h), [`pos_hold_multirotor.h`](../src/main/flight/pos_hold_multirotor.h), [`target.h`](../src/platform/ARIES/target/ARIESV3/target.h), [`phase8_mavlink_test.py`](../scripts/phase8_mavlink_test.py), [`aries_phase9_rate_and_nav_unittest.cc`](../src/test/unit/aries_phase9_rate_and_nav_unittest.cc) | 6 Scored (`Host, 25/50 Hz, Client Fix, BENCH Capture & Dry-Run 205.5 KB PASS; MAVLINK_ONLY Retest Pending`) | `onWaypointReached()` lacked `fp.state != FP_NAV_TARGETING` (`116/117`); [`phase8_mavlink_test.py`](../scripts/phase8_mavlink_test.py) lumped `02 03` CLI delimiters with `[HBHEX`/`[T2FRZ`; [`mavlink_logs_phase9.log`](../tempfiles/mavlink_logs_phase9.log) received `02 03` (MSP/CLI board state); activating `ENABLE_FLIGHT_PLAN=1` needs `flight/flight_plan_capture.c`. | Separated `_hbhex_seen`/`_t2frz_seen`/`_cli_marker_seen` in `Suite`; kept `50 Hz` in `ARIESV3/target.h`; verify exact Phase 9 `MAVLINK_ONLY` flash SHA-256 (`28e50673...`) and boot cleanly on `COM9` (Phase 8 & Phase 9 binaries differ only in `desiredPeriodUs` `10->20 ms`). | **520/520 across `17/17` C++ suites** (`117/117` `flight_plan_nav`, `36/36` `position_estimator`, `75/75` `poshold`, `3/3` `aries_phase9_rate_and_nav` at `25/50 Hz`) **+ 30/30 Python (`19/19` bench) + `build_verify.sh` 10/10 + `aries_elf_invariants` 10/10 PASS**; **Dry-Run `MAVLINK_ONLY + Phase 9`**: `205,514 B` SRAM (`42,294 B` free); [`betaflight_logs_phase9.log`](../tempfiles/betaflight_logs_phase9.log) `BENCH` verified (`20/20` motors). [Capture analysis](../logs/dev/opt_phase_09_nav_estimator_holds_and_failsafe.md#7-phase-9-host-bench-capture) · [MAVLink bench fix guide](../logs/dev/opt_phase_09_mavlink_bench_fix_guide.md) Phase 9.1 verified temporary UART0 MAVLink in all three sessions with 854 valid frames and zero CRC failures or sequence gaps. The flashed hash, GPS telemetry, and mission transfer remain pending. [Retest result](../logs/dev/opt_phase_09_nav_estimator_holds_and_failsafe.md#phase-91-retest-result) |
| **[OP10 (Opt Phase 10)](../logs/dev/opt_phase_10_spi3_flight_logger_and_signoff.md)** · [Test Plan](../logs/dev/opt_phase_10_unit_test_plan.md) · [Guide](../logs/dev/opt_phase_10_implementation_guide.md) · [Fix Plan](../logs/dev/opt_phase_10_configurator_fix_plan.md) · [Batches 2 & 4](../logs/dev/opt_phase_10_audit_batches_2_4_remediation.md) · [Wire Script](../scripts/phase8_mavlink_test.py) | [`bus_spi_aries.c`](../src/platform/ARIES/bus_spi_aries.c), [`spi3_flash_aries.c`](../src/platform/ARIES/spi3_flash_aries.c), [`aries_logger.c`](../src/main/flight/aries_logger.c), [`aries_logger_task.c`](../src/main/flight/aries_logger_task.c), [`mavlink_log.c`](../src/main/telemetry/mavlink_log.c), [`mavlink.c`](../src/main/telemetry/mavlink.c), [`tasks.c`](../src/main/fc/tasks.c), [`init.c`](../src/main/fc/init.c), [`core.c`](../src/main/fc/core.c) | 11 Scored (**Updated 4-Pair Deliverables, Batches 1–4 Remediated, Host & Verifier PASS; Live Flash + Gyro/ESC Bench Pending**) | `bus_spi_aries.c` aliased unmapped controllers; `USE_FLASHFS`/`USE_BLACKBOX` forbidden (`target_config`); bare-board `COM9` earlier hit `NOGYRO BOOTGRACE` (`LOG_ENTRY {num_logs:0}`); `#undef USE_GPS`/`USE_FLIGHT_PLAN` remain gated pending `[PENDING CONFIRMATION 1..3]`; Post-Phase-10 Batches 1–4 (`RUN-1..5`, `NAV-1..8`, `DRV-1..8`, `TEL-1..8`) all remediated. | Flash updated [`betaflight_ARIESV3_bench.bin`](../tempfiles/phase_10/betaflight_ARIESV3_bench.bin) / [`betaflight_ARIESV3_mavlink_only.bin`](../tempfiles/phase_10/betaflight_ARIESV3_mavlink_only.bin) (allowing ~20–30 s on first empty-flash cold boot for `256 B` blank-tail scan under `500 us` cap) with attached Header J1 gyro to verify `WHO_AM_I != 0`, motor permutation, warm reset timing, stack watermark, and non-empty `SPI3` `LOG_DOWNLOAD` (`--log-only`), then reclaim temporary `UART0` MAVLink + enable Ph9 nav once `[PENDING CONFIRMATION 1..3]` locks. | **`65/65` C++ (`1,270/1,270` cases)** + **`54/54` Python** (`10/10` `aries_elf_invariants`, `6/6` `Phase10ArtifactTest` incl. non-empty `taskStackCheck` `160/128 B`, `6/6` `AriesBuildVerifyScriptTest`, `24/24` `AriesPhase8BenchTest`, `8/8` `AriesComProxyTest`) + **`8/8` [`SHA256SUMS`](../tempfiles/phase_10/SHA256SUMS)** + **`build_verify.sh` `10/10` across all 5 profiles** (`bench` `199,226 B`/`170,800 B` `6f7fe524...`, `bench_thin_probe` `200,314 B`/`171,864 B`, `mavlink_only` `147,038 B`/`117,432 B` `c037b78c...`, `mavlink_only_thin_probe` `147,902 B`/`118,264 B`, `LEAN_MSP` `152,134 B`/`124,100 B`; `0` RVC by hex-width & `c.*`, `0` M-ext, `0` FPU, `0` double-float). [Signoff](../logs/dev/opt_phase_10_spi3_flight_logger_and_signoff.md#phase-10-audit-batch-2--batch-4-remediation-sign-off) · [Batches 2 & 4](../logs/dev/opt_phase_10_audit_batches_2_4_remediation.md) |
| **[E18](codebase_evaluations/18_EVAL_ARIES_FLIGHT_AND_RUNTIME_AUDIT.md)** | [Batch 3 flight audit](../logs/dev/phase_10_audit_batch_3_navigation_flight_control_failsafe.md) · [Batch 1 runtime audit](../logs/dev/phase_10_audit_batch_1_memory_runtime_build.md) · [Remediation signoff](../logs/dev/opt_phase_10_spi3_flight_logger_and_signoff.md#phase-10-audit-batch-1--batch-3-remediation-sign-off) | 5 scored (**Remediated: 9–10/10**) | Failed gyro reads reached controller, analog motor protocols/permutation mismatched backend, rescue could lose/retain wrong plan, runtime PID cap could be bypassed, and verifier/LTO stack checks missed aliased/elided cases. | All 13 findings (`RUN-1..5`, `NAV-1..8`) fixed in C, `build_verify.sh`, and test suites while preserving zero-struct motor defaults & failsafe stub interfaces. | **`62/62` C++ (`1,197/1,197` cases)** + **`54/54` Python** + **`5` builds `build_verify.sh` `10/10`** + **`8/8` `SHA256SUMS`** verified; physical attached-gyro/ESC/warm-reset/stack bench checks remain pending user. |
| **[E19](codebase_evaluations/19_EVAL_ARIES_DRIVERS_TELEMETRY_STORAGE_AUDIT.md)** | [Batch 2 driver audit](../logs/dev/phase_10_audit_batch_2_drivers_sensors_board_integration.md) · [Batch 4 telemetry audit](../logs/dev/phase_10_audit_batch_4_telemetry_configuration_logging.md) · [Implementation guide](../logs/dev/opt_phase_10_audit_batches_2_4_implementation_guide.md) · [Regression baseline](../logs/dev/phase_10_audit_batches_2_4_regression_tests.md) · [Remediation signoff](../logs/dev/opt_phase_10_audit_batches_2_4_remediation.md) | 5 scored (**Remediated & D5 Re-Verified: 9–10/10**) | Stale/failed ADC masked drops, shared I2C clients overwrote errors/pre-TX flags (and initial `DRV-7` pre-step timeout + `adcLastPollUs` throttle caused 344 ready-phase I2C2 aborts in `i2c_betaflight.log`), SPI0 ignored transfer failures, motor/EXTI/UART ops risked partial pin/ISR state, and SPI3 logger lacked deferral/budget/cursor/erase safety, mission truthfulness, MSP idle timeout, and same-board PG migration. | All 16 findings (`DRV-1..8`, `TEL-1..8`) + Step D5 `I2C2`/`ADC` late-poll fix implemented cleanly (`I2C_TIMEOUT_US` first, step attempt before `THEJAS32_I2C_STEP_TIMEOUT_US`, `adcLastPollValid`/`adcBackoffActive` active service before `1,500 us` gate). | **`74/74` C++ runs (`73` unique targets, `1,264/1,264` cases incl. `62/62` focused)** + **`54/54` Python** + **`6` builds `build_verify.sh` `10/10`** + **`8/8` `SHA256SUMS`** verified; post-D5 silicon confirmation, sensor fault, EEPROM migration, and armed SPI3 extraction runs remain pending user. |
| **[ER8 receiver bench](../logs/dev/phase_10_er8_uart1_bench.md#10-timestamped-follow-up-capture)** | [Standalone UART1 capture](../src/platform/ARIES/bench/er8_uart1_capture.cpp) · [Host decoder](../scripts/er8_uart1_capture.py) | [9–10/10](../logs/dev/phase_10_er8_uart1_bench.md#7-decision-scoring-and-remaining-verification) | The first proxy run opened COM9 at 115200 baud and yielded zero valid records. | Open COM9 at 576000 baud for the standalone receiver image. Failsafe and the full Betaflight Receiver tab remain separate tests. | Four COM9 captures verified 17,009 RC frames and 692 link-statistics frames. The latest capture recorded changes on CH1–CH4. CH5–CH16 stayed fixed within the captured windows. |
| **[USB MAVLink and Mission Planner](../logs/dev/phase_10_mavlink_usb_bench.md)** | [UART0 profile](../src/platform/ARIES/target/ARIESV3/target.h#L309) · [MAVLink dispatch](../src/main/telemetry/mavlink.c#L903) | 8–10/10 | Mission Planner repeatedly requested the parameter list. The dispatcher lacks the handler, and the UART0 MAVLink profile excludes MSP. | Use background parameter download for telemetry-only Mission Planner startup. USB Configurator uses the ER8/M10 BENCH build. | 117,996 B BIN, 151,706 B SRAM, zero compressed instructions, 78 host tests, 11 applicable ELF checks, and all 10 build audits pass. Three Mission Planner logs verify USB telemetry and command replies, with 57 list requests and zero parameter replies. Three Configurator API-version requests received zero MSP replies. |
| **[Combined M10 and USB MAVLink](../logs/dev/phase_10_m10_mavlink_combined.md)** | [Target options](../src/platform/ARIES/mk/ARIES.mk#L61) · [Boot recovery](../src/main/config/config.c#L220) · [Serial validator](../src/main/io/serial.c#L470) | 9–10/10 | The original build rejected the pairing, and the serial validator required MSP even in an MSP-free build. | Enable the combined opt-ins and reuse the tested M10 defaults and UART assignments on warm uploads. | 179 C++ cases, 40 Python cases, 12 ELF checks, and all 10 build audits pass. 131,140 B BIN and 165,734 B SRAM with zero compressed instructions. The Dec 16 capture identified the older MSP probe from its build stamp. A combined-image capture is pending. |
| **[Combined Configurator profiles](../logs/dev/phase_10_configurator_cli_profiles.md)** | [Build option](../src/platform/ARIES/mk/ARIES.mk#L63) · [Target CLI guard](../src/platform/ARIES/target/ARIESV3/target.h#L293) | 9–10/10 | Full BENCH previously required CLI. LEAN_MSP also trims MSP commands. | Add a BENCH CLI opt-out that preserves the drivers and MSP transport. | 60 C++ and 34 Python cases pass. Both binaries have zero compressed instructions and pass 10 build and 12 ELF checks. The [Configurator-only COM9 capture](../logs/dev/phase_10_configurator_cli_profiles.md#6-configurator-only-physical-capture-on-december-16) confirms the build stamp, MSP handshake, and save/reboot sequence. A subsequent GCS connection received zero board MAVLink packets, as expected for USB MSP. The CLI-enabled physical test remains pending. |
| **[Concurrent Configurator and MAVLink bench](../logs/dev/phase_10_dual_usb_bench.md)** | [USB serial router](../src/main/io/serial_usb_mux.c) · [Host proxy](../scripts/com_proxy.py) · [MAVLink handler](../src/main/telemetry/mavlink.c) | 9–10/10 | Earlier profiles each allocated UART0 to one ground protocol. The GCS had no parameter-list response. | One firmware routes both framed protocols on the existing USB UART. Mission Planner receives three read-only build identifiers. The M10/GPS, ER8, IMU, compass, barometer, PWM, ADC, and logger remain on the current interfaces. | 166,884 B BIN, 204,218 B linked SRAM, zero RVC. The [physical capture](../logs/dev/phase_10_dual_usb_bench.md#8-physical-com9-result) verifies MSP replies alongside 28 vehicle heartbeats during Configurator use, followed by all three Mission Planner parameter replies. The two client sessions were sequential. Concurrent sockets passed the host check. |
| **[Split UART1 57600 & raw probe](integration_testing/03_UART1_MAVLINK_TELEMETRY_BENCH_SESSION.md)** *(branch `optimization/uart1-mavlink-raw-probe`, `6f2f8caa7`)* | [Serial router](../src/main/io/serial.c) · [Config recovery](../src/main/config/config.c) · [UART1 driver](../src/platform/ARIES/serial_uart_aries.c) | 9–10/10 | Split `UART0` MSP + `UART1` MAVLink hit `serial.c` mux hijack, `.noinit` `extra2=0` silencing, swapped `J2` wires, and PC Ground SiK baud mismatch. | Keep experimental code on dedicated branch `optimization/uart1-mavlink-raw-probe`: guard `BENCH_DUAL_USB` muxing (`MSP_UART == MAVLINK_TELEMETRY_UART`), recover `extra2=2`, add opt-in raw `UART1` probe, and verify loopback + SiK on silicon. | `6/6` probe, `55/55` C++ suites, `60/60` Python, `168,248 B` release (`10/10` + `11/11` ELF), `170,460 B` (`0` RVC) probe pass. Hardware captures verified `95,117 B` `1:1` TX, `7,493 B` `J2_13<->J2_15` loopback (`err=0`), and `265/265` Air SiK `RADIO_STATUS` @ `57600` (`err=0`); user confirmed PC Ground SiK wrong baud. |
| **[A20](code_audit/20_ARIES_RUNTIME_CONCURRENCY_AUDIT/README.md)** | [Batch 1 interrupts and timing](code_audit/20_ARIES_RUNTIME_CONCURRENCY_AUDIT/01_INTERRUPTS_AND_TIMING.md) | Four timing decisions scored | SPI3 page transfers exceed the gyro scheduling window, Timer 1 reloads carry ISR latency forward, the optional Timer 2 ISR polls UART0, and the scheduler tests background admission against the elapsed release. | Findings recorded for the implementation owner. | Six existing host suites pass. Physical timing is unmeasured. |
| **[A20 Batch 2](code_audit/20_ARIES_RUNTIME_CONCURRENCY_AUDIT/02_PROGRESS_AND_CONTENTION.md)** | Serial, scheduler, I²C0, and MAVLink | Five progress decisions scored | GPS passthrough can wait on its own TX service. Serial TX waits hold the foreground. A rejected task can defer smaller tasks. I²C0 has no fair handoff. MAVLink urgent frames wait behind bulk TX. | Findings recorded for the implementation owner. | Eight existing host suites pass. Contention paths were audited in source. |
| **[A20 Batch 3](code_audit/20_ARIES_RUNTIME_CONCURRENCY_AUDIT/03_SHARED_STATE_AND_ATOMICITY.md)** | UART rings and line status, gyro EXTI scheduler, and I²C completion history | Four shared-state decisions scored | Ring snapshots can wrap between loads. A TX readiness check can clear RX errors. The gyro EXTI threshold can expire early at counter wrap. I²C completion history can lose an unclaimed success. | Findings recorded for the implementation owner. | Nine existing host suites pass. New findings are source-backed. |
| **[A20 Batch 4](code_audit/20_ARIES_RUNTIME_CONCURRENCY_AUDIT/04_ORDERING_AND_VISIBILITY.md)** | Gyro EXTI timing, CRSF statistic expiry, UBX baud detection, and I²C STOP | Four ordering decisions scored | The scheduler can mix gyro event epochs. A CRSF timeout can replace fresh statistics. Old UBX responses can survive a baud change. I²C abort can publish idle before STOP acknowledgment. | Findings recorded for the implementation owner. | Nine existing host suites pass. Archived ELF confirms compiler order for gyro timing and the previously reported CRSF mailbox race. |
| **[A20 Batch 5](code_audit/20_ARIES_RUNTIME_CONCURRENCY_AUDIT/05_GPIO_BUS_AND_DMA.md)** | PA22 GPIO, I²C compass, SPI0 IMU, SPI3 logger, and DMA | Three GPIO and bus decisions scored | Concurrent PA22 toggles can lose a transition. The IST8310 can publish a sample without a successful read. IMU initialization can proceed after a failed SPI configuration write. | Findings recorded for the implementation owner. | Seven existing host suites pass, totaling 140 tests. The audited ARIES paths use no active DMA transfers. |
| **[A20 Batch 6](code_audit/20_ARIES_RUNTIME_CONCURRENCY_AUDIT/06_POWER_UP_AND_RESET.md)** | Software reset, SPI3 log recovery and close, and I²C reinitialization | Three reset decisions scored | An erased gap can hide committed logs. Reboot can precede the closing log's commit. Warm reset drops active I²C software state without closing the bus phase. | Findings recorded for the implementation owner. | Ten host suites pass, totaling 166 tests. Two isolated host checks reproduce the logger failures. I²C wire behavior remains unverified. |
| **[A20 Batch 7](code_audit/20_ARIES_RUNTIME_CONCURRENCY_AUDIT/07_STACK_FALSE_SHARING_AND_THRASHING.md)** | Stack margin and scan, probe telemetry, SPI0 recovery, and gyro sample accounting | Five stack and repeated-work decisions scored | The 256-byte warning margin is smaller than one 304-byte UART1 interrupt chain. The probe misses deeper frames. The checker rescans untouched stack. SPI0 repeats recovery under persistent faults. The gyro caller counts failed reads in downsampling. | Findings recorded for the implementation owner. | Thirteen existing host suites and four ELF checks pass. An isolated host check reproduces stale gyro sample accounting. No physical overflow was established. |
| **[A20 Batch 8](code_audit/20_ARIES_RUNTIME_CONCURRENCY_AUDIT/08_RECEIVER_LATENCY_AND_FAILSAFE.md)** | ER8/CRSF receiver, UART1, scheduler, PID input, and failsafe | Six receiver timing decisions scored | UART1 rearm follows serial polling. The frame mailbox can change during decode. Cooperative RX stages defer PID input. Processing time can extend loss timers. AUX and stick actions have additional timing offsets. Partial CRSF frames can refresh held channels. | Findings recorded for the implementation owner. | Nine existing host suites pass. End-to-end delay remains unmeasured. |
| **[A20 Remediation](../logs/dev/runtime_concurrency_audit_remediation.md)** | Batches 1–8 (`36/36` findings) across logger, PWM, probe, scheduler, serial, I²C, SPI0, CRSF, RX, failsafe, stack | 9.5/10 TDD; host/ELF verified | All 36 findings reproduced via TDD Step 1 and fixed incrementally with zero regressions (`AuditTel3`, `TriggerWriteFailureRetries`, single-LSR noise tracking preserved). | Residual: `spi3_flash_aries.c` per-byte `4096`-iter guard deferred pending clock-advancing MMIO hook. | All batch host suites, `20/20` Python, `11/11` ELF invariants, and `10/10` `build_verify.sh` pass (`204,406 / 247,808 B`, `171,460 B` `.bin`, `0` RVC); host flash pending. |
| **[A21 Batch 1](code_audit/21_ARIES_HARDWARE_DECOUPLING_AUDIT/01_GNSS_AND_COMPASS.md)** | Holybro M10 GNSS, IST8310 and LIS3MDL, UART2 and I²C0 | Seven replacement boundaries scored | The M10 switch ties together two devices, GNSS protocol policy, output features and saved UART settings. The compass paths have retained-settings and completion-result dependencies. | The report maps independent replacement scenarios and their acceptance checks. | Eleven existing host suites pass, totaling 113 tests. Archived artifacts corroborate the two existing driver selections. |
| **[A21 Batch 2](code_audit/21_ARIES_HARDWARE_DECOUPLING_AUDIT/02_IMU_AND_BAROMETER.md)** | ICM-42688P, BMP388, SPI0/EXTI and I²C0 | Seven replacement boundaries scored | A gyro setup failure can follow successful detection. BMP388 detection ignores factory trim and setup failures. Replacement timing depends on actual gyro rate, SPI/EXTI constraints, and barometer conversion cadence. | Four replacement scenarios map what to reuse and what to implement after decoupling. | Twelve host suites pass, totaling 179 tests. An archived ELF contains both driver families. |
| **[A21 Batch 3](code_audit/21_ARIES_HARDWARE_DECOUPLING_AUDIT/03_RC_RECEIVER_AND_TELEMETRY.md)** | RadioMaster ER8, SiK radio, CRSF and MAVLink serial paths | Nine replacement boundaries scored | The two physical UART1 bench configurations conflict. Shared failsafe timing loses the frame-time epoch on microsecond wrap, and partial CRSF updates can extend stale primary channels. MAVLink radio profiles depend on mux routing, saved stream rates, and port capacity. | Five replacement scenarios map existing logic and new implementation effort. | Nineteen host suites pass, totaling 359 tests including three test-command rechecks. Separate ER8 and SiK bench evidence is recorded in the report. |
| **[A21 Batch 4](code_audit/21_ARIES_HARDWARE_DECOUPLING_AUDIT/04_BATTERY_SENSING_AND_ESC_OUTPUT.md)** | ADS1015 on I²C2, INA219 on I²C0, battery policy and Timer 1 standard PWM | Ten replacement boundaries scored | Source selection hides the physical voltage monitor, INA219 unavailability can clear battery state while armed, and elapsed current integration can span a missing interval. PWM cadence and motor count depend on command tick timing and GPIO resolution. | Five replacement scenarios estimate which acquisition and output logic carries over and how much code to add. | Eight host suites pass, totaling 138 tests. Historical captures verify communication and motor commands, with pin-level PWM timing still unmeasured. |
| **[A21 Batch 5](code_audit/21_ARIES_HARDWARE_DECOUPLING_AUDIT/05_USB_BRIDGE_FLASH_AND_STATUS_LED.md)** | CP2102N via UART0, AT25SF161 via SPI3, and PA22 status LED | Ten replacement boundaries scored | NOR geometry and timing sit in the logger, erased-tail scanning delays readiness, append capacity omits an in-flight frame, and freeze indication is fixed to PA22. | Five replacement scenarios estimate reused firmware and host logic and implementation effort. | Thirteen suites pass, totaling 260 tests. Archived bench records show USB traffic and a log-list response; physical nonempty log persistence was outside that capture. |
| **[A21 Strategy](code_audit/21_ARIES_HARDWARE_DECOUPLING_AUDIT/06_DECOUPLING_AND_NO_HW_REGRESSION_STRATEGY.md)** | Batches 1–4 decoupling & no-hardware regression strategy (Batch 5 frozen) | 6 decisions scored (9–9.5/10) | Defines declarative per-slot registry (`gps`/`mag`/`imu`/`baro`/`rx`/`telem`/`vbat`/`curr`/`esc`), zero `m10.c` fork, and three-layer placement to eliminate `ARIES_M10_GPS_BENCH` leakage and avoid liar mocks. | Two-phase test lock, real-seam/Width×Depth/`gcov`/differential/fuzz/sanitizer/`-fstack-usage`/ELF matrix, `tempfiles/` proxy-log replay, `BEHAVIOR_FIX(<ID>)` revertable ledger, and Week-2 bench checklist. | **Batches 1–4 complete & bare-board PASS** (`03ef5e387`..`9cb7dc1b3`); Batch 5 frozen. |
| **[A21 Batch 1 Impl](../logs/dev/decoupling_batch_1_gnss_compass.md)** | `ARIES_GPS`/`ARIES_MAG` registry, `build_aries.py`, 6 `BEHAVIOR_FIX` commits | 4 decisions scored (9–10/10) | Removes `ARIES_M10_GPS_BENCH` from `src/main/{io,pg}/gps.c`; fixes `GNSS-MAG-01/03/06/07`, `B1-NEW-01/02` in separate `git revert`-able commits. | Combined ELF `1,293 -> 1,293` symbols; only `busBusy` (`-20 B`), `ensureUsbBenchTelemetryConfig` (`+72 B`), `ist8310Init` (`+16 B`) changed. | `66/66` C++ (`905/905`), `62/62` Batch 1/proxy Python, 6 firmware builds (`175,300 B` `.bin`, `0` RVC), and bare-board `com9_20261221_162639_proxy.log` (`44/44` `ok=1`, Save/Reboot) pass; peripheral wire checks pending HW. |
| **[A21 Batch 2 Impl](../logs/dev/decoupling_batch_2_imu_barometer.md)** | `ARIES_IMU`/`ARIES_BARO` registry, `--imu`/`--baro`, 4 `BEHAVIOR_FIX` commits | 4 decisions scored (9.5–10/10) | Fixes `HD2-02` (checked reset/init), `HD2-04` SPI `DIV_128..2048`, `HD2-05` (ID/trim/OSR/`busError`), `HD2-07` (deferred EOC EXTI); keeps `exti_aries.c` Erratum 6 intact. | Combined ELF `1,293 -> 1,291` symbols (`spiWriteReg` removed); `none+none` saves `12.75 KB`. | `67/72` C++ (`949` PASS, `0` regressions), `11/11` B1 Python, 6 builds (`175,444 B` `.bin`, `0` RVC), and bare-board `com9_20261221_165131_proxy.log` (`53/53` `ok=1`) pass; IMU/baro wire checks pending HW. |
| **[A21 Batch 3 Impl](../logs/dev/decoupling_batch_3_rc_telemetry.md)** | `ARIES_RX`/`ARIES_TELEM` registry, `--rx`/`--telem`, `HD3-01/03/08`, `B3-NEW-01` | 4 decisions scored (9.5–10/10) | Fail-fast `UART1` conflict gate (`crsf`+`mavlink_uart1`), full `sbusFrameData` reset, 1 Hz `HEARTBEAT` floor when `extra2_rate==0`. | B2→B3 ELF diff: `0` added/removed, only `configureMAVLinkOutputMessagesIntervals` (`72→96 B`). | `69/72` C++ (`951` PASS, `0` regressions), `42/42` Python, 5 builds (`175,468 B` `.bin`, `0` RVC), and bare-board `com9_20261221_170858_proxy.log` (`43/43` `ok=1`, `0` stalls, `180` HBs, Save/Reboot) pass; ER8/SiK pending HW. |
| **[A21 Batch 4 Impl](../logs/dev/decoupling_batch_4_battery_esc.md)** | `ARIES_VBAT`/`ARIES_CURR`/`ARIES_ESC` registry, `--vbat`/`--curr`/`--esc`, `HD4-03/04/05/06/07/09`, `B4-NEW-01` | 4 decisions scored (9.5–10/10) | Adds Batch 4 registry/CLI with legacy `ARIES_INA219_VBAT` conflict checks; fixes ADS1015 conv timing/seq/rotation, INA219 `0x399F` init write, armed fault retention, `float` mAh math, `ibatLastServiced` gap reset, and invalid motor tag rejection. | B3→B4 ELF diff: `1,291→1,297` symbols (`+264 B` `.bin` / `+272 B` SRAM; `+500 B` `.bin` cumulative B1–B4 vs. baseline). | `72/72` C++ (`960` PASS, `0` failures after inverting Erratum 6 test to enforce the 1-pin-per-bank guardrail), `47/47` Python, 3 builds (`175,732 B` `.bin`, `0` RVC, `12/12` ELF, `10/10` audit), and bare-board `com9_20261221_172548_proxy.log` (`44/44` live `ok=1`, `i2c0Err=19.41/s`, `1,069` MAV2, `0` CRC/traps) pass; live battery/ESC checks pending HW. |
| **[A21 Changes & Assumptions](code_audit/21_ARIES_HARDWARE_DECOUPLING_AUDIT/07_DECOUPLING_CHANGES_AND_ASSUMPTIONS.md)** | Complete Batches 1–4 diff (`38` commits, `31` files) & `ASM-01..18` explicit assumptions register | 18 assumptions scored (8–10/10) | Synthesizes every registry slot, `BEHAVIOR_FIX(<ID>)` commit, and provisional assumption (`HD4-06` `0x399F`, `HD4-05` armed hold, `HD2-04` SPI `DIV_128..2048` unscoped, `HD3-08` `1 Hz` HB floor, `GNSS-MAG-03` heuristic, `ASM-18` bare-board limit). | Canonical handoff preventing future agents from mistaking bare-board PASS or provisional policy choices for live peripheral verification. | All `38` commits indexed against `tempfiles/phase_decoupling_b{1..4}/`; `0` Batch 5 changes. |

---

## 4A. M10 GNSS Bench Testing (Temporary SKU12040)

The [GNSS bench log](../logs/dev/gnss_testing_m10_2026_12_12.md) and [scored retrospective](retrospective_logs/15_RETROSPECTIVE_M10_GNSS_BENCH.md) document a separate user-flashed Arduino IDE check. It is not a production GNSS or competition hardware sign-off.

| Test | Measured evidence | Interpretation and limit |
| :--- | :--- | :--- |
| UART setting | [Divisor scan](../tempfiles/com9_20261212_202455_proxy.log): `NAV-PVT` decoded only at divisor `27` among the scanned settings, on two passes | Use divisor `27` for this tested stream; the module's actual configured baud and UART clock were not independently measured |
| Indoor solution | [Indoor log](../tempfiles/com9_20261212_203144_proxy.log): 394 valid of 895 `NAV-PVT` reports, 0–5 satellites used, zero reported checksum/line errors | Serial receive is sound; GNSS solution is unstable |
| Outdoor solution | [Outdoor log](../tempfiles/com9_20261212_205438_proxy.log): 198 valid 3D of 211 reports, 4–6 satellites used, one roughly 2–3 s invalid interval, zero reported checksum/line errors | Strong evidence that sky visibility was a main factor indoors; long-term and altitude accuracy remain untested |
| Fix-light wiring | User reports the power-only check did not work; the outdoor check worked with GPS TX connected to ARIES RX2 | Preserve TX-connected test setup; the reason for the light behavior remains unproven |
| Configurator startup test | [Receive-only state-machine test](../src/test/unit/aries_m10_gps_startup_unittest.cc): with `autoConfig=OFF` and no replies, current code sent 96 bytes and changed UART2 baud three times over 5 s | The opt-in bench profile needs a fixed-baud receive path; this is a host test finding, not another hardware observation |
| Opt-in Configurator build | [Phase 10 M10 bench verification](../logs/dev/phase_10_m10_gps_betaflight_bench.md): captured outdoor NAV-PVT reaches the actual GPS task; `MSP_RAW_GPS` and two-second `[M10]` coordinate probe pass host tests; 218094/247808-byte SRAM footprint and zero RVC | [User-flashed COM9/Configurator run](../tempfiles/gnss%20test.log) lasted about nine minutes: live fix/coordinates and increasing navigation count, 1768 decoded GPS MSP replies, 272 good heartbeats, no logged CRC/stall/trap alerts; user reports display success. GNSS command RX and competition selection remain open. |
| Opt-in IST8310 compass build | [Phase 10 IST8310 verification](../logs/dev/phase_10_m10_ist8310_compass_bench.md): `target.h` selects `USE_MAG_IST8310` for the M10 profile, and `ARIES.mk`/`target.mk` compile the IST8310 object while excluding the LIS3MDL object. Both sources remain available; ordinary builds retain LIS3MDL. ELF map contains `ist8310Detect` and no `lis3mdlDetect`. | Host and ELF audits pass (`218202/247808` SRAM bytes, 0 RVC). [User-flashed COM9 capture](../tempfiles/com9_20261213_111009_proxy.log) confirms physical MAG presence (MSP mask `0x000C`, later `0x0004`) and 771 checksum-valid magnetic XYZ replies with changing values. GPS UART2 receive stalls twice, once with spontaneous recovery; the cause is open. Heading calibration and orientation remain unverified. |
| Battery-sense capture | [COM9 motor test](../logs/dev/phase_10_m10_battery_sense_capture.md) recorded 5.85–7.23 V before motor commands and 5.60–7.68 V during the run, with a 16.2 V pack reported by the operator. With INA219 wired to I2C0, the [follow-up](../logs/dev/phase_10_m10_battery_sense_capture.md#8-ina219-follow-up) recorded 5.87–7.51 V. | Both live meter-source fields select the onboard ADS1015 on I2C2. A banner-only result from the first standalone sketch prompted the [raw I2C0 probe](../logs/dev/phase_10_m10_battery_sense_capture.md#10-raw-register-probe-after-banner-only-output). The [latest capture](../logs/dev/phase_10_m10_battery_sense_capture.md#12-valid-ina219-reads-with-near-zero-sense-voltage) confirms valid INA219 I2C reads and 36 of 38 bus samples at 0 mV. The subsequent standalone test measured live pack voltage. [Standalone COM10 capture](../tempfiles/com10_20261218_194019_proxy.log) |
| Combined INA219, IST8310 and ER8 bench | The INA219 client polls I2C0 before a due request so it can share the bus with IST8310. [combined_fixed.bin](../tempfiles/phase_10/combined_fixed.bin) | Host and ELF checks passed. The user confirmed the hardware bench pass on 18 December 2026. [Phase 10 bench result](../logs/dev/phase_10_ina219_shared_i2c0.md#6-silicon-build-audit-and-bench-acceptance) |

The `NAV-PVT` parser must use both `fixType` and `flags.gnssFixOK`; the captured `fix=3 INVALID` epochs demonstrate why. Production compass selection, GNSS RX input, and the competition GNSS selection remain open in [the knowledge gaps](CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md).

---

## 5. First-Boot & Configurator Verification Checklist

When the minimal build is flashed into SRAM and executed:

| Step | Verification Milestone | Expected Observable Result | Log Blueprint |
| :---: | :--- | :--- | :--- |
| **1** | Machine Reset & Stack Init | CPU enters `Reset_Handler`, clears GPRs `x1`–`x31`, initializes `sp = _estack` within `0x00202000`–`0x0023FFFF`. | [03_STM32_STARTUP_ASSEMBLY.md](../logs/hardware_inspection/03_STM32_STARTUP_ASSEMBLY.md) & [`02_RETROSPECTIVE_HAL_PROGRESS.md`](retrospective_logs/02_RETROSPECTIVE_HAL_PROGRESS.md) |
| **2** | Opcode Disassembly Audit (`T8-09`) | Script greps `betaflight_ARIESV3.elf` for 16-bit compressed instructions: `c.` count strictly equals **0**. | [`04_RETROSPECTIVE_TEST_LOGS.md`](retrospective_logs/04_RETROSPECTIVE_TEST_LOGS.md) & [`10_RETROSPECTIVE_RENODE_CHANGES.md`](retrospective_logs/10_RETROSPECTIVE_RENODE_CHANGES.md) |
| **3** | Binary Footprint Ceiling (`T8-10`) | Raw binary artifact size is strictly **$\le 131,072$ bytes (128 KB)**, well within the 248 KB SRAM limit. | [`04_RETROSPECTIVE_TEST_LOGS.md`](retrospective_logs/04_RETROSPECTIVE_TEST_LOGS.md) & [`TARGET_OPTIMIZATION_128KB.md`](TARGET_OPTIMIZATION_128KB.md) |
| **4** | Parameter Group Init in RAM | `initPhase1()` -> `initEEPROM()` initializes `eepromData[8192]` in `.bss` at `0x0023B640`; zero access to unmapped `0x201F8000`. | [`02_RETROSPECTIVE_HAL_PROGRESS.md`](retrospective_logs/02_RETROSPECTIVE_HAL_PROGRESS.md) |
| **5** | Microsecond Monotonic Clock | `micros()` advances monotonically via atomic double-read of `mcycle`/`mcycleh` with reciprocal division (0 `__udivdi3` calls). | [01_STM32_COMMON_SYSTEM.md](../logs/hardware_inspection/01_STM32_COMMON_SYSTEM.md) & [`04_RETROSPECTIVE_TEST_LOGS.md`](retrospective_logs/04_RETROSPECTIVE_TEST_LOGS.md) |
| **6** | Global Interrupt Unmasking | `run()` explicitly executes `__enable_irq()`, setting `mstatus.MIE` (bit 3) and `mie.MEIE` (bit 11). | [`01_RETROSPECTIVE_DEBUG_SESSION.md`](retrospective_logs/01_RETROSPECTIVE_DEBUG_SESSION.md) |
| **7** | UART0 115,200 Baud Init | Dedicated pin tags `PA30`/`PA31` active; divisor 54 programmed; RX interrupt unmasked (`UART_IE = 0x01`); TX interrupt disabled. | [05_STM32_SERIAL_UART_HW.md](../logs/hardware_inspection/05_STM32_SERIAL_UART_HW.md) & [`01_RETROSPECTIVE_DEBUG_SESSION.md`](retrospective_logs/01_RETROSPECTIVE_DEBUG_SESSION.md) |
| **8** | MSP Serial Poll Loop | `scheduler()` calls `TASK_SERIAL` every loop without blocking; synchronous bounded drain pushes replies within $< 1\text{ ms}$. | [15_MSP_SERIAL_PARSER.md](../logs/hardware_inspection/15_MSP_SERIAL_PARSER.md) & [`02_RETROSPECTIVE_HAL_PROGRESS.md`](retrospective_logs/02_RETROSPECTIVE_HAL_PROGRESS.md) |
| **9** | Protocol Wire Cleanliness | Zero ASCII diagnostic strings emitted on UART0; 10,000 MSP frames streamed with 0% CRC/framing errors. | [`01_RETROSPECTIVE_DEBUG_SESSION.md`](retrospective_logs/01_RETROSPECTIVE_DEBUG_SESSION.md) & [`06_RETROSPECTIVE_SOFTWARE_TEST_PLAN.md`](retrospective_logs/06_RETROSPECTIVE_SOFTWARE_TEST_PLAN.md) |
| **10** | Configurator Handshake | Betaflight Configurator connects to `/dev/ttyUSB0` at 115200 baud; sends `MSP_API_VERSION`; firmware responds `$M>3\x01\x01...`. UI indicates **"Connected"**! | [MSP_CONFIGURATOR_HANDSHAKE_GRAPH.md](MSP_CONFIGURATOR_HANDSHAKE_GRAPH.md) |
| **11** | 5-Minute Monotonic Soak Test | System runs in CLI/Configurator for $> 300\text{ seconds}$ crossing the 42.95s rollover without jitter, panic, or disconnects. | [`07_RETROSPECTIVE_TEST_PLAN.md`](retrospective_logs/07_RETROSPECTIVE_TEST_PLAN.md) |

