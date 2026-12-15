# Evaluation Node 20: Current ARIESV3 Size Opportunities

## 1. Executive Summary & File Traceability

- **Date and branch:** 2026-12-13, `optimization/m10-gps-betaflight-test`.
- **Evaluated artifact:** [`obj/main/betaflight_ARIESV3.elf`](../../obj/main/betaflight_ARIESV3.elf), [`map`](../../obj/main/betaflight_ARIESV3.map), and [flashable binary](../../obj/betaflight_2026.12.0-alpha_ARIESV3.bin). The build is the M10/IST8310 BENCH image with `ARIES_M10_GPS_BENCH=1`, `ARIES_PROBE_DEBUG=1`, and `ARIES_DEV_LOGGING=0`, as recorded in the [Phase 10 bench log](../../logs/dev/phase_10_m10_ist8310_compass_bench.md#L35-L59).
- **Inspected source:** [`ARIES.mk`](../../src/platform/ARIES/mk/ARIES.mk), [`target.mk`](../../src/platform/ARIES/target/ARIESV3/target.mk), [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h), [`cli.c`](../../src/main/cli/cli.c), [`msp.c`](../../src/main/msp/msp.c), [`msp_serial.c`](../../src/main/msp/msp_serial.c), [`gps.c`](../../src/main/io/gps.c), [`aries_logger.c`](../../src/main/flight/aries_logger.c), [`pid_init.c`](../../src/main/flight/pid_init.c), [`barometer.c`](../../src/main/sensors/barometer.c), and [`barometer_bmp388.c`](../../src/main/drivers/barometer/barometer_bmp388.c).
- **Prior art:** [Optimization audit 01](../optimization/01_CODEBASE_FOOTPRINT_AND_PRUNING_AUDIT.md) and [audit 04](../optimization/04_DEEP_SRAM_OPTIMIZATION_PLAYBOOK.md). Their size estimates describe earlier builds; they are not measured savings against this image.
- **Scope:** Read-only linked-symbol and selected source audit. No build, code change, or hardware test was run. The list below is all opportunities identified in this pass, not a claim that every source file was exhaustively reviewed.

The binary is **188,724 B**. `size` reports `text=188,014`, `data=708`, `bss=29,480`, `dec=218,202 B`; [the verifier](../../logs/dev/phase_10_m10_ist8310_compass_bench.md#L35-L59) records **29,606 B** below the `247,808 B` safe SRAM ceiling. The map attributes `0x27960 B` to `.text`, `0x5f08 B` to `.rodata`, `0x42c0 B` to `.bss`, `0x1040 B` to `.noinit`, and `0x2028 B` to `.stack`. The `size` BSS total includes the NOLOAD regions. A smaller `.bin` and lower SRAM occupancy are related but distinct outcomes.

The follow-up implemented P2 and restored the 8 KiB configuration reservation. The same M10 BENCH profile now produces a **184,464 B** BIN and **218,030 B** linked footprint with the 8 KiB stack. Physical verification is pending. [Implementation and verification](../../logs/dev/phase_10_m10_size_integrity.md)

---

## 2. Decision & Action Scoring Rubric (0 to 10)

Scores rank **audit priority**, including likely benefit, current evidence, and functional risk. Symbol sizes are attribution, **not** measured net savings. Savings require paired builds with the same toolchain and feature contract.

| Priority / Candidate | Score | Current evidence and next measurement |
| :--- | :---: | :--- |
| **P1. Compact BENCH CLI setting text and commands without losing required configuration** | **9/10** | [`cli.c`](../../src/main/cli/cli.c) and [`settings.c`](../../src/main/cli/settings.c) contribute `valueTable=3,794 B`, `cmdTable=480 B`, and many CLI functions. The map has `15,061 B` of pooled string literals, not all attributable to CLI. Inventory the commands/settings actually needed by the bench and Configurator, then measure a narrowly gated build. Test CLI dump/set/get, configuration round trip, and MSP coexistence. |
| **P2. Replace CLI 64-bit number parsing with range-checked 32-bit parsing if equivalent** | **8/10** | [`cli.c#L5959-L5985`](../../src/main/cli/cli.c#L5959-L5985) uses `strtoull`/`strtoll` only to assign `uint32_t`/`int32_t`. The linked parser functions are `584+612 B`; `__udivdi3=1,476 B` and `__umoddi3=1,232 B` are also linked, though other callers may retain them. Measure exact call-site ownership first. Test signed minima/maxima, overflow, trailing characters, negative unsigned input, and saved settings. |
| **P3. Specialize MSP handlers for the M10 Configurator contract** | **8/10** | [`msp.c`](../../src/main/msp/msp.c) has `mspFcProcessCommand=10,592 B`, `mspProcessOutCommand=7,148 B`, and `mspCommonProcessOutCommand=2,000 B`. Existing [`LEAN_MSP`/`MAVLINK_ONLY` profiles](../../src/platform/ARIES/target/ARIESV3/target.mk#L147-L176) show this is already a supported architectural direction. Identify the commands actually used for setup, sensors, motor test, and GPS before gating branches; verify Configurator request/response captures. |
| **P4. Build a release profile after the M10 diagnostic work** | **8/10** | Current image explicitly enables [the thin probe](../../src/platform/ARIES/mk/ARIES.mk#L109-L111) and [BENCH CLI](../../src/platform/ARIES/target/ARIESV3/target.h#L223-L230). A probe-off or flight profile would remove diagnostic/UI code, but its net delta is unmeasured for this exact build. Preserve the current diagnostic image while the [GPS RX dropout](../../logs/dev/phase_10_m10_ist8310_compass_bench.md#L74-L87) is unresolved. Compare like-for-like builds only when the target use case is agreed. |
| **P5. Reduce linked `powf` dependencies while preserving numerical behavior** | **7/10** | `__ieee754_powf` alone is `2,676 B`, with additional libm helpers. [`barometer_bmp388.c#L330-L331`](../../src/main/drivers/barometer/barometer_bmp388.c#L330-L331) calls `powf(2, constant)` in a fixed oversampling calculation; use a compile-time integer expression if bounds match. Other callers in [`pid_init.c#L339-L367`](../../src/main/flight/pid_init.c#L339-L367) and [`barometer.c#L440`](../../src/main/sensors/barometer.c#L440) require numerical/flight validation before any substitution. Constant folding alone will not remove libm while those calls remain. |
| **P6. Bound logger RAM to measured throughput and retention needs** | **6/10** | [`aries_logger.c#L53-L55`](../../src/main/flight/aries_logger.c#L53-L55) reserves a 1,024 B ring and 32 log-directory slots; linked `s_log=2,612 B` includes those, a 256 B frame scratch, and two 260 B SPI buffers. A 512 B ring would reclaim 512 B BSS; 16 directory slots would reclaim 256 B if acceptable. Prove no dropped records or broken log listing under worst-case SPI latency before shrinking. This does **not** reduce `.bin` by the same amount. |
| **P7. Review MSP/UART buffer counts against the actual port layout** | **5/10** | Linked `mspPorts=732 B`, `mspSerialOutBuf=512 B`, and `uart0TxBuffer=1,024 B`; [`msp_serial.h#L30-L64`](../../src/main/msp/msp_serial.h#L30-L64) defaults to three MSP ports plus implied ports. Compare the actual active port count and burst/timeout evidence before changing capacity. SRAM gain is bounded by these allocations, but reducing buffers risks CLI stalls and dropped MSP responses. |
| **P8. Consider a compact UBX-only GNSS path for a future flight profile** | **5/10** | The linked [`gps.c`](../../src/main/io/gps.c) contains `gpsUpdate=3,204 B` and `gpsNewFrameUBLOX=3,500 B`; [target config](../../src/platform/ARIES/target/ARIESV3/target.h#L95-L101) selects UBLOX. NMEA code is already absent from this linked image. A custom parser must preserve valid navigation, timeout, and MSP freshness semantics, so this is lower priority than CLI/MSP trims. The current RX dropout needs diagnosis before replacing the parser. |

---

## 3. Deep-Dive Critique

### What Went Wrong

1. Historical [optimization audits](../optimization/04_DEEP_SRAM_OPTIMIZATION_PLAYBOOK.md) propose `EEPROM_SIZE=4096` and stack shrink as savings. The present [`target.h#L245-L254`](../../src/platform/ARIES/target/ARIESV3/target.h#L245-L254) already uses `4096`, but the workspace silicon ground truth requires `CONFIG_IN_RAM` with **8,192 B** and records a fatal configuration-store panic at 4,096 B. This is a **configuration compliance discrepancy to resolve**, not an available optimization. Do not count another 4,096 B of hypothetical savings.
2. The [linker script](../../src/platform/ARIES/link/aries_v3.ld#L130-L165) enforces at least an 8 KiB stack with an assertion. Stack shrinking cannot be treated as an ordinary size reduction. Keep that margin until live watermark data covers the current GPS, compass, logger, and interrupt workloads.
3. Historical candidate savings cannot be summed against this current image. `-Os`, `-msave-restore`, `-fno-jump-tables`, LTO partitioning, single profile counts, quad mixer, and prior source exclusions are already configured in [`ARIES.mk`](../../src/platform/ARIES/mk/ARIES.mk#L90-L99) and [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h#L164-L183).

### What Could Have Been Done Better

1. Keep a reproducible size ledger for each profile: build flags, commit, `.bin`, `size`, `_end`, section map, and the exact feature contract. This avoids comparing a BENCH probe image with an older flight image.
2. For each P1–P8 experiment, make one change per paired build and check the 242 KiB SRAM bound, zero RVC/M/F opcodes, functional host tests, and physical serial behavior where relevant. Code changes follow the repository TDD approval gate.

### What Were the Good Parts

1. The existing `MCU_EXCLUDES`, single RC rate curve, quad mixer, and size flags have already removed the broadest generic Betaflight baggage.
2. Keeping the M10 diagnostic probe while the UART2 reception issue remains open preserves the evidence needed for a safe later release trim.
