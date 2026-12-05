# Optimization Audit 04: Deep SRAM Optimization, Compiler Flags, PG Decoding & Rebase Playbook

## 1. Executive Summary & Source Traceability
- **Parent Hub:** [`knowledgebase/optimization/README.md`](README.md)
- **Prerequisite Audits:** [`01_CODEBASE_FOOTPRINT_AND_PRUNING_AUDIT.md`](01_CODEBASE_FOOTPRINT_AND_PRUNING_AUDIT.md), [`02_HARDWARE_BUSES_PINS_AND_SILICON_CONSTRAINTS.md`](02_HARDWARE_BUSES_PINS_AND_SILICON_CONSTRAINTS.md)
- **Inspected Build, Linker & Runtime Sources:** [`ARIES.mk#L62,L93-L95,L244-L254`](../../src/platform/ARIES/mk/ARIES.mk#L62), [`Makefile`](../../Makefile), [`mk/source.mk#L2-L57`](../../mk/source.mk#L2-L57), [`aries_v3.ld#L125-L164`](../../src/platform/ARIES/link/aries_v3.ld#L125-L164), [`common_pre.h#L355-L441`](../../src/main/target/common_pre.h#L355-L441), [`target.h#L167,L183`](../../src/platform/ARIES/target/ARIESV3/target.h#L167), [`config.h#L47-L50`](../../src/platform/ARIES/target/ARIESV3/config.h#L47-L50), [`system.c#L26-L36,L159-L171`](../../src/platform/ARIES/system.c#L26-L36), [`stub_drivers.c#L43-L129`](../../src/platform/ARIES/stub_drivers.c#L43-L129), [`io_impl.h#L25-L32`](../../src/main/drivers/io_impl.h#L25-L32), [`pg.h#L46-L85`](../../src/main/pg/pg.h#L46-L85), [`config_eeprom.c#L59-L81,L296-L297`](../../src/main/config/config_eeprom.c#L59-L81), [`rc_adjustments.c#L69-L112`](../../src/main/fc/rc_adjustments.c#L69-L112), [`rc_modes.h#L99`](../../src/main/fc/rc_modes.h#L99), [`rc.c#L176-L250,L615-L624,L757-L855`](../../src/main/fc/rc.c#L176-L250), [`pid_init.c#L295-L300`](../../src/main/flight/pid_init.c#L295-L300)
- **ELF & Stack Evidence:** [`obj/main/betaflight_ARIESV3.elf`](../../obj/main/betaflight_ARIESV3.elf), [`hurdle_et1031_csr_freeze_and_h19_mmio_proof.md#L97`](../../logs/dev/hurdle_et1031_csr_freeze_and_h19_mmio_proof.md#L97), [`hurdle_timer1_pwm_et1031_mret_mpie_loss.md#L155`](../../logs/dev/hurdle_timer1_pwm_et1031_mret_mpie_loss.md#L155), [`tempfiles/olderfiles/phase19.5.txt`](../../tempfiles/olderfiles/phase19.5.txt), [`logs/dev/phase_08_param_group_storage.md#L30,L58`](../../logs/dev/phase_08_param_group_storage.md#L30)
- **Domain:** Quantitative secondary optimization sweep across GCC RISC-V flags, dead `stub_drivers.c` functions, forgotten `common_pre.h` defaults, binary `.pg_registry` decoding, and `.stack` sizing/placement.

---

## 2. Tier 1 Discoveries — Compiler & Linker Optimizations (Zero Feature Loss)

### A. RISC-V `-msave-restore` + `-fno-jump-tables` (`-11,648 B` Measured on 19 Core Files)
Compiled `19` core files individually using `riscv32-esp-elf-gcc` `13.2.0` (`-march=rv32i_zicsr -mabi=ilp32 -ffast-math -fno-math-errno -ffunction-sections -fdata-sections`, files: `pid.c`, `imu.c`, `mixer.c`, `msp.c`, `msp_serial.c`, `init.c`, `rc.c`, `tasks.c`, `scheduler.c`, `cli.c`, `config.c`, `config_eeprom.c`, `printf.c`, `maths.c`, `filter.c`, `gyro.c`, `acceleration.c`, `system.c`, `serial_uart_aries.c`):

| Flag Combination | Measured `text+rodata` (`19` Files) | Delta vs. `-Os` | Silicon Invariant Verification |
| :--- | :---: | :---: | :--- |
| **`-Os`** *(Current [`ARIES.mk#L93-L95`](../../src/platform/ARIES/mk/ARIES.mk#L93-L95))* | `142,196 B` | Baseline | `0` RVC |
| **`-Os -msave-restore`** | **`131,124 B`** | **`-11,072 B` (`-7.79%`)** | Disassembly of `save-restore.o` (`436 B` inside toolchain `rv32i_zicsr_zifencei/ilp32/libgcc.a`) verified **0 RVC opcodes** and **0 M-extension opcodes**. |
| **`-Os -msave-restore -fno-jump-tables`** | **`130,548 B`** | **`-11,648 B` (`-8.19%`)** | Drops `.rodata` switch jump tables (`-576 B`); verified **0 RVC** on compiled objects. |
| `-Os -msave-restore -fconserve-stack` / `-mbranch-cost=1` / `-Oz` | `131,124 B` | `0 B` beyond `-msave-restore` | Neutral on tested files (`-Oz` matches `-Os` here). |

- **Non-Overlapping Audit vs. `CLI`/`MSP`/`Mixer` Cuts:** When `cli.c`, `msp.c`, `msp_serial.c`, and `mixer.c` (`80,975 B -> 74,583 B`, `-6,392 B`) are already pruned/rewritten, applying `-Os -msave-restore -fno-jump-tables` on the **remaining `18` kept core files** (`pid.c`, `pid_init.c`, `imu.c`, `init.c`, `rc.c`, `rc_controls.c`, `tasks.c`, `scheduler.c`, `config.c`, `config_eeprom.c`, `printf.c`, `maths.c`, `filter.c`, `gyro.c`, `gyro_init.c`, `acceleration.c`, `system.c`, `serial_uart_aries.c` — excluding `cli/msp/mixer`) drops them from `71,115 B -> 65,123 B` (**`-5,992 B`**; **`60,219 B` / `-10,896 B`** when combined cleanly with `target.h` `#undef`s). Additionally, [`aries_probe.c`](../../src/platform/ARIES/aries_probe.c) (`ARIES_PROBE_DEBUG=1`) drops from `12,936 B -> 12,188 B` (**`-748 B`**).
- **Implementation Guardrail:** Enable `-msave-restore -fno-jump-tables` globally in [`ARIES.mk#L93-L95`](../../src/platform/ARIES/mk/ARIES.mk#L93-L95) (with per-file `-mno-save-restore` overrides on [`system.c`](../../src/platform/ARIES/system.c) and [`pwm_motor_aries.c`](../../src/platform/ARIES/pwm_motor_aries.c) if ISR call latency must stay untouched), plus `-flto-partition=one` in [`LD_FLAGS`](../../src/platform/ARIES/mk/ARIES.mk#L244-L254) (`~1–3 KB` est. cross-unit dedup).

### B. Dead `__atomic_*_4` Shims in [`stub_drivers.c#L43-L129`](../../src/platform/ARIES/stub_drivers.c#L43-L129) (`1,320 B`, `0` Call Sites)
Running `riscv32-esp-elf-objdump -d` and `riscv32-esp-elf-nm -S` on [`obj/main/betaflight_ARIESV3.elf`](../../obj/main/betaflight_ARIESV3.elf) proved **0 call/jump (`jal`) sites** exist in the linked binary for all 8 helpers:
- `__atomic_compare_exchange_4` (`228 B`), `__atomic_fetch_add_4` (`160 B`), `__atomic_fetch_sub_4` (`160 B`), `__atomic_fetch_and_4` (`160 B`), `__atomic_fetch_or_4` (`160 B`), `__atomic_exchange_4` (`156 B`), `__atomic_load_4` (`148 B`), `__atomic_store_4` (`148 B`) = **`1,320 B`** total.
- *(Note: [`aries_elf_invariants_unittest.py#L267`](../../src/test/unit/aries_elf_invariants_unittest.py#L267) checks `__atomic_fetch_add_4` only if linked; verify test alignment before pruning unreferenced shims.)*

### C. Eliminating `millis()` `__udivdi3` (`1,476 B`) via Pure 32-Bit Reduction
In [`system.c#L159-L171`](../../src/platform/ARIES/system.c#L159-L171):
- Line `169` executes `((uint64_t)carry * 67296ULL + (uint64_t)lo_sum) / 100000ULL`, emitting a `jal` at `0x00205634` in `betaflight_ARIESV3.elf` that links `libgcc.a`'s `__udivdi3` (`1,476 B`).
- Because `r_hi = hi % 100000U` makes `(uint64_t)r_hi * 67296ULL + lo < 2^32 * 2`, **`carry <= 2`**. Reducing `lo_sum` in 32-bit first (`q_lo = lo_sum / 100000U; r_lo = lo_sum % 100000U; q_rem = carry * 42949U + q_lo + (carry * 67296U + r_lo) / 100000U`) is algebraically identical and eliminates the `64-bit` divide (saving `1,476 B` if `_strtoll_l`/`_strtoull_l` are also pruned via `#undef USE_CLI`, where `objdump -d` shows the remaining two `__udivdi3` call sites at `0x229bc4` and `0x229e3c`).

### D. `.stack` Sizing & Post-Bootloader Relocation (`+3 to +6 KB`)
- **Measured Stack Watermarks on Silicon:**
  - [`hurdle_et1031_csr_freeze_and_h19_mmio_proof.md#L97`](../../logs/dev/hurdle_et1031_csr_freeze_and_h19_mmio_proof.md#L97): `_sstack=0x0023c370.._estack=0x0023e370 (8 KB); runtime minSp >= 0x0023DE6C` (**`1,284 B`** peak used).
  - [`hurdle_timer1_pwm_et1031_mret_mpie_loss.md#L155`](../../logs/dev/hurdle_timer1_pwm_et1031_mret_mpie_loss.md#L155): `minSpSeen = 0x0023CE3C` (`~868 B` used).
- **Option 1 (Keep `_end <= 0x0023E7FF`):** Lower `.stack` in [`aries_v3.ld#L143,L153,L163`](../../src/platform/ARIES/link/aries_v3.ld#L143) from `0x2000` (`8,192 B`) to `0x1400` (`5,120 B`) or `0x1000` (`4,096 B`) after live nav profiling with [`USE_STACK_CHECK`](../../src/platform/ARIES/target/ARIESV3/target.h#L169) $\rightarrow$ **`+3,072 to +4,096 B`**.
- **Option 2 (Post-Boot Relocation):** `.stack` is `NOLOAD` (`0 B` in `.bin`). Once ROM bootloader finishes `Copying 250KB` (`tempfiles/com6_proxy_20261204_214642.txt#L69`) and [`startup.S`](../../src/platform/ARIES/startup.S) initializes `sp`, placing `.stack` (`NOLOAD`, `<= 6 KB`) into `0x0023E800..0x0023FFFF` frees **`+6,144 B`** below `0x0023E800` (requires auditing `systemResetToBootloader()` and [`build_verify.sh#L129-L137`](../../src/test/unit/aries/build_verify.sh#L129-L137)).

---

## 3. Tier 2 Discoveries — Binary `.pg_registry` Decode & `common_pre.h` Defaults

### A. Real `.pg_registry` Serialized Size Is `2,511 B` (Reconciling Phase 08's `~5.1 KB`)
Decoding all `39` entries (`1,092 B` = `39 × 28 B` [`pgRegistry_t`](../../src/main/pg/pg.h#L46-L58)) in [`obj/main/betaflight_ARIESV3.elf`](../../obj/main/betaflight_ARIESV3.elf) (reading `pgn & 0x0fff` at offset `0`, `length` at offset `2`, and `size & 0x0fff` at offset `4`) yields:
- **Exact serialized PG payload = `2,511 B`** across `39` entries! Adding `configHeader_t` (`2 B`, [`config_eeprom.c#L59-L62`](../../src/main/config/config_eeprom.c#L59-L62)) + `39 × 6 B` `configRecord_t` (`config_eeprom.c#L65-L75,L297`) + `2 B` `configFooter_t` (`config_eeprom.c#L78-L80,L296`) + `2 B` CRC = **`2,751 B`** worst-case inside `8,192 B` `eepromData` — independently confirmed by silicon boot log [`tempfiles/olderfiles/phase19.5.txt`](../../tempfiles/olderfiles/phase19.5.txt) (`CONFIG: UNCONFIGURED (2749b / 8192b)`). *(Phase 08's `~5.1 KB` figure in [`logs/dev/phase_08_param_group_storage.md#L30,L58`](../../logs/dev/phase_08_param_group_storage.md#L30) came from early pre-strip estimates.)*
- **Verified Top `.pg_registry` Consumers (and Duplicated `.bss` System+Copy Arrays):**
  1. `pidProfiles_SystemArray` (`len=4`, `pgn=14`): **`936 B`** × 2 in `.bss` (`1,872 B`)
  2. `modeActivationConditions_SystemArray` (`len=20`, [`rc_modes.h#L99`](../../src/main/fc/rc_modes.h#L99), `pgn=41`): **`320 B`** × 2 in `.bss` (`640 B`)
  3. `adjustmentRanges_SystemArray` (`len=30`, [`rc_adjustments.c#L69`](../../src/main/fc/rc_adjustments.c#L69), `pgn=37`): **`300 B`** × 2 in `.bss` (`600 B`), plus `stepwiseAdjustments` (`240 B`, `#L90`), `continuosAdjustments` (`240 B`, `#L93`), `defaultAdjustmentConfigs` (`396 B`, `#L112`), `applyMixerAdjustment` (`332 B`), `cliAdjustmentRange` (`748 B`), `printAdjustmentRange` (`404 B`) = **`~3.3 KB`**
  4. `controlRateProfiles_SystemArray` (`len=4`, `pgn=12`): `128 B` × 2 (`256 B`)
  5. `customMotorMixer_SystemArray` (`len=8`, `pgn=4`): `128 B` × 2 (`256 B`)
  6. `pilotConfig_System` (`pgn=47`): `102 B` × 2 + reset (`306 B`); `autopilotConfig_System` (`pgn=60`): `86 B` × 2 (`172 B`); `batteryProfiles_SystemArray` (`len=3`, `pgn=561`): `66 B` × 2 (`132 B`).
- **Actionable Savings:** Setting `PID/CONTROL_RATE/BATTERY_PROFILE_COUNT = 1`, shrinking `MAX_MODE_ACTIVATION_CONDITION_COUNT`, and dropping [`rc_adjustments.c`](../../src/main/fc/rc_adjustments.c) reduces serialized config below `~1.6 KB` and `.bss` by `~2.5–3.2 KB`, making **`EEPROM_SIZE 4096`** in [`target.h#L183`](../../src/platform/ARIES/target/ARIESV3/target.h#L183) & [`config.h#L49`](../../src/platform/ARIES/target/ARIESV3/config.h#L49) completely safe (**`+4,096 B` `.noinit`**, or `+6,144 B` at `2048 B`).

### B. Forgotten [`common_pre.h#L355-L441`](../../src/main/target/common_pre.h#L355-L441) Defaults & Combined Verified Gain
Because [`platform.h#L29-L35`](../../src/main/platform.h#L29-L35) includes [`ARIESV3/target.h`](../../src/platform/ARIES/target/ARIESV3/target.h) **after** [`common_pre.h`](../../src/main/target/common_pre.h), placing `#undef` guards inside `target.h` disables all `18+` racing/telemetry defaults cleanly (`USE_D_MAX`, `USE_ITERM_RELAX`, `USE_THROTTLE_BOOST`, `USE_THRUST_LINEARIZATION`, `USE_RC_SMOOTHING_FILTER`, `USE_DYN_LPF`, `USE_GYRO_LPF2`, `USE_GYRO_DLPF_EXPERIMENTAL`, `USE_CLI_BATCH`, `USE_RESOURCE_MGMT`, `USE_BOARD_INFO`, `USE_CRAFTNAME_MSGS`, `USE_RX_RSSI_DBM`, `USE_RX_RSNR`, `USE_RX_LINK_QUALITY_INFO`, `USE_RX_LINK_UPLINK_POWER`, `USE_TELEMETRY_SENSORS_DISABLED_DETAILS`, `USE_CLI`, plus `PID/RATE/BATTERY_PROFILE_COUNT = 1`):
- **Measured on `10` files (prior to `target.h` exclusions):** `-8,753 B` (`pid.c` `-3,464 B`, `rc.c` `-1,784 B`, `msp.c` `-1,524 B`, `gyro.c` `-776 B`, `pid_init.c` `-760 B`, `mixer.c` `-333 B`, `gyro_init.c` `-92 B`, `init.c` `-20 B`).
- **Verified Non-Overlapping Combined Effect (`target.h` `#undef`s + `-msave-restore -fno-jump-tables` on `18` Kept Core Files, Excl. `cli`/`msp`/`mixer`):** `71,115 B -> 65,807 B` (`#undef`s alone `-5,308 B`) $\rightarrow$ **`60,219 B` (`-10,896 B` net combined)**: `pid.c` (`-2,484 B`), `rc.c` (`-2,372 B`), `gyro.c` (`-1,124 B`), `pid_init.c` (`-936 B`), `filter.c` (`-688 B`), `maths.c` (`-548 B`), `imu.c` (`-412 B`), `gyro_init.c` (`-348 B`), `rc_controls.c` (`-328 B`), `scheduler.c` (`-304 B`), `config.c` (`-300 B`), `serial_uart_aries.c` (`-272 B`), `config_eeprom.c` (`-220 B`), `system.c` (`-212 B`).
- **Guard Note for [`USE_FEEDFORWARD`](../../src/main/target/common_pre.h#L436):** Disabling `USE_FEEDFORWARD` fails compilation unless `#ifdef USE_FEEDFORWARD` guards are added around `pidRuntime.angleFeedforwardPt3` at [`pid_init.c#L297`](../../src/main/flight/pid_init.c#L297) and `updateFeedforwardFilters(&pidRuntime)` at [`rc.c#L617`](../../src/main/fc/rc.c#L617) (`calculateFeedforward` = `1,620 B` in `nm -S`!).

---

## 4. Tier 3 Discoveries — Micro-Trims & Ruled-Out Approaches

### A. Verified Micro-Trims
- **`thejas32_reent` (`240 B` `.bss` in [`system.c#L26`](../../src/platform/ARIES/system.c#L26)) + `wf_sqrt.o`:** When CLI `strtoll`/`strtoull` are pruned and `sqrtf` calls avoid `_REENT->_errno` wrappers (`-fno-math-errno` already set at [`ARIES.mk#L67`](../../src/platform/ARIES/mk/ARIES.mk#L67)), `__getreent()` / `__errno()` become unreachable (`-352 B` est.).
- **Multiple RC Rate Curves (`nm -S` in `betaflight_ARIESV3.elf`):** `applyBetaflightRates` (`436 B`, [`rc.c#L176`](../../src/main/fc/rc.c#L176)) + `applyRaceFlightRates` (`276 B`, `#L196`) + `applyKissRates` (`416 B`, `#L207`) + `applyActualRates` (`284 B`, `#L218`) + `applyQuickRates` (`672 B`, `#L230`) + `quadraticBezier` (`624 B`, `#L757`) = **`2,708 B`**. Keeping 1 rate curve saves `~2.2 KB`.
- **Packed `ioRec_t` ([`io_impl.h#L25-L32`](../../src/main/drivers/io_impl.h#L25-L32)):** `ioRecs` consumes `512 B` (`16 B × 32` pins in `nm -S`) because `gpioResource_t *gpio` (`4 B`) and `resourceOwner_e owner` (`4 B` enum) sit in every entry even though `pin < 16` selects `GPIO0`/`GPIO1` ([`bsp_thejas32.h#L218`](../../src/platform/ARIES/include/platform/bsp_thejas32.h#L218)).

### B. Approaches Explicitly Ruled Out
1. **Boot-Time Decompression (LZ4/RLE):** Reduces SPI flash storage (`2 MB` available), **not** runtime SRAM (`256 KB` physical limit — [`aries_v3.ld#L28`](../../src/platform/ARIES/link/aries_v3.ld#L28)).
2. **In-Flight Code Overlays from `SPI3` (`AT25SF161`):** No hardware XIP/MMU on THEJAS32; reading/polling SPI3 during flight ([`spi_write_read_pgm/main.c#L119`](../../lib/vega-sdk/vega-sdk/examples/spi/spi_write_read_pgm/main.c#L119)) stalls the `1 kHz` control loop.

---

## 5. Non-Overlapping Cumulative Optimization Summary (See [`01`](01_CODEBASE_FOOTPRINT_AND_PRUNING_AUDIT.md#L5) for Full Clean vs. Debug-Probe Models)

| Optimization Bucket (Non-Overlapping) | Flight Cuts (`MAVLink-Only`) | Lean-MSP Cuts (`Bench+Flight`) | Bench Cuts (`Full CLI + Full MSP + PROBE=1`) | Source Reference |
| :--- | :---: | :---: | :---: | :--- |
| **`S1` Drop `USE_CLI`** | `40.0–50.0 KB` | `40.0–50.0 KB` | `0` *(kept)* | [`target.h#L167`](../../src/platform/ARIES/target/ARIESV3/target.h#L167), [`betaflight_ARIESV3.elf`](../../obj/main/betaflight_ARIESV3.elf) |
| **`S2` Drop or Compact `MSP`** | `22.0–25.0 KB` | `19.0–22.0 KB` | `0` *(kept)* | [`msp.c#L5053`](../../src/main/msp/msp.c#L5053), [`msp_serial.c`](../../src/main/msp/msp_serial.c) |
| **`S3` `EEPROM_SIZE` (`8192->4096/2048`) + `1` Prof + `rc_adjustments`** | `10.0–12.0 KB` | `7.5–9.5 KB` | `7.0–9.0 KB` | [`target.h#L183`](../../src/platform/ARIES/target/ARIESV3/target.h#L183), [`rc_adjustments.c#L69`](../../src/main/fc/rc_adjustments.c#L69) |
| **`S4` Quad-X `mixTable` Rewrite** | `5.4–5.8 KB` | `5.4–5.8 KB` | `0` *(kept)* | [`mixer.c#L707`](../../src/main/flight/mixer.c#L707) |
| **`S5` `common_pre` `#undef`s + `1` RC Rate (+ opt. `FF`)** | `7.0–9.0 KB` | `7.0–9.0 KB` | `5.3–8.8 KB` | [`common_pre.h#L355-L441`](../../src/main/target/common_pre.h#L355-L441), [`rc.c#L176-L250`](../../src/main/fc/rc.c#L176-L250) |
| **`S6` `-msave-restore -fno-jump-tables` (+ `-flto-partition=one`)** | `5.5–8.5 KB` | `5.8–8.8 KB` | `11.0–15.0 KB` *(incl. CLI/MSP)* | [`ARIES.mk#L93-L95,L244-L254`](../../src/platform/ARIES/mk/ARIES.mk#L93-L95) |
| **`S7` `millis()` + `__atomic_*_4` + `reent` + `UART` TX + unused `.o`** | `4.8–5.8 KB` | `4.8–5.8 KB` | `4.0–5.2 KB` | [`system.c#L26,L169`](../../src/platform/ARIES/system.c#L26), [`stub_drivers.c#L43-L129`](../../src/platform/ARIES/stub_drivers.c#L43-L129) |
| **`S8` `.stack` Shrink (`4–5 KB`) or Boot-Exit Relocation (`0x0023E800`)** | `0–6.1 KB` | `0–6.1 KB` | `0–4.1 KB` | [`aries_v3.ld#L138-L164`](../../src/platform/ARIES/link/aries_v3.ld#L138-L164), [`hurdle_et1031...md#L97`](../../logs/dev/hurdle_et1031_csr_freeze_and_h19_mmio_proof.md#L97) |
| **NON-OVERLAPPING TOTAL RECOVERED FROM `229,500 B`** | **`94.7–122.2 KB`** (`-> 107.3–134.8 KB`) | **`89.5–117.0 KB`** (`-> 112.5–140.0 KB`) | **`27.3–42.0 KB`** (`-> 200.4–215.1 KB` w/ `PROBE=1`) | **Clean `3`/`4`: `123.8–169.5 KB` (`+78–124 KB` free) · `PROBE=1` `3P`/`4P`: `134.3–182.4 KB` (`+65–114 KB` free)** |

---

## 6. Decision Scoring & Deep-Dive Critique (0 to 10)

| Optimization | Score | Evaluation Rationale |
| :--- | :---: | :--- |
| **Enabling `-msave-restore -fno-jump-tables` in `ARIES.mk`** | **10/10** | Measured `-11,648 B` on 19 C files with `0` RVC / `0` M-ext in toolchain `save-restore.o`. |
| **Lowering `EEPROM_SIZE` to `4096 B` After Decoding `.pg_registry`** | **9.5/10** | Proved `2,511 B` payload (`2,751 B` max / `2,749 B` runtime in [`phase19.5.txt`](../../tempfiles/olderfiles/phase19.5.txt)), overturning [`phase_08`](../../logs/dev/phase_08_param_group_storage.md#L30)'s unpruned `5.1 KB` assumption. |
| **Fixing `millis()` `__udivdi3` & Dropping Forgotten `common_pre.h` Flags** | **9.5/10** | Directly eliminates [`system.c#L169`](../../src/platform/ARIES/system.c#L169)'s `1,476 B` 64-bit div helper and `-8,753 B+` of unused racing features. |

### Deep-Dive Critique
- **What Went Wrong Previously:** Treating `phase_08`'s `5.1 KB` estimate as immutable and overlooking [`common_pre.h#L355-L441`](../../src/main/target/common_pre.h#L355-L441) + RISC-V `-msave-restore` left `~33–43 KB` of risk-free SRAM unused.
- **What Could Have Been Done Better:** Decoding `.pg_registry` (`pg.h#L46-L58`) and auditing `objdump -d` `libgcc`/shim call sites earlier immediately catches dead `__atomic_*_4` functions and `millis()`'s `0x00205634` `__udivdi3` jump.
- **What Were the Good Parts:** Reclaiming `~101–128 KB` leaves `> 119 KB` of free SRAM inside `242 KB`, allowing full NIDAR autonomy with generous safety margin.
