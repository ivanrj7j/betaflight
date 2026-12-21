# Decoupling & No-Hardware Regression Strategy (Batches 1–4)

- **Date:** `2026-12-21`
- **Branch:** `optimization/m10-gps-betaflight-test` (never touch `master`)
- **Status:** **STRATEGY RECORDED — NO PRODUCTION OR TEST CODE EDITED YET**
- **Scope:** Batches 1–4 only ([GNSS & compass](01_GNSS_AND_COMPASS.md), [IMU & barometer](02_IMU_AND_BAROMETER.md), [RC receiver & telemetry](03_RC_RECEIVER_AND_TELEMETRY.md), [Battery sensing & ESC output](04_BATTERY_SENSING_AND_ESC_OUTPUT.md)). [Batch 5](05_USB_BRIDGE_FLASH_AND_STATUS_LED.md) (CP2102N, AT25SF161/SPI3 logger, LED0, and Timer 2 `PA22` freeze blink) is **explicitly out of scope / untouched**.
- **Environment Constraint:** **No physical ARIES v3.0 hardware access for the next week.** All verification during this window is host/replay/compiler/ELF-based; physical bench verification waits until hardware returns.
- **Related References:** [Audit overview](README.md) · [Runtime concurrency audit](../20_ARIES_RUNTIME_CONCURRENCY_AUDIT/README.md) · [Knowledge gaps](../../CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md) · [Build audit script](../../../src/test/unit/aries/build_verify.sh) · [ELF invariants](../../../src/test/unit/aries_elf_invariants_unittest.py)

---

## 1. Non-Negotiable Ground Rules

1. **Zero unintended behavior change.** Pure decoupling commits must preserve exact observable behavior of the baseline firmware.
2. **Freeze hardware-only truths while hardware is unavailable.** Register bit meanings, clock divisors, pin mappings, timing constants, and IRQ sequences stay byte-for-byte identical to the last silicon-verified baseline unless fixing a specifically reproduced bug.
3. **Anti-assumption gate.** Any item marked `[PENDING TEAM CONFIRMATION]` in [CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md](../../CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md) (final `UART1` ER8 vs. SiK allocation, replacement sensor SKUs/orientations, writable flash region, ESC protocol, divider calibration) remains configurable and unassumed.
4. **Preserve the default full combined profile.** Keep the verified combined build (`BENCH_DUAL_USB`, `M10=1`, `INA219=1`, `PROBE=1`, `CLI=0`, `DEV_LOGGING=0`) working as an explicit default/preset alias throughout.
5. **No silent driver bloat.** Only the selected driver for each slot is compiled and linked (extending the `USE_MAG_SINGLE_DRIVER` pattern), keeping total footprint strictly `<= 247,808 B` (`242 KB` bootloader-safe limit).

---

## 2. Target Decoupled Architecture (Declarative Per-Slot Selection)

### 2.1 User Goal: One Default Stack + Independent Per-Slot Overrides
- Building with no overrides produces the canonical default hardware stack.
- Each Batch 1–4 slot is selectable independently at build time (via Make variables, and optionally a thin `scripts/` CLI wrapper providing literal `--<slot> <name>` flags and `--list`):
  - `gps` · `mag` · `imu` · `baro` · `rx` · `telem` · `vbat` · `curr` · `esc`
- Selecting a component only selects drivers that **already exist** in the repo. Unknown names, missing drivers, conflicting UART/bus ownership, or unsupported electrical capabilities (e.g., inverted SBUS without hardware inverter) **fail the build immediately** before compilation.

### 2.2 Static 4-Step Compile-Time Resolution Pipeline
1. **Central registry (`src/platform/ARIES/mk/`):** One declarative table maps each slot choice name to `{source file(s), USE_* macro(s), fresh defaults (bus/UART, addr/baud, policy flags)}`.
2. **Fail-fast validation:** Make checks every knob with strict allowlists (eliminating Make `=1` vs. C `>0` mismatches like `GNSS-MAG-01`) and rejects resource conflicts.
3. **Single-driver filtering (`target.mk` → `ARIES.mk` → `mk/source.mk`):** Unselected sibling drivers stay in `MCU_EXCLUDES`; only the selected driver's `.c` file is compiled and linked.
4. **Standard `#ifdef USE_*` dispatch:** Shared C code consumes generic macros and function-pointer contracts (`gpsSol`, `magDev_t`, `gyroDev_t`/`accDev_t`, `baroDev_t`, `rxRuntimeState_t`, `motorDevice_t`, meter APIs). Core flight code never branches on module brand names (`M10`, `ER8`, `SKU12040`).

### 2.3 Three-Layer File Placement (No New Directories)

| Layer | Location | What Lives Here (Batches 1–4) |
| :--- | :--- | :--- |
| **Board selection, wiring & SoC transports** | `src/platform/ARIES/` | Build registry & exclusions (`mk/ARIES.mk`, `target/ARIESV3/target.mk`); board defaults/pins/constraints (`target/ARIESV3/{target.h,config.h}`); MCU peripheral transports (`serial_uart_aries.c`, `bus_i2c_aries.c`, `bus_spi_aries.c`, `exti_aries.c`, `pwm_motor_aries.c`); ARIES board-bound power adapters (`adc_aries.c`, `ina219_aries.c`); `[M10]`/`INA219` compile gates in `aries_probe.c` only (not Timer 2 `PA22` LED blink). |
| **Reusable external chip & protocol drivers** | `src/main/` | `io/gps.c` (or future `io/gps_<proto>.c`), `drivers/compass/`, `drivers/accgyro/`, `drivers/barometer/`, `rx/`, `telemetry/`, `drivers/motor.c`, `drivers/pwm_output.c`. |
| **Hardware-agnostic common flight logic** | `src/main/` | Driver contracts (`*.h`, `drivers/bus_i2c_busdev.c`), orchestration/consumers (`sensors/`, `flight/`, `msp/`, `io/serial*.c`), PG templates (`pg/`), generic validation (`config/config.c` with ARIES bench-override policy strictly opt-in). Keep `target/common_post.h` guarded by standard Betaflight macros only. |
| **Verification** | `src/test/` | Host C++/Python unit, replay, and contract suites (`src/test/unit/`), `src/test/Makefile`, and ELF matrix audits (`src/test/unit/aries_elf_invariants_unittest.py`). |

### 2.4 Worked Reference Example: Holybro M10 GNSS
There is **no `m10.c` driver** — the M10 speaks standard UBX via shared [`src/main/io/gps.c`](../../../src/main/io/gps.c). Today `ARIES_M10_GPS_BENCH` leaks across [`target.h`](../../../src/platform/ARIES/target/ARIESV3/target.h#L95-L103), [`target.h`](../../../src/platform/ARIES/target/ARIESV3/target.h#L347-L358), [`target.mk`](../../../src/platform/ARIES/target/ARIESV3/target.mk#L139-L144), [`ARIES.mk`](../../../src/platform/ARIES/mk/ARIES.mk#L61-L97), [`ARIES.mk`](../../../src/platform/ARIES/mk/ARIES.mk#L278-L282), [`pg/gps.c`](../../../src/main/pg/gps.c#L35-L68), [`io/gps.c`](../../../src/main/io/gps.c#L509-L517), [`io/gps.c`](../../../src/main/io/gps.c#L1666-L1671), `config.c`, and `aries_probe.c`.

After decoupling:
- `m10_ubx` becomes **one registry row** in `src/platform/ARIES/mk/` enabling `USE_GPS` + `USE_GPS_UBLOX`, `GPS_UART=SERIAL_PORT_USART2`, `DEFAULT_GPS_PROVIDER=GPS_UBLOX`, `DEFAULT_GPS_BAUD=BAUD_230400`, `DEFAULT_GPS_AUTOCONFIG=GPS_AUTOCONFIG_OFF`, and a **generic** fixed-stream capability macro (not named `M10`).
- Compass selection (`ist8310` vs. `lis3mdl`) moves completely to the `mag` slot.
- Bench warm-boot override moves behind an explicit bench-recovery flag; `[M10]` diagnostics stay strictly behind `ARIES_PROBE_DEBUG`.
- `src/main/pg/gps.c` and `src/main/io/gps.c` contain **zero** `ARIES_M10_GPS_BENCH` references.
- Future UBX/NMEA swaps = **1 registry row, 0 common edits**; a brand-new protocol = **1 parser file + 1 `#ifdef` dispatch case + 1 registry row**.

---

## 3. General Unit-Testing Methodology (No-Hardware Week)

> **Honest boundary:** Software tests cannot verify electrical levels, pull-ups, baud clock drift, physical axis orientation, real ISR latency, or silicon errata. The objective is **100% proven behavioral, build, ABI, and machine-code equivalence** across everything software controls, paired with a frozen hardware baseline.

### 3.1 Two-Phase Test Lock
- **Pure decoupling (equivalence) commits:** Write characterization tests against the current code first; they must pass **before and after** with zero edits to assertions. If an existing test breaks during a pure refactor, assume a regression (never relax the test).
- **Bug-fix commits:** Separate from decoupling commits. Write the contract test first and verify it **fails (red)** for the exact expected reason against unfixed code before applying the fix to turn it **green**.
- **Never delete or weaken existing tests.** Redirect legacy profile tests through preset aliases where needed (e.g., preserving [`aries_m10_gps_bench_unittest.cc`](../../../src/test/unit/aries_m10_gps_bench_unittest.cc)).

### 3.2 Real-Seam Testing (Ban "Liar Mocks")
- Mock **only** the lowest hardware boundary (MMIO registers, raw wire bytes, deterministic fake clock ticks).
- **Compile and execute the real driver + real wrapper + real shared caller together** (e.g., never stub `busBusy()` to always return idle when testing `bus_i2c_busdev.c` completion lifetimes).
- Do not rely on hardcoded duplicate sets (as in [`aries_mcu_excludes_unittest.cc`](../../../src/test/unit/aries_mcu_excludes_unittest.cc)) or source-grep checks as behavioral proof.

### 3.3 Seven Mandatory Test Dimensions per Decoupled Boundary
1. **Golden replay** — feed real historical wire/capture bytes and assert identical outputs before and after decoupling.
2. **Negative & fail-fast tests** — invalid flags/names rejected, wrong ID/NACK/bad checksum rejected, unsupported options refused loudly, unselected drivers confirmed **absent** from linked ELFs.
3. **Every-step fault injection (1..N matrix)** — inject failure at step 1, 2, …, N of every multi-step init/read/commit path; verify no false healthy/ready flag, no partial state published, clean cleanup, and recovery on the next healthy call.
4. **Multi-tick state lifetime & recovery** — step FSMs through `idle → submit → busy → late completion → error → post-error poll → retry → recovered` (catches sticky errors, unreset buffers on reopen, starvation).
5. **Fake-clock, rollover & contention** — test `t=0`, `timeout-1`, `timeout`, `timeout+1`, jitter, **32-bit unsigned wraparound** (`0xFFFFFFFF → 0x00000000`), and concurrent competing clients over shared buses/rings.
6. **Three-world config & migration matrix** — (a) cold blank reset, (b) dirty warm boot over *incompatible retained PGs*, (c) unrelated-PG preservation control.
7. **Boundary & arithmetic extremes** — `0`, `min-1`, `min`, nominal, `max`, `max+1`, negative, empty/full/truncated/oversized buffers, and intermediate integer overflow before cast/division.

### 3.4 Depth × Width, Equivalence & Static Proof Multipliers
- **Explicit Depth × Width matrix:** Enumerate columns (build combos, entry points, callers, enum/switch branches, error codes, FSM states) × rows (the 7 dimensions above) so blind spots cannot hide behind large test counts.
- **Branch-coverage diffing (`gcov`):** Use `--coverage` (already supported via `GCOV_PREFIX` in `src/test/Makefile`). Require **branch coverage >= baseline** on every touched file; every split `#ifdef`/selector branch executes both sides.
- **Differential / shadow testing:** Snapshot pre-refactor outputs across a large input corpus (or compare old vs. new side-by-side) and assert bit-exact equality (return values, emitted bytes, transitions, zero-padded `memcmp`).
- **Exhaustive FSM transition tables (`State × Event`):** Include out-of-order and "impossible" events (timeout while idle, completion while unsubmitted, error during recovery, re-init mid-transfer).
- **Deterministic fuzz / property-based tests:** Fixed-seed PRNG throwing arbitrary chunk splits (`1..N`), truncation, garbage prefixes, bit flips, random interleaving, and wrap timestamps; assert crash-free, OOB-free, livelock-free, range/CRC invariants. Save any failing seed permanently.
- **Combinatorial build matrix:** Default full stack + minimal/`none` stack + **pairwise** slot coverage + known-illegal combinations asserted to fail loudly.
- **Compiler strictness, headers, ABI & stack usage:**
  - Strict warnings: `-Wundef` (catches silently zeroed renamed macros), `-Wswitch-enum`, `-Wshadow`, `-Wconversion`, `-Wsign-compare`.
  - Host sanitizers: `-fsanitize=address,undefined` on newly exercised C code.
  - Self-contained header compilation checks (no hidden include-order dependencies).
  - ABI/layout freeze: `sizeof`, `offsetof`, enum values, and PG version numbers.
  - RISC-V `-fstack-usage` diff on refactored functions (protects the 8 KB stack without hardware).
- **Order-independence & simulated preemption:** Run suites with `--gtest_shuffle`; exercise double `init()`/`close()` and `update()` before `init()`; trigger fake ISR callbacks mid-operation inside MMIO/wire hooks.
- **Mutation check:** Temporarily perturb one guard/branch/error check per new test suite and verify at least one test immediately turns **red**.

### 3.5 Target ELF & Silicon Invariant Gates (Every Build)
Run [`src/test/unit/aries/build_verify.sh`](../../../src/test/unit/aries/build_verify.sh) and [`src/test/unit/aries_elf_invariants_unittest.py`](../../../src/test/unit/aries_elf_invariants_unittest.py) (`ARIES_EXPECT_M10_MAG=1 ARIES_EXPECT_M10_PROBE=1` for the full combined preset):
- Size `<= 247,808 B`, entry `0x00202000`, `_end <= 0x0023E800`, `_stack_size == 0x2000`, `>= 32 B` `.noinit`→`.stack` guard band, `trap_entry` 64 B aligned.
- `0` RVC (16-bit), `0` hardware M-ext, `0` HW-FP instructions.
- `0` `csrc/csrrci mstatus`, `0` runtime `csrs mstatus, 8`, H19 MMIO `0x20010` + `fence`, `fence; 4x nop` before every `mret`.
- `eepromData` strictly `8,192 B` inside `.noinit` (`CONFIG_IN_RAM`).
- No `libnosys.a(getreent.o)`, `.sdata/.sbss` inside 12-bit GP window, no `strtoll`/`strtoull`, check Audit 6 double-precision warnings.
- **Positive + negative symbol assertions** confirming selected drivers are linked and unselected/conflicting drivers are absent; compare symbol/section size deltas against the archived baseline ELF.

---

## 4. Real Proxy-Log Replay Strategy (`tempfiles/`)

Verified archive inventory currently available in `tempfiles/`:
- ~30 `com9_*_proxy.log` and `com10_*_proxy.log` captures (multi-MB total), 6 Mission Planner `.tlog` files, plus older Dec 12–13 captures in `tempfiles/older files/`.
- Verified formats: timestamped chunked `[RX ...]` `HEX : ...` bytes (e.g., `64 B` / `4 B` / `34 B` MAVLink v2 `FD ...` splits), `[TX(...) <- WS ... MSP1/MSP2(...)]` host commands, and probe text lines (`[HBHEX ...]`, `[M10 ...]`, `[RX1 ...]`).

Three replay levels:
1. **Proxy parser replay (no COM port):** Feed recorded `[RX]` hex chunks with original sizes and inter-chunk gaps (plus injected garbage prefixes, bit flips, truncations, and `>100 ms` gaps) into [`scripts/com_proxy.py`](../../../scripts/com_proxy.py).
2. **Firmware C replay + fault injection (highest decoupling value):** Feed extracted `TX` commands and raw GNSS/CRSF captures into real compiled C units (`serial_usb_mux.c`, `msp_serial.c`, `mavlink.c`, `gps.c`, `crsf.c`) with arbitrary splits, drops, ring-full backpressure, bad CRCs, and clock wraps; assert bit-exact pre- vs. post-decoupling equivalence.
3. **Round-trip protocol check:** Replay historical `[TX]` requests against decoupled firmware (with fixed synthetic sensor state) and verify emitted MSP/MAVLink reply IDs, payload lengths, and CRCs match recorded `[RX]` response structure.

**Honest scope limit:** Standard `com9`/`com10` proxy logs cover **UART0** only (MSP, MAVLink, probe text). Raw **I²C0/I²C2**, **SPI0**, and **Timer 1 PWM** transactions are verified via synthetic/modeled register traces inside `aries_host_mmio.*` (plus any raw UART1/UART2 captures already archived).

---

## 5. Recoverable Bug-Fix Protocol & Ledgers

When decoupling exposes a bug, keep legacy behavior instantly recoverable **without** leaving permanent `#ifdef OLD_BUG` rot in production code:

1. **One bug = one dedicated commit**, strictly separate from structural decoupling commits (`git revert <sha>` restores exact old behavior in one command).
2. **Greppable one-line code marker** right beside the fix:
   ```c
   // BEHAVIOR_FIX(<AUDIT_ID>): was <old behavior>; revert this commit to restore
   ```
3. **Dual-expectation regression test:** Reference the audit ID, exact old behavior, new expected behavior, and commit SHA.
4. **Preserve-or-ask rule for ambiguous quirks:** If behavior might be an intentional hardware workaround (timing delays, retries, clamps, POR assumptions), **do not silently change it** — ask first, or use a *temporary* compile-time A/B switch solely for the Week-2 bench check and delete it after silicon signoff.

### Behavior-Change Ledger *(Populate As Fixes Land)*

| Audit ID | File | Old Behavior | New Behavior | Test Proof | Commit SHA | Week-2 Bench Check |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| *(none yet)* | — | — | — | — | — | — |

### Week-2 Hardware Verification Delta Checklist *(Populate Per Commit)*

| Commit / Stage | Change Summary | Required Physical Bench Observable (Props Off, 5 V BEC, `470–1000 µF` Cap) | Status |
| :--- | :--- | :--- | :--- |
| Baseline archive | Save last silicon-verified `.bin`/`.elf`/`.map` before edits | Instant rollback reference | Pending |

---

## 6. Open Confirmations Before First Edit

1. **CLI interface:** Keep Make variables (`ARIES_GPS=...`) only, or also add a thin `scripts/` wrapper accepting literal `--gps <name>` / `--list` flags?
2. **Default profile vs. legacy bare fallback:** Should the new selector's default be the full verified stack (leaving bare `ARIES.mk` fallback intact if legacy target-config tests expect it) or update both?
3. **Ambiguous hardware-quirk policy:** Confirm how to treat items like `HD4-06` (explicit INA219 mode write vs. POR assumption) and `HD4-05` (hold/unavailable while armed vs. immediate `batteryDisconnect()`).

---

## 7. Decision Scoring Rubric (0–10) & Critique

| Decision | Score (0–10) | Rationale |
| :--- | :---: | :--- |
| **Batches 1–4 only (Batch 5 frozen)** | 9/10 | Caps blast radius during the no-hardware week; keeps logger/USB/LED0 untouched until needed. |
| **Declarative per-slot registry + single-driver linking** | 9.5/10 | Eliminates `ARIES_M10_GPS_BENCH` leakage across `src/main/`, stays inside the `242 KB` SRAM cap, and enables trivial future swaps. |
| **No `m10.c` driver fork (generic UBX + capability flag)** | 9.5/10 | Reuses Betaflight's shared UBX parser cleanly; prevents duplicating 545+ lines of protocol code per vendor SKU. |
| **Two-phase lock + real-seam testing + mutation checks** | 9.5/10 | Directly eliminates the historical "100% passing mocked tests on broken silicon" failure mode noted in `04_RETROSPECTIVE_TEST_LOGS.md`. |
| **Width × Depth + `gcov` branch diff + differential replay + fuzz + sanitizers + `-fstack-usage`** | 9.5/10 | Maximizes equivalence confidence across logic, UB, ABI, memory, and stack while hardware is unavailable. |
| **Dedicated bug-fix commit + `BEHAVIOR_FIX(<ID>)` marker + ledger** | 9/10 | Instant `git revert` recovery and full auditability with zero dead `#ifdef` bloat in production SRAM. |

### 3-Part Critique
- **What went wrong previously:** Bundling unrelated choices into `ARIES_M10_GPS_BENCH` caused Make `=1` vs. C `>0` drift, warm-boot clobbering, and vendor-name leakage in `src/main/`. Always-idle stubs and hardcoded exclusion sets (`aries_mcu_excludes_unittest.cc`) masked real wrapper bugs (e.g., IST8310 sticky-error recovery, BMP388 partial trim, `micros()` wrap failsafe).
- **What could be better / current limits:** Without hardware for a week, no test suite can prove real ET1031 timing, electrical levels, sensor orientation, or UART clock drift. Three standalone Batch 3 test fixtures also need Makefile hygiene fixes before the entire host suite runs from one command.
- **What is strong about this strategy:** It converts existing multi-MB `tempfiles/` captures into deterministic regression evidence, strictly isolates pure refactoring from behavioral fixes, guarantees instant rollback, and keeps core Betaflight cleanly decoupled for future hardware swaps.
