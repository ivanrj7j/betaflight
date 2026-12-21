# Decoupling & No-Hardware Regression Strategy (Batches 1–4)

- **Date:** `2026-12-21`
- **Branch:** `optimization/hardware-decoupling` (branched off `optimization/m10-gps-betaflight-test` @ `529398c4474c052ab58bf0d05bbe760e677dd9e1`; never touch `master`)
- **Status:** **Batches 1–4 COMPLETE, `72/72` C++ Host Green (`960/960`), & Bare-Board Silicon Verified (Batch 5 Frozen)** — see [Changes & Assumptions Register](07_DECOUPLING_CHANGES_AND_ASSUMPTIONS.md)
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

### Discovered Bugs Beyond Written Audit *(TDD Step 1 — Unfixed Until Code Phase)*

| Bug ID | Batch | File & Lines | Root Cause & Real-World Impact | Regression Test & Status |
| :--- | :---: | :--- | :--- | :--- |
| **`B1-NEW-01`** | Batch 1 | `src/main/drivers/bus_i2c_busdev.c:145-149` | When `ist8310Read()` has `asyncSeq == 0` (idle between transfers), `i2cBusBusy()` fell through to controller-wide `i2cBusy(busDev, error)`. A sibling `I2C0` NACK (e.g., INA219 @ `0x40` or BMP388 @ `0x76`) left `i2cDevice[I2CDEV_0].state.error = true`, which `ist8310Read()` treated as its own error and stalled until another transfer cleared the shared flag. | **FIXED** (`71a8e5dbd`) — `src/test/unit/aries_batch1_ist8310_contract_unittest.cc` (`Defect_B1New01_SharedI2c0SiblingNack_DoesNotPoisonIst8310Sequence`, **PASS**) |
| **`B1-NEW-02`** | Batch 1 | `src/main/drivers/compass/compass_ist8310.c:123-138` | `ist8310Read()` held `static state`, `status`, `retries`, and `pendingSample` that `ist8310Init()` never reset (unlike `lis3mdlInit()`, which resets `lis3mdlPendingRead = true`). Re-initializing after a wedged/failed read inherited stale FSM state and retries (also leaked across unit tests in the same process). | **FIXED** (`73be913e0`; test decoupled from `GNSS-MAG-06` in `14bae5f0d`) — `src/test/unit/aries_batch1_ist8310_contract_unittest.cc` (`Defect_B1New02_Ist8310Init_MustResetStaticReadFsmAfterWedgedState`, **PASS**) |
| **`B3-NEW-01`** | Batch 3 | `src/main/rx/sbus.c:175-182` | Alongside `HD3-03` (unreset `position`/`done`), `sbusInit()` never cleared `sbusFrameData.lastByteAtUs`. When `sbusInit()` reopens while `position == 25` and `microsISR()` is behind the stale `lastByteAtUs`, `interByteUs > SBUS_INTERBYTE_TIMEOUT_US` is false and every incoming SBUS byte is dropped. Fixed via `memset(&sbusFrameData, 0, sizeof(sbusFrameData))`. | **FIXED** (`628d9dc6c`) — `src/test/unit/aries_batch3_sbus_handover_unittest.cc` (`2/2 PASS`) |
| **`B4-NEW-01`** | Batch 4 | `src/main/sensors/battery.c:531` | `static uint32_t ibatLastServiced` inside `batteryUpdateCurrentMeter()` is never reset by `batteryInit()` or `currentMeterADCInit()`. Combined with `HD4-07b` (early return while `batteryCellCount == 0`), a stale timestamp persists across re-init/mode resets. Fixed via file-scope `ibatLastServiced` + `ibatLastServicedValid` reset in `batteryInit()` and on `batteryCellCount == 0`. | **FIXED** (`3e1990592`) — `src/test/unit/aries_batch4_battery_contract_unittest.cc` (`8/8 PASS`) |

*(Batch 4 archive notes: `b4_pwm_timer1_phase16_standalone_bench.txt` is truncated at line 160 inside `TEST 17/18` — the full `TEST 18/20` Timer 1 base `0x10000A14` output lives in Batch 2's `b2_icm42688p_phase18_standalone_bench.txt`. The 3 INA219 starvation/error-storm logs (`short_fault`, `long_fault`, `error_storm`) record `bus[0x02]=unavailable` (`18`, `590`, `102` times respectively) with `0` numeric bus words, whereas `b4_ina219_combined_post_fix_20261218.log` records `74` numeric words and `0` unavailable.)*

*(Audit drift verified in Batch 3 on branch `529398c4`: `HD3-05` wrap-safe RX failsafe age is already implemented in `src/main/rx/rx.c:1087-1089`, and `HD3-06` `crsfSubsetFlightMask` is already implemented in `src/main/rx/crsf.c:654-668`. Both are locked with GREEN regression guards in `src/test/unit/aries_batch3_rx_replay_unittest.cc`.)*

*(Parser note, not a bug: in `src/main/io/gps.c:2989`, `UBLOX_MAX_PAYLOAD_SANITY_SIZE` is `776`, so a stray `0xB5 0x62 0x99 0x01` immediately before a real `NAV-PVT` parses `0x62B5` as length, rejects it, and returns to `SYNC_1` — consuming the real frame's `0xB5 0x62` preamble because `0x62 != 0xB5`. That is standard UBX byte-stream framing ambiguity, not a sanity-check defect.)*

### Behavior-Change Ledger *(Populate As Fixes Land)*

| Audit ID | File | Old Behavior | New Behavior | Test Proof | Commit SHA | Week-2 Bench Check |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **`GNSS-MAG-01`** | `src/platform/ARIES/mk/ARIES.mk` | Non-boolean `ARIES_M10_GPS_BENCH` (e.g., `2`) silently passed Make checks while disagreeing with C `#if > 0` | Strict allowlist rejects any value outside `{0,1}` at parse time via `$(error ...)` | `aries_batch1_build_gate_unittest.py` (`4/4 PASS`) | `0ed2f6422` | N/A (build-time gate) |
| **`GNSS-MAG-06`** | `src/main/drivers/bus_i2c_busdev.c` | `asyncFailed` stayed latched with nonzero `asyncSeq` after non-busy delivery, wedging `ist8310Read()` forever on a single NACK | Clears `asyncSeq = 0U` and `asyncFailed = false` once `!busStillBusy` delivers the result | `aries_batch1_ist8310_contract_unittest.cc` (`Defect_GnssMag06_*`, **9/9 PASS**) | `cdb351985` | Confirm `I2C0` IST8310 recovers after transient `SDA0`/`SCL0` disturbance |
| **`B1-NEW-02`** | `src/main/drivers/compass/compass_ist8310.c` | `ist8310Init()` left `static state/status/retries/pendingSample` stale across re-init | Promoted to file-scope `ist8310*` statics and reset in `ist8310Init()` | `aries_batch1_ist8310_contract_unittest.cc` (`Defect_B1New02_*`, **9/9 PASS**) | `73be913e0` (test `14bae5f0d`) | Confirm clean mag readout after reboot/re-init |
| **`GNSS-MAG-07`** | `src/main/drivers/compass/compass_lis3mdl.c` | Ignored return values of 5 `busWriteRegister()` init writes and always waited `delay(100)` / returned `true` | Checks all 5 init writes; returns `false` immediately skipping `delay(100)` on any NACK | `aries_batch1_lis3mdl_contract_unittest.cc` (`6/6 PASS`) | `d6b00b57f` | Optional if testing `--mag lis3mdl` |
| **`GNSS-MAG-03`** | `src/main/config/config.c` | `ensureUsbBenchTelemetryConfig()` unconditionally overwrote saved GPS/RX settings on every warm boot | Guards reclaim with `needsBenchReclaim` (invalid serial config, disabled `FEATURE_GPS`/`FEATURE_RX_SERIAL`, `NONE`/USB-port conflict, `serialrx_inverted`, `halfDuplex`, or explicit `ARIES_BENCH_AUTO_RECOVER > 0`) | `aries_batch1_config_coupling_unittest.cc` (`5/5 PASS`), `aries_dual_usb_boot_unittest.cc` (`5/5 PASS`), `aries_m10_mavlink_boot_unittest.cc` (`9/9 PASS`) | `7741004bc` | Save non-default `gps_baud` / `autoConfig=ON` + `MSP_EEPROM_WRITE` + `MSP_REBOOT`; verify preserved |
| **`B1-NEW-01`** | `src/main/drivers/bus_i2c_busdev.c` | Idle `asyncSeq == 0` fell through to shared controller `i2cBusy(busDev, error)`, so sibling `I2C0` NACK poisoned `ist8310Read()` | When `error != NULL && asyncSeq == 0U` on `ARIES`, sets `*error = false` and returns `i2cBusy(busDev, NULL)` | `aries_batch1_ist8310_contract_unittest.cc` (`Defect_B1New01_*`, **9/9 PASS**) | `71a8e5dbd` | Run `INA219` + `IST8310` together; confirm disconnected/NACKed sibling does not freeze `MAG` |
| **`HD2-02`** | `src/main/drivers/accgyro/accgyro_spi_icm426xx.c`, `src/main/sensors/gyro_init.c` | `icm426xxSoftReset()` and `PWR_MGMT0` writes were unchecked; `gyroInit()` still published `SENSOR_GYRO` if `initFn` latched `transferFailed` | `icm426xxSoftReset()` returns `bool` checking bank-select & reset; `icm426xxSpiDetect()` checks reset & `PWR_MGMT0`; `gyroInit()` drops any gyro whose `bus->transferFailed` is latched and clears `SENSOR_GYRO` if none remain | `aries_batch2_imu_contract_unittest.cc` (`Defect_Hd2_02_*`, **7/8 PASS**), `aries_spi_hw_unittest` (`32/32 PASS`) | `bce1bf79f` | Test ICM-42688P boot and disconnected/faulted SPI0 recovery |
| **`HD2-04` (SPI)** | `src/platform/ARIES/bus_spi_aries.c` | `spiCalculateDivider()` clamped `< 6.25 MHz` requests to `DIV_32` (`3.125 MHz`), exceeding `<= 1 MHz` probe ceiling | Adds VEGA SDK `SPI_BAUD_CFD_128..2048` (`5..9`) so `1 MHz` maps to `DIV_128` (`781.25 kHz`), keeping `>= 12.5 MHz` clamped to `DIV_8` (`exti_aries.c` Bank-0 1-pin Erratum 6 limit intentionally retained) | `aries_batch2_imu_contract_unittest.cc` (`8/8 PASS` after `7ad2213d5` inverted Bank-0 test to enforce Erratum 6 guardrail) | `03f6dab25` (test `7ad2213d5`) | Confirm ICM-42688P probes cleanly at `781.25 kHz` then switches to `12.5 MHz` |
| **`HD2-05`** | `src/main/drivers/barometer/barometer_bmp388.c` | `bmp388Detect()` reused stale `bmp388_chip_id` and ignored ID, `INT_CTRL`, trim (`16+5`), `OSR`, and async first-conversion failures (`busBusy(..., NULL)`) | Resets `bmp388_chip_id = 0`, checks all 5 bus steps plus `busError` from `while (busBusy(..., &busError))`, restores `defaultAddressApplied` & calls `bmp388BusDeinit()` on any failure | `aries_batch2_baro_contract_unittest.cc` (`8/8 PASS`), `aries_phase6_i2c_sensors_unittest` (`18/18 PASS`) | `7e88e6846` | Confirm absent/NACKed BMP388 never publishes `SENSOR_BARO` and valid BMP388 reads room pressure |
| **`HD2-07`** | `src/main/drivers/barometer/barometer_bmp388.c` | Claimed `OWNER_BARO_EOC` and enabled EXTI before verifying chip ID or setup, leaving blocking I²C ISR active on absent BMP388 | Defers `IOInit(OWNER_BARO_EOC)`, `EXTIHandlerInit`, `EXTIConfig`, `EXTIEnable` until all detect/trim/OSR/first-conversion checks succeed | `aries_batch2_baro_contract_unittest.cc` (`Defect_Hd2_07_*`, **8/8 PASS**) | `9406053e7` | Optional if wiring BMP388 EOC pin |
| **`HD3-03` / `B3-NEW-01`** | `src/main/rx/sbus.c` | `sbusInit()` left static `position`, `done`, frame bytes, and `lastByteAtUs` stale across reopen | `memset(&sbusFrameData, 0, sizeof(sbusFrameData))` in `sbusInit()` | `aries_batch3_sbus_handover_unittest.cc` (`2/2 PASS`) | `628d9dc6c` | Optional if enabling SBUS |
| **`HD3-08`** | `src/main/telemetry/mavlink.c` | Retained `mavlink_extra2_rate == 0` silenced `HEARTBEAT` permanently | On `ARIES`, enforces a `1000 ms` (1 Hz) floor on `MAVLINK_MSG_ID_HEARTBEAT` (`VFR_HUD` stays disabled) | `aries_batch3_mavlink_contract_unittest.cc` (`25/25 PASS`) | `74900bc97` (test `0963558bc`) | Verify MAVLink heartbeats persist even if `extra2_rate=0` |
| **`HD4-03`** | `src/platform/ARIES/adc_aries.c` | Conversion wait anchored to config write submission time | Restamps `adcConvStartUs = currentTimeUs` when `WAIT_CFG_WRITE` completes | `aries_batch4_battery_contract_unittest.cc` (`8/8 PASS`), `aries_phase6_i2c_sensors_unittest` (`18/18 PASS`) | `c7c6dabb0` | Confirm stable ADS1015 voltage/current with delayed `I2C2` traffic |
| **`HD4-04`** | `src/platform/ARIES/adc_aries.c` | Controller-wide `i2cBusy()` check & stuck on failing channel forever | Per-sequence `ariesI2cQuerySeq()` tracking + `ariesAdcSelectNextChannel()` on write/read error | `aries_batch4_battery_contract_unittest.cc` (`8/8 PASS`) | `3e7fb59c3` | Confirm `AIN0` disconnect/NACK does not starve `AIN1` |
| **`HD4-05`** | `src/main/sensors/battery.c` | Transient INA219 fault while `ARMED` called `batteryDisconnect()` | Skips `batteryDisconnect()` while `ARMING_FLAG(ARMED)` (still reports `0 V`) | `aries_batch4_battery_contract_unittest.cc` (`8/8 PASS`), `aries_ina219_battery_unittest` (`15/15 PASS`) | `08c13ee0c` | Test transient `I2C0` fault while armed on bench (props off) |
| **`HD4-06`** | `src/platform/ARIES/ina219_aries.c` | Never wrote continuous mode (`0x399F`) to `CONFIG_REG` (`0x00`) | Writes `{0x39, 0x9F}` on first idle `I2C0` turn; retries at `50 ms` cadence on NACK | `aries_batch4_battery_contract_unittest.cc` (`8/8 PASS`), `aries_ina219_battery_unittest` (`15/15 PASS`) | `fde436a98` | Verify power-down INA219 wakes cleanly; bare-board `i2c0Err` stays `~20 Hz` |
| **`HD4-07`** | `src/main/sensors/current.c` | `amperageLatest * lastUpdateAt` overflowed `int32_t` at `10 A * 3 s` | Casts both operands to `float` before multiplying (`0` double-float / `int64_t` helpers) | `aries_batch4_battery_contract_unittest.cc` (`8/8 PASS`) | `3a4d35a17` | Confirm positive mAh integration under sustained load |
| **`HD4-09`** | `src/platform/ARIES/pwm_motor_aries.c` | Invalid non-zero `ioTag` skipped & compacted remaining motors | Returns `false` during preflight validation (`tag == 0` still skips) | `aries_batch4_pwm_contract_unittest.cc` (`4/4 PASS`), `aries_pwm_motor_unittest` (`37/37 PASS`) | `930ad7b54` | Confirm normal `PA1..PA4` motor spin & invalid pin fails init cleanly |

### Week-2 Hardware Verification Delta Checklist *(Populate Per Commit)*

| Commit / Stage | Change Summary | Required Physical Bench Observable (Props Off, 5 V BEC, `470–1000 µF` Cap) | Status |
| :--- | :--- | :--- | :--- |
| Baseline archive | Pre-decoupling `.bin`/`.elf`/`.map` in `tempfiles/decoupling_baseline/` | Instant rollback reference (`combined_dual_usb_full`: `175,232 B`, `bench_plain`: `131,232 B`, `mavlink_only`: `121,132 B`) | Saved |
| Batch 1 (`03ef5e387`..`4418b0868`) | Declarative `ARIES_GPS`/`ARIES_MAG` registry + `scripts/build_aries.py` + 6 Batch 1 fixes (`GNSS-MAG-01/03/06/07`, `B1-NEW-01/02`) | Flash `tempfiles/phase_decoupling_b1/betaflight_ARIESV3.bin` (`175,300 B`, `0` RVC); check `[M10 ...]`, `[RX1 ...]`, `[INA219 ...]`, `MSP_STATUS` mask `0x000C`, warm-boot preservation of saved GPS settings, and `I2C0` coexistence/recovery | **Bare-board PASS** (`com9_20261221_162639_proxy.log`, `44/44` `ok=1`, Save/Reboot PASS); peripheral wire + GPS-tab checks pending HW |
| Batch 2 (`421ba783f`..`9406053e7`) | Declarative `ARIES_IMU`/`ARIES_BARO` registry + `--imu`/`--baro` CLI + `HD2-02`, `HD2-04` (SPI), `HD2-05`, `HD2-07` (`exti_aries.c` Erratum 6 untouched) | Flash `tempfiles/phase_decoupling_b2/betaflight_ARIESV3.bin` (`175,444 B`, `0` RVC); bare-board smoke + when HW returns confirm ICM-42688P probes at `781.25 kHz` then runs `12.5 MHz` and BMP388 validates full trim/conversion | **Bare-board PASS** (`com9_20261221_165131_proxy.log`, `53/53` `ok=1`, `0` traps/CRC); IMU/baro wire checks pending HW |
| Batch 3 (`92b788502`..`b3cb334d5`) | Declarative `ARIES_RX`/`ARIES_TELEM` registry + `HD3-01` UART1 conflict gate + `HD3-03`/`B3-NEW-01` (`sbus.c`) + `HD3-08` (`mavlink.c`) | Flash `tempfiles/phase_decoupling_b3/betaflight_ARIESV3.bin` (`175,468 B`, `0` RVC); bare-board dual-USB MSP + MAVLink heartbeat check; ER8 & SiK UART1 wire checks pending HW | **Bare-board PASS** (`com9_20261221_170858_proxy.log`, `43/43` `ok=1`, `0` stalls, `180` HBs, Save/Reboot PASS); ER8/SiK pending HW |
| Batch 4 (`b7db3c8b1`..`7ad2213d5`) | Declarative `ARIES_VBAT`/`ARIES_CURR`/`ARIES_ESC` registry + `--vbat`/`--curr`/`--esc` CLI + `HD4-03/04/05/06/07/09` + `B4-NEW-01` + Erratum 6 test inversion | Flash `tempfiles/phase_decoupling_b4/betaflight_ARIESV3.bin` (`175,732 B`, `0` RVC); bare-board boot, dual-USB MSP + MAVLink, bounded `~20 Hz` `i2c0Err`; ADS1015/INA219/ESC wire checks pending HW | **Bare-board PASS** (`com9_20261221_172548_proxy.log`, `44/44` live `ok=1`, `i2c0Err=19.41/s`, `1,069` MAV2, `0` CRC/traps; `72/72` C++ host PASS); Save/Reboot not re-run in this capture; battery/ESC pending HW |

---

## 6. Open Confirmations (Resolved & Still Provisional)

1. **CLI interface (RESOLVED):** Added thin [`scripts/build_aries.py`](../../../scripts/build_aries.py) exposing `--list`, `--dry-run`, `--gps`, `--mag`, `--imu`, `--baro`, `--rx`, `--telem`, `--vbat`, `--curr`, `--esc`, backed directly by [`device_registry.mk`](../../../src/platform/ARIES/mk/device_registry.mk).
2. **Default profile vs. legacy bare fallback (RESOLVED):** `scripts/build_aries.py` defaults to the full combined build (`BENCH_DUAL_USB`, `INA219=1`, `M10=1`, `CLI=0`, `PROBE=1`, `DEV_LOGGING=0`), while bare `make TARGET=ARIESV3` retains legacy defaults (`BENCH`, `PROBE=0`, no M10/INA219) for existing target-config tests.
3. **Ambiguous hardware-quirk policy (STILL PROVISIONAL PENDING LIVE HW):** `HD4-06` (explicit `0x399F` INA219 write) and `HD4-05` (hold `batteryCellCount` while armed across transient INA219 fault) are implemented in separate `git revert`-able commits (`fde436a98`, `08c13ee0c`) and tracked with all 18 assumptions in [07_DECOUPLING_CHANGES_AND_ASSUMPTIONS.md](07_DECOUPLING_CHANGES_AND_ASSUMPTIONS.md). Confirm desired behavior once the INA219 module is reconnected.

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
