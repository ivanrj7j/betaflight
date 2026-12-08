# Code Audit Node 19: Phase 10 Audit 2 Bench Capture & `I2C2` Silicon Regression Debug (`hardware-debug` Steps D1–D3)

## 1. Executive Summary & File Traceability

- **Investigation State:** **Step D5 production fix & build verification complete; ready for host flash confirmation.** [Probe verdict and implementation handoff](../../logs/dev/phase_10_i2c2_probe_regression_report.md) · [Updated remediation log](../../logs/dev/opt_phase_10_audit_batches_2_4_remediation.md)
- **Branch & Baseline:** `optimization/nidar-v2-2-footprint-and-nav` (post-Batch 2/4 remediation on `15214a0fd`; working tree has Batch 2/4 fixes plus compile-time-gated `#if defined(ARIES_I2C_DIAG_PROBE)` instrumentation only)
- **Primary Bench Captures:**
  - Configurator (`BENCH_THIN_PROBE` built `Dec  8 2026 21:48:13`, bare board): [`tempfiles/betaflight_audit2.log`](../../tempfiles/betaflight_audit2.log) (`35,253` lines)
  - MAVLink (`MAVLINK_ONLY`, bare board): [`tempfiles/mavlink_audit2.log`](../../tempfiles/mavlink_audit2.log) (`891` lines)
  - Pre-Batch-2 Clean Reference (`Dec 6`): [`tempfiles/p10 betaflight.log`](../../tempfiles/p10%20betaflight.log), [`tempfiles/p10 mavlink.log`](../../tempfiles/p10%20mavlink.log)
- **Implicated Production Code:**
  - Non-blocking `I2C` driver: [`src/platform/ARIES/bus_i2c_aries.c`](../../src/platform/ARIES/bus_i2c_aries.c#L139-L311), [`src/platform/ARIES/include/platform/i2c_aries.h`](../../src/platform/ARIES/include/platform/i2c_aries.h#L41-L45)
  - Split-tick `ADS1015` (`U9` @ `0x48`, `I2CDEV_2`) ADC caller: [`src/platform/ARIES/adc_aries.c`](../../src/platform/ARIES/adc_aries.c#L173-L236)
  - Task scheduling & logger budget (`DRV-8` / `TEL-3`): [`src/main/fc/tasks.c`](../../src/main/fc/tasks.c#L436-L574), [`src/main/flight/aries_logger.c`](../../src/main/flight/aries_logger.c)
  - Reversible Step D3 probe hooks: [`aries_probe.h`](../../src/platform/ARIES/include/platform/aries_probe.h#L43-L60), [`aries_probe.c`](../../src/platform/ARIES/aries_probe.c#L160-L198)
- **Staged Post-Fix Verification Binaries (Ready for Host Flash):**
  - Clean / Thin-Probe deliverables in [`tempfiles/phase_10/SHA256SUMS`](../../tempfiles/phase_10/SHA256SUMS) (`8/8` OK: `bench` `170,844 B`, `bench_thin_probe` `171,908 B`, `mavlink_only` `117,480 B`, `mavlink_only_thin_probe` `118,308 B`, `0 B` diagnostic leakage).
  - Updated Step D5 diagnostic probe in [`tempfiles/phase_10_debug/betaflight_ARIESV3_bench_i2c_probe.bin`](../../tempfiles/phase_10_debug/betaflight_ARIESV3_bench_i2c_probe.bin) (`172,936 B` `.bin`, `201,438 / 247,808 B` SRAM, `_end = 0x002332e0`, `0` RVC/M-ext/FPU/`__*df*`, `build_verify.sh` `10/10 PASS`, SHA-256 `89145b6fea15736677d1234684918d67b27f3720903de0bbec457404c6dd6057`).

---

## 2. Decision & Investigation Scoring Rubric (0 to 10)

| Assessment Area / Decision | Score (0–10) | Evaluation Rationale |
| :--- | :---: | :--- |
| **`UART0` / `MSP` / `.noinit` / `MAVLink` Wire Stability in `audit2`** | **10 / 10** | Zero `[BAD CRC]`, zero `[TRAP]`, zero `[T2FRZ]`, zero `[STALL]`, `u1Err=0`, `u2Err=0`, `spi3=0`, `minSp=0x00232DA0` (`ok=1`) across `35,253` lines; `MSP_EEPROM_WRITE` + `MSP_REBOOT` persisted `Aircraft name: mr` in `.noinit`; `MAVLINK_ONLY` passed `4/4` wire checks (`0` unparsed chunks). |
| **Post-Batch-2 `I2C2` (`ADS1015` `U9`) Physical Silicon Regression** | **3.0 / 10** | Pre-Batch-2 `p10 betaflight.log` logged `1` `I2C2` error in ~3 min (`i2cErr total = 3`). `betaflight_audit2.log` spiked `i2c2Err` to `222` in the first `20 s` (and `209` in `20 s` after reboot -> `382` total) before slowing `> 10x` once the `SPI3` `20 s` cold-boot tail scan finished. |
| **Step D1/D2 Root-Cause Localization (Non-Guesswork Discipline)** | **9.5 / 10** | Stopped before guessing/patching blind; correlated exact `0..20 s` surge & `~25 s` inflection against `DRV-7` pre-step timeout (`2,500 us` step / `10,000 us` txn), `adcLastPollUs < 1500` throttling, `TASK_ARIES_LOGGER` `500 us` ticks, and `[HBHEX]` `maxLoopUs = 2,335..3,859 us`. |
| **Step D3 Reversible Probe Instrumentation Hygiene** | **9.5 / 10** | Isolated behind `#if defined(ARIES_I2C_DIAG_PROBE)` (`0 B` in normal profiles/tests, `16/16` ELF/artifact invariants & `19/19` host I2C+probe tests PASS), idle-guarded behind `ariesProbeUart0Idle()`, and staged out-of-band in `tempfiles/phase_10_debug/`. |

---

## 3. Forensic Event Timeline & Evidence (`Step D1`)

### A. [`betaflight_audit2.log`](../../tempfiles/betaflight_audit2.log) (`bench_thin_probe` built `Dec  8 2026 21:48:13`, bare board)

| Time / `ms` | Event / Telemetry Observed | Key Quantitative Signal |
| :--- | :--- | :--- |
| `21:56:08.474` | Boot 1 started (`FLASHER` -> `Flash Initialized`) | Cold-boot `TEL-3` `PROBE_STEP_VERIFY_ERASED_TAIL` running (`<= 500 us` per `100 Hz` tick) |
| `21:56:13.975` (`ms=5011`) | Idle `[HBHEX]` (pre-Configurator connect) | `maxLoopUs=2335`, `i2c0Err=2`, **`i2c2Err=47`** (`~9.4 errors/s` while idle) |
| `21:56:18.975` (`ms=10011`) | Idle `[HBHEX]` (still pre-Configurator connect) | `maxLoopUs=3598`, `i2c0Err=2`, **`i2c2Err=115`** (`+68` in `5 s` = `13.6 errors/s`!) |
| `21:56:21.730` | Configurator WS connect #1 (`API 1.49.0`, `ARV3`) | `MSP_ANALOG`/`MSP_BATTERY_STATE` read floating bare-USB `U9` (`7.7 -> 7.0 V`, `13.4–14.5 A`, `7–626 mAh`) |
| `21:56:23` -> `28` (`15s..20s`) | `[HBHEX]` + Configurator `I2C error detected` | `i2c2Err = 176 -> 222` (`~9–12 errors/s`) |
| **`21:56:33` -> `53` (`25s..45s`)** | **Post-tail-scan `[HBHEX]` inflection window** | `i2c2Err` slowed `> 10x`: **`224` (`+2`), `225` (`+1`), `227` (`+2`), `228` (`+1`), `236` (`+8`)** |
| `21:56:53.82..54.15` | Configurator Save (`MSP2_SET_TEXT` `"mr"`, `cmd=250`, `cmd=68`) | Clean `.noinit` persistence across warm reboot |
| `21:56:59` -> `21:57:14` (`5s..20s` post-reboot) | **Identical post-reboot surge** | `i2c2Err`: **`60` (`5s`) -> `130` (`10s`) -> `193` (`15s`) -> `209` (`20s`)**; then **`215` (`25s`)**, `217`, `218`, `222` -> creeping to **`382`** at `181063 ms` under MSP polling |
| `21:57:04` -> `21:59:55` | WS sessions #2/#3 + `1` `[STRAY 0x02]` CLI probe | Read back `Aircraft name: mr`; `get esc_sensor_uart` latched `maxLoopUs=65535`; `0` CRC errors/traps/stalls |

### B. [`mavlink_audit2.log`](../../tempfiles/mavlink_audit2.log) (`MAVLINK_ONLY`, `891` lines, bare board)

- **Passed:** `4/4` wire checks (`unsupported command acknowledgement`, `wrong-system routing`, `bad CRC rejection and recovery`, `split command frame`); `0` unparsed chunks; steady `SYS_STATUS`/`BATTERY_STATUS` (`6760–6960 mV`, `1295–1357 cA`, `46–87 mAh`).
- **Expected Fails (`2`):** `MAVLink 2 telemetry - waiting for GLOBAL_POSITION_INT, GPS_RAW_INT, MISSION_CURRENT` and `read-only mission download - waiting for MISSION_COUNT` (because [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h) keeps `#undef USE_GPS` and `#undef USE_FLIGHT_PLAN` gated pending `[PENDING CONFIRMATION 1..3]`, and [`phase8_mavlink_test.py`](../../scripts/phase8_mavlink_test.py) was run without `--transport-only`).
- **Open Check Gap:** `--log-only --log-list` was not invoked in this capture, so `LOG_ENTRY(0)` vs `"Log storage unavailable"` (`TEL-1`) was not exercised on silicon.

---

## 4. Deep-Dive Critique & Ranked Hypotheses (`Step D2`)

### What Went Wrong / Architectural Interaction Exposed by Silicon
On STM32, I2C interrupt handlers step each bus event immediately within microseconds. On ARIES v3.0, `I2C2` (`ADS1015 U9`) has **zero hardware IRQ (`ev_irq = 0, er_irq = 0`)** and `I2C0` runs polled via `ariesI2cPoll()`. Wait-sensitive `DRV-7` changes moved `stepDt >= 2,500 us` (`THEJAS32_I2C_STEP_TIMEOUT_US`) and `txnDt >= 10,000 us` (`I2C_TIMEOUT_US`) checks **before** inspecting `hw->SR0` in [`bus_i2c_aries.c#L293-L307`](../../src/platform/ARIES/bus_i2c_aries.c#L293-L307). Simultaneously, [`adc_aries.c#L181`](../../src/platform/ARIES/adc_aries.c#L181) throttles **all** calls (including in-flight `i2cBusy(I2CDEV_2)`) with `cmpTimeUs(currentTimeUs, adcLastPollUs) < 1500`:
- At nominal `1 kHz` `TASK_MAIN` (`1,000 us`), `adc_aries.c` skips every odd tick, giving a `~2,000 us` inter-poll interval (`5 * 2,000 us = 10,000 us` right on `I2C_TIMEOUT_US` for a 5–6 phase `i2cReadBuffer`).
- While `SPI3` `PROBE_STEP_VERIFY_ERASED_TAIL` uses up to `500 us` every `10 ms` during the first `~20 s` (and `maxLoopUs` hit `2,335–3,859 us`), polling intervals cross `2,500 us` / `10,000 us` and **abort already-completed `I2C2` transfers before `hw->SR0` is checked**.
- **Secondary Watch-Out for Future `I2C0` Sensors (`BMP388` / `LIS3MDL`):** Note that `taskUpdateBaro()` (`TASK_BARO`, `20 ms` convert) and `taskUpdateMag()` (`TASK_COMPASS` `10 Hz` / `100 ms`) also exceed `2,500 us` / `10,000 us` between task dispatches unless active I2C transactions are polled directly at `>= 1 kHz`!

### Ranked Hypotheses Under Test

| ID | Rank | Hypothesis | Exact Discriminating Prediction on `[I2C2D ...]` Probe |
| :--- | :---: | :--- | :--- |
| **`H1`** | **Primary** | Pre-step timeout check (`2,500 us` step / `10,000 us` txn) aborts already-completed `I2C2` transfers because `adcLastPollUs < 1500` + `TASK_ARIES_LOGGER` `500 us` ticks delay `ariesI2cPoll(I2CDEV_2)` past deadlines. | **`sR > 0`** and/or **`tR > 0`** (timeout fired when `hw->SR0` ALREADY had the expected completion bit set and `n == 0`), with `gap >= 2500` or `tDt >= 10000`. |
| **`H2`** | **Secondary** | Skipping `TXCLR` when `SR0_TxFFE` is already set (`bus_i2c_aries.c:143`) or waiting only on `SR0_TxFFE` (`line 164`) leaves stale/mismatched VEGA IP flags on physical `I2C2`. | **`n > 0`** or **`sH > 0`** persisting after `25 s` independently of `gap` (`< 2500 us`). |
| **`H3`** | **Hardware** | Physical electrical glitch or genuine `ADS1015` NACK on `I2C2`. | **`n > 0`** with `s1 & 0x01` regardless of `gap`/`pDt`/`tDt` timing. |

---

## 5. Step D3 Probe Specification & Hand-Off State

- **Probe Macro:** `-DARIES_I2C_DIAG_PROBE=1` (compiled strictly into [`tempfiles/phase_10_debug/betaflight_ARIESV3_bench_i2c_probe.bin`](../../tempfiles/phase_10_debug/betaflight_ARIESV3_bench_i2c_probe.bin); compiles to `0 B` in all release builds).
- **Idle-Guarded Output Line (emitted every `5 s` right after `[HBHEX]` via `ariesProbeUart0Idle()`):**
  `[I2C2D ok,sR,sH,tR,tH,n,rxE,gap,pDt,tDt,ph,s0,s1]`
  - `ok`: successful `I2C2` transactions
  - `sR` / `sH`: step-timeout (`>= 2,500 us`) aborts where `hw->SR0` WAS already ready (`sR` -> `H1a`) vs hung (`sH`)
  - `tR` / `tH`: txn-timeout (`>= 10,000 us`) aborts where `hw->SR0` WAS already ready (`tR` -> `H1b`) vs hung (`tH`)
  - `n` / `rxE`: `SR1_NACK` / `RxFFE` counts (`H2`/`H3`)
  - `gap` / `pDt` / `tDt`: peak inter-poll gap, phase age, and txn duration (`us`)
  - `ph` / `s0` / `s1`: last aborted FSM phase enum (`1..7`) and raw `SR0`/`SR1` hex registers.
- **Original D3 handoff:** Once the user returns the `[I2C2D ...]` proxy log from `~30 s` idle + `~15 s` Configurator + `--log-only --log-list`, classify `H1`/`H2`/`H3`, strip `ARIES_I2C_DIAG_PROBE`, write TDD regression tests (`AuditDrv7` vs non-blocking polling cadence — e.g. decoupled unthrottled polling of in-flight `i2cBusy(I2CDEV_*)` in `taskMain` / `adc_aries.c`), verify all 5 profiles, and update `19_EVAL` + `INDEX.md`.

## 6. Step D4 verdict

The returned probe reproduced the regression. All 33 reconstructed diagnostics attributed every counted I²C2 error to a ready-phase timeout. The traced boot reached 344 such aborts, with no recorded NACK, missing-ready phase, or RX-empty error. The new tests cover the physical signatures, the ADC service gate and the retained total deadline. The earlier SPI3 timing correlation remains a hypothesis for individual scheduler delays. [Capture](../../tempfiles/i2c_betaflight.log#L12383-L12392) · [Detailed verdict, tests and guide](../../logs/dev/phase_10_i2c2_probe_regression_report.md)

## 7. Post-fix capture and probe timing

The new capture has zero ready-phase aborts, 99,009 completed transfers and 17 total-deadline aborts with ready status. Routine probe output now uses the existing UART TX queue to remove synchronous wire delay from the I²C service path. The queued image passed host and build checks and awaits a repeat physical capture. [Second capture](../../tempfiles/i2c2.log#L15664-L15674) · [Implementation and artifacts](../../logs/dev/phase_10_i2c2_probe_uart_queue.md)

## 7. Step D5 remediation & build verification

- **Implemented Fixes:**
  1. [`src/platform/ARIES/bus_i2c_aries.c`](../../src/platform/ARIES/bus_i2c_aries.c): Moved total `I2C_TIMEOUT_US` (`10 ms`) check before FSM stepping; executed `ariesI2cStepWritePhase()` / `ariesI2cStepReadPhase()` first on active phases; triggered `THEJAS32_I2C_STEP_TIMEOUT_US` (`2,500 us`) only when `state->busy && !progressed`, classifying total-vs-phase aborts distinctly under `ARIES_I2C_DIAG_PROBE`.
  2. [`src/platform/ARIES/adc_aries.c`](../../src/platform/ARIES/adc_aries.c): Added explicit `adcLastPollValid`/`adcBackoffActive` flags (avoiding `t=0` and rollover `0U` sentinel collisions) and serviced live `WAIT_CFG_WRITE`/`WAIT_DATA_READ` transfers prior to the `1,500 us` admission throttle.
- **Verification Results:** Focused regression gate advanced from `59/62` (`3` expected failures) to **`62/62` PASS** (`aries_phase6_i2c_sensors` `14/14`, `aries_adc_i2c_battery` `7/7`, `aries_phase10_logger` `25/25`, `aries_phase10_integration` `16/16`); full observed host matrix **`74/74` runs (`1,264` cases)** + **`54/54` Python (`3.201 s`)** + **`build_verify.sh` `10/10` across all 6 builds (`BENCH`, `BENCH_THIN_PROBE`, `MAVLINK_ONLY`, `MAVLINK_ONLY_THIN_PROBE`, `LEAN_MSP`, `BENCH_I2C_PROBE`)** + **`8/8` `SHA256SUMS`**. Physical silicon capture on updated `bench_thin_probe` / `bench_i2c_probe` remains pending host flash.
