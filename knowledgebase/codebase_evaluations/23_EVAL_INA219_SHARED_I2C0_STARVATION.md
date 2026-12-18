# Evaluation Node 23 · INA219 Shared I2C0 Starvation by IST8310 & TDD Step 1 Reproduction

On 18 December 2026, the user confirmed that the combined INA219, IST8310, and ER8 hardware bench passed with `combined_fixed.bin`. The client poll fix passed 793 ARIES and scheduler tests, 20 Python tests, 12 ELF checks and 10 build audits. The opt-in bench build uses the existing `VOLTAGE_METER_ADC` setting to route VBAT to INA219. The fixed-image bench result is user-reported. The captures below document the failure baseline and standalone sensor behavior. [Implementation and verification](../../logs/dev/phase_10_ina219_shared_i2c0.md#6-silicon-build-audit-and-bench-acceptance)

## 1. Executive Summary & File Traceability

Physical silicon captures taken on **December 18, 2026** proved why `INA219` battery voltage reads `0.00 V` (`BATTERY_NOT_PRESENT`) in Betaflight Configurator on `confirmed.bin` while succeeding continuously in the standalone Arduino `v3` sketch immediately afterward on identical hardware wiring:

- **Physical Hardware Baseline Proven Healthy (`v3` standalone):** [`com10_20261218_194019_proxy.log`](../../tempfiles/com10_20261218_194019_proxy.log) read `config[0x00]=0x399F` and live voltage transitions (`13.88 V` -> `23.90 V` -> `15.90 V`), confirming `INA219` (`0x40`) silicon, `I2C0` bus wiring, and common ground reference are functional.
- **Betaflight `confirmed.bin` Capture (`0.00 V` / `status=STALE`):** [`com10_20261218_193855_proxy.log`](../../tempfiles/com10_20261218_193855_proxy.log) (branch `optimization/m10-gps-betaflight-test`, commit `802101944`, build stamp `Dec 18 2026 19:01:46`, `171,140 B` `.bin`, SRAM `208,582 / 247,808 B`, `0` RVC, SHA-256 `ec17e63d415948e651aee08149dc1a0476276f0c297b8e6f4a69c536df77de3e`) detected `IST8310` + `M10 GPS` (`sensors = 0x000C`), returned `voltageMeterSource = 0x01` (`VOLTAGE_METER_ADC`) on `MSP_BATTERY_CONFIG` (`cmd=32`), succeeded **exactly once** on `INA219` right after boot (`reads_ok=1`), and then remained **`status=STALE`** (`age_ms` climbed from `354` to `492091` across two boots; `i2c0Err` stopped at `8` from `ms=18996` through `35757`).
- **Root Cause Proven (`I2C0` Sibling Starvation):** `compassUpdate()` calls `busBusy()` -> `i2cBusy(I2CDEV_0, NULL)` every `~7.5 ms` and immediately starts the next `IST8310` transfer inside `ist8310Read()`, leaving `i2cDevice[I2CDEV_0].state.busy == true` 100% of the time between `compassUpdate()` ticks. Meanwhile, `ariesIna219Update()` calls `i2cReadBuffer(I2CDEV_0, ...)` directly **without calling `i2cBusy(I2CDEV_0, NULL)`**, so [`bus_i2c_aries.c`](../../src/platform/ARIES/bus_i2c_aries.c#L586) rejects every `INA219` request whenever `state.busy` is `true` without advancing `ariesI2cPoll()`.
- **Pre-fix TDD Step 1 RED baseline:** The host regression test `PollsSharedI2c0BusToRetireSiblingTransferAndAvoidStarvation` reproduced the failure before the production fix (`12 PASSED, 1 FAILED`). [INA219 unit tests](../../src/test/unit/aries_ina219_battery_unittest.cc)

### Primary File Traceability

| Artifact / Code Path | Role in Investigation & Verification | Status |
| :--- | :--- | :--- |
| [`tempfiles/com10_20261218_193855_proxy.log`](../../tempfiles/com10_20261218_193855_proxy.log) | Physical `COM10` capture of `confirmed.bin` (`Dec 18 2026 19:01:46`) showing `sensors=0x000C`, `reads_ok=1`, `status=STALE`, `age_ms=354..492091`, `i2c0Err=8` frozen, and `cmd=32` `voltageMeterSource=0x01` | Captured |
| [`tempfiles/com10_20261218_194019_proxy.log`](../../tempfiles/com10_20261218_194019_proxy.log) | Physical `COM10` capture of standalone `v3` INA219 check immediately after `193855` (`config=0x399F`, live `13.88 V -> 23.90 V -> 15.90 V`) | Captured |
| [`tempfiles/com10_20261218_085932_proxy.log`](../../tempfiles/com10_20261218_085932_proxy.log) · [`090054`](../../tempfiles/com10_20261218_090054_proxy.log) | Earlier baseline captures identifying pre-rebuild `Dec 17 20:40:12` image (`sensors=0x0`, `i2cErrorCount=2`, `0.00 V`) before matching `confirmed.bin` | Superseded by `193855` |
| [`src/platform/ARIES/ina219_aries.c#L64-L100`](../../src/platform/ARIES/ina219_aries.c#L64-L100) | `ariesIna219Update()` calls `i2cReadBuffer(I2CDEV_0, ...)` without calling `i2cBusy(I2CDEV_0, NULL)` first | Pre-fix behavior |
| [`src/platform/ARIES/bus_i2c_aries.c#L342-L424`](../../src/platform/ARIES/bus_i2c_aries.c#L342-L424) · [`L578-L630`](../../src/platform/ARIES/bus_i2c_aries.c#L578-L630) | `i2cReadBuffer()` (`L586`) rejects `dev->state.busy` without polling; `i2cBusy()` (`L615-L630`) is what calls `ariesI2cPoll()` (`L342-L424`) | Analyzed |
| [`src/main/sensors/compass.c#L596-L617`](../../src/main/sensors/compass.c#L596-L617) · [`compass_ist8310.c#L158-L183`](../../src/main/drivers/compass/compass_ist8310.c#L158-L183) | `compassUpdate()` calls `busBusy()` -> `i2cBusy(I2CDEV_0, NULL)` and immediately starts next `IST8310` `STAT1 -> DATA -> CNTRL1` transfer every `~7.5 ms` | Analyzed |
| [`src/main/drivers/bus_i2c_busdev.c#L114-L141`](../../src/main/drivers/bus_i2c_busdev.c#L114-L141) · [`src/main/fc/tasks.c#L177-L181`](../../src/main/fc/tasks.c#L177-L181) | `i2cBusBusy()` forwards `error == NULL` to `i2cBusy(busDev, NULL)`; `taskMain()` invokes `ariesIna219Update(currentTimeUs)` | Analyzed |
| [`src/main/sensors/voltage.c`](../../src/main/sensors/voltage.c) · [`src/main/sensors/battery.c`](../../src/main/sensors/battery.c) | `voltageMeterIna219Refresh()`, `batteryUpdateVoltage()`, and `DEFAULT_VOLTAGE_METER_SOURCE = VOLTAGE_METER_ADC` (`0x01`) | INA219 routing verified for the opt-in bench build |
| [`src/test/unit/aries_ina219_battery_unittest.cc#L407-L448`](../../src/test/unit/aries_ina219_battery_unittest.cc#L407-L448) | Added `i2cBusy()` mock + `PollsSharedI2c0BusToRetireSiblingTransferAndAvoidStarvation` (`12 PASS, 1 FAIL` RED) | **TDD Step 1 RED** |
| [`src/test/unit/aries_phase6_i2c_sensors_unittest.cc#L413-L416`](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc#L413-L416) | Existing contract test proving `i2cReadBuffer()` / `i2cWriteBuffer()` must return `false` when `busy == true` | Contract Preserved |

---

## 2. Decision & Action Scoring Rubric (0 to 10)

| # | Decision / Diagnostic Step Evaluated | Score | Technical Rationale & Evidence |
| :---: | :--- | :---: | :--- |
| **1** | **Cherry-pick miscommitted `"intermediate commit"` (`c0efd10b0` -> `802101944`) and stage fresh paired `confirmed.bin` before bench diagnosis** | **10/10** | Eliminated branch/stale-binary ambiguity first (`ARIES_PROBE_DEBUG=1`, `ARIES_INA219_VBAT=1`, `ARIES_M10_GPS_BENCH=1`, `10/10` `build_verify.sh`, `12/12` ELF invariants, `ec17e63d...` verified). Comparing `193855` against the immediately subsequent `v3` run (`194019`) removed any doubt about stale firmware or loose wiring. |
| **2** | **Sequential dual-capture root-cause isolation (`193855` Betaflight vs. `194019` standalone `v3`)** | **10/10** | Running `v3` right after `confirmed.bin` proved physical hardware (`0x399F`, `13.88–23.90–15.90 V`) while `193855` probe telemetry isolated `reads_ok=1` followed by `status=STALE` (`age_ms=354..492091`) and frozen `i2c0Err=8`—ruling out NACKs, wiring faults, and bus deadlocks. |
| **3** | **Initial `aries_ina219_battery_unittest.cc` mock abstraction (`bool busy` in `i2cReadBuffer` without modeling `i2cBusy` retirement of `IST8310`)** | **5/10** | Unit tests validated register parsing, scaling, and standalone I2C state transitions, but mocked `i2cReadBuffer()` in isolation and did not couple `ariesIna219Update()` with a sibling client holding `I2CDEV_0.state.busy` across `compassUpdate()` cycles. |
| **4** | **Designing the fix in `ariesIna219Update()` (`i2cBusy(I2CDEV_0, NULL)`) rather than modifying `i2cReadBuffer()`** | **9/10** | Existing [`aries_phase6_i2c_sensors_unittest.cc#L413-L416`](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc#L413-L416) explicitly asserts `i2cReadBuffer()` returns `false` when `busy == true` without hidden side effects. Calling `if (i2cBusy(I2CDEV_0, NULL)) { return; }` before `i2cReadBuffer()` in `ina219_aries.c` matches Betaflight's `busBusy()` pattern used by `compassUpdate()`. |
| **5** | **Stopping at TDD Step 1 RED (`12 PASS, 1 FAIL`) and logging KB for senior review before editing `ina219_aries.c`** | **10/10** | Enforces the 4-step TDD gate and preserves clean separation between reproducible fault proof, secondary telemetry questions (`cmd=32` `VOLTAGE_METER_ADC`, `RxFFE` under contention), and implementation signoff. |

---

## 3. Deep-Dive Critique

### What Went Wrong

1. **Unpolled Shared `I2C0` Handoff Starved `INA219` Immediately After First Read:**
   - On `optimization/m10-gps-betaflight-test` (`ARIES_M10_GPS_BENCH=1` + `ARIES_INA219_VBAT=1`), `IST8310` and `INA219` both share `I2CDEV_0`.
   - Every `~7.5 ms`, `compassUpdate()` ([`compass.c#L596-L617`](../../src/main/sensors/compass.c#L596-L617)) calls `busBusy(&magDev.dev, NULL)`, which calls `i2cBusy(I2CDEV_0, NULL)` -> `ariesI2cPoll()`. The moment the hardware transaction finishes, `ist8310Read()` ([`compass_ist8310.c#L158-L183`](../../src/main/drivers/compass/compass_ist8310.c#L158-L183)) immediately queues the next `I2C0` transaction (`STAT1` -> `DATA` -> `CNTRL1` -> next interval).
   - Consequently, between `compassUpdate()` invocations, `i2cDevice[I2CDEV_0].state.busy` remains `true` waiting for `ariesI2cPoll()` to observe completion and clear `busy`.
   - Because `ariesIna219Update()` ([`ina219_aries.c#L64-L100`](../../src/platform/ARIES/ina219_aries.c#L64-L100)) skips `i2cBusy(I2CDEV_0, NULL)` and calls `i2cReadBuffer(I2CDEV_0, ...)` directly, `bus_i2c_aries.c#L586` immediately returns `false`. `INA219` never retires `IST8310`'s finished transfer, never acquires `I2CDEV_0`, and never reaches `finishRead()` again after its single pre-compass read (`reads_ok=1` -> permanent `status=STALE`).

2. **Host Test Suite Masked Sibling-Bus Contention:**
   - [`aries_ina219_battery_unittest.cc`](../../src/test/unit/aries_ina219_battery_unittest.cc) simulated `busy` inside `i2cReadBuffer()` as a transient mock flag without requiring `i2cBusy(I2CDEV_0, NULL)` to retire a sibling transfer first.
   - [`aries_phase6_i2c_sensors_unittest.cc`](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc) validated `BMP388` / `ADS1015` contracts separately rather than `IST8310` (`compassUpdate()`) + `INA219` (`ariesIna219Update()`) coexisting on `I2CDEV_0`.

### What Could Have Been Done Better

1. **Co-Test Shared-Bus Arbitration in TDD Before Combining `IST8310` + `INA219`:**
   - Any driver polling an `I2CDEV_*` instance directly outside `busdev` (`compassUpdate()` uses `busBusy()`, whereas `ina219_aries.c` calls `i2cReadBuffer()` directly) must call `i2cBusy(I2CDEV_x, NULL)` before issuing a transfer—and host tests should verify `bus.polls > 0` retirement of a sibling-busy bus.
2. **Audit Configurator Voltage Source Reporting (`MSP_BATTERY_CONFIG` `cmd=32`) Alongside `INA219` Bus Fix:**
   - In [`com10_20261218_193855_proxy.log`](../../tempfiles/com10_20261218_193855_proxy.log), `MSP_BATTERY_CONFIG` (`cmd=32`) reported `voltageMeterSource = 0x01` (`VOLTAGE_METER_ADC` from `DEFAULT_VOLTAGE_METER_SOURCE` in [`battery.c`](../../src/main/sensors/battery.c)). Senior agent should confirm whether Configurator's `BATTERY_NOT_PRESENT` / `0.00 V` stems purely from `INA219` returning stale/`0` (`voltageMeterIna219Refresh()` in [`voltage.c`](../../src/main/sensors/voltage.c) when `INA219` stays `STALE`) or if `DEFAULT_VOLTAGE_METER_SOURCE` / profile meter source also requires explicit mapping when `ARIES_INA219_VBAT=1`.
3. **Check `bus_i2c_aries.c` `RxFFE` Edge Case After Starvation Fix:**
   - `v3` (`194019`) succeeded using bounded per-byte `RxFFE == 0` waiting (`2.5 ms` timeout), whereas [`bus_i2c_aries.c#L302`](../../src/platform/ARIES/bus_i2c_aries.c#L302) aborts immediately if `RxFFE` is `1` when `RxC` asserts. While `193855` proved `INA219` failed via `STALE` starvation (not `RxFFE` abort, because `finishRead()` was never re-entered and `i2c0Err` froze at `8`), senior review should monitor `i2c0Err` once `INA219` resumes polling concurrently with `IST8310`.

### What Were the Good Parts

1. **Deterministic Host-Proxy & Probe Telemetry Isolation:**
   - [`scripts/com_proxy.py`](../../scripts/com_proxy.py) + thin-probe telemetry decoded live `cmd=32` replies, `sensors=0x000C`, exact `reads_ok=1` / `status=STALE` / `age_ms` progression, and frozen `i2c0Err=8` from a single user capture without bloating SRAM or altering timing.
2. **TDD Step 1 RED Lock-In:**
   - Adding [`PollsSharedI2c0BusToRetireSiblingTransferAndAvoidStarvation`](../../src/test/unit/aries_ina219_battery_unittest.cc#L407-L448) deterministically reproduces the `193855` field failure on host (`12 PASSED, 1 FAILED`: `bus.polls == 0`, `bus.rx == nullptr`, `reads == 60`).

---

## 4. Hardware Evidence, TDD Step 1 RED Output & Senior Agent Review Queue

### 4.1 Silicon Capture Comparison (`2026-12-18`)

| Metric / Signal | `confirmed.bin` Betaflight ([`193855`](../../tempfiles/com10_20261218_193855_proxy.log)) | Standalone Arduino `v3` ([`194019`](../../tempfiles/com10_20261218_194019_proxy.log)) |
| :--- | :--- | :--- |
| **Build / Sketch** | `Dec 18 2026 19:01:46` (`802101944`, `171,140 B` `.bin`) | Standalone `INA219 v3` test sketch (per-byte `RxFFE==0` wait, `2.5 ms`) |
| **Active `I2C0` Clients** | `IST8310` (`sensors=0x000C`, `~7.5 ms` loop) + `INA219` (`50 ms` loop) | `INA219` only (`0x40`) |
| **Observed `INA219` Outcome** | `reads_ok=1`, then permanent **`status=STALE`** (`age_ms=354..492091`), Configurator **`0.00 V`** | **`config[0x00]=0x399F`**, live **`13.88 V -> 23.90 V -> 15.90 V`** |
| **Error Counter (`i2c0Err`)** | Reached `8`, then **froze at `8`** across `ms=18996..35757` (`finishRead` never re-entered) | Zero persistent read failures |
| **`MSP_BATTERY_CONFIG` (`cmd=32`)** | `voltageMeterSource = 0x01` (`VOLTAGE_METER_ADC`) | N/A |

### 4.2 TDD Step 1 Host Failure Proof (Pre-fix Baseline)

- Command run on `optimization/m10-gps-betaflight-test` (`802101944`):
  - `make -C src/test test_aries_ina219_battery_unittest`
- Result: **`12 PASSED, 1 FAILED`**
  - Failing case: `AriesIna219BatteryTest.PollsSharedI2c0BusToRetireSiblingTransferAndAvoidStarvation` ([`aries_ina219_battery_unittest.cc#L407-L448`](../../src/test/unit/aries_ina219_battery_unittest.cc#L407-L448))
  - Failure signature: `bus.polls == 0` (expected sibling-transfer retirement via `i2cBusy(I2CDEV_0, NULL)`), `bus.rx == nullptr`, and `reads` remained stuck at `60` (`status == ARIES_INA219_STATUS_STALE` / unserviced due to `dev->state.busy`).

### 4.3 Original Step 1 Proposal

1. **Approve implementing the minimal `I2C0` poll gate in [`src/platform/ARIES/ina219_aries.c`](../../src/platform/ARIES/ina219_aries.c):**
   - Right before calling `i2cReadBuffer(I2CDEV_0, ...)` inside `ariesIna219Update()`, add `if (i2cBusy(I2CDEV_0, NULL)) { return; }` so `INA219` advances `ariesI2cPoll()` to retire any completed/in-flight `IST8310` transfer rather than getting rejected by [`bus_i2c_aries.c#L586`](../../src/platform/ARIES/bus_i2c_aries.c#L586).
   - Keep `i2cReadBuffer()` unchanged to preserve [`aries_phase6_i2c_sensors_unittest.cc#L413-L416`](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc#L413-L416).
2. **Verify whether `DEFAULT_VOLTAGE_METER_SOURCE` / `MSP_BATTERY_CONFIG` (`cmd=32`) needs adjustment under `ARIES_INA219_VBAT=1`**, or confirm [`voltage.c`](../../src/main/sensors/voltage.c) / [`battery.c`](../../src/main/sensors/battery.c) behavior once `INA219` stays `FRESH`.
3. **Re-run host suites, ELF/build verification (`build_verify.sh`), and stage a fresh silicon test binary for Configurator verification.**
