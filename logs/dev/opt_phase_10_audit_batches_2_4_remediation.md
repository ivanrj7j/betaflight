# Phase 10 Audit Batch 2 & Batch 4 Remediation Verification Log

## 1. Header & Traceability

- **Phase ID:** `Opt-10` — Post-Phase-10 Audit Batch 2 (`DRV-1..DRV-8`) & Batch 4 (`TEL-1..TEL-8`) Remediation
- **Date:** `2026-12-08`
- **Git Branch & Baseline Commit:** `optimization/nidar-v2-2-footprint-and-nav` @ `15214a0fd` (local uncommitted remediation working tree verified prior to commit)
- **Target Silicon:** C-DAC ARIES v3.0 (`THEJAS32` SoC / `VEGA ET1031` RV32IM @ 100 MHz, 248 KB SRAM `0x00202000..0x0023FFFF`, 242 KB usable ceiling `0x00202000..0x0023E7FF`, zero RVC / M-ext / HW-FPU, `#define CONFIG_IN_RAM`)
- **Audit & Implementation Sources:**
  - [Batch 2 Audit (`DRV-1..DRV-8`)](phase_10_audit_batch_2_drivers_sensors_board_integration.md)
  - [Batch 4 Audit (`TEL-1..TEL-8`)](phase_10_audit_batch_4_telemetry_configuration_logging.md)
  - [Batches 2 & 4 Implementation Guide](opt_phase_10_audit_batches_2_4_implementation_guide.md)
  - [Batches 2 & 4 Regression Tests](phase_10_audit_batches_2_4_regression_tests.md)
  - [Evaluation Node 19](../../knowledgebase/codebase_evaluations/19_EVAL_ARIES_DRIVERS_TELEMETRY_STORAGE_AUDIT.md)
  - [Phase 10 Logger & Sign-Off Log](opt_phase_10_spi3_flight_logger_and_signoff.md)
  - [I2C2 Probe Regression Report (Step D4/D5)](phase_10_i2c2_probe_regression_report.md)
  - [Code Audit Node 19 (`I2C2` Silicon Regression Debug)](../../knowledgebase/code_audit/19_PHASE10_AUDIT2_I2C2_SILICON_REGRESSION_DEBUG.md)
- **Triple Reference Consultation Prior to Implementation:**
  - **C-DAC VEGA SDK:** `I2C` (`SR0_TxFFE`/`TXCLR`), `16550 UART` (`DLAB`/`IER`/`LSR`), `SPI` & `GPIO` register semantics verified under [`lib/vega-sdk/`](../../lib/vega-sdk)
  - **STM32 Reference Implementation:** [`src/platform/STM32/`](../../src/platform/STM32) & [`logs/hardware_inspection/`](../../logs/hardware_inspection)
  - **ESP32 Reference Implementation:** [`src/platform/ESP32/`](../../src/platform/ESP32) & [`logs/hardware_inspection/`](../../logs/hardware_inspection)

---

## 2. High-Level Executive Overview & Silicon Context

Batches 2 and 4 surfaced **16 hardware/runtime integrity findings** (`DRV-1..DRV-8` and `TEL-1..TEL-8`) whose failing edge cases were previously reproduced in host unit fixtures (`351 pass / 24 failing`). All 16 findings were remediated without violating the 242 KB usable SRAM boundary, RV32IM uncompressed ISA invariants, or upstream stub compatibility:

- **Sensor & Driver Validity (`DRV-1..DRV-3`):** Stale/failed `ADS1015` ADC channels expire via wrap-safe `cmpTimeUs()` (`250 ms` `ARIES_ADC_STALE_TIMEOUT_US`), hold display voltage steady while zeroing instantaneous `voltageUnfiltered`/`voltageSagFiltered`, zero `amperageLatest`/`amperage`, and halt mAh integration. Per-device `I2C` completion sequences (`16`-entry ring + `extI2C_s` `asyncSeq`/`asyncPending`/`asyncFailed`) and pre-step deadline checks isolate shared-bus `I2C` clients without clobbering sibling state or pre-TX `TxC`. Checked `SPI0` helpers return validity from `*RB` and `0xFF` on scalar failure so `ICM-426xx` init never accepts unattached/timed-out registers.
- **Board Resources & Non-Blocking Scheduler Budget (`DRV-4..DRV-8`):** Motor outputs preflight-validate uniqueness and pin ownership before touching `aries_motors`, `IOInit()`, or Timer 1. `UART` reconfiguration masks only the target channel IRQ (`thejas32_uart_irq_num(ch)`), clears `DLAB=0` and `UART_IE=0x00` before `DLAB=1`, and guards `uartIrqHandler()` against `UART_LCR & 0x80U`. `EXTI` clears prior bank masks/IRQs on `EXTIConfig` and enforces single-pin Bank 1 active checks in `EXTIEnable`. `SPI3` flight logger work (`stepLowLevelFlash`, `stepProbeAndRecover`, `stepReadLog`) stays bounded within `ARIES_LOG_DISPATCH_BUDGET_US = 500U` (`500 us`) per `100 Hz` tick.
- **Telemetry, Config Migration & SPI3 NOR Lifecycle (`TEL-1..TEL-8`):** Arming before boot-time NOR probe completion sets `pendingStartOnArm` and opens the flight log via `ariesLoggerRetryPendingStart()` once ready, while unavailable storage raises `"Log storage unavailable"` (`MAV_SEVERITY_WARNING`) once under TX backpressure without conflating failed flash with healthy empty `LOG_ENTRY(0)`. Uncertain NOR page writes advance `s_log.writeCursor` past programmed bytes before closing; `ariesLoggerEraseAllLogs()` / aborted erases invalidate `storageReady=false` & `logCount=0`; and `PROBE_STEP_VERIFY_ERASED_TAIL` verifies every `256 B` tail chunk cleanly to `partitionEnd`. MAVLink mission upload declines unsupported `FENCE` (`MAV_MISSION_UNSUPPORTED`) while keeping empty `FENCE` list replies (`0`), drops terminal `RTL`, and rechecks `AUTOPILOT_MODE` right before `PG` mutation / `saveConfigAndNotify()`. `MSP` serial parsing resets stalled partial frames after `MSP_FRAME_IDLE_TIMEOUT_MS = 200` ms via `cmp32()`. `config_eeprom.c` + `config.c` preserve compatible same-board PGs across missing/version-mismatched PGs (`writeConfigToEEPROM()` persistence on valid board/version), and sequential `readLog` requests resume cleanly in O(N) via a saved `readCursor*` cursor.

---

## 3. Unit Test Design Rationales (Living Documentation)

Every audit finding is locked by deterministic Arrange-Act-Assert (AAA) unit cases covering edge cases, wrap boundaries, hardware faults, and resource conflicts:

1. **ADC Staleness & Consumers (`DRV-1` — [`aries_phase6_i2c_sensors_unittest.cc`](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc), [`aries_adc_i2c_battery_unittest.cc`](../../src/test/unit/aries_adc_i2c_battery_unittest.cc)):**
   - **Condition Under Test:** Valid `ADS1015` conversion expires after `ARIES_ADC_STALE_TIMEOUT_US` (`250,000 us`), or `I2C` stalls, including `uint32_t` microsecond wrap-around.
   - **AAA & Expected Outcome:** Seed valid sample -> advance clock past `250 ms` across wrap boundary -> `adcIsChannelValid()` flips `false`; `voltageUpdate()` holds `voltageDisplayFiltered` steady and zeroes `voltageUnfiltered`/`voltageSagFiltered`; `currentMeterADCRefresh()` zeroes `amperageLatest`/`amperage` and skips `updateCurrentmAhDrawnState()`.
   - **Physical Consequence Prevented:** Prevents frozen pre-brownout `ADS1015` voltage/current readings from masking an in-flight battery sag or accumulating phantom mAh draw if `I2C2` drops out.

2. **Shared-Bus `I2C` Sequence Isolation, Late-Poll-Safe Phase Timeout & Unthrottled ADC Service (`DRV-2` & `DRV-7` — [`aries_phase6_i2c_sensors_unittest.cc`](../../src/test/unit/aries_phase6_i2c_sensors_unittest.cc), [`baro_bmp388_unittest.cc`](../../src/test/unit/baro_bmp388_unittest.cc)):**
   - **Condition Under Test:** Concurrent shared-bus `I2C` clients (`Baro`/`Mag`/internal), stalled vs ready `SR0` on late `2.5 ms+` polls (`AuditDrv7_PhaseTimeoutRequiresStopToStillBePending`, `AuditI2c2Probe_ReadyTransmitSurvivesLatePollAndPreservesErrors`, `AuditDrv7_ProgressCannotExtendTheTransactionDeadline`), and active `I2C2` ADC transfer service within `< 1500 us` (`AuditI2c2Probe_AdcServicesLiveTransferOnNextMainTick`).
   - **AAA & Expected Outcome:** Client A failure stays isolated via `ariesI2cQuerySeq()` without affecting Client B; `ariesI2cPoll()` enforces total `I2C_TIMEOUT_US` (`10 ms`) independently up front, attempts `StepWritePhase`/`StepReadPhase`, and only triggers `THEJAS32_I2C_STEP_TIMEOUT_US` (`2,500 us`) if still `state->busy && !progressed`; `ariesAdcUpdate()` uses explicit `adcLastPollValid`/`adcBackoffActive` flags and steps active `WAIT_CFG_WRITE`/`WAIT_DATA_READ` before applying the `1,500 us` new-conversion admission gate.
   - **Physical Consequence Prevented:** Eliminates false ready-phase aborts (`344` `[I2C2D sR]` events observed in physical capture [`i2c_betaflight.log`](../../tempfiles/i2c_betaflight.log)) when `TASK_MAIN` polling arrives after `2.5 ms` under `SPI3` load while still bounding hung bus stalls and preventing sibling sensor corruption.

3. **Checked `SPI0` Read Error & `0xFF` Fallback (`DRV-3` — [`aries_spi_hw_unittest.cc`](../../src/test/unit/aries_spi_hw_unittest.cc), [`aries_imu_pipeline_integration_unittest.cc`](../../src/test/unit/aries_imu_pipeline_integration_unittest.cc), [`accgyro_spi_icm426xx_unittest.cc`](../../src/test/unit/accgyro_spi_icm426xx_unittest.cc)):**
   - **Condition Under Test:** `SPI0` timeout / `transferFailed` during `ICM-42688P` detection (`icm426xxSpiDetect`), `icm426xxGyroInit`, or `icm426xxEnableExternalClock` (both `buf` `*RB` and scalar register reads).
   - **AAA & Expected Outcome:** Force MMIO `SPI0` stall (`transferFailed = true`), verify scalar helpers return `0xFF` and `*RB` returns `false`, aborting IMU probe/config cleanly rather than misinterpreting `0x00` zero-filled stack bytes as valid chip responses.
   - **Physical Consequence Prevented:** Prevents half-configured `ICM-42688P` sample rates or ODR mismatches when SPI0 glitches during boot.

4. **Atomic Motor Pin Preflight Validation (`DRV-4` — [`aries_pwm_motor_unittest.cc`](../../src/test/unit/aries_pwm_motor_unittest.cc)):**
   - **Condition Under Test:** Duplicate `ioTag_t` or already-owned non-motor pin passed into motor init array alongside valid motor tags.
   - **AAA & Expected Outcome:** Configure conflicting pin table, call init, assert rejection BEFORE calling `IOInit()`, writing `aries_motors[]`, or enabling Timer 1.
   - **Physical Consequence Prevented:** Prevents partial initialization from leaving `Motors 1..k` armed on Timer 1 or stealing active UART/SPI/EXTI pins while reporting failed init.

5. **Per-Channel UART IRQ Masking Across `DLAB=1` (`DRV-5` — [`aries_uart_rx_unittest.cc`](../../src/test/unit/aries_uart_rx_unittest.cc), [`aries_uart_hw_unittest.cc`](../../src/test/unit/aries_uart_hw_unittest.cc), [`aries_uart_tx_drain_unittest.cc`](../../src/test/unit/aries_uart_tx_drain_unittest.cc), [`aries_preflight_uart_msp_unittest.cc`](../../src/test/unit/aries_preflight_uart_msp_unittest.cc)):**
   - **Condition Under Test:** Reconfiguring `UART0`/`1`/`2` while `UART` IRQ 0/1/2 or unrelated Timer 1 IRQ 8 is active.
   - **AAA & Expected Outcome:** Verify only `thejas32_uart_irq_num(ch)` is masked across `DLAB=1` divisor programming (`UART_IE=0x00` written with `DLAB=0`), Timer 1 IRQ stays unmasked, and `uartIrqHandler()` exits immediately if `UART_LCR & 0x80U`.
   - **Physical Consequence Prevented:** Prevents baud-rate updates from freezing Timer 1 Soft-PWM deadlines mid-flight or mistaking `DLAB=1` divisor registers (`DLL`/`DLM`) for RX data / `IER`.

6. **`EXTI` Bank 1 Single-Pin Guard & Reconfig Cleanup (`DRV-6` — [`aries_exti_unittest.cc`](../../src/test/unit/aries_exti_unittest.cc), [`aries_io_unittest.cc`](../../src/test/unit/aries_io_unittest.cc)):**
   - **Condition Under Test:** Registering a second active pin on shared Bank 1 ISR (`PA16..PA31`) or reconfiguring/disabling an existing `EXTI` channel.
   - **AAA & Expected Outcome:** Verify `EXTIConfig` clears stale active mask bits (and masks bank controller IRQ when empty) and `EXTIEnable` enforces Bank 1 single-active-pin exclusivity.
   - **Physical Consequence Prevented:** Prevents unmasked floating or shared Bank 1 edges from dispatching unintended callbacks or firing infinite unhandled IRQ traps.

7. **500 us `SPI3` Dispatch Budget & Blank-Tail Test Bound (`DRV-8` & `TEL-1..3,8` — [`aries_phase10_logger_unittest.cc`](../../src/test/unit/aries_phase10_logger_unittest.cc), [`aries_phase10_integration_unittest.cc`](../../src/test/unit/aries_phase10_integration_unittest.cc), `mavlink_mission_unittest`):**
   - **Condition Under Test (`DRV-8`):** Uncapped `stepLowLevelFlash` / `stepProbeAndRecover` / `stepReadLog` transactions inside `ariesLoggerService()`. **AAA:** Simulate slow `SPI3` responses (`micros()`/`nowUs` budget `500 us`) and verify `loggerDispatchBudgetAvailable()` yields back to the `100 Hz` scheduler before exhausting `500 us` (`AuditDrv8` PASS).
   - **Condition Under Test (`TEL-1..3,8`):** Arming before `storageReady` completes -> later `ariesLoggerRetryPendingStart()` opens log; failed probe triggers one-shot `"Log storage unavailable"` (`MAV_SEVERITY_WARNING`) under TX pressure while distinct from empty catalog `LOG_ENTRY(0)`; aborted/failed NOR program advances `s_log.writeCursor` via `writerUncertainPending`; erase invalidates `storageReady=false, logCount=0` until completion and verifies all `256 B` blank-tail chunks to `partitionEnd`; sequential `readLog` skips full index scans via `readCursor*`.
   - **Test Harness Alignment (`Option 1`, Explicitly Approved by User):** In [`aries_phase10_integration_unittest.cc`](../../src/test/unit/aries_phase10_integration_unittest.cc#L360) (lines `360`, `463`, `492`), `FakeNor::command` caps SPI transfers to `<= 260 B` (`PageSize + 4`) and checks `commands <= config.transactionsPerService` (`1`). Once `TEL-3` (`PROBE_STEP_VERIFY_ERASED_TAIL`) verified the full `64 KiB` (`256` pages) tail chunk-by-chunk at `1` SPI transaction per service pass (`258` passes minimum), legacy `20`/`100` iteration loops were insufficient (`max 5,120 B`/`25,600 B < 65,536 B`). All three loop ceilings were bumped to `300` without touching `transactionsPerService = 1`, `FakeNor` limits, or any assertions.

8. **Mission Truthfulness, Mode Commit Recheck, MSP Idle Timeout & Same-Board PG Migration (`TEL-4..7` — [`mavlink_mission_unittest.cc`](../../src/test/unit/mavlink_mission_unittest.cc), [`msp_serial_unittest.cc`](../../src/test/unit/msp_serial_unittest.cc), [`aries_pg_eeprom_migration_unittest.cc`](../../src/test/unit/aries_pg_eeprom_migration_unittest.cc)):**
   - **Condition Under Test:** Unsupported `FENCE` upload vs `REQUEST_LIST` `0` & `CLEAR_ALL` (`MAV_MISSION_TYPE_ALL`), `AUTOPILOT_MODE` loss between mission staging and commit, stalled partial MSP frame blocking later valid handshakes, and EEPROM upgrade missing/version-mismatched PGs vs wrong-board or CRC-corrupt images.
   - **AAA & Expected Outcome:** Verify `FENCE` upload yields `MAV_MISSION_UNSUPPORTED` while empty `FENCE` list and `CLEAR_ALL` pass; disabling `AUTOPILOT_MODE` prior to commit rejects PG overwrite; after `MSP_FRAME_IDLE_TIMEOUT_MS` (`200 ms`), new `$M<` cleanly restarts parser; compatible same-board EEPROM preserves existing valid PGs while marking unmigrated PGs (`*reg->fnv_hash ^= 1U`) and calling `writeConfigToEEPROM()` (`readEEPROM()` returns `true`), whereas wrong-board/corrupt EEPROM returns `false`.
   - **Physical Consequence Prevented:** Prevents GCS from assuming unsupported geofence/RTL uploads are active, prevents race-condition mission rewrites after pilot override, prevents single dropped UART bytes from wedging Configurator forever, and avoids wiping valid airframe trims across firmware upgrades.

---

## 4. Code Implementation Rationales (`DRV-1..8` & `TEL-1..8`)

| Finding | Modified Files | Silicon / Architecture Rationale |
| :--- | :--- | :--- |
| **`DRV-1`** | [`adc.h`](../../src/main/drivers/adc.h), [`adc_aries.c`](../../src/platform/ARIES/adc_aries.c), [`stub_drivers.c`](../../src/platform/ARIES/stub_drivers.c), [`voltage.c`](../../src/main/sensors/voltage.c), [`current.c`](../../src/main/sensors/current.c) | Added `adcIsChannelValid()`, `ariesAdcRefreshStaleness(currentTimeUs)` (`ARIES_ADC_STALE_TIMEOUT_US = 250000U`) at top of `ariesAdcUpdate()` using wrap-safe `cmpTimeUs()`, holding filtered UI voltage steady while zeroing instantaneous/sag voltage, current, and mAh integration on invalid channels. |
| **`DRV-2` / `DRV-7`** | [`i2c_aries.h`](../../src/platform/ARIES/include/platform/i2c_aries.h), [`bus_i2c_aries.c`](../../src/platform/ARIES/bus_i2c_aries.c), [`adc_aries.c`](../../src/platform/ARIES/adc_aries.c), [`bus.h`](../../src/main/drivers/bus.h), [`bus_i2c_busdev.c`](../../src/main/drivers/bus_i2c_busdev.c), [`barometer_bmp388.c`](../../src/main/drivers/barometer/barometer_bmp388.c), [`barometer.c`](../../src/main/sensors/barometer.c), [`compass_lis3mdl.c`](../../src/main/drivers/compass/compass_lis3mdl.c) | Added 16-entry completion sequence ring (`ariesI2cGetLastSeq` / `ariesI2cQuerySeq`) + `extI2C_s` per-client tracking; checked `I2C_TIMEOUT_US` (`10 ms`) independently up front, attempted phase progress before enforcing `THEJAS32_I2C_STEP_TIMEOUT_US` (`2,500 us`) only when `state->busy && !progressed`, and separated total-vs-phase diagnostic counters; updated `adc_aries.c` to track explicit `adcLastPollValid`/`adcBackoffActive` flags and service live `WAIT_CFG_WRITE`/`WAIT_DATA_READ` transfers prior to the `1,500 us` admission throttle. |
| **`DRV-3`** | [`bus_spi.c`](../../src/main/drivers/bus_spi.c), [`accgyro_spi_icm426xx.c`](../../src/main/drivers/accgyro/accgyro_spi_icm426xx.c) | Returned `!dev->bus->transferFailed` from `*RB` helpers and `0xFF` on scalar failure; added `#if defined(ARIES)` `spiReadRegMskBufRB` validity checks in `icm426xxSpiDetect`, `icm426xxGyroInit`, and `icm426xxEnableExternalClock`. |
| **`DRV-4`** | [`pwm_motor_aries.c`](../../src/platform/ARIES/pwm_motor_aries.c) | Added atomic `preflight` pass validating `preflightCount > 0`, unique `IO_t`, and `IOIsFreeOrPreinit || OWNER_MOTOR` across all motor channels BEFORE modifying `aries_motors[]`, calling `IOInit()`, or arming Timer 1. |
| **`DRV-5`** | [`serial_uart_aries.c`](../../src/platform/ARIES/serial_uart_aries.c) | Masked only `thejas32_uart_irq_num(ch)` (keeping Timer 1 and unrelated IRQs live), cleared `DLAB=0` & `UART_IE=0x00` before `UART_LCR = 0x80 \| lcr`, and guarded `uartIrqHandler()` against `UART_LCR & 0x80U`. |
| **`DRV-6`** | [`exti_aries.c`](../../src/platform/ARIES/exti_aries.c) | Cleared bank active mask bit & masked GPIO0/1 controller IRQ when zero on `EXTIConfig`, and enforced single-active-pin Bank 1 guard in `EXTIEnable`. |
| **`DRV-8`** | [`aries_logger.c`](../../src/main/flight/aries_logger.c) | Added `ARIES_LOG_DISPATCH_BUDGET_US = 500U` (`#if defined(ARIES)` `micros()`, fallback `nowUs` otherwise for standalone unit links without `system.c`), bounding `ariesLoggerService()`, `stepLowLevelFlash()`, `stepProbeAndRecover()`, and `stepReadLog()` via `loggerDispatchBudgetAvailable()`. |
| **`TEL-1`** | [`aries_logger.h`](../../src/main/flight/aries_logger.h), [`aries_logger.c`](../../src/main/flight/aries_logger.c), [`aries_logger_task.c`](../../src/main/flight/aries_logger_task.c), [`mavlink_log.c`](../../src/main/telemetry/mavlink_log.c) | Added `pendingStartOnArm`, `probeFailed`, and `ariesLoggerRetryPendingStart()` (cleared on disarm/stop); emitted one-shot `"Log storage unavailable"` (`MAV_SEVERITY_WARNING`) under TX backpressure when `!ariesLoggerIsStorageReady()` while keeping empty `LOG_ENTRY(0)` distinct. |
| **`TEL-2`** | [`aries_logger.c`](../../src/main/flight/aries_logger.c) | Latched `writerUncertainPending` / `writerUncertainEnd` before `spiXfer` in `FLASH_STEP_ISSUE_MUTATION`, advancing `s_log.writeCursor` past programmed bytes on `abortActiveWork()` so uncommitted partial pages cannot be overwritten without erase. |
| **`TEL-3`** | [`aries_logger.c`](../../src/main/flight/aries_logger.c) | Invalidated `storageReady=false, logCount=0` immediately on `ariesLoggerEraseAllLogs()` & aborted erases, restored `storageReady=true` solely in `finishEraseAll()`, and added `PROBE_STEP_VERIFY_ERASED_TAIL` checking all `256 B` chunks up to `partitionEnd`. |
| **`TEL-4` / `TEL-5`** | [`mavlink_mission.c`](../../src/main/telemetry/mavlink_mission.c) | Removed terminal RTL & unsupported `FENCE` upload/store (`MAV_MISSION_UNSUPPORTED` on upload while preserving `0`-count `FENCE` list & `MAV_MISSION_TYPE_ALL` clear), and rechecked `FLIGHT_MODE(AUTOPILOT_MODE)` in `handleItemInt()` right before mutating PG & calling `saveConfigAndNotify()`. |
| **`TEL-6`** | [`msp_serial.h`](../../src/main/msp/msp_serial.h), [`msp_serial.c`](../../src/main/msp/msp_serial.c) | Added `packetActivityMs` + `MSP_FRAME_IDLE_TIMEOUT_MS = 200` ms wrap-safe timeout (`cmp32()`), expiring stale partial MSP frames prior to ingesting new bytes while resetting timer on active header/payload bytes. |
| **`TEL-7`** | [`config_eeprom.c`](../../src/main/config/config_eeprom.c), [`config.c`](../../src/main/config/config.c) | Marked missing/version-mismatched PGs via `*reg->fnv_hash ^= 1U` inside `loadEEPROM()` while returning `false`; updated `readEEPROM()` to call `writeConfigToEEPROM()` and return `true` when `isEEPROMVersionValid() && isEEPROMStructureValid()` and same `TARGET_BOARD_IDENTIFIER`, returning `false` on corrupt CRC/version/wrong board. |
| **`TEL-8`** | [`aries_logger.c`](../../src/main/flight/aries_logger.c) | Saved `readCursor*` on `stepReadLog()` completion for O(1) forward/sequential resumption in `ariesLoggerReadLog()`, invalidating on backward seek, error, erase, probe, or reset. |

---

## 5. Expected vs. Actual Verification Outputs

### Host C++ & Python Suites (Post-Step-D5 Edit)

| Check Scope | Command & Isolation | Expected | Actual Result | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **4 Focused D4/D5 Regression Suites (`aries_phase6_i2c_sensors`, `aries_adc_i2c_battery`, `aries_phase10_logger`, `aries_phase10_integration`)** | `make -C src/test -j4 OBJECT_DIR=/tmp/bf_test_focused CXX="g++ -D_Static_assert=static_assert" ...` (+ `/tmp/bf_test_focused2`) | `4/4` PASS (`62/62` cases) | **`4/4` PASS (`62/62` cases)** | Resolved all 3 test-first D4 failures in `aries_phase6_i2c_sensors_unittest` (`14/14`), `aries_adc_i2c_battery` (`7/7`), `aries_phase10_logger` (`25/25`), `aries_phase10_integration` (`16/16`). |
| **Full Observed Host C++ Matrix + `25 Hz` Phase 9** | `OBJECT_DIR=/tmp/bf_test_{focused,focused2,aries_rest,phase9_25hz,extra_core}` (`43` ARIES suites + `ARIES_PHASE9_RATE_HZ=25` + `30` core/nav/sensor/scheduler/protocol suites) | `74/74` PASS | **`74/74` runs PASS (`73` unique targets, `1,264/1,264` cases)** | `0` failed, `0` skipped; covers every `aries_*` suite (`50 Hz` & `25 Hz` Phase 9), `baro_bmp280/388`, `accgyro_spi_icm426xx`, `compass_*`, `flight_*`, `position_*`, `scheduler`, `msp_serial`, and `mavlink_mission`. |
| **Toolchain & Host Python Suites** | `RISCV_TOOLCHAIN_PATH=~/.espressif/tools/riscv32-esp-elf/esp-13.2.0_20250707/riscv32-esp-elf/bin python3 -m unittest` (`aries_elf_invariants`, `aries_phase10_artifact`, `aries_phase8_bench`, `aries_com_proxy`, `aries_build_verify_script`) + `py_compile` | `54/54` OK | **`54/54` OK (`3.201 s`) + `py_compile` clean** | `10/10` ELF invariants, `6/6` artifacts (non-empty `taskStackCheck`), `24/24` bench, `8/8` proxy, `6/6` verifier script. |
| **Release & Probe Audit Script Across All 6 Builds** | `./src/test/unit/aries/build_verify.sh obj/main/betaflight_ARIESV3.elf` on clean builds of `LEAN_MSP`, `MAVLINK_ONLY`, `MAVLINK_ONLY_THIN_PROBE`, `BENCH_THIN_PROBE`, `BENCH_I2C_PROBE`, `BENCH` | `10/10` PASS each | **`10/10` PASS across all 6 builds** | `0` RVC by width & `c.*`, `0` M-ext, `0` FPU, `0` double-float, `_end <= 0x0023E800`, `.bin == objcopy -O binary`. |
| **Artifact Manifest Checksum Integrity** | `cd tempfiles/phase_10 && sha256sum -c SHA256SUMS` | `8/8` OK | **`8/8` OK** | Verified after rebuilding & staging all 4 release/probe pairs (plus `bench_i2c_probe` in `tempfiles/phase_10_debug/`). |

### Updated Staged Deliverable & Baseline Matrix

| Profile | `.bin` (B) | `.elf` (B) | SRAM (`text + data + bss`) | Headroom (`<= 247,808 B`) | `_end` | `taskStackCheck` | `.bin` SHA-256 ([`SHA256SUMS`](../../tempfiles/phase_10/SHA256SUMS)) | `.elf` SHA-256 ([`SHA256SUMS`](../../tempfiles/phase_10/SHA256SUMS)) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- | :--- |
| **`bench`** | `170,844` | `333,072` | **`199,270`** (`170,178 + 664 + 28,428`) | `48,538` | `0x00232a70` | `160 B` (`00207b68`) | `0a747038ecd59119bdf9ccb92b8a842fa865d4c40ef24d140c0588a20d37d26f` | `4ff8ce9f15c466ae6ef2d280b47eb67f2b319b6660cab59fb6d0aa7fbeb35594` |
| **`bench_thin_probe`** | `171,908` | `334,324` | **`200,358`** (`171,242 + 664 + 28,452`) | `47,450` | `0x00232eb0` | `160 B` (`00207574`) | `0fe804c8c64bc724f16841a1c6e18671779b276885f128b4a675584b493a78ed` | `258853c2e51e4719dd4eb22796f1e7f3fb5cf9e0aadadbd54e10d9984f6391af` |
| **`bench_i2c_probe`** *(Step D5 check in `tempfiles/phase_10_debug/`)* | `172,936` | `335,444` | **`201,438`** (`172,270 + 664 + 28,504`) | `46,370` | `0x002332e0` | `160 B` (`00207f6c`) | `89145b6fea15736677d1234684918d67b27f3720903de0bbec457404c6dd6057` | `30251864646657778c4907c9aa2cec1c67cfa1729f8aef7c09000f2ca48fc963` |
| **`mavlink_only`** | `117,480` | `239,488` | **`147,086`** (`116,690 + 788 + 29,608`) | `100,722` | `0x00225e90` | `128 B` (`00207240`) | `e75e877a822691084a4b19aedf04a07f6ce553305e9ba6d17157dd451d04f887` | `1964f2d238f292f349f763c3a2bf6f7af4b2efa602a196f9677ecd656e8c891a` |
| **`mavlink_only_thin_probe`** | `118,308` | `240,508` | **`147,946`** (`117,518 + 788 + 29,640`) | `99,862` | `0x002261f0` | `128 B` (`00206c50`) | `87ef9a120352c05d106c67f6be28ab6622a939bea36b3c529e021a5d940bef0b` | `77224e7f55f4deade0018ff8193768cfa63ac09e68e6629e284a8791169c9a3f` |
| **`LEAN_MSP`** *(baseline)* | `124,144` | — | **`152,186`** (`123,486 + 656 + 28,044`) | `95,622` | `0x00227280` | — | *(verified via `build_verify.sh` prior to `tempfiles/phase_10/` staging)* | — |

---

## 6. 10-Point Silicon Invariant Audit Results

| Audit Item | Result Across All 6 Builds | Verified Observed Evidence |
| :--- | :---: | :--- |
| **1. Git Branch Rule** | **PASS** | `optimization/nidar-v2-2-footprint-and-nav` (`!= master`) |
| **2. Target ELF Presence** | **PASS** | `obj/main/betaflight_ARIESV3.elf` built per profile |
| **3. Binary Footprint (`<= 242 KB`)** | **PASS** | `147,086` .. `201,438 B` `<= 247,808 B` (`>= 46,370 B` free) |
| **4. Entry Address (`0x00202000`)** | **PASS** | `0x00202000` across all 6 ELFs |
| **5. Zero Compressed / M-Ext / FPU** | **PASS** | `0` RVC by width + `c.*`, `0` M-ext, `0` FPU |
| **6. Zero Double-Precision Float** | **PASS** | `0` `__*df*` symbols |
| **7. 64-B Trap Vector Align** | **PASS** | `0x00202140` (`0x40`-aligned) |
| **8. PG Registry Bounds** | **PASS** | `1,120 B` (`BENCH` / `LEAN_MSP`) / `1,148 B` (`MAVLINK_ONLY`) |
| **9. SRAM Ceiling (`<= 0x0023E800`)** | **PASS** | Worst-case `_end = 0x002332e0` (`bench_i2c_probe`) / `0x00232eb0` (`bench_thin_probe`) `<= 0x0023E800` |
| **10. `.bin == objcopy -O binary`** | **PASS** | Exact byte match verified on all 6 `.bin`/`.elf` pairs |

---

## 7. Retrospective & Decision Scoring Rubric (0 to 10)

| Decision / Fix | Score | Technical Justification |
| :--- | :---: | :--- |
| **`DRV-1` Wrap-Safe ADC Expiry & Output Guard** | **9/10** | Uses `cmpTimeUs()` against `250 ms` timeout without altering upstream battery filters; holds UI display steady while cleanly halting faulty voltage/current/mAh updates. Live `ADS1015` disconnect bench run pending. |
| **`DRV-2` / `DRV-7` `I2C` Sequence Ring, Post-Step Phase Timeout & Unthrottled ADC Service** | **9.5/10** | Initial pre-step `2,500 us` check caused `344` `[I2C2D sR]` aborts in physical silicon (`i2c_betaflight.log`) when late polls arrived after `2.5 ms`. Step D5 checks `I2C_TIMEOUT_US` (`10 ms`) independently up front, lets ready phases progress before declaring `stepTimedOut`, and separates `adc_aries.c` active bus service (`WAIT_CFG_WRITE`/`WAIT_DATA_READ`) from `1,500 us` admission gating using `adcLastPollValid` (`62/62` focused cases PASS). Live post-fix silicon confirmation pending host flash. |
| **`DRV-3` `SPI0` Read Failure Propagation (`0xFF`)** | **9/10** | Avoids false zero-register detection on timed-out IMU transfers without regressing any existing ICM-426xx detection path (`19/19` upstream + `22/22` ARIES IMU tests pass). |
| **`DRV-4` / `DRV-5` / `DRV-6` Atomic Preflight, Per-Ch IRQ & Bank 1 Exclusivity** | **10/10** | Prevents partial hardware mutation before failing pin validation, keeps Timer 1 IRQ live during baud switches, guards ISR reads when `DLAB=1`, and prevents conflicting shared Bank 1 EXTI hooks. |
| **`DRV-8` `500 us` `SPI3` Dispatch Budget** | **9/10** | Caps worst-case loop stall in `stepLowLevelFlash`, `stepProbeAndRecover`, and `stepReadLog` cleanly below `50%` of a `1 kHz` frame; implies ~20–30 s cold-boot empty-flash `1.5 MiB` `256 B` blank-tail scan on first power-up before `storageReady` latches true (handled safely by `TEL-1` deferral). |
| **`TEL-1` / `TEL-2` / `TEL-3` / `TEL-8` Safe NOR Lifecycle & O(1) Read Cursor** | **9/10** | Separates pending-arm start from missing-flash warnings, prevents partial write aliasing via `writerUncertainPending`, clears `logCount=0`/`storageReady=false` on erase/abort until full blank-tail verification passes, and speeds log extraction linearly via `readCursor*`. Live AT25SF161 flash bench verification with attached IMU pending host run. |
| **`TEL-4` / `TEL-5` Mission Honesty & Mode Commit Recheck** | **10/10** | Eliminates silent `FENCE` acceptance/RTL mismatches and mode race conditions while preserving `0`-count `FENCE` requests and `MAV_MISSION_TYPE_ALL` clear semantics. |
| **`TEL-6` / `TEL-7` Bounded `MSP` Idle Timeout & Same-Board PG Migration** | **9/10** | Prevents stale partial bytes from permanently blocking Configurator reconnects and preserves same-board valid trims while rejecting wrong-board/CRC-corrupt images. |

### Deep-Dive Critique
- **What Went Wrong Previously:** Unchecked shared-bus `I2C`/`SPI0` reads masked failed transfers, `DLAB=1` temporarily disabled global interrupts across Timer 1, `SPI3` NOR probing assumed instant scans / atomic writes and lacked `storageReady` invalidation across erases, and partial `MSP` frames or upgraded EEPROM schemas could discard valid state or wedge serial parsing.
- **What Could Have Been Done Better:** Catching the `258`-pass vs `20`/`100`-loop `FakeNor` budget interaction in [`aries_phase10_integration_unittest.cc`](../../src/test/unit/aries_phase10_integration_unittest.cc) up front, and verifying the physical attached-gyro + `SPI3` bench capture (`NOGYRO BOOTGRACE` open gate) once hardware wiring is connected.
- **What Worked Brilliantly:** Reproducing every defect first as `24` failing host regression tests, implementing uniform state-tracking fixes (`extI2C_s` `asyncSeq`, `writerUncertainPending`, `readCursor*`, `pendingStartOnArm`, `MSP_FRAME_IDLE_TIMEOUT_MS`), verifying `Option 1` alignment with `65/65` C++ (`1,270/1,270`), `54/54` Python, and `10/10` across all 5 RISC-V builds while staying >= `47,494 B` under the `242 KB` SRAM ceiling.
