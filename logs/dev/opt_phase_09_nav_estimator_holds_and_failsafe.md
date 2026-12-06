# Optimization Phase 09: Bounded-Rate Navigation Estimator, Hold Modes, Mission Execution & Failsafes

> **Status:** PASS (Host C++/Python Verification, `25 Hz` & `50 Hz` Real-Code Integration Tests, Standalone RV32I Single-Float Audit, Production `ARIESV3` `MAVLINK_ONLY` / `LEAN_MSP` / `BENCH` Audits & Full Phase 9 RV32I Dry-Run Link Audit Complete; Live Target Flight Activation Awaits Phase 8 GPS Telemetry Sign-Off & `[PENDING CONFIRMATION 1..3]` Wiring Lock)  
> **Git Commit / Branch:** `2b8c31ba8` base + uncommitted Phase 9 work on `optimization/nidar-v2-2-footprint-and-nav`  
> **Primary Scope:** Post-abort mission arrival guard ([`flight_plan_nav.c`](../../src/main/flight/flight_plan_nav.c#L2111-L2116)), `#ifndef`-overridable estimator/hold rate macros ([`position.h`](../../src/main/flight/position.h#L25-L26), [`alt_hold_multirotor.h`](../../src/main/flight/alt_hold_multirotor.h#L27-L28), [`pos_hold_multirotor.h`](../../src/main/flight/pos_hold_multirotor.h#L25-L26)), ARIES `50 Hz` target navigation cadence ([`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h#L233-L235)), integrated `25 Hz`/`50 Hz` real-stack regression harness ([`aries_phase9_rate_and_nav_unittest.cc`](../../src/test/unit/aries_phase9_rate_and_nav_unittest.cc), [`src/test/Makefile`](../../src/test/Makefile#L1504-L1549)), and RV32I SRAM/soft-float/M-extension compliance audits.  
> **IMPORTANT — FEATURE GATES & TEMPORARY BENCH PORT:** [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h#L95-L99) intentionally keeps `USE_GPS`, `USE_GPS_RESCUE`, `USE_ALTITUDE_HOLD`, and `USE_POSITION_HOLD` disabled (`#undef`) in committed builds pending `[PENDING CONFIRMATION 1..3]` ([`CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md)) and Phase 8 GNSS telemetry verification. In addition, `ARIES_FLIGHT_MODE=MAVLINK_ONLY` keeps Phase 8's temporary **`UART0` (`CP2102N` USB @ `115200` baud)** telemetry routing (`BENCH` and `LEAN_MSP` remain MSP on `UART0`).  
> **Implementation Blueprint & References:** [`opt_phase_09_implementation_guide.md`](opt_phase_09_implementation_guide.md), [`20_DEVELOPMENT_PHASES.md`](../../PLAN/20_DEVELOPMENT_PHASES.md), [`06_10_PHASE_IMPLEMENTATION_PLAN.md`](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md)

---

## 1. High-Level Executive Overview & Silicon Context

Optimization Phase 09 closes the software correctness, scheduling-rate consistency, and RV32I footprint/soft-float safety requirements across Betaflight's navigation stack (`position_estimator.c`, `position.c`, `position_filter.c`, `position_nav.c`, `alt_hold_multirotor.c`, `pos_hold_multirotor.c`, `autopilot_multirotor.c`, `flight_plan_nav.c`, `gps_rescue_multirotor.c`, and `failsafe.c`) for the C-DAC ARIES v3.0 (`THEJAS32` / `VEGA ET1031` RV32I @ `100 MHz`, soft-float, `242 KB` / `247,808 B` SRAM ceiling from `0x00202000`):

1. **Eliminating Post-Abort Late Arrival Resurrection ([`flight_plan_nav.c`](../../src/main/flight/flight_plan_nav.c#L2111-L2116)):**
   - When `abortMission()` aborts an active mission, it sets `fp.state = FP_NAV_ABORTED` and calls `positionNavClearTarget()`, while intentionally leaving `fp.active = true` so [`failsafe.c`](../../src/main/flight/failsafe.c) continues honoring abort status (`failsafe.c` consumers).
   - Previously, `onWaypointReached()` only checked `if (!fp.active)`, allowing a stale or delayed arrival callback from a prior leg (`FP_NAV_HOLDING` or `FP_NAV_ABORTED`) to resurrect mission progression or start a hold timer after an abort. Guarding `onWaypointReached()` with `if (!fp.active || fp.state != FP_NAV_TARGETING)` locks arrival transitions strictly to active targeting legs.
2. **Bounded `50 Hz` Navigation & Hold Scheduling Without Breaking Upstream `100 Hz` Targets:**
   - On soft-float `100 MHz` RV32I with a clamped `1 kHz` flight loop (`DEFAULT_PID_PROCESS_DENOM 8`), running the 3D Kalman estimator, PT2/PT3 filters, and hold loops at `50 Hz` (`20 ms`) instead of `100 Hz` cuts navigation CPU demand by `2x`, divides the `1 kHz` loop cleanly (`20:1`), and still gives `2x` Nyquist margin over `40 ms` baro updates and `5x` over `10 Hz` GNSS fixes.
   - Wrapping `TASK_POSITION_RATE_HZ`, `ALTHOLD_TASK_RATE_HZ`, and `POSHOLD_TASK_RATE_HZ` in `#ifndef` guards inside their headers and defining all three to `50` in [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h#L233-L235) ensures `TASK_PERIOD_HZ`, Kalman `dt`, filter cutoff scaling, and `pos_hold` feedforward scale identically at `25 Hz`, `50 Hz`, and `100 Hz` without mutating upstream `100 Hz` targets.
3. **Host Integration Proof & RV32I Dry-Run Margin Check:**
   - Added [`aries_phase9_rate_and_nav_unittest.cc`](../../src/test/unit/aries_phase9_rate_and_nav_unittest.cc) linking the real production navigation, hold, failsafe, and MAVLink mission C modules and executed it cleanly at both **`25 Hz`** (`ARIES_PHASE9_RATE_HZ=25`) and **`50 Hz`** (`ARIES_PHASE9_RATE_HZ=50`).
   - Verified both standalone Phase 9 RV32I `.o` objects (`0` `__df*` / `0` 64-bit div) and a non-committed dry-run RV32I `MAVLINK_ONLY + Phase 9` firmware link (`205,514 B` SRAM / `174,004 B` `.bin`, leaving `42,294 B` SRAM headroom below `0x0023E7FF`, `0` RVC `c.`, `0` M-ext, `0` `__df*`), while exposing an unexpected link dependency on `flight/flight_plan_capture.c` when `ENABLE_FLIGHT_PLAN=1` is turned on.

---

## 2. Unit Test Design Rationales (Living Documentation)

Nine pre-authored `Phase9_*` tests in upstream suites ([`position_estimator_unittest.cc`](../../src/test/unit/position_estimator_unittest.cc), [`poshold_unittest.cc`](../../src/test/unit/poshold_unittest.cc), [`flight_plan_nav_unittest.cc`](../../src/test/unit/flight_plan_nav_unittest.cc)) plus three new end-to-end integration tests in [`aries_phase9_rate_and_nav_unittest.cc`](../../src/test/unit/aries_phase9_rate_and_nav_unittest.cc) serve as executable Phase 9 specifications:

### A. Approved `Phase9_*` Functional & Safety Tests

| Test Case | Condition Under Test (AAA) | Expected Outcome & Baseline Status | Real-World Flight / Silicon Failure Consequence |
| :--- | :--- | :--- | :--- |
| **`PositionEstimatorTest.Phase9_GnssDropoutExpiresAcrossClockWrapAtBothNavigationRates`** | Advance mock `micros()` across `UINT32_MAX` rollover while GNSS fix/updates drop out at both navigation cadences. | Estimator expires GNSS freshness cleanly across unsigned wraparound at exact timeout boundary (`36/36` PASS). | Overflow bug across the 71.58-minute `micros()` wraparound (`0xFFFFFFFF -> 0`) would leave stale GNSS position/velocity latched forever after GNSS loss. |
| **`PositionEstimatorTest.Phase9_UnavailableGnssRateDoesNotExtendPreviousFreshnessWindow`** | Supply valid GNSS samples, then stall GNSS packet arrival (`gpsIsHealthy` false / zero rate) without refreshing timestamps. | Previous freshness deadline does not slide forward (`PASS`). | Dead GNSS receiver would masquerade as healthy during `POSHOLD`/`AUTOPILOT`, delaying RTL/failsafe handoff until drift or crash. |
| **`PositionEstimatorTest.Phase9_BaroFutureSampleWaitsAndExpiresAtItsOwnDeadline`** | Stage barometer measurement timestamped ahead/on boundary and evaluate validity up to and past its own expiry window. | Baro stays unpromoted before validity / expires deterministically at its deadline (`PASS`). | Stale baro readings could pin altitude hold to frozen pressure after I2C bus NACK or stall. |
| **`PositionEstimatorTest.Phase9_DelayedBaroDeliveryDoesNotRefreshAnExpiredSample`** | Deliver a previously captured baro sample late after its freshness deadline has already expired. | Late delivery does not re-validate expired altitude fusion (`PASS`). | Re-accepting aged baro data after an I2C task overrun would inject stale pressure steps into vertical velocity estimation. |
| **`PosHoldTest.Phase9_AccelerationFeedforwardMatchesAt25And50Hz`** | Inject identical stick/target step kinematics at `25 Hz` and `50 Hz` mock rates in `pos_hold_multirotor.c`. | Derivative/feedforward pitch/roll response matches consistently across rate halving (`75/75` PASS). | Rate-uncoupled feedforward gains would double or halve stick/brake aggression if task frequency drops from `50 Hz` to `25 Hz`. |
| **`FlightPlanNavTest.Phase9_FiveWaypointMissionHoldsEachPointForFiveSeconds`** | Load a 5-waypoint mission with `duration = 50 ds` (`5.0 s` each) and advance simulated position/time across all legs. | Every waypoint (`0..4`) executes an independent `5.0 s` (`5,000,000 us`) hold before advancing (`117/117` post-fix). | Merged or skipped holds would blow past NIDAR inspection points without completing mandatory dwell times. |
| **`FlightPlanNavTest.Phase9_TouchdownBounceRestartsTheContinuousQuietTimer`** | Enter `LAND` touchdown detection, inject a brief bounce/spike in velocity or altitude before quiet timer expires, then settle again. | Quiet-landing timer resets on bounce and requires a full uninterrupted quiet window before disarm (`PASS`). | Premature mid-bounce disarm at low altitude would drop the multirotor onto hard ground instead of settling cleanly. |
| **`FlightPlanNavSafetyTest.Phase9_EstimatorLossAtHoldDeadlineTakesPriorityOverNextWaypoint`** | Trigger estimator invalidity (`!isAltitudeAvailable()` / GNSS loss) on the exact tick a waypoint hold timer hits deadline. | Safety abort preempts advancement to `seq + 1` (`PASS`). | Blindly launching the next leg without a valid 3D position estimate would fly away unguided. |
| **`FlightPlanNavSafetyTest.Phase9_LateArrivalCallbackCannotAdvanceAnAbortedMission`** | **Baseline RED (`116/117`) -> Post-Fix PASS (`117/117`)**: Start mission targeting leg, invoke `abortMission()`, then invoke stale `onWaypointReached()` callback. | `fp.state` stays `FP_NAV_ABORTED`, abort reason stays intact, `fp.waypointIndex` does not increment, and no new hold/leg starts. | A race between `positionNav` arrival callback and mission abort (or GNSS failsafe) would re-arm waypoint sequencing on a dead mission, causing sudden uncommanded flyaway. |

> [!NOTE]
> **Upstream `position_estimator_unittest.cc` `100 Hz` Fixture Finding:** Compiling [`position_estimator_unittest.cc`](../../src/test/unit/position_estimator_unittest.cc) directly with `-DTASK_POSITION_RATE_HZ=50` leaves `GenuineClimbIsNotRejectedByStepGate` and `GroundEffectDerateSurvivesRangefinderDropout` sensitive ONLY because that upstream test's local `stepEstimator()` helper hardcodes `fakeMicros += 10000;` (`100 Hz`) and `baroAltCm += 5.0f;` (`500 cm/s` at `100 Hz`) while `TASK_POSITION_RATE_HZ` defaults cleanly to `100` in [`position.h`](../../src/main/flight/position.h#L25-L26) for upstream tests. Rather than modifying the approved upstream test file, we left `position.h` defaulting to `100` when undefined and authored [`aries_phase9_rate_and_nav_unittest.cc`](../../src/test/unit/aries_phase9_rate_and_nav_unittest.cc) to scale simulated time/kinematics dynamically from `TASK_POSITION_RATE_HZ`.

### B. New ARIES Rate-Consistency & End-to-End Integration Tests ([`aries_phase9_rate_and_nav_unittest.cc`](../../src/test/unit/aries_phase9_rate_and_nav_unittest.cc))

1. **`RateConsistentEstimatorAndHoldSchedulingAcross25And50Hz`:**
   - **Arrange:** Configure `positionConfig` (`baro_cf_alt`, `gps_alt_trust`), `altHoldConfig`, `posHoldConfig`, and initialize real `positionInit()`, `altHoldInit()`, `posHoldInit()` at the compiled macro rate (`ARIES_PHASE9_RATE_HZ` = `25` or `50`).
   - **Act:** Step baro + GPS through a `2.0 s` `+5.0 m/s` vertical climb (`TASK_POSITION_RATE_HZ * 2U` ticks, exact `dt` `20,000 us` or `40,000 us`).
   - **Assert:** `positionEstimatorIsValidZ()`, altitude converges to `1000.0f ± 120.0f cm`, vertical velocity `> 400.0f cm/s`, and `isAltitudeAvailable()` is `true` identically at both `25 Hz` and `50 Hz`.
2. **`MavlinkMissionUploadReadbackAndFiveWaypointExecutionFiveSecondHolds`:**
   - **Arrange:** Link real [`mavlink_mission.c`](../../src/main/telemetry/mavlink_mission.c), [`flight_plan_nav.c`](../../src/main/flight/flight_plan_nav.c), [`autopilot_multirotor.c`](../../src/main/flight/autopilot_multirotor.c), and estimator/hold layers with TX message capture.
   - **Act:** Upload 5 `MAV_CMD_NAV_LOITER_TIME` (`param1 = 5.0f -> 50 ds`) items over `mavMissionHandleMessage()`, verify readback via `MISSION_REQUEST_LIST` + `MISSION_REQUEST_INT`, arm and step flight execution across all 5 waypoints.
   - **Assert:** `MAV_MISSION_ACCEPTED`, exact 5-item `duration == 50` (`5.0 s`) readback fidelity, and sequential execution through all 5 timed holds.
3. **`GnssLossThroughDispatcherAndFailsafeTransitionsCleanlyAndRecovers`:**
   - **Arrange:** Engage active flight plan and healthy GNSS + RX link with failsafe state machine ([`failsafe.c`](../../src/main/flight/failsafe.c)).
   - **Act:** Drop GNSS health/freshness during active waypoint execution, observe failsafe + mission transition, then restore valid RX/GNSS stream across `failsafe_recovery_delay` (`6x` `failsafeOnValidDataReceived()` ticks).
   - **Assert:** Dispatcher/executor cleanly aborts or halts active navigation without dangling target overrides (`positionNav`), and failsafe exits `FAILSAFE_IDLE` cleanly once link recovery settles.

---

## 3. Code Implementation Rationales

1. **Strict State Precondition in `onWaypointReached()` ([`src/main/flight/flight_plan_nav.c`](../../src/main/flight/flight_plan_nav.c#L2111-L2116)):**
   ```c
   static void onWaypointReached(void *userData)
   {
       UNUSED(userData);
       if (!fp.active || fp.state != FP_NAV_TARGETING) {
           return;
       }
   ```
   - **Why `fp.state != FP_NAV_TARGETING`:** [`failsafe.c`](../../src/main/flight/failsafe.c) checks active mission state alongside abort status, so clearing `fp.active` at the abort source would break failsafe/rescue handoffs (`flight_plan_rescue_unittest` and `flight_failsafe_unittest`). Checking `fp.state != FP_NAV_TARGETING` directly at the `onWaypointReached()` arrival callback preserves normal targeting arrivals (call sites at lines `1304` and `2081`) while blocking late callbacks in `FP_NAV_ABORTED`, `FP_NAV_HOLDING`, or idle states.
   - Duplicate/replaced-leg sequence semantics were intentionally left unchanged per [`opt_phase_09_implementation_guide.md`](opt_phase_09_implementation_guide.md).

2. **`#ifndef`-Guarded Header Rate Macros & ARIES `50 Hz` Target Cadence:**
   - Wrapped defaults in [`src/main/flight/position.h`](../../src/main/flight/position.h#L25-L26) (`TASK_POSITION_RATE_HZ`), [`src/main/flight/alt_hold_multirotor.h`](../../src/main/flight/alt_hold_multirotor.h#L27-L28) (`ALTHOLD_TASK_RATE_HZ`), and [`src/main/flight/pos_hold_multirotor.h`](../../src/main/flight/pos_hold_multirotor.h#L25-L26) (`POSHOLD_TASK_RATE_HZ`) with `#ifndef ... #endif`, leaving non-ARIES targets (`STM32`, `ESP32`, `SITL`) and upstream `100 Hz` tests unchanged.
   - Defined `TASK_POSITION_RATE_HZ 50`, `ALTHOLD_TASK_RATE_HZ 50`, and `POSHOLD_TASK_RATE_HZ 50` in [`src/platform/ARIES/target/ARIESV3/target.h`](../../src/platform/ARIES/target/ARIESV3/target.h#L233-L235) right after `DEFAULT_PID_PROCESS_DENOM 8`:
     - Halves periodic estimator + hold CPU utilization on soft-float `100 MHz` RV32I while preserving integer division of the `1 kHz` PID loop (`20:1`), `2x` Nyquist oversampling of `BMP388` `40 ms` baro cadence, and `5x` oversampling of `10 Hz` GNSS fixes.
   - Left `USE_GPS`, `USE_GPS_RESCUE`, `USE_ALTITUDE_HOLD`, `USE_POSITION_HOLD`, and `USE_FLIGHT_PLAN` `#undef`'d in [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h#L95-L99) per [`CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md) (`[PENDING CONFIRMATION 1..3]`) and [`aries_target_config_unittest.cc`](../../src/test/unit/aries_target_config_unittest.cc).

3. **Rate-Parameterized Real-Stack Harness in [`src/test/Makefile`](../../src/test/Makefile#L1504-L1549):**
   - Introduced `ARIES_PHASE9_RATE_HZ ?= 50` in `aries_phase9_rate_and_nav_unittest_DEFINES` so CI/operators can compile and verify zero-warning runs at both `25 Hz` (`make test_aries_phase9_rate_and_nav_unittest ARIES_PHASE9_RATE_HZ=25`) and `50 Hz` without touching source headers.
   - Verified and preserved existing `flight_plan_rescue_unittest_SRC` (`pg/gps_rescue_multirotor.c`) cleanly after catching and fixing a duplicate-symbol build slip during full-suite validation.

---

## 4. Expected vs. Actual Outputs

### A. Host Test Suites (Sandboxed GCC/G++)

| Test Target / Command | Expected Result | Actual Observed Result | Notes |
| :--- | :--- | :--- | :--- |
| Pre-fix `test_flight_plan_nav_unittest` (`CXX="g++ -D_Static_assert=static_assert"`) | Fails specifically on `Phase9_LateArrivalCallbackCannotAdvanceAnAbortedMission` | **`116 / 117` FAIL** (baseline reproduced exact guide defect) | `onWaypointReached()` lacked `fp.state != FP_NAV_TARGETING` guard |
| `make -C src/test -j4 test_aries_phase9_rate_and_nav_unittest ARIES_PHASE9_RATE_HZ=25` (clean obj) | Clean `25 Hz` compile + `3/3` PASS, `0` redefinition warnings | **`3 / 3` PASS** (`7 ms`, clean build) | `RateConsistent...`, `MavlinkMissionUpload...`, `GnssLoss...` PASS at `25 Hz` |
| `make -C src/test -j4 test_aries_phase9_rate_and_nav_unittest` (`50 Hz` default, clean obj) | Clean `50 Hz` compile + `3/3` PASS | **`3 / 3` PASS** (`25 ms`, clean build) | Cached `obj/test/` left at `50 Hz` ARIES target default |
| Phase 9 core + regression C++ batch (`14` targets default + `3` flight-plan targets w/ `_Static_assert=static_assert`) | All `17` C++ targets PASS (`0` failures) | **`520 / 520` PASS across `17/17` targets** | `althold` (`11/11`), `poshold` (`75/75`), `position_estimator` (`36/36`), `position_nav` (`61/61`), `flight_plan_nav` (`117/117`), `flight_plan_nav_wing` (`43/43`), `flight_plan_rescue` (`51/51`), `flight_failsafe` (`24/24`), `flight_failsafe_rescue` (`5/5`), `telemetry_mavlink_mission` (`29/29`), `scheduler` (`12/12`), `aries_phase9_rate_and_nav` (`3/3`), `aries_target_config` (`14/14`), `aries_phase5_opt` (`6/6`), `aries_phase8_mavlink` (`17/17`), `aries_phase8_mavlink_boot` (`3/3`), `aries_linker` (`13/13`) |
| `python3 -m unittest src.test.unit.aries_phase8_bench_unittest src.test.unit.aries_com_proxy_unittest src.test.unit.aries_build_verify_script_unittest -v` | All host proxy, bench, and audit-script tests PASS | **`30 / 30` PASS** (`1.877 s`) | `19` bench (incl. `test_heartbeat_timeout_with_only_phase9_cli_markers_names_the_observed_bytes`) + `7` proxy + `4` build_verify |

### B. RV32I Single-Float Objects, Production Profiles & Dry-Run Combined Link (`TARGET=ARIESV3`)

| Build / Audit Artifact | `.text` / `.data` / `.bss` | Total SRAM / `.bin` Size | Headroom (`247,808 B` cap) | Audit Verification |
| :--- | :--- | :--- | :--- | :--- |
| **Standalone Phase 9 `rv32im_zicsr` `.o` Audit** (`10` Phase 9 nav/failsafe modules, `-Os`) | `position` `816`, `position_estimator` `5561`, `position_filter` `2780`, `position_nav` `4207`, `alt_hold` `1188`, `pos_hold` `756`, `autopilot` `11950`, `flight_plan_nav` `19504`, `gps_rescue` `930`, `failsafe` `2007` | `49,699 B` un-LTO'd total `.text/.data/.bss` | Verified single-float before LTO | `nm -u`: **`ZERO_DOUBLE_OR_64BIT_DIV_HELPERS`**; only `f`-suffixed/`approx` calls (`atan2_approx`, `atan2f`, `cos_approx`, `cosf`, `fmaxf`, `fminf`, `fmodf`, `lrintf`, `sin_approx`, `sinf`, `sqrtf`, `tanf`) |
| **Production `MAVLINK_ONLY` (`PROBE=0`, `LOG=0`, TEMP `UART0` @ `115200`)** | `103,238` / `764` / `26,024` (`_end = 0x00221bf0`) | `130,026 B` SRAM / `104,004 B` `.bin` | **`117,782 B`** | `build_verify.sh` **10/10 PASS**, `aries_elf_invariants` **10/10 OK**, `0` RVC `c.`, `0` M-ext, `0` `__df*`/`__udivdi3`; SHA-256 `.bin`: `28e506732adf31099b8ad251ac51b8838350aa83536fbc45e760bbf60faa6940`; SHA-256 `.elf`: `feccb2fe9dacb49ba7f994a76e7c19f473b46d21da4524dddcdd048d758dcf39`; staged [`betaflight_ARIESV3_mavlink_only_uart0_temp.bin`](../../tempfiles/phase_9/betaflight_ARIESV3_mavlink_only_uart0_temp.bin) & [`.elf`](../../tempfiles/phase_9/betaflight_ARIESV3_mavlink_only_uart0_temp.elf) |
| **Production `LEAN_MSP` (`PROBE=0`, `LOG=0`)** | `114,030` / `632` / `25,016` (`_end = 0x002241a0`) | `139,678 B` SRAM / `114,664 B` `.bin` | **`108,130 B`** | `build_verify.sh` **10/10 PASS**, `aries_elf_invariants` **10/10 OK**, `0` RVC `c.`, `0` `__df*`/`__udivdi3`; SHA-256: `016242266987dbc1f468edec2074b2417ccab32689086667d5d8be1bb7c93463`; staged [`betaflight_ARIESV3_lean_msp.bin`](../../tempfiles/phase_9/betaflight_ARIESV3_lean_msp.bin) |
| **Production Clean `BENCH` (`PROBE=0`, `LOG=0`)** | `160,746` / `640` / `25,404` (`_end = 0x0022f9b0`) | `186,790 B` SRAM / `161,388 B` `.bin` | **`61,018 B`** | `build_verify.sh` **10/10 PASS**, `aries_elf_invariants` **10/10 OK**, `0` RVC `c.`, `0` M-ext, `0` `__df*` (contains `2` CLI 64-bit integer helpers `__udivdi3`, `__umoddi3`); SHA-256: `c0915f3c5c08dd63c28fa441459738253682cfd956125b7630776f6642508850`; staged [`betaflight_ARIESV3_bench.bin`](../../tempfiles/phase_9/betaflight_ARIESV3_bench.bin) |
| **Dry-Run `MAVLINK_ONLY + Phase 9` (`USE_GPS` + `UBLOX` + `FLIGHT_PLAN` + `RESCUE` + `ALTHOLD` + `POSHOLD` + `MAVLINK_MISSION` + `flight_plan_capture.c`; auto-reverted)** | `172,962` / `1,040` / `31,512` (`_end = 0x002342d0`) | `205,514 B` SRAM / `174,004 B` `.bin` (`+75,488 B` delta vs `MAVLINK_ONLY`) | **`42,294 B`** | `build_verify.sh` **10/10 PASS**, `aries_elf_invariants` **10/10 OK**, `0` RVC `c.`, **`0` M-ext**, **`ZERO_DOUBLE_OR_64BIT_DIV_HELPERS`**, `.pg_registry` `1,316 B`, `.pg_resetdata` `1,154 B`, `.noinit` `4,160 B`; proved whole Phase 9 nav stack + `MAX_WAYPOINTS=30` fits comfortably inside `242 KB` SRAM |

---

## 5. 10-Point Silicon Invariant Audit Results

| # | Silicon Invariant | Phase 09 Verification Evidence | Status |
| :--- | :--- | :--- | :--- |
| 1 | **0 Compressed (`c.`) Instructions (RV32I)** | `build_verify.sh` Audit 5 & `aries_elf_invariants` `test_02` verified **0 `c.` opcodes** across `MAVLINK_ONLY`, `LEAN_MSP`, `BENCH`, and Dry-Run Phase 9 ELFs | **PASS** |
| 2 | **0 M-Extension (`mul`/`div`/`rem`) Instructions** | `-march=rv32i_zicsr`; `objdump -d` grep returned **0** M-extension opcodes in `MAVLINK_ONLY`, `BENCH`, and Dry-Run Phase 9 ELFs | **PASS** |
| 3 | **0 Double-Precision Float Helpers (`__*df*`)** | `ZERO_DOUBLE_OR_64BIT_DIV_HELPERS` in standalone Phase 9 objects, `MAVLINK_ONLY`, `LEAN_MSP`, and Dry-Run Phase 9 (`0` `__df*` in `BENCH` too) | **PASS** |
| 4 | **In-SRAM Execution Origin & Bounds (`0x00202000`–`0x0023E7FF`)** | `_start = 0x00202000`; `_end = 0x00221bf0` (`MAVLINK_ONLY`), `0x002241a0` (`LEAN_MSP`), `0x0022f9b0` (`BENCH`), `0x002342d0` (Dry-Run Phase 9) `<= 0x0023E7FF` | **PASS** |
| 5 | **Safe Binary Size Ceiling ($\le 242\text{ KB}$ / $247,808\text{ B}$)** | `130,026 B` (`MAVLINK_ONLY`), `139,678 B` (`LEAN_MSP`), `186,790 B` (`BENCH`), `205,514 B` (Dry-Run Phase 9 with `42,294 B` free headroom) | **PASS** |
| 6 | **Post-Abort Mission Safety Lock** | `onWaypointReached()` guards `if (!fp.active \|\| fp.state != FP_NAV_TARGETING)` (`flight_plan_nav.c:2114`), eliminating late callback resurrection | **PASS** |
| 7 | **Multi-Rate Estimator & Hold Consistency (`25 Hz` & `50 Hz`)** | `#ifndef` rate macros in `position.h`/`alt_hold_multirotor.h`/`pos_hold_multirotor.h`; `target.h` `50 Hz`; verified at both `25 Hz` and `50 Hz` (`3/3` PASS each) | **PASS** |
| 8 | **Parameter Group Bounds Inside `4 KB` EEPROM Layout** | Dry-Run Phase 9 `.pg_registry = 1,316 B`, `.pg_resetdata = 1,154 B`, `.noinit = 4,160 B` (`aries_elf_invariants` `test_03` & `test_09` OK) | **PASS** |
| 9 | **Zero Unconfirmed Hardware Pin/Feature Guessing** | `USE_GPS`, `USE_GPS_RESCUE`, `USE_ALTITUDE_HOLD`, `USE_POSITION_HOLD`, `USE_FLIGHT_PLAN` stay `#undef`'d in `target.h` until `[PENDING CONFIRMATION 1..3]` + Phase 8 close | **PASS** |
| 10 | **Cross-Suite Host & Toolchain Regression** | `520 / 520` C++ across `17/17` targets + `3/3` `25 Hz` override + `29 / 29` Python + `build_verify.sh 10/10` + `aries_elf_invariants 10/10` PASS | **PASS** |

---

## 6. Retrospective & 0 to 10 Decision Scoring Rubric

### Decision Scoring Summary

| Decision / Action | Score | Evaluation Rationale |
| :--- | :---: | :--- |
| **State-Guard `fp.state != FP_NAV_TARGETING` in `onWaypointReached()`** | **10.0 / 10** | Minimal, surgical 1-line precondition fix at [`flight_plan_nav.c#L2114`](../../src/main/flight/flight_plan_nav.c#L2111-L2116) that closes late-callback mission resurrection (`116/117 -> 117/117`) without mutating `fp.active` expected by `failsafe.c` or touching out-of-scope leg replacement logic. |
| **Header `#ifndef` Guards + ARIES `50 Hz` Cadence + `ARIES_PHASE9_RATE_HZ` Test Harness** | **9.5 / 10** | Cleanly targets `50 Hz` on soft-float RV32I while leaving upstream `100 Hz` targets and `position_estimator_unittest.cc` untouched, and proves real multi-module `25 Hz` & `50 Hz` equivalence (`-0.5` until live airborne telemetry measures actual `maxLoopUs` on `50 Hz` nav ticks). |
| **Honest Dry-Run RV32I Link Verification Without Violating `[PENDING CONFIRMATION 1..3]`** | **10.0 / 10** | Auto-reverted dry-run proved full `MAVLINK_ONLY + Phase 9` fits at `205,514 B` (`42,294 B` headroom) with `0` RVC/`0` M-ext/`0 __df*`, caught the missing `flight/flight_plan_capture.c` exclusion dependency early, and kept committed `target.h`/`target.mk` clean. |

### Three-Part Deep-Dive Critique

1. **What Went Wrong Previously:**
   - `abortMission()` in `flight_plan_nav.c` transitioned `fp.state` to `FP_NAV_ABORTED` while leaving `fp.active = true` so `failsafe.c` could observe the aborted plan, leaving `onWaypointReached()` vulnerable whenever only `!fp.active` was checked.
   - Separately, an interim `Makefile` edit replaced `pg/gps_rescue_multirotor.c` with `flight/gps_rescue_multirotor.c` in `flight_plan_rescue_unittest_SRC`, causing a duplicate `gpsRescueGetMaxAltitudeCm` link failure caught immediately on the full regression run and restored cleanly.
2. **What Could Have Been Done Better:**
   - First-attempt `25 Hz` Makefile override via `CC="gcc -DTASK_POSITION_RATE_HZ=25 ..."` was shadowed because `src/test/Makefile` places `$(..._DEFINES)` *after* `$(CC)` flags; parameterizing `ARIES_PHASE9_RATE_HZ ?= 50` in [`src/test/Makefile`](../../src/test/Makefile#L1533-L1549) should have been done from step 1 so `25 Hz` and `50 Hz` compile cleanly with zero redefinition warnings.
   - Including `flight/flight_plan_capture.c` in future `target.mk` nav activation checklists avoids an immediate LTO link error when Phase 8/10 flips `USE_FLIGHT_PLAN` live.
3. **What Were the Good / Brilliant Parts:**
   - **Proving Full Phase 9 SRAM Headroom Before Hardware Lock:** Instead of guessing whether GNSS + Baro/Mag + Kalman estimator + AltHold + PosHold + 30-waypoint `flight_plan_nav` + `gps_rescue` + MAVLink mission fits under the `242 KB` (`247,808 B`) ET1031 SRAM cap without double-float traps, the auto-reverted dry-run RV32I link proved **`205,514 B` total SRAM (`42,294 B` free headroom, `.bin = 174,004 B`)** with **zero** `__df*`, **zero** `64-bit div`, **zero** `c.`, and **zero** M-extension opcodes.
   - **Zero-Edit Protection of Approved Tests:** Diagnosed the `position_estimator_unittest.cc` `100 Hz` helper assumption directly without altering upstream tests and validated real production `25 Hz` and `50 Hz` execution cleanly via [`aries_phase9_rate_and_nav_unittest.cc`](../../src/test/unit/aries_phase9_rate_and_nav_unittest.cc).

## 7. Phase 9 host bench capture

The implementation handoff covers the client diagnostic patch, host verification of the flashed image, and the Phase 8 comparison if the heartbeat timeout recurs. [Phase 9 MAVLink bench fix guide](opt_phase_09_mavlink_bench_fix_guide.md)

The BENCH image completed the Configurator handshake, saved configuration, rebooted, and reconnected. Its reported build time, `Dec 6 2026 14:37:16`, matches the staged BENCH binary. The proxy shows 20 MSP motor-test commands and 20 replies. The capture also contains six MSP rejects, two CLI escape alerts during Configurator's `esc_sensor_uart` query, and one reported I2C error increment to three. The RTC and beeper requests target features compiled out of this ARIES profile. The build-key query also returned a rejection. These events occurred in the earlier Configurator session, which continued exchanging MSP. [MSP handshake](../../tempfiles/betaflight_logs_phase9.log#L244) · [Motor-test traffic](../../tempfiles/betaflight_logs_phase9.log#L4006) · [Configurator save and reconnect](../../tempfiles/betaflight_logs_phase9.log#L27886) · [CLI query](../../tempfiles/betaflight_logs_phase9.log#L795) · [Target feature flags](../../src/platform/ARIES/target/ARIESV3/target.h#L144)

### MAVLink timeline and artifact comparison

| WebSocket connected | GCS heartbeat with sequence `02` sent | UART returned `02 03` | Client timed out |
| --- | --- | --- | --- |
| 14:53:56.696 | 14:53:58.703 | 14:53:58.725 | 14:54:01.707 |
| 14:54:18.104 | 14:54:20.110 | 14:54:20.131 | 14:54:23.112 |
| 14:54:33.432 | 14:54:35.449 | 14:54:35.474 | 14:54:38.439 |

All three sessions used COM9 at 115200 through the same WebSocket proxy. Each sent five 21-byte heartbeats and received only the two CLI delimiters, 21–25 ms after the packet with sequence byte `02`. That packet also contained byte `03` in its payload. On an idle, CLI-enabled MSP port, `mspSerialProcess()` uses byte `02` to enter noninteractive CLI, `cliEnter()` emits `02`, and `cliProcess()` writes `03` on the terminating byte. The repeatable byte sequence and timing point to the MSP/CLI profile on the wire. The capture contains neither a complete MSP reply in these three sessions nor a running-image identifier. Both Phase 9 captures include the ROM boot and `Flash Initialized` messages, which by themselves cannot identify the loaded image. [MAVLink proxy timeline](../../tempfiles/mavlink_logs_phase9.log#L244) · [MSP binary CLI entry](../../src/main/msp/msp_serial.c#L650) · [CLI exit](../../src/main/cli/cli.c#L8976) · [CLI start delimiter](../../src/main/cli/cli.c#L9030)

Phase 8.1 detected a MAVLink 2 autopilot heartbeat from `1:1` with the same COM port, baud, and proxy endpoint. Direct comparison of the two staged 104,004-byte MAVLink-only images found only two changed bytes at zero-based offsets `0x195A8` and `0x195A9`. They are in the `POSITION` task's `desiredPeriodUs` word at `0x0021B5A8`, which changes from `10,000` to `20,000` microseconds. Both images match their paired ELF load bytes, and the MAVLink code is byte-for-byte identical. Both ELFs link the MAVLink heartbeat sender and omit the MSP parser and CLI entry. The board's CLI signature is strong evidence that the session reached a different running profile. The capture leaves open which image was selected, written, and booted. [Phase 8.1 heartbeat](../../tempfiles/phase8.1.log#L2211) · [Phase 8 baseline binary](../../tempfiles/phase_8/betaflight_ARIESV3_mavlink_only_uart0_temp.bin) · [Phase 9 staged binary](../../tempfiles/phase_9/betaflight_ARIESV3_mavlink_only_uart0_temp.bin) · [POSITION task](../../src/main/fc/tasks.c#L483)

### Confirmed host diagnostic defect (FIXED)

Previously, the pymavlink harness set a single `_diag_marker_seen` flag for `02 03`, `[HBHEX`, and `[T2FRZ`, causing `_timeout_message()` to report literal `[HBHEX] diagnostic traffic` even when the Phase 9 capture received only `02 03`. [`scripts/phase8_mavlink_test.py`](../../scripts/phase8_mavlink_test.py#L172-L263) now tracks `_hbhex_seen`, `_t2frz_seen`, and `_cli_marker_seen` separately while preserving the 64-byte cross-read `_marker_tail`, valid MSP CRC framing, silent-link/wrong-autopilot messages, and immediate selection of MAVLink 2 heartbeats after CLI bytes. Both `test_heartbeat_timeout_with_only_phase9_cli_markers_names_the_observed_bytes` (`1/1`, covering single-chunk and split `02`/`03` reads), the full bench suite (`19/19`), and the full Python harness suite (`30/30`) PASS on the host. [Recorded timeout](../../tempfiles/mavlink_logs_phase9.log#L332) · [Marker classification](../../scripts/phase8_mavlink_test.py#L186) · [Regression test](../../src/test/unit/aries_phase8_bench_unittest.py#L140)

### Host retest

1. Verify the exact Phase 9 MAVLink-only file on the flashing host. The SHA-256 is `28e506732adf31099b8ad251ac51b8838350aa83536fbc45e760bbf60faa6940` and the size is 104,004 bytes. Flash the verified file, retain the flasher completion output, and run only the proxy and pymavlink against COM9. [Staged file](../../tempfiles/phase_9/betaflight_ARIESV3_mavlink_only_uart0_temp.bin) · [Host flashing guide](../../Flash_GUIDE.md)
2. The first checkpoint is `[TARGET] MAVLink heartbeat from 1:1`. If `02 03` recurs, compare against the known-working Phase 8.1 image on the same host and serial path, and record the selected file, flash verification result, and boot mode for each run. A valid MSP API reply on the failing endpoint would independently confirm the active MSP profile. A silent endpoint after a verified flash calls for checking startup and effective UART ownership. [Phase 8.1 baseline](../../tempfiles/phase8.1.log#L2211) · [Temporary UART0 assignment](../../src/platform/ARIES/target/ARIESV3/target.h#L301)
3. The temporary transport image omits GPS and mission support. `--transport-only` skips the mission transfer stage, while the harness still checks GPS and mission telemetry. Judge this retest on the initial heartbeat and command replies. Full GPS telemetry and mission upload and readback still require the mission-enabled build. [Script check order](../../scripts/phase8_mavlink_test.py#L637) · [Phase 8 exit criteria](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md#L76)

| Diagnostic decision | Score | Rationale |
| --- | --- | --- |
| Compare the exact staged binaries and their paired ELFs | 10/10 | The comparison identifies the sole firmware difference without relying on filenames or source assumptions. |
| Record flasher completion and capture the first heartbeat | 9/10 | This ties the next run to the selected image and distinguishes a profile mismatch from a startup failure. |
| Replay the two observed bytes in the host test | 9/10 | The fixture isolates the misleading label and checks that framing survives fragmented reads. |

### Phase 9.1 retest result

**Temporary UART0 MAVLink 2 transport passed.** On COM9 at 115200, the harness selected autopilot `1:1` in all three sessions, 129–235 ms after WebSocket connection. Unsupported-command acknowledgement, wrong-system routing, deliberate bad-CRC rejection and recovery, and split command handling passed in each session. The earlier CLI-only reply and heartbeat timeout did not recur during the retest. [First heartbeat](../../tempfiles/phase9.1.log#L1392) · [Second heartbeat](../../tempfiles/phase9.1.log#L1675) · [Third heartbeat](../../tempfiles/phase9.1.log#L1958) · [Final test results](../../tempfiles/phase9.1.log#L2206)

The proxy RX hex dump spans 70.6 seconds. Reassembling it across read boundaries and checking CRCs against the bundled MAVLink dialect yielded 854 frames from `1:1`, zero CRC failures and zero sequence gaps after the 18 bytes preceding the first complete frame. Valid telemetry continued after the last client disconnected. The available capture identifies the live MAVLink profile. The exact flashed artifact hash and the reason the earlier run returned CLI bytes remain unverified. [Start of RX capture](../../tempfiles/phase9.1.log#L6) · [Last client disconnect](../../tempfiles/phase9.1.log#L938) · [End of RX capture](../../tempfiles/phase9.1.log#L1368)

Each session reported the same two feature failures. `GLOBAL_POSITION_INT`, `GPS_RAW_INT`, and `MISSION_CURRENT` did not arrive. `AUTOPILOT_VERSION.capabilities` was `8200`, which includes MAVLink 2 and `COMMAND_INT` and leaves the `MISSION_INT` bit clear. This matches the temporary profile with GPS and mission support omitted. `--transport-only` skipped the transfer tests. GPS telemetry, five-waypoint upload and readback, and hardware navigation remain pending. `SYS_STATUS` and `BATTERY_STATUS` arrived with unavailable readings, so live battery measurements also remain unverified. [Telemetry deadline](../../tempfiles/phase9.1.log#L2111) · [Capability reply](../../tempfiles/phase9.1.log#L2145) · [Mission skip](../../tempfiles/phase9.1.log#L2218) · [Firmware capability flags](../../src/main/telemetry/mavlink.c#L409)
