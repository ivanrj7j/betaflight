# Optimization Phase 9 implementation guide

The user approved the nine Phase 9 unit tests on `optimization/nidar-v2-2-footprint-and-nav` at baseline commit `2b8c31ba8`. This guide hands off estimator, hold-mode, mission executor, RTL, and failsafe work to the implementation agent. Host test results, target audits, and hardware verification are pending. [Optimization roadmap](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md#L83) · [TDD workflow](../../DEVELOPMENT_GUIDE.md)

## Phase 8 prerequisite

The Phase 8.1 UART0 capture shows MAVLink command replies on the temporary USB image. The image was built without `USE_GPS` and `USE_FLIGHT_PLAN`. The script waited for `GPS_RAW_INT`, `GLOBAL_POSITION_INT`, and `MISSION_CURRENT` and reported the missing `MISSION_INT` capability. Before Phase 9 target integration, verify attitude, GPS, mode, battery, and a five-waypoint integer mission upload and readback on the mission-enabled image over the confirmed telemetry link. Keep the approved host cases usable with mocks while that check is pending. [Phase 8.1 capture](../../tempfiles/phase8.1.log#L2913) · [Phase 8 staging notes](opt_phase_08_mavlink_and_mission_staging.md) · [MAVLink test script](../../scripts/phase8_mavlink_test.py)

The hardware gap register still lists the GNSS and barometer selection, RC and telemetry wiring, ESC settings, and battery sense calibration as pending. Keep those values out of the generic navigation changes. Confirm the selected hardware and its bench measurements before committing its configuration. [Hardware gap register](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md#L146)

## Implementation sequence

### 1. Establish the host baseline and fix mission arrival after abort

Run the three approved suites first and record each result. Source inspection points to `onWaypointReached()` as the first likely failure. `abortMission()` latches `FP_NAV_ABORTED` and clears the target while `fp.active` can remain true. The arrival handler checks `fp.active` and can then notify the reached listener, restart a hold, enter landing, or advance the plan. The failsafe path reads the latched abort, so retain that state and reject completion events at the arrival handler before any listener calls or executor changes. [Abort path](../../src/main/flight/flight_plan_nav.c#L962) · [Arrival handler](../../src/main/flight/flight_plan_nav.c#L2111) · [Failsafe consumer](../../src/main/flight/failsafe.c#L498)

Accept an arrival only for the current mission leg in the state that expects it. The minimum change for the approved regression is a state guard at the arrival boundary. When checking stale events after a replacement target or mission restart, use the existing `positionNavCommand_t.sequence` where its semantics fit. The sequence of the event must be captured when its target is issued, since reading the current command when an old callback runs will see the replacement. Preserve valid point-target callbacks and synchronous pass-gate arrivals. Keep injected rescue progress out of uploaded mission notifications. A test for a duplicate or replaced-leg callback should be approved before extending the fix to cover those cases. [Target and callback lifecycle](../../src/main/flight/position_nav.c#L76) · [Completion dispatch](../../src/main/flight/position_nav.c#L464) · [Pass-gate arrival](../../src/main/flight/flight_plan_nav.c#L1298)

### 2. Integrate estimator and hold timing

Reuse the existing estimator and hold controllers if the target build and timing measurements support them. The current `TASK_POSITION_RATE_HZ` is `100` and supplies the estimator prediction step and the altitude filter sample time. Trace the estimator task, both hold tasks, and the mission update in `core.c` before selecting the ARIES rate within `25–50 Hz`. Keep the actual task period, prediction step, and filter coefficients consistent. Verify both endpoint rates in host runs and measure the selected cadence on the target alongside the 1 kHz flight loop. [Position task](../../src/main/fc/tasks.c#L483) · [Current rate](../../src/main/flight/position.h#L25) · [Altitude filters](../../src/main/flight/position.c#L70) · [Estimator update](../../src/main/flight/position_estimator.c#L1303) · [Mission update caller](../../src/main/fc/core.c#L1224)

Fuse IMU acceleration, barometric altitude, and GNSS position and velocity with single-precision math. Keep the existing estimator and controller ENU axes and centimeter units consistent at their interfaces. For any NED input or output, verify axis permutation, vertical sign, and scaling at the conversion boundary. Retain the GNSS source-period check, the barometer conversion timestamp, and the distinction between measurement freshness and estimate validity. The approved freshness tests drive the fusion predicates directly. Confirm the full estimator and controller behavior under sensor dropout separately. [GNSS and barometer fusion gates](../../src/main/flight/position_estimator.c#L651) · [AltHold](../../src/main/flight/alt_hold_multirotor.c) · [PosHold](../../src/main/flight/pos_hold_multirotor.c)

### 3. Connect the mission upload to the executor

Use five timed `MAV_CMD_NAV_LOITER_TIME` items for the integration fixture. The existing MAVLink decoder maps them to `WAYPOINT_TYPE_HOLD` and converts `param1 = 5` seconds into `50` deciseconds. `MAV_CMD_NAV_WAYPOINT` maps to `WAYPOINT_TYPE_FLYBY`, while the executor starts a hold only on a station-keeping waypoint. If the selected GCS exports a five-second hold as `NAV_WAYPOINT`, record that wire format and get a separate mapping contract and regression test approved before changing it. [MAVLink decoder](../../src/main/telemetry/mavlink_mission.c#L352) · [Station-keeping types](../../src/main/flight/flight_plan_nav.c#L419)

Read back the committed count, sequence, coordinates, altitude, command, and hold duration before executing the same fixture in SITL. Verify five ordered arrivals and five independent holds of at least five seconds measured from the accepted arrival. Keep the validity check before the hold-expiry transition. When XY validity drops on the expiry tick, retain the estimator abort reason and clear the target. Position recovery alone must leave the mission aborted. [Mission staging](../../src/main/telemetry/mavlink_mission.c) · [Executor update](../../src/main/flight/flight_plan_nav.c#L2428) · [Hold expiry](../../src/main/flight/flight_plan_nav.c#L2507)

### 4. Verify RTL, landing and fault transitions

Trace the existing rescue and landing paths before enabling them in the target profile. Check the handoff from RTL to descent, landing completion, and the fallback when required position or home data is unavailable. Keep the touchdown quiet timer continuous and reset it on a bounce. Verify a single landing disarm at the end of the configured window. The approved landing unit test uses a one-second fixture. [Rescue controller](../../src/main/flight/gps_rescue_multirotor.c) · [Touchdown detector](../../src/main/flight/flight_plan_nav.c#L1513) · [Existing rescue-plan tests](../../src/test/unit/flight_plan_rescue_unittest.cc)

Use existing failsafe tests as the initial baseline. For low battery, RC loss, GCS loss, GNSS loss, excess angle, and explicit abort, trace the event source and existing action. Use separate fault injections in SITL so each transition can be attributed to its trigger. Document simultaneous-fault priority, the fallback when RTL prerequisites are missing, and recovery or re-engagement behavior. Where a policy or threshold is undefined, confirm the expected action and obtain approval of its regression test before implementing it. [Failsafe implementation](../../src/main/flight/failsafe.c) · [Failsafe tests](../../src/test/unit/flight_failsafe_unittest.cc) · [Failsafe rescue tests](../../src/test/unit/flight_failsafe_rescue_unittest.cc)

Exercise GNSS loss through the flight-mode dispatcher as well as the executor. The approved hold-expiry test invalidates XY in the executor. A real fix or altitude loss can also make the dispatcher disengage the mission before the executor updates. Verify that the configured fallback takes over without publishing another waypoint arrival and that recovery behaves as intended through the same dispatcher. [Flight-mode dispatcher](../../src/main/fc/core.c#L1207) · [Hold-expiry regression](../../src/test/unit/flight_plan_nav_unittest.cc#L1539)

## Approved unit test contracts

| Case | Stimulus and expected result | Rationale |
| --- | --- | --- |
| `Phase9_GnssDropoutExpiresAcrossClockWrapAtBothNavigationRates` | Start with a 10 Hz fix near the timer wrap and step at 20 ms and 40 ms. The sample expires at 100 ms and a new fix becomes usable. | The navigation loop must stop reusing old receiver data on time at either rate. |
| `Phase9_UnavailableGnssRateDoesNotExtendPreviousFreshnessWindow` | Switch from a known rate to an unknown rate. Accept the next observation once and reject subsequent reuse. | A previous receiver cadence must never lengthen the life of a fix with no known cadence. |
| `Phase9_BaroFutureSampleWaitsAndExpiresAtItsOwnDeadline` | A sample dated `120000 µs` is rejected a microsecond early, valid during its `40000 µs` interval, and expired at the deadline. A newer sample is valid. | Poll timing must respect the actual conversion timestamps. |
| `Phase9_DelayedBaroDeliveryDoesNotRefreshAnExpiredSample` | Present an expired conversion after timer wrap and then a fresh conversion. The old sample stays expired and the fresh one expires on schedule. | Delayed delivery must never extend vertical measurement freshness. |
| `Phase9_AccelerationFeedforwardMatchesAt25And50Hz` | Subtract the zero-acceleration baseline at both rates and compare the resulting feedforward contribution. | A cadence change must preserve the physical acceleration response. |
| `Phase9_FiveWaypointMissionHoldsEachPointForFiveSeconds` | Dispatch five timed holds with the first crossing timer wrap. Check each at the final microsecond before expiry and at expiry. Finish without a landing disarm. | Each waypoint gets its own dwell interval and the final hold completes the mission. |
| `Phase9_TouchdownBounceRestartsTheContinuousQuietTimer` | Establish descent, stop, bounce, and settle again. Verify zero early disarms and exactly one landing disarm after the restarted interval. | An interrupted touchdown window cannot count toward landing completion. |
| `Phase9_EstimatorLossAtHoldDeadlineTakesPriorityOverNextWaypoint` | Invalidate XY at hold expiry and restore it on a later tick. Verify the latched abort, unchanged index, cleared target, and unchanged dispatch count. | A hold expiring on a fault tick must never select the next leg. |
| `Phase9_LateArrivalCallbackCannotAdvanceAnAbortedMission` | Save the prior target callback, abort on XY loss, and invoke the old callback after XY recovers. Verify the abort, reason and index remain latched and the target stays clear. | A stale event must never revive an abandoned leg. |

[Estimator tests](../../src/test/unit/position_estimator_unittest.cc#L204) · [PosHold test](../../src/test/unit/poshold_unittest.cc#L843) · [Mission hold test](../../src/test/unit/flight_plan_nav_unittest.cc#L611) · [Landing test](../../src/test/unit/flight_plan_nav_unittest.cc#L1454) · [Mission safety tests](../../src/test/unit/flight_plan_nav_unittest.cc#L1539)

## Verification and handoff

Run the focused suites on the host before and after the changes. Expect all nine new cases and the existing cases in those suites to pass after implementation. If the baseline already passes a case, use it as a regression check.

```sh
make -C src/test -j4 test_position_estimator_unittest test_poshold_unittest test_flight_plan_nav_unittest
make -C src/test -j4 test_althold_unittest test_position_nav_unittest test_flight_plan_nav_wing_unittest \
  test_flight_plan_rescue_unittest test_flight_failsafe_unittest test_flight_failsafe_rescue_unittest \
  test_telemetry_mavlink_mission_unittest test_scheduler_unittest
```

1. **SITL.** Verify AltHold and PosHold under wind and sensor dropout, then run mission transfer and execution, RTL and landing, and the fault cases above. Capture mode changes, estimator validity, mission index, hold start and end timestamps, abort reason, and disarm status. [Phase 9 exit criteria](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md#L83)
2. **Target build.** Consult the VEGA SDK, STM32, and ESP32 references before editing target code or enabling hardware features. Once the Phase 8 prerequisite is met, audit the exact ARIESV3 profile to be handed off. Verify entry `0x00202000`, SRAM use at or below `247808` bytes, zero RVC instructions, zero hardware M-extension instructions in the current build profile, and zero double-precision helpers. Check the full symbol table for double-precision helpers, including conversions and comparisons. The build script reports only four double-precision arithmetic helpers and reports them as a warning. Record the SRAM delta for the same profile before and after Phase 9. The roadmap estimates an addition of 7–11 KB. [VEGA SDK BSP](../../lib/vega-sdk/vega-sdk/bsp) · [STM32 reference](../../src/platform/STM32) · [ESP32 reference](../../src/platform/ESP32) · [Build audit](../../src/test/unit/aries/build_verify.sh#L91) · [ELF invariants](../../src/test/unit/aries_elf_invariants_unittest.py)
3. **Host handoff.** Stage the audited `.bin` in `obj/main/` and `tempfiles/phase_9/`. Record its size, SHA-256, paired ELF, profile flags, SRAM headroom, and opcode counts. The user handles flashing and captures. Begin with the project's prop-off bench checks and save the results before any flight validation. [Build and bench workflow](../../AGENTS.md)
4. **Phase exit.** The roadmap calls for tethered AltHold within ±1 m for 30 seconds and outdoor PosHold within ±3 m for 30 seconds, followed by a five-waypoint run and RTL rehearsal. Record loop execution time under the combined load and compare it with the roadmap's 600–650 µs peak target and greater than 35% idle target. Save the actual results and ten-point audit in the Phase 9 verification log once the evidence is available. [Phase 9 roadmap](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md#L83) · [Verification log format](../../.agents/skills/knowledge-update/SKILL.md)

## Planning decisions

| Decision | Score | Rationale |
| --- | --- | --- |
| Validate arrival ownership where the executor consumes the event | 9/10 | It protects the target, state, and reached notification together and preserves the abort state consumed by failsafe. |
| Reuse the estimator and related controllers subject to profile measurements | 9/10 | It preserves established sensor and controller interfaces and leaves the rate and footprint tradeoff measurable. |
| Round-trip five timed loiter items before the SITL mission | 9/10 | It exercises the existing public mission path and establishes that the executor receives all five requested holds. |
