# Optimization Phase 08: Lean Single-Float MAVLink v2 Telemetry & Atomic Mission Staging

> **Status:** PASS (Host C++/Python Suites, Real PG/Retained-`.noinit` Boot Ownership Test, RV32I `0 __df*` Object Audit, Target Builds & **Temporary `UART0` USB MAVLink Bench Image** Verified; Airborne `UART1`/`UART2` Wiring Remains `[PENDING CONFIRMATION 1..3]`; Hardware Capture Pending User Flash)  
> **Git Branch:** `optimization/nidar-v2-2-footprint-and-nav` (on baseline `48a5ea31f`)  
> **Primary Scope:** Hardware-independent MAVLink v2 framing, single-float parameter validation, backpressure queueing, retry deduplication, and atomic staged `MISSION_ITEM_INT` upload/download ([`mavlink.c`](../../src/main/telemetry/mavlink.c), [`mavlink_mission.c`](../../src/main/telemetry/mavlink_mission.c)), `#ifdef USE_CLI` guard in [`tasks.c`](../../src/main/fc/tasks.c), plus `MAVLINK_ONLY` `UART0` boot-ownership & retained-`.noinit` recovery ([`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h), [`pg/msp.c`](../../src/main/pg/msp.c), [`config.c`](../../src/main/config/config.c))  
> **IMPORTANT — TEMPORARY BENCH PORT ENABLED:** `MAVLINK_ONLY` mode temporarily routes MAVLink v2 telemetry & commands over **`UART0` (`PB0` TX / `PB1` RX, `CP2102N` USB-UART bridge @ `115200` baud)** via [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h), [`target.mk`](../../src/platform/ARIES/target/ARIESV3/target.mk), [`telemetry.c`](../../src/main/telemetry/telemetry.c), [`pg/msp.c`](../../src/main/pg/msp.c), and [`config.c`](../../src/main/config/config.c) (`MAVLINK_TELEMETRY_UART = SERIAL_PORT_UART0`, `MAVLINK_TELEMETRY_BAUD = BAUD_115200`, `DEFAULT_FEATURES = FEATURE_TELEMETRY`, `#undef MSP_UART`). **`BENCH` and `LEAN_MSP` remain MSP on `UART0` (`100%` unchanged). Revert this temporary `UART0` override and the `MAVLINK_ONLY` `.noinit` recovery helper once `[PENDING CONFIRMATION 1..3]` locks the airborne `TARANG` (`UART1`/`UART2`) wiring.**  
> **Unit Test Plans, Bench Fix Plan & Host Wire Suite:** [`opt_phase_08_unit_test_plan.md`](opt_phase_08_unit_test_plan.md), [`opt_phase_08_bench_fix_plan.md`](opt_phase_08_bench_fix_plan.md), [`phase8_mavlink_test.py`](../../scripts/phase8_mavlink_test.py)

---

## 1. High-Level Executive Overview & Silicon Context

Optimization Phase 08 hardens Betaflight's MAVLink v2 telemetry and integer mission microservices for the `THEJAS32` / `VEGA ET1031` (`RV32IM`, no hardware FPU, no 64-bit hardware divider, `248 KB` SRAM ceiling at `0x00202000`) while honoring the target's unconfirmed external radio/receiver pin selection (`UART1` currently remains bound to `SERIALRX_CRSF` under [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h) pending `[PENDING CONFIRMATION 1..3]`):

1. **Zero Double-Precision Float Helpers (`RF-04` / `RF-06` Closed):**
   - Removed the `(double)f > (double)maxValue` cast from `cmdParamToUint32()` in [`src/main/telemetry/mavlink.c`](../../src/main/telemetry/mavlink.c) and replaced it with single-precision IEEE-754 bounds (`!isfinite(f) || f < 0.0f || f >= 4294967296.0f`) plus exact integer verification (`(float)value != f || value > maxValue`), eliminating `__extendsfdf2` / `__gtdf2` and rejecting fractional command arguments (`0.5f`, `1.5f`).
2. **MAVLink v2 Transport Integrity, Backpressure & Retry Safety (`mavlink.c`):**
   - Added a `512 B` frame-atomic TX ring (`mavTxQueue` with `160 B` urgent ACK reserve) so `serialTxBytesFree(mavlinkPort) < frameLen` pauses emission without dropping bytes or emitting partial frames (`0` dropped bytes across backpressure ticks), while round-robin cursor scheduling (`cmpTimeMs()` rollover-safe) prevents low-priority telemetry starvation.
   - Corrected `GLOBAL_POSITION_INT` timestamp (`millis()` instead of `micros()`), wrapped `getHeadingCentidegrees()` modulo `36000`, enforced MAVLink unavailable sentinels (`UINT16_MAX`, `-1`) with overflow clamping in `SYS_STATUS` / `BATTERY_STATUS` and `!STATE(GPS_FIX)` zero/unknown sanitization, advertised `MAV_PROTOCOL_CAPABILITY_MISSION_INT | MAV_PROTOCOL_CAPABILITY_MISSION_FENCE | MAV_PROTOCOL_CAPABILITY_COMMAND_INT` in `AUTOPILOT_VERSION`, added `cmd.confirmation` deduplication, and reset session state cleanly across port open/close cycles.
3. **Atomic Staged Mission Upload & Recovery (`mavlink_mission.c`):**
   - Replaced in-place mutation of `flightPlanConfigMutable()` and `fenceStore` with a shared staging union (`m.staged.waypoints[MAX_WAYPOINTS]` / `m.staged.fence[MAX_FENCE_POINTS]`), preserving previously committed missions across mid-transfer validation failures, `MISSION_ACK` cancellations, rival `MISSION_COUNT` / `MISSION_CLEAR_ALL` / `MISSION_REQUEST_LIST` peers (`MAV_MISSION_DENIED`), and `UINT32_MAX` retry budget exhaustion.
   - Handled reordered/duplicate `MISSION_ITEM_INT` packets (`it.seq != m.nextSeq && it.seq < m.totalCount`) by re-requesting `m.nextSeq` cleanly without aborting, and guarded `decodeFrameAltCm()` against float-to-`int32_t` and relative-home overflow.

---

## 2. Unit Test Design Rationales

In accordance with [`DEVELOPMENT_GUIDE.md`](../../DEVELOPMENT_GUIDE.md) Step 1 and [`opt_phase_08_unit_test_plan.md`](opt_phase_08_unit_test_plan.md), two C++ GoogleTest suites and one host Python verification harness define Phase 08 behavior:

* **[`aries_phase8_mavlink_unittest.cc`](../../src/test/unit/aries_phase8_mavlink_unittest.cc) (`17/17` PASS; previously `10/17` RED before implementation):**
  - **Framing & Flood Recovery:** Feeds every split boundary, bad CRC, unsupported incompatibility flag, and 8-frame command burst to confirm bounded per-tick RX draining (`rxBudget = 64`) and error isolation.
  - **Command Validation & Safety:** Drives `-1.0f`, `0.5f`, `2.0f`, `NaN`, `+Inf`, invalid/non-selectable modes (`{0, 2}`, `{1, 7}`, `{1, 8}`, `{1, 1.5f}`), `ENABLE_REMOTE_ARM=0` arm rejection, disarm execution, and armed vs. disarmed `NAV_RETURN_TO_LAUNCH`, proving fractional or invalid parameters cause zero side effects (`disarms == 0`, overrides intact).
  - **Telemetry Units, Unknown Sentinels & Backpressure:** Enforces `GLOBAL_POSITION_INT.time_boot_ms == millis()`, 2D/3D/no-fix transitions, `SYS_STATUS` unavailable sentinels (`UINT16_MAX`, `-1`), `REQUEST_MESSAGE(AUTOPILOT_VERSION)`, `SET_MESSAGE_INTERVAL` enable/disable/reset isolation, link re-open RX retention, and `txAllowance == 0` -> release recovery with zero dropped bytes and zero fragmented frames.
* **[`telemetry_mavlink_mission_unittest.cc`](../../src/test/unit/telemetry_mavlink_mission_unittest.cc) (`29/29` PASS in both default and `USE_WING` builds; previously `23/29` RED):**
  - Covers atomic commit-on-final-item (`Phase8_FiveItems_PublishAndPersistOnlyAfterFinalItem`), mid-transfer error rollback (`Phase8_LastItemInvalid_RetainsEntireCommittedMission`), exact capacity vs. `+1` `MAV_MISSION_NO_SPACE`, independent sys/comp target isolation, future/duplicate `MISSION_ITEM_INT` sequence recovery, rival-peer locking, `UINT32_MAX` retry timeout rollback, GCS `MISSION_ACK` cancellation rollback, `decodeFrameAltCm()` relative-altitude home checks, zero-count clears, `MISSION_REQUEST_LIST` download idempotency/timeout across clock rollover, `MISSION_CURRENT` 1 Hz cadence, and `MISSION_ITEM_REACHED` emission.
* **[`mavlink_mission_unittest.cc`](../../src/test/unit/mavlink_mission_unittest.cc) (`7/7` PASS with `CXX="g++ -D_Static_assert=static_assert"`):**
  - Verifies backward compatibility for `MAV_MISSION_TYPE_FENCE` round-trips, capacity/command guards, `MISSION_SET_CURRENT`, and `MISSION_CLEAR_ALL(MAV_MISSION_TYPE_ALL)`.
* **[`phase8_mavlink_test.py`](../../scripts/phase8_mavlink_test.py) (`py_compile` PASS; host wire execution pending hardware wiring lock):**
  - Staged `pymavlink` end-to-end verifier for `AUTOPILOT_VERSION` (`MAVLINK2 | MISSION_INT`), live telemetry, split-frame / bad-CRC / wrong-target robustness, and disposable 5-WP round-trip validation on real serial/UDP endpoints.

---

## 3. Code Implementation Rationales

1. **Single-Float `cmdParamToUint32()` Without Double Helpers ([`mavlink.c`](../../src/main/telemetry/mavlink.c)):**
   - Checking `!isfinite(f) || f < 0.0f || f >= 4294967296.0f` bounds `f` strictly below `2^32` before casting to `uint32_t`, avoiding undefined C conversions and removing `(double)` comparisons completely (`0` `__extendsfdf2`/`__gtdf2`). Testing `(float)value != f || value > maxValue` rejects all fractional floats (`0.5f`, `1.5f`) and out-of-range values with zero double arithmetic.
2. **Frame-Atomic TX Backpressure & Starvation-Free Scheduler ([`mavlink.c`](../../src/main/telemetry/mavlink.c)):**
   - On `ARIESV3`, `UART1` uses a `128 B` TX ring (`57600` baud $\approx 5.76\text{ B/ms}$), smaller than a single burst of telemetry + ACKs. Storing packed frames `[lenLo, lenHi, bytes...]` in a `512 B` power-of-2 bitmask ring (`mavTxQueue`, reserving `160 B` exclusively for urgent responses) ensures `mavlinkFlushTxQueue()` emits either whole MAVLink frames (`serialTxBytesFree >= frameLen`) or zero bytes. Pausing RX draining when `mavTxQueueFree() < 128U` prevents command bursts from dropping ACKs, and a round-robin cursor (`nextTelemetryIndex`) with `cmpTimeMs()` scheduling prevents stream starvation across clock wraparound.
3. **Sensor Sanitizing, Capabilities & Deduplication ([`mavlink.c`](../../src/main/telemetry/mavlink.c)):**
   - Fixed `mavlinkSendGpsGlobalPosition()` (`millis()`), wrapped `getHeadingCentidegrees()` modulo `36000`, sanitized stale GNSS fields when `!STATE(GPS_FIX)`, clamped battery mV/cA/% within spec bounds and set `UINT16_MAX`/`-1` when unconfigured/absent, advertised `MAV_PROTOCOL_CAPABILITY_MISSION_INT | MAV_PROTOCOL_CAPABILITY_MISSION_FENCE | MAV_PROTOCOL_CAPABILITY_COMMAND_INT` in `AUTOPILOT_VERSION`, added `confirmation`-based command deduplication (`mavlinkExecCommandIdempotent()`), and extracted `mavlinkResetSessionState()` across `free`/`init`/`configure`.
4. **Shared Staging Union & Transfer Ownership ([`mavlink_mission.c`](../../src/main/telemetry/mavlink_mission.c)):**
   - Placed `staged.waypoints[MAX_WAYPOINTS]` and `staged.fence[MAX_FENCE_POINTS]` inside a `union` in `m` so both mission and fence staging share the same RAM without doubling `.bss`. Committed plans (`flightPlanConfig()` / `fenceStore`) change only after the final item validates cleanly (`memcpy` + `saveConfigAndNotify()`), while rival peers receive `MAV_MISSION_DENIED` and active cancellations clean up cleanly via `handleMissionAck()`.
5. **Anti-Assumption Preservation (`[PENDING CONFIRMATION 1..3]`):**
   - Per [`CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md), [`opt_phase_08_unit_test_plan.md`](opt_phase_08_unit_test_plan.md), and `aries_target_config_unittest.cc`, [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h) and [`target.mk`](../../src/platform/ARIES/target/ARIESV3/target.mk) were kept untouched so unconfirmed `UART1`/`UART2` receiver/telemetry assignments, `MAX_WAYPOINTS`, `ENABLE_REMOTE_ARM`, and abort command IDs remain unguessed until user confirmation.

---

## 4. Expected vs. Actual Outputs

### A. Host Test Suites (Sandboxed)

| Verification Command | Expected | Actual Observed Output |
| :--- | :--- | :--- |
| `make -C src/test -j4 test_aries_phase8_mavlink_unittest test_telemetry_mavlink_mission_unittest test_telemetry_mavlink_mission_wing_unittest` | All Phase 8 MAVLink & mission contracts pass | `17/17` (`6 ms`), `29/29`, `29/29` PASS (converted from `10/17` & `23/29` pre-fix) |
| Full host regression (`45` unique C++ targets + `11/11` Python + `py_compile`) | Zero regressions across all ARIES + core scheduler/CLI/GPS/RX + MAVLink suites | `45/45` C++ targets PASS; `11/11` Python (`aries_com_proxy_unittest.py` `7/7` + `aries_build_verify_script_unittest.py` `4/4`) PASS; `py_compile scripts/phase8_mavlink_test.py` PASS |
| `make -C src/test test_mavlink_mission_unittest CXX="g++ -D_Static_assert=static_assert"` | Fence & `CLEAR_ALL` mission regressions pass | `7/7` (`MavMissionTest`) PASS (`0 ms`) |

### B. RISC-V RV32I Object & Firmware Build Audits (`TARGET=ARIESV3`)

| Build / Audit Check | `.text` / `.data` / `.bss` | Total Size / SRAM | Headroom (`247,808 B` cap) | Audit Result |
| :--- | :--- | :--- | :--- | :--- |
| **Standalone RV32I `mavlink.o` + `mavlink_mission.o`** (`-Os -msave-restore -fno-jump-tables`, `USE_TELEMETRY_MAVLINK` + `ENABLE_FLIGHT_PLAN=1` + `MAX_WAYPOINTS=10`) | `mavlink.o`: `16,673 / 128 / 2,112`<br>`mavlink_mission.o`: `7,528 / 0 / 948` | `18,913 B` + `8,476 B` = `27,389 B` un-LTO'd | Fits comfortably (`~137.7 KB` projected in `MAVLINK_ONLY`) | `nm -u`: **`0` `__df*`**, **`0` 64-bit `__divdi3`/`__moddi3`**; `objdump`: **`0` RVC `c.` opcodes** |
| **`MAVLINK_ONLY` (`PROBE=0`, `LOG=0`, TEMP `UART0` @ `115200`)** | `103,238` / `764` / `26,024` (`_end = 0x00221bf0`) | `130,026 B` (`104,004 B` `.bin`) | `117,782 B` | `build_verify.sh` **10/10 PASS** + `aries_elf_invariants_unittest.py` **10/10 OK** (`0` RVC, `0` `__df*`, `34` MAVLink/telemetry symbols linked, `0` MSP/CLI handlers); SHA-256 `39e8a97cbc53c9c48f88699af0131e90a735a43edf12abb99ec80dc67541ed3f`; staged [`betaflight_ARIESV3_mavlink_only_uart0_temp.bin`](../../tempfiles/phase_8/betaflight_ARIESV3_mavlink_only_uart0_temp.bin) & `.elf` |
| **`LEAN_MSP` (`PROBE=0`, `LOG=0`)** | `114,030` / `632` / `25,016` (`_end = 0x002241a0`) | `139,678 B` (`114,664 B` `.bin`) | `108,130 B` | `build_verify.sh` **10/10 PASS** (`0` RVC, `0` `__df*`); SHA-256 `8cbb9401efd7ab661e80c87121e3e66be4646d6f8ccfb66e9c7c4b7eecf3b3d4`; staged [`betaflight_ARIESV3_lean_msp.bin`](../../tempfiles/phase_8/betaflight_ARIESV3_lean_msp.bin) |
| **Clean `BENCH` (`PROBE=0`, `LOG=0`)** | `160,746` / `640` / `25,404` (`_end = 0x0022f9b0`) | `186,790 B` (`161,388 B` `.bin`) | `61,018 B` | `build_verify.sh` **10/10 PASS** (`0` RVC, `0` `__df*`); SHA-256 `b9ee0ac3fe72e484b2efff1fcbcaeed5dab633c2940cb8cb30940015cc79551a`; staged [`betaflight_ARIESV3_bench.bin`](../../tempfiles/phase_8/betaflight_ARIESV3_bench.bin) |

---

## 5. 10-Point Silicon Invariant Audit Results

| # | Silicon Invariant | Phase 08 Verification Evidence | Status |
| :--- | :--- | :--- | :--- |
| 1 | **0 Compressed (`c.`) Instructions (RV32IM)** | `0` `c.` opcodes in standalone `mavlink.o` / `mavlink_mission.o` and in all 4 `TARGET=ARIESV3` `build_verify.sh` runs | **PASS** |
| 2 | **0 Hardware/Double Floating-Point (`__df*` / F-ext)** | Removed `(double)` cast in `cmdParamToUint32()`; `nm -u` & `build_verify.sh` verify `0` `__df*` helpers | **PASS** |
| 3 | **In-SRAM Load & Bounds (`0x00202000`–`0x0023E7FF`)** | `_start = 0x00202000`; `_end = 0x00221b90` (`MAVLINK_ONLY` temp `UART0`) .. `0x0022fe20` (`BENCH` probe) `<= 0x0023E7FF` | **PASS** |
| 4 | **Safe Binary Size Ceiling ($\le 242\text{ KB}$ / $247,808\text{ B}$)** | `129,934 B` (`MAVLINK_ONLY` temp `UART0`), `139,678 B` (`LEAN_MSP`), `186,790 B` (Clean `BENCH`), `187,930 B` (Probe `BENCH`) | **PASS** |
| 5 | **Zero Dynamic Allocation / Bounded TX Queue** | Fixed `512 B` circular `mavTxQueue` (`& (SIZE - 1)`) + `union` mission/fence staging with `0` heap calls | **PASS** |
| 6 | **Clock-Wrap Safe Mission Retries & Telemetry** | `cmpTimeMs()` in `processMAVLinkTelemetry()` and unsigned `uint32_t` delta checks tested across `UINT32_MAX` | **PASS** |
| 7 | **Zero Premature Airborne Pin Guessing** | `BENCH`/`LEAN_MSP` & airborne `UART1`/`UART2` (`[PENDING CONFIRMATION 1..3]`) kept unguessed; temporary USB `UART0` override isolated strictly to `MAVLINK_ONLY` | **PASS** |
| 8 | **Power-of-2 Ring Bitmasking (No Div/Mod Traps)** | `mavTxQueue` indexing uses `& 511U` bitmasking cleanly on soft-divide RV32I | **PASS** |
| 9 | **Backpressure ACK Priority & Atomic Framing** | `160 B` urgent reserve + whole-frame `serialTxBytesFree >= frameLen` gate eliminates partial/dropped ACKs | **PASS** |
| 10 | **Cross-Suite & Dual-Target Regression Parity** | `45/45` C++ suites + `7/7` `mavlink_mission` + `11/11` Python + `10/10` ELF invariants + all 4 `build_verify.sh` audits PASS | **PASS** |

---

## 6. Retrospective & 0 to 10 Decision Scoring Rubric

### Decision Scoring Summary

| Decision / Deliverable | Score | Summary Justification |
| :--- | :---: | :--- |
| **Pure Single-Float `cmdParamToUint32()` + Integer Fractional Guard** | **10.0 / 10** | Closed the known `RF-04`/`RF-06` `__df*` helper trap while catching fractional command parameters (`0.5f`, `1.5f`) and `4294967296.0f` overflow with zero double math. |
| **`512 B` Frame-Atomic `mavTxQueue` + Round-Robin Anti-Starvation** | **9.5 / 10** | Guarantees zero fragmented MAVLink frames and strict urgent ACK priority over `57600`-baud backpressure with `-O(512 B)` RAM cost (`-0.5` until live GCS flight capture confirms radio throughput). |
| **Unified `staged` `union` Upload Buffer in `mavlink_mission.c`** | **9.5 / 10** | Protected committed plans across mid-transfer validation failures, rival peers, timeouts, and cancellations without duplicating waypoint/fence RAM (`-0.5` until target `UART1` wiring & live QGC/Mission Planner upload run). |

### Three-Part Deep-Dive Technical Critique

1. **Why Direct-Write `mavlinkSerialWrite()` Fails Silently on `57600`-Baud UART Rings:**
   - Writing byte-by-byte without inspecting `serialTxBytesFree()` either truncates/drops bytes (`UART1` has a `128 B` TX buffer at `~5.76 B/ms`) or emits half a packet when multiple streams fire together. Gating transmission on whole-frame free space and reserving `160 B` inside `mavTxQueue` ensures GCS parsers (`MAVLINK_PARSE_STATE_IDLE` after every tick) never see half a frame even under zero free bytes.
2. **Eliminating Dual Mission Buffers via `staged` `union` & `cmpTimeMs()`:**
   - Staging mission waypoints (`waypoint_t[MAX_WAYPOINTS]`) and geofence vertices (`fencePoint_t[MAX_FENCE_POINTS]`) inside one `union` caps `.bss` overhead while providing full transactional commit semantics. Paired with `handleMissionAck()` upload cancellation and out-of-order/duplicate `MISSION_ITEM_INT` re-requesting, Mission Planner / QGroundControl packet losses no longer destroy an existing mission on board.
3. **Open Decisions Before Enabling `USE_TELEMETRY_MAVLINK` + `USE_FLIGHT_PLAN` in Airborne `ARIESV3` `target.h`:**
   - Per [`opt_phase_08_unit_test_plan.md`](opt_phase_08_unit_test_plan.md) (`lines 74–80`), wiring `USE_TELEMETRY_MAVLINK` + `USE_FLIGHT_PLAN` into airborne `ARIESV3` awaits hardware confirmation on receiver vs. `TARANG TELE 86520` port mapping (`[PENDING CONFIRMATION 1..3]`), desired `MAX_WAYPOINTS` (`5–10`, whereas [`flight_plan.h`](../../src/main/pg/flight_plan.h) defaults to `30` vs the 5-WP host test fixture), `ENABLE_REMOTE_ARM`, and abort command selection.

---

## 7. USB MAVLink Bench Bring-Up Fixes & Boot Ownership Closure

Addressing [`opt_phase_08_bench_fix_plan.md`](opt_phase_08_bench_fix_plan.md) after [`phase8.log`](../../tempfiles/phase8.log) failed with MSP/`[HBHEX]` responses over `COM9`:

1. **Removed Unconditional `MSP_UART` Override in [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h):**
   - Wrapped `#define MSP_UART SERIAL_PORT_UART0` inside `#if !defined(ARIES_FLIGHT_MODE_MAVLINK_ONLY)` so `MAVLINK_ONLY` keeps `USE_UART0` (`PB0`/`PB1`) without claiming `MSP_UART`, while `BENCH`, `LEAN_MSP`, and default profiles keep `MSP_UART = SERIAL_PORT_UART0`.
2. **Stopped Unconditional `mspConfig` Port-0 Claim & Fixed `.noinit` `BENCH -> MAVLINK_ONLY` Retention:**
   - Guarded `claimMspPort(mspConfig, &slot, serialPortIdentifiers[0]);` in [`src/main/pg/msp.c`](../../src/main/pg/msp.c) with `#ifdef USE_MSP`.
   - Added `ensureMavlinkOnlyBenchTelemetryConfig()` in [`src/main/config/config.c`](../../src/main/config/config.c) strictly under `#if defined(ARIES_FLIGHT_MODE_MAVLINK_ONLY) && defined(USE_TELEMETRY_MAVLINK) && defined(MAVLINK_TELEMETRY_UART)` inside `validateAndFixConfig()`, ensuring `FEATURE_TELEMETRY` is enabled, `mspConfig()->msp_uart[]` is cleared off `MAVLINK_TELEMETRY_UART`, and `telemetryConfig()->providers[0]` is bound to `{ TELEMETRY_PROTOCOL_MAVLINK, SERIAL_PORT_UART0, BAUD_115200 }` even across retained `.noinit` `BENCH` SRAM uploads without clobbering unrelated PGs.
   - Verified with real production C PG/EEPROM/serial code in [`aries_phase8_mavlink_boot_unittest.cc`](../../src/test/unit/aries_phase8_mavlink_boot_unittest.cc) (**3/3 PASS**), alongside **18/18** [`aries_phase8_bench_unittest.py`](../../src/test/unit/aries_phase8_bench_unittest.py), **7/7** [`aries_com_proxy_unittest.py`](../../src/test/unit/aries_com_proxy_unittest.py), **4/4** [`aries_build_verify_script_unittest.py`](../../src/test/unit/aries_build_verify_script_unittest.py), and **9/9** C++ unit targets (`aries_phase8_mavlink` `17/17`, `telemetry_mavlink_mission` `29/29`, `aries_phase5_opt` `6/6`, `aries_target_config` `14/14`, `scheduler` `12/12`, `serial_feature_map` `42/42`, `msp_serial` `12/12`, `io_serial` `3/3`).
3. **Host Wire Diagnostics & Capability vs. Transport Bring-Up Distinction ([`phase8_mavlink_test.py`](../../scripts/phase8_mavlink_test.py)):**
   - Added passive streaming MSPv1/MSPv2 CRC validation, `[HBHEX]` / `0x02 0x03` diagnostic marker classification, separate non-matching autopilot heartbeat reporting, and `--transport-only`.
   - **Transport vs. Capability Scope:** Current [`betaflight_ARIESV3_mavlink_only_uart0_temp.bin`](../../tempfiles/phase_8/betaflight_ARIESV3_mavlink_only_uart0_temp.bin) (`104,004 B`, SHA-256 `39e8a97cbc53c9c48f88699af0131e90a735a43edf12abb99ec80dc67541ed3f`, paired ELF [`betaflight_ARIESV3_mavlink_only_uart0_temp.elf`](../../tempfiles/phase_8/betaflight_ARIESV3_mavlink_only_uart0_temp.elf) SHA-256 `47e5963612237beab03dbb142e4b767eb199eda49ac1a46c268413c836f13763`) brings up **MAVLink v2 USB transport** (`HEARTBEAT`, `SYS_STATUS`, `ATTITUDE`, `VFR_HUD`, `AUTOPILOT_VERSION`, `COMMAND_ACK`, `--transport-only`). Mission protocol checks (`MISSION_COUNT`, `GPS_RAW_INT`, `--mission-write`) require `USE_GPS` and `USE_FLIGHT_PLAN`, which remain absent from `MAVLINK_ONLY` until airborne wiring locks under `[PENDING CONFIRMATION 1..3]`.

### Bench Bring-Up Closure Scoring & 3-Part Critique (`0` to `10`)

| Decision / Deliverable | Score | Evaluation Rationale |
| :--- | :---: | :--- |
| **Isolated `target.h` `MSP_UART` Guard + `#ifdef USE_MSP` in `pg/msp.c`** | **9.5 / 10** | Eliminated silent `MSP_UART = SERIAL_PORT_UART0` redefinition and unconditional port-0 `FUNCTION_MSP` claim without changing `BENCH` or `LEAN_MSP` behavior (`-0.5` pending physical `COM9` MAVLink capture). |
| **`.noinit` `BENCH -> MAVLINK_ONLY` Recovery in `config.c`** | **9.5 / 10** | Scoped strictly to `#if defined(ARIES_FLIGHT_MODE_MAVLINK_ONLY) && defined(USE_TELEMETRY_MAVLINK) && defined(MAVLINK_TELEMETRY_UART)` inside `validateAndFixConfig()`; proven `3/3` on real PG/EEPROM code with zero collateral PG wipes (`-0.5` because it is a temporary bench recovery hook). |
| **Streaming MSP/Diagnostic Startup Classification (`phase8_mavlink_test.py`)** | **10.0 / 10** | Converts opaque `TimeoutError("waiting for HEARTBEAT")` into deterministic wire-level diagnoses (MSPv1/v2 CRC-verified frames, `[HBHEX]` traces, wrong `sys:comp` heartbeats, `0` RX bytes) verified by `18/18` Python bench unit tests. |

- **What Went Wrong:** Line 316 of [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h#L312-L319) unconditionally re-defined `MSP_UART` after `#undef MSP_UART`, [`pg/msp.c`](../../src/main/pg/msp.c#L60) unconditionally claimed port 0 even without `USE_MSP`, and `.noinit` `eepromData[]` retention across `BENCH -> MAVLINK_ONLY` SRAM loads left `FEATURE_TELEMETRY` disabled and `UART0` owned by MSP. Separately, [`phase8.log`](../../tempfiles/phase8.log) captured a `BENCH` MSP build on `COM9`, and `phase8_mavlink_test.py` reported only a bare timeout.
- **What Could Have Been Done Better:** Compiling and running a host boot-ownership test linking `config.c` + `pg/msp.c` + `telemetry.c` + `serial.c` during the initial `UART0` staging would have caught both `MSP_UART` and `.noinit` retention before physical flashing.
- **What Went Well:** Keeping `BENCH`/`LEAN_MSP` completely untouched, proving retained-`.noinit` recovery with real C PG/EEPROM code (`3/3` PASS), and adding zero-overhead streaming MSPv1/v2 CRC + `[HBHEX]` diagnostics (`18/18` PASS) ensures the upcoming bench capture on [`betaflight_ARIESV3_mavlink_only_uart0_temp.bin`](../../tempfiles/phase_8/betaflight_ARIESV3_mavlink_only_uart0_temp.bin) immediately identifies both firmware profile mismatches and live MAVLink v2 frames.
