# M10 Betaflight Configurator bench profile: unit test plan

**Implementation status (2026-12-12):** Approved test-first plan implemented, including the user's requested readable latitude/longitude and fix debug probe. Focused M10 host suites, physical packet replay, `MSP_RAW_GPS` wire tests, ELF invariants and the ten-point silicon build audit pass. The flashable binary is [the M10 bench probe](../../tempfiles/phase_10/betaflight_ARIESV3_m10_bench_probe.bin). The later [user-flashed COM9/Configurator capture](../../tempfiles/gnss%20test.log) physically verified live fixes, coordinates and GPS MSP replies; the user reports display success. Full commands, metrics, limits and the one unrelated host-test failure are recorded in the [phase verification log](phase_10_m10_gps_betaflight_bench.md). The red results and proposed sequence below remain as the historical TDD record.

> **Branch:** `optimization/m10-gps-betaflight-test`  
> **Scope:** Temporary GPS display in Betaflight Configurator over UART0 while Holybro SKU12040 UBX arrives on ARIES UART2. This is an isolated bench profile, not competition GNSS selection or GPS Rescue validation.  
> **Evidence:** [M10 bench log](gnss_testing_m10_2026_12_12.md), [Phase 7 parser log](opt_phase_07_gnss_ppm_pwm_and_probe_fix.md), [optimization Phase 7 plan](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md), [knowledge gaps](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md), [development guide](../../DEVELOPMENT_GUIDE.md).

## Current boundary

`target.h` currently undefines `USE_GPS`; `target.mk` excludes `io/gps.c` and `common/gps_conversion.c`. `pg/gps.c` defaults to no GPS UART and 57600. `common_post.h` automatically enables `USE_GPS_NMEA` and `USE_GPS_RESCUE` when `USE_GPS` and `USE_ACC` coexist. The successful standalone receive probe used UART2 divisor `27`, nominally 230400 at a 100 MHz UART clock, and observed UBX-only traffic at about 5 Hz. The user reported that the fix-light check required GNSS TX connected to ARIES RX2 in this setup. The GNSS RX input remains unverified. A source audit then found that `autoConfig=OFF` alone does **not** make Betaflight's UBX startup receive-only: `gpsConfigureUblox()` still sends `MON-VER` polls and sweeps UART baud while waiting for replies.

## Proposed test profile

Use one opt-in macro, `ARIES_M10_GPS_BENCH`, so default BENCH, LEAN_MSP, and MAVLINK_ONLY builds retain their existing feature set. In the opt-in profile, preserve UART0 MSP/Configurator at 115200 and UART1 receiver assignment, route GPS to UART2 (`J5_1` receive), select UBLOX at the observed 230400 setting, and default the GPS feature on so Configurator receives `MSP_RAW_GPS`. The GPS startup path must enter receive mode at the fixed baud without transmitting `MON-VER`/CFG or sweeping baud, including after a no-data timeout. This is required because GNSS RX command delivery has not been tested. Accept the module's existing roughly 5 Hz output; setting `gps_update_rate_hz=5` in the FC parameter group would not change the module while auto-configuration is off. Do not enable GPS Rescue, hold, mission, NMEA parsing, or a competition-specific compass selection.

## Unit cases to write first

| ID | Arrange / Act / Assert | Failure caught |
| :--- | :--- | :--- |
| T1: opt-in target | Compile the ARIES header with `ARIES_M10_GPS_BENCH`; inspect the resulting feature macros and pin assignments; assert GPS/UBLOX/MSP/UART2 are enabled, `GPS_UART=SERIAL_PORT_USART2`, UART0 remains the MSP port, and GPS Rescue, NMEA, hold, and mission features remain disabled. | Feature leakage, wrong port, and unexpected navigation code or SRAM growth. |
| T2: default target isolation | Run the existing normal target-config suite without the opt-in macro; assert GPS stays disabled. | Experimental GPS silently entering ordinary or competition builds. |
| T3: GPS defaults | Reset the GPS parameter group under the opt-in profile; assert UBLOX, UART2, 230400, auto-config off, and auto-baud off. Confirm the default feature mask includes GPS while preserving MSP. | Firmware opens the wrong baud/port or never starts the GPS task. |
| T4: UART2 transport | Open real ARIES UART2 mock at 230400; assert divisor `27` and repeated 100-byte UBX-sized bursts arrive in order. The existing UART0 tests independently cover Configurator's port. | Baud regression or dropped bytes. |
| T5: captured M10 payload | Replay full checksum-valid NAV-PVT frames from the outdoor and indoor COM9 captures into the production parser; assert valid 3D, then `fixType=3` with `gnssFixOK=0`, then valid 3D recovery. Separately replay a genuine valid 2D frame with three satellites. Check satellite count, coordinates, altitude, and pDOP; neither invalid 3D nor valid 2D may set Betaflight's usable 3D-fix flag. | Parser misreads physical packets or exposes a 2D/invalid solution as a usable 3D fix. |
| T6: Configurator protocol | Under GPS-enabled MSP configuration, request `MSP_RAW_GPS` through real MSP and UART0 code with known valid and invalid solutions; assert complete frame, checksum, fix flag, satellite count, coordinates, altitude, speed, and DOP in wire order. | GNSS works internally but Configurator's GPS tab stays blank or displays corrupted values. |
| T7: feature and artifact gate | Host-side profile/build check asserts `io/gps.c` and `common/gps_conversion.c` are linked for opt-in only; then check SRAM bound, 0 RVC, and no unrequested Rescue symbols in the eventual ELF. | A passing parser test hiding a missing GPS object or an oversized build. |
| T8: receive-only startup | Use the real GPS state machine and a mock UART2 at 230400 with no receiver replies; set auto-config and auto-baud off, run past the baud-detect window and 2.5-second no-data timeout; assert the GPS enters receive state, sends zero bytes, never changes baud, and stays at 230400. | A disconnected or unverified GNSS RX wire causes repeated polls or a baud sweep that hides otherwise valid M10 packets. |

Tests T1–T6 and T8 are unit or focused integration tests; T7 is an implementation-stage target audit. Existing Phase 7 parser tests already cover split frames, bad checksums, wrong length, unrelated messages, stale epochs, and week rollover, so the new replay test uses physical bytes and fix transitions instead of duplicating those synthetic cases. The new tests are in [the profile suite](../../src/test/unit/aries_m10_gps_bench_unittest.cc), [the captured-packet suite](../../src/test/unit/aries_phase7_nav_pvt_unittest.cc), [the UART2 suite](../../src/test/unit/aries_uart_hw_unittest.cc), [the MSP wire suite](../../src/test/unit/aries_m10_gps_msp_unittest.cc), and [the startup state-machine suite](../../src/test/unit/aries_m10_gps_startup_unittest.cc).

## Test-first result, 2026-12-12

| Command | Expected now | Actual |
| :--- | :--- | :--- |
| `make -C src/test test_aries_m10_gps_bench_unittest` | Red until the opt-in target exists | 1 passed, 3 failed: GPS target macros, GPS parameter group/defaults, and default feature mask absent. |
| `make -C src/test test_aries_m10_gps_msp_unittest` | Red until GPS commands are compiled into MSP | 8 existing protocol tests passed, 2 new GPS cases failed; `MSP_RAW_GPS` replies had 6 bytes instead of the expected 29. |
| `make -C src/test test_aries_m10_gps_startup_unittest` | Red until the opt-in startup becomes receive-only | 1 failed: it entered baud detection rather than receive mode; with no GNSS replies over 5 s, it transmitted 96 bytes and changed UART2 baud three times, ending at 38400. |
| `make -C src/test test_aries_phase7_nav_pvt_unittest` | Existing parser and captured physical bytes pass | 9 passed, including valid → invalid → valid M10 packet replay and a separate captured valid 2D packet. |
| `make -C src/test test_aries_uart_hw_unittest` | Existing UART and observed GNSS speed pass | 21 passed, including divisor `27` and three 100-byte RX bursts. |
| `make -C src/test test_aries_target_config_unittest` | Default profile remains GPS-disabled | The GPS-disabled contract passed. Suite total: 13 passed, 1 unrelated failure from the already edited `Flash_GUIDE.md` lacking its historical `com9_betaflight_proxy.py` text. |

No firmware build, ELF audit, or hardware flash has occurred in this test-design step. The existing `Flash_GUIDE.md` edit is preserved for its owner to review; it is not part of this GPS profile.

## Design decisions and scores

| Decision | Score | Rationale |
| :--- | :---: | :--- |
| Isolate the GNSS display profile behind one opt-in macro | 9/10 | Existing ordinary target behavior and tests remain separately observable. |
| Use measured 230400 UART2 with UBX NAV-PVT | 9/10 | The bench captures establish divisor `27` and repeated checksum-valid frames for this module. |
| Disable auto-configuration for the first Configurator test | 6/10 | The receiver's UART input path has not been verified. This suppresses CFG commands but is insufficient by itself: the startup path still polls and sweeps baud. |
| Test the actual startup state machine, not only parameter defaults | 10/10 | An `autoConfig=OFF` setting alone still sent polls and swept baud in the host test. The opt-in path must prove it does neither. |
| Replay actual valid and invalid packets | 9/10 | Tests the physical receiver's layout and shows that a valid checksum does not imply a usable fix. |
| Verify `MSP_RAW_GPS` over UART0 | 9/10 | Exercises the exact serial path used by Configurator and the wire fields that drive its GPS display. |

## Red/green sequence

1. Add the opt-in target and captured-packet tests first. They should compile as tests and fail against the current target configuration.
2. Present these scenarios for user approval as required by the development guide.
3. After approval, consult VEGA SDK, STM32, and ESP32 reference implementations, implement the smallest profile-specific changes, run focused tests and the complete ARIES regression gate, build and audit the experimental binary, and provide it for user flashing. No agent-side flashing is permitted.
