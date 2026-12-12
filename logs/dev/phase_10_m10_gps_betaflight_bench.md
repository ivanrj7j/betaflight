# Phase 10 follow-up: M10 GPS Configurator bench profile

**Date:** 2026-12-12. **Branch:** `optimization/m10-gps-betaflight-test` at `9ef0bd036` plus working-tree changes. **Target:** ARIES v3, THEJAS32, 100 MHz, SRAM execution. **Status:** host tests, binary audit, and user-flashed M10/Configurator bench run verified. This is a temporary test profile, separate from the competition GNSS selection.

References: [test-first plan](m10_betaflight_gps_unit_test_plan.md), [physical M10 testing](gnss_testing_m10_2026_12_12.md), [optimization plan](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md), [development guide](../../DEVELOPMENT_GUIDE.md), [knowledge gaps](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md).

## High-level overview and silicon context

The physical SKU12040 M10 sent checksum-valid UBX NAV-PVT over ARIES UART2 at divisor 27 (nominal 230400 baud), with an outdoor valid 3D fix. The earlier Betaflight target did not compile or enable GPS. A host test showed that setting `autoConfig=OFF` alone still let the existing startup logic send MON-VER polls and sweep baud when there was no GNSS command reply. The tested receiver RX command path remains unverified. The opt-in `ARIES_M10_GPS_BENCH=1` BENCH profile therefore opens UART2 at 230400 and receives existing UBX traffic without command exchange or baud search. UART0 keeps MSP for Configurator. UART1 remains assigned to CRSF. GPS Rescue and NMEA stay disabled.

The user requested independent proof of GPS data even if the Configurator GPS tab stays blank. With `ARIES_PROBE_DEBUG=1`, the UART0 heartbeat now includes a two-second `[M10 rx=... nav=... fix=... sats=... lat=... lon=... age_ms=...]` line. The line is queued only when the UART0 hardware and software TX ring are idle and have room, protecting MSP frame boundaries. `rx` counts consumed UART2 bytes; `nav` counts published navigation solutions. `fix` is Betaflight's usable 3D-fix flag, not the receiver LED state. Coordinates remain visible even for a 2D or invalid fix, so fix must be read separately.

## Unit test design rationales

| Test and source | Arrange, act, assert | Silicon or user-visible failure caught |
| :--- | :--- | :--- |
| Target and defaults in [profile suite](../../src/test/unit/aries_m10_gps_bench_unittest.cc) | Compile opt-in header, reset PGs, assert UBLOX, UART2, 230400, GPS feature, UART0 MSP, no Rescue/NMEA; default target suite asserts GPS stays off. | Wrong port or silent feature leakage into normal builds. |
| UART2 burst in [UART suite](../../src/test/unit/aries_uart_hw_unittest.cc) | Open real mocked ARIES UART2 at 230400, check divisor 27 and three 100-byte bursts in order. | A baud regression or RX ring loss makes valid UBX disappear. |
| Physical NAV-PVT in [parser suite](../../src/test/unit/aries_phase7_nav_pvt_unittest.cc) | Replay full outdoor valid, indoor invalid, outdoor recovery, and indoor valid-2D packets; assert checksum acceptance, coordinates, satellites and fix flag. | Confusing valid checksum or 2D position with a usable 3D fix. |
| Fixed startup in [state-machine suite](../../src/test/unit/aries_m10_gps_startup_unittest.cc) | Run the real GPS task past no-data timeout with no command replies; assert zero TX, zero baud changes, receive state. Then feed a complete captured outdoor packet through the task and assert 3D solution. | GNSS RX command wire being unverified stalls reception, or bytes reach the parser but not Betaflight state. |
| MSP in [wire suite](../../src/test/unit/aries_m10_gps_msp_unittest.cc) | Request `MSP_RAW_GPS` through the real MSP/UART0 path for valid and invalid solutions; assert frame checksum, boolean fix, satellites, coordinates and remaining fields. | GPS works internally but Configurator receives a blank or malformed GPS response. |
| Diagnostic line in [probe suite](../../src/test/unit/aries_m10_gps_probe_unittest.cc) | Put an incomplete MSP response in UART0 TX ring, tick the heartbeat, then drain it; assert deferred readable M10 coordinates and no-data counters. | Probe text splits an MSP frame or hides the difference between zero bytes and zero fix. |
| Build gate in [ELF invariants](../../src/test/unit/aries_elf_invariants_unittest.py) and [verifier](../../src/test/unit/aries/build_verify.sh) | Build the opt-in profile and inspect symbols, output bytes, SRAM bounds and disassembly. | Test-only code passes on host while the flashed image lacks GPS/probe or traps on silicon. |

The tests were written and shown before implementation. The user's subsequent approval included the readable latitude/longitude debug probe. The first host run was red on GPS target, startup and MSP cases; the completed focused tests are green.

## Code implementation rationales

| Decision | Implementation and checked basis |
| :--- | :--- |
| Opt-in build | [ARIES.mk](../../src/platform/ARIES/mk/ARIES.mk) permits `ARIES_M10_GPS_BENCH=1` only in BENCH mode; [target.h](../../src/platform/ARIES/target/ARIESV3/target.h) enables UBLOX/GPS on UART2; [target.mk](../../src/platform/ARIES/target/ARIESV3/target.mk) includes GPS objects. Normal target remains GPS disabled. |
| Receive-only configuration | [GPS PG](../../src/main/pg/gps.c) defaults to UBLOX, UART2, 230400, autoConfig OFF and autoBaud OFF. [GPS task](../../src/main/io/gps.c) enters receive mode directly and returns there after a timeout. This follows the measured divisor-27 link and does not depend on the unproven receiver RX command wire. The module's existing roughly 5 Hz stream is accepted without commanding its update rate. |
| No unrequested navigation | [common_post.h](../../src/main/target/common_post.h) avoids implicit GPS Rescue and NMEA in this profile. The fallback GPS indicator minimum is `GPS_MIN_SAT_COUNT=4` without Rescue PG access. This does not prove the M10's own fix LED mechanism. |
| Configurator fix field | [MSP](../../src/main/msp/msp.c) sends `1` or `0` for the usable fix flag; the previous state bitmask could send `2`, which was found by the wire test. |
| Independent UART0 diagnosis | [probe](../../src/platform/ARIES/aries_probe.c) formats signed E7 coordinates as decimal degrees and combines M10 text with the heartbeat only after the UART0 idle check. The probe adds no UART2 configuration commands. |
| Silicon boundary | The existing target keeps SRAM origin `0x00202000`, software floating point, CPU loop clamp, MMIO interrupt guard, Timer 1 motor scheduler, SPI0 clamp and UART0 CP2102N wiring. No register address or alternate pinout was guessed. The UART2 divisor test and prior [physical capture](gnss_testing_m10_2026_12_12.md) establish the tested link. |

The VEGA SDK UART driver, STM32 serial/GPS architecture, and ESP32 serial/target implementation were consulted before implementation, alongside the knowledge base. The GPS test profile does not claim compass, receiver RX wire, or competition navigation readiness.

## Expected versus actual outputs

| Command or check | Expected | Actual |
| :--- | :--- | :--- |
| Focused M10 suites | Target, startup, physical NAV-PVT, MSP and probe pass | Profile `4/4`, startup `2/2`, NAV-PVT `9/9`, MSP `10/10`, probe `2/2`; UART hardware `21/21`. |
| Full `make -C src/test -k -j4` ARIES and scheduler target list | No GPS regressions | 47 of 48 targets passed. The sole failure is the pre-existing `AriesTargetConfigTest.Test_Audit2Cleanup_NoTemporaryProbeFilesHooksBytecodeOrStaleGuideLinks`: the already edited `Flash_GUIDE.md` lacks historical `scripts/com9_betaflight_proxy.py` text. It is unrelated to GPS and was not changed for this profile. |
| `python3 -m unittest src/test/unit/aries_com_proxy_unittest.py src/test/unit/aries_build_verify_script_unittest.py -v` | Host proxy and branch gate pass | `14/14` pass. |
| `ARIES_EXPECT_M10_PROBE=1 python3 src/test/unit/aries_elf_invariants_unittest.py -v` | M10 probe symbols and silicon invariants present | `10/10` pass. |
| `./src/test/unit/aries/build_verify.sh` | All 10 checks pass; footprint at most 247808 bytes | `10/10` pass; 218094 bytes total, 29714 bytes headroom. |
| Build output | Flashable SRAM `.bin`, no RVC | [M10 bench probe binary](../../tempfiles/phase_10/betaflight_ARIESV3_m10_bench_probe.bin) is 188632 bytes, SHA256 `3df114e05f471df4c372434a1319068a609196604116f0200cbf47203c1eaf15`; [ELF](../../obj/main/betaflight_ARIESV3.elf) is 355128 file bytes. Entry `0x00202000`; zero compressed, M-extension and hardware FPU opcodes. |

Build settings: `make TARGET=ARIESV3 ARIES_M10_GPS_BENCH=1 ARIES_PROBE_DEBUG=1 ARIES_DEV_LOGGING=0`. The `.bin` was also copied to [the verifier path](../../obj/main/betaflight_ARIESV3.bin). The agent did not flash hardware. The user-flashed results are analyzed below.

## User-flashed physical verification: `gnss test.log`

The user reported that the Configurator test succeeded. The [2026-12-12 COM9 proxy and Configurator capture](../../tempfiles/gnss%20test.log) independently establishes that the M10 receive path, Betaflight GPS state, UART0 probe, and `MSP_RAW_GPS` response path were active on the same run. The proxy started at 22:09:51; Configurator connected in Manual mode at 22:10:23 and disconnected at 22:19:19. Its own log identified `Board: ARIESV3` and firmware `2026.12.0-alpha`. This is physical bench verification of the temporary display profile, not a flight or competition GNSS sign-off.

| Expected on live hardware | Actual capture and interpretation |
| :--- | :--- |
| GPS bytes and decoded NAV solutions increase near the observed 5 Hz | `[M10]` progressed from `rx=2338 nav=17` at firmware 4.012 s to `rx=388330 nav=2881` at 576.841 s (the last `nav` value is split across proxy text chunks). Consecutive early reports advanced by 10 solutions over two seconds. |
| Usable 3D fix, satellites and changing position reach Betaflight | Readable probe records show `fix=1`, generally 6–10 satellites in early samples, and live coordinates near `10.0574, 76.6209`. Three visible `fix=0` snippets show transient loss is still represented honestly; the receiver's own fix LED mechanism is not established by this log. |
| Configurator sees actual board and GPS MSP replies | One Manual WebSocket client connected; the proxy decoded `MSP_RAW_GPS` request `cmd=106` and 23-byte replies `1768` times. A late reply includes fix byte `01`, 8 satellites and coordinate bytes (`24 4D 3E 17 6A 01 08 ...`); other logged replies carry fix byte `00` during brief invalid epochs. The user's report confirms the Configurator display worked; the text log by itself proves the wire replies, not the pixels of the GPS tab. |
| No serial protocol or runtime fault while probe and MSP coexist | 272 decoded `[HBHEX]` reports with `ok=1`, `u1Err=0`, `u2Err=0`; no `[BAD CRC]`, `[STALL]`, `[T2FRZ]` or trap alert string in the supplied proxy text. The client remained connected about 8 min 56 s before a normal WebSocket close. |
| Other telemetry remains visible without claiming unrelated subsystem success | The heartbeat reports `i2c0Err=2` and later `i2c2Err=3`; Configurator also reported I2C errors. `maxLoopUs` eventually saturated at `65535`, so this capture cannot establish a worst-case loop time. These observations do not invalidate the GPS display result and are not explained by the GNSS trace. |

The proxy prints each UART read chunk separately, so some `[M10]` lines appear split or embedded beside decoded MSP bytes. That presentation alone is not a CRC error. Counts above are counts of identifiable records in this text log; request/reply counts are not asserted to pair exactly at the capture boundaries. GNSS RX command delivery, I2C compass, absolute position accuracy, long-term open-sky performance, and competition module choice remain unverified.

## Ten-point silicon invariant audit

| Point | Result |
| :--- | :--- |
| 1. Permitted branch | PASS: `optimization/m10-gps-betaflight-test`. |
| 2. ELF exists | PASS. |
| 3. SRAM footprint | PASS: `218094/247808` bytes; `29714` bytes safe headroom. |
| 4. Entry point | PASS: `0x00202000`. |
| 5. Instruction set | PASS: 0 RVC, 0 hardware M extension, 0 hardware FPU. |
| 6. Double-precision helpers | PASS: none. |
| 7. Trap vector | PASS: `0x00202140`, 64-byte aligned. |
| 8. PG registry | PASS: 1148 bytes. |
| 9. SRAM upper bound | PASS: `_end=0x002373f0 <= 0x0023E800`. |
| 10. ELF/bin pairing | PASS: 188632-byte binary matches ELF. |

## Retrospective and 0–10 decision scoring

| Decision | Score | Reason |
| :--- | :---: | :--- |
| Use the physically observed divisor-27/UBX stream | 9/10 | Checks the actual module output; absolute UART clock and long-term rate remain unmeasured. |
| Skip GNSS command exchange in this bench profile | 9/10 | The GNSS RX wire is unverified; the earlier host test proved startup could otherwise sweep away from working baud. |
| Replay exact indoor and outdoor packets | 9/10 | Exercises genuine fix transitions and position fields; the later physical run also confirmed the live receive and MSP path. |
| Include a guarded human-readable coordinate probe | 9/10 | Separates UART2 reception, parser output and Configurator rendering while respecting the MSP TX-ring hazard. |
| Encode MSP fix as boolean | 10/10 | The wire test found the previous response could send state-bit value `2`; the field represents 0/1 fix status. |
| Keep the profile opt-in and omit Rescue/NMEA | 9/10 | Limits this experiment to GPS display and preserves ordinary target behavior. |

**What went wrong previously:** `autoConfig=OFF` was assumed to stop GNSS commands; the red host test showed MON-VER polls and three baud changes over five seconds. A separate MSP wire test found a nonboolean fix byte. **What could improve next:** retain the raw UART capture with future proxy sessions if exact request/reply pairing or intermittent probe/MSP ordering needs analysis; resolve the separate I2C error and saturated loop-time counters in their own tests. **What worked:** physical NAV-PVT replay, task-level integration tests, readable UART0 probe, ELF audit, and the user-flashed nine-minute bench capture jointly establish GPS reception and Configurator MSP output for this test profile.
