# Phase 10 M10 compass follow-up: IST8310 build selection

**Date:** 2026-12-13. **Branch:** `optimization/m10-gps-betaflight-test` at `4fd6e2cd8` plus working-tree edits. **Target:** ARIES v3, THEJAS32 at 100 MHz. **Status:** source selection, host tests, ELF, binary, and physical IST8310 detection verified; calibration and heading accuracy remain open. This is a temporary SKU12040 bench profile, not a competition GNSS or flight-heading sign-off.

Traceability: [test-first plan](m10_ist8310_compass_test_plan.md), [prior GPS physical run](phase_10_m10_gps_betaflight_bench.md), [Phase 6 I2C plan](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md), [hardware gaps](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md), [Holybro SKU12040 listing](https://holybro.com/products/m10-gps).

## High-level overview and silicon context

Holybro identifies standard 10-pin SKU12040 as the IST8310 compass variant. The prior M10 firmware already received UART2 GNSS and answered Configurator over UART0, but its compass build selected LIS3MDL. The existing IST8310 driver source was present and excluded by ARIES.mk. This follow-up changes **the build selection**, not the driver implementation: `ARIES_M10_GPS_BENCH=1` now defines `USE_MAG_IST8310`, compiles `compass_ist8310.c`, and excludes `compass_lis3mdl.c`. Ordinary ARIES builds still define and compile LIS3MDL. Both driver source files remain in the repository.

M10 pin 4 SCL and pin 5 SDA are the untested companion I2C path. ARIES target maps external I2C0 SCL to PB6/J10_12 and SDA to PB7/J10_10 at 400 kHz. The IST8310 driver expects `WHO_AM_I=0x10` and uses default I2C address `0x0E` when the configured address is zero. Those chip values are driver contracts, not yet measured from this user's module. No orientation, calibration, heading accuracy, or flight use is assumed.

## Unit test design rationales

| Test | Arrange / act / assert | Real-world consequence |
| :--- | :--- | :--- |
| [M10 target contract](../../src/test/unit/aries_m10_gps_bench_unittest.cc) | Compile opt-in profile; assert IST8310 and one-driver gate, reject LIS3MDL macro, assert I2C0 PB6/PB7. Written before source change; initially 4/5 pass with the new case red. | Prevents a GPS-successful image from silently missing the actual compass or using the wrong bus. |
| [Normal target contract](../../src/test/unit/aries_target_config_unittest.cc) | Compile without M10 flag; existing test requires LIS3MDL. | Keeps the reusable LIS3MDL option active outside the temporary M10 profile. |
| [Existing IST8310 driver suite](../../src/test/unit/compass_ist8310_unittest.cc) | Mock detection success/failure, address override, DRDY, data decode, timeout and retry; 10/10 pass. | Catches obvious driver protocol faults before connecting external I2C. It cannot prove the attached chip's orientation or bus integrity. |
| [M10 ELF link audit](../../src/test/unit/aries_elf_invariants_unittest.py) | Set `ARIES_EXPECT_M10_MAG=1`; require `ist8310Detect` and reject `lis3mdlDetect` in the linked map. Written before source change; red against prior GPS-only ELF, green in this build. | A host-only macro success cannot mask an omitted detector or accidentally compiled LIS3MDL driver. |

The user approved these tests after their red baseline and explicitly required that the other driver not compile into the M10 build.

## Code implementation rationales

| Decision | Source and rationale |
| :--- | :--- |
| Select IST8310 only for M10 | [target.h](../../src/platform/ARIES/target/ARIESV3/target.h) defines `USE_MAG_IST8310` under the approved `ARIES_M10_GPS_BENCH=1` flag, otherwise `USE_MAG_LIS3MDL`. `USE_MAG_SINGLE_DRIVER` is retained to avoid automatic inclusion of all compass drivers. |
| Select source objects at the correct build stage | [ARIES.mk](../../src/platform/ARIES/mk/ARIES.mk) conditionally excludes IST8310 from normal builds. [target.mk](../../src/platform/ARIES/target/ARIESV3/target.mk) excludes LIS3MDL in the M10 build. A first attempted `filter-out` in target.mk failed at link because ARIES.mk later appended IST8310 to `MCU_EXCLUDES`; moving that condition to ARIES.mk fixed the build. The resulting ELF map shows `LOAD .../compass_ist8310.o` and `ist8310Detect`, with no LIS3MDL object/detector. |
| Preserve existing hardware path | `MAG_I2C_INSTANCE=I2CDEV_0`, PB6/PB7 and 400 kHz remain unchanged. The VEGA SDK I2C controller code, STM32 LL I2C driver and ESP32 I2C driver were consulted for the bus boundary before source edits. No register or pin mapping was invented. |
| Preserve silicon limits | The target retains SRAM execution at `0x00202000`, software floating point, `CONFIG_IN_RAM`, 1 kHz loop clamp, H19 interrupt atomic scheme, Timer 1 motor scheduler, polled SPI0 and UART0 MSP. The added driver is checked through the actual ELF, 10-point binary audit and zero-RVC disassembly gate. |

## Expected versus actual output

| Check | Expected | Actual |
| :--- | :--- | :--- |
| `make -C src/test test_aries_m10_gps_bench_unittest` | Five profile cases pass | `5/5` pass. |
| `make -C src/test test_compass_ist8310_unittest` | Existing driver checks pass | `10/10` pass. |
| Broad host ARIES/scheduler target run | No regression from profile switch | `47/48` targets pass. The sole failure is the already known `Flash_GUIDE.md` historical proxy-link assertion in `aries_target_config_unittest`; its LIS3MDL target contract passed. |
| M10 ELF invariant suite | IST8310 in map, LIS3MDL absent, silicon gates pass | `11/11` pass with `ARIES_EXPECT_M10_PROBE=1 ARIES_EXPECT_M10_MAG=1`. |
| `./src/test/unit/aries/build_verify.sh` | 10 audit checks pass | `10/10` pass; 218202/247808-byte SRAM footprint, 29606-byte headroom. |
| Linked output | Flashable M10 GPS/compass probe | [IST8310 bench `.bin`](../../tempfiles/phase_10/betaflight_ARIESV3_m10_ist8310_bench_probe.bin): 188724 bytes, SHA256 `fa97d68ee76319356ca6159929574827bdc8caad5124e9d8a65496e6c0ebadf8`; [paired ELF](../../obj/main/betaflight_ARIESV3.elf): 355288 file bytes. |

Build command: `make TARGET=ARIESV3 ARIES_M10_GPS_BENCH=1 ARIES_PROBE_DEBUG=1 ARIES_DEV_LOGGING=0 -j4`. The binary was copied to [the build verifier path](../../obj/main/betaflight_ARIESV3.bin) and the Phase 10 artifact directory. The agent did not flash hardware.

## Ten-point silicon invariant audit

| Audit | Actual result |
| :--- | :--- |
| 1. Permitted branch | PASS: `optimization/m10-gps-betaflight-test`. |
| 2. ELF existence | PASS. |
| 3. Safe SRAM footprint | PASS: 218202/247808 bytes, 29606 bytes headroom. |
| 4. Entry | PASS: `0x00202000`. |
| 5. Instructions | PASS: 0 RVC, 0 hardware M extension, 0 hardware FPU. |
| 6. Double-precision helpers | PASS: none. |
| 7. Trap vector | PASS: `0x00202140`, 64-byte aligned. |
| 8. PG registry | PASS: 1148 bytes. |
| 9. SRAM end | PASS: `_end=0x00237460 <= 0x0023E800`. |
| 10. ELF/bin pairing | PASS: 188724-byte binary matches ELF. |

## Retrospective and 0–10 scoring

| Decision | Score | Reason |
| :--- | :---: | :--- |
| Use Holybro SKU12040 IST8310 identification | 9/10 | Product variant gives a specific driver target; actual I2C ACK/ID remains for physical verification. |
| Keep both drivers in source but compile only one per profile | 10/10 | Preserves reusable LIS3MDL code and SRAM while meeting the user's explicit build request. |
| Test the ELF map, not only macros | 10/10 | Caught a real makefile ordering problem that caused an undefined IST8310 detector despite green macro tests. |
| Defer orientation/calibration judgment until a physical reading | 10/10 | A detected compass can still report wrong heading if axes or magnetic environment differ. |

**What went wrong:** Filtering `MCU_EXCLUDES` in target.mk did not survive later ARIES.mk additions; the first cross-link failed with undefined `ist8310Detect`. **What could improve:** calibration, orientation, and heading checks are needed before treating the compass as a flight heading source. The newly observed GNSS receive interruptions need a separate host-first root-cause test. **What worked:** the red-first target and ELF tests separated build configuration from actual linked objects; the user-flashed image now reports MAG present and changing magnetic samples.

## User-flashed physical capture: 13 December 2026, 11:10–11:15 IST

Source: [COM9 proxy capture](../../tempfiles/com9_20261213_111009_proxy.log). The log's raw `HEX` chunks were parsed as MSPv1 frames with matching XOR checksums before interpreting sensor flags or magnetic samples. This is the physical verification of the same 188724-byte IST8310 bench image; no new image was built or flashed by the agent.

| Time (IST) | Observed wire/probe evidence | Verdict |
| :--- | :--- | :--- |
| 11:10:10–11:10:48 | `[M10]` receive and NAV-PVT counters rise; fix becomes 1 with 4–5 satellites. Configurator connects at 11:10:48.545 and receives `MSP_STATUS` mask `0x000C`. | M10 UART2 and Configurator MSP initially work. Mask bits 2 and 3 are MAG and GPS respectively in this MSP packing. |
| 11:11:32–11:15:17 | 771 checksum-valid `MSP_RAW_IMU` replies carry 228 distinct magnetic XYZ triples; X spans -525..468, Y -204..402, Z -447..249. `MSP_STATUS_EX` retains MAG bit `0x0004` even when GPS later drops. | Physical IST8310 detection and data path pass. Raw changes do not establish calibration, orientation, or heading accuracy. |
| 11:12:02–11:12:07 | Configurator saves sensor settings and reboots; `[M10 rx]` restarts at 1006, then rises again. `MSP_STATUS` still reports `0x000C`. | First reboot preserved both sensor paths. Sensor configuration reply later shows MAG hardware selection `0` (AUTO), which is compatible with detected MAG. |
| 11:13:43–11:14:05 | `[M10 rx]` stalls at 65605 and `nav` at 485. GPS presence disappears from `MSP_STATUS_EX` by 11:13:45 (`0x0004`). A few bytes arrive without valid NAV-PVT, then normal receive and fix resume by 11:14:05; GPS bit returns at 11:14:04. | GNSS reception is intermittent. Recovery occurs without an intervening configuration save, so the 11:12 save alone does not explain it. |
| 11:14:35–11:15:43 | `[M10 rx]` stalls again at 85717/`nav=619`; GPS bit drops by 11:14:37. Configurator still receives stale `MSP_RAW_GPS` fix/coordinates during part of the stall. A second save/reboot at 11:15:38–40 leaves two final heartbeats with `[M10 rx=0 nav=0]`, only 4 seconds of post-boot observation. | GPS dropout predates the final save. The last 4 seconds are insufficient to establish whether reception would recover after that reboot. A reported MSP GPS fix alone is insufficient evidence of fresh UART reception. |
| Throughout | UART1/UART2 error counters remain zero; I2C0 error count reaches 13 and I2C2 reaches 9 before final reboot, then reset to 1/1. There is no logged trap or proxy disconnection until Configurator closes after the final save. | I2C errors exist, but their device/source is not isolated by this capture; MAG presence and changing XYZ refute a complete compass bus failure. Zero UART framing errors does not identify why incoming GNSS bytes stopped. |

**D1–D4 hardware-debug verdict:** Physical IST8310 detection and sample delivery are **confirmed**. Persistent GPS UART receive starvation after 11:14:35 is **confirmed**, with one earlier interruption and spontaneous recovery. Its electrical or firmware cause is **inconclusive**; a hypothesis that either Configurator save directly causes the interruption or that I2C errors prove a dead magnetometer is **refuted** by the timestamps and raw samples. Next discriminating observation: hold the same wiring and power setup, restart the board without Configurator, capture `[M10 rx/nav]` for several minutes, then connect Configurator and compare the exact time of any plateau. The GNSS TX line, module power, and UART2 receive path should be checked if the plateau persists; do not infer which failed from this log.

**Decision scoring (0–10):** Use checksummed MSP status plus raw XYZ to accept physical compass detection: **9/10** (direct, repeatable protocol evidence, but no heading validation). Keep GPS interruption as a separate unresolved fault: **10/10** (the MAG samples continue through the GPS loss, and GPS recovers once without a save). Treat rising I2C error totals as a device-specific compass diagnosis: **2/10** (the counters aggregate multiple devices and buses).
