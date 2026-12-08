# Optimization Phase 10: Asynchronous SPI3 Flight Logger, MAVLink Log Transfer & System Verification

> **Status:** PARTIAL SILICON PASS (`47/47` C++ + `51/51` Python + `8/8` `SHA256SUMS` + `build_verify.sh` `10/10` + `aries_elf_invariants` `10/10`; `COM9` `BENCH` Configurator & `MAVLINK_ONLY` Wire + `LOG_ENTRY {num_logs:0}` Verified in `p10 betaflight.log`/`p10 mavlink.log`; Armed `SPI3` Persistence Blocked on `NOGYRO BOOTGRACE` Until Physical Gyro Connects)  
> **Git Commit / Branch:** `be59efa2c` base (`phase 9`) + Phase 10 changes on `optimization/nidar-v2-2-footprint-and-nav`  
> **Primary Scope:** Bus isolation fix ([`bus_spi_aries.c`](../../src/platform/ARIES/bus_spi_aries.c)), isolated polled SPI3 MMIO driver ([`spi3_flash_aries.h`](../../src/platform/ARIES/include/platform/spi3_flash_aries.h), [`spi3_flash_aries.c`](../../src/platform/ARIES/spi3_flash_aries.c)), async AT25SF161 partition logger & power-loss recovery engine ([`aries_logger.h`](../../src/main/flight/aries_logger.h), [`aries_logger.c`](../../src/main/flight/aries_logger.c), [`aries_logger_task.c`](../../src/main/flight/aries_logger_task.c)), MAVLink v2 `LOG_*` transfer microservice ([`mavlink_log.h`](../../src/main/telemetry/mavlink_log.h), [`mavlink_log.c`](../../src/main/telemetry/mavlink_log.c), [`mavlink.c`](../../src/main/telemetry/mavlink.c)), scheduler/arming lifecycle ([`scheduler.h`](../../src/main/scheduler/scheduler.h), [`tasks.c`](../../src/main/fc/tasks.c), [`init.c`](../../src/main/fc/init.c), [`core.c`](../../src/main/fc/core.c)), host extraction client ([`phase8_mavlink_test.py`](../../scripts/phase8_mavlink_test.py)), and host test suites ([`aries_phase10_logger_unittest.cc`](../../src/test/unit/aries_phase10_logger_unittest.cc), [`aries_phase10_integration_unittest.cc`](../../src/test/unit/aries_phase10_integration_unittest.cc), [`aries_phase8_bench_unittest.py`](../../src/test/unit/aries_phase8_bench_unittest.py)).  
> **IMPORTANT — BENCH ROUTING & FEATURE GATES:** [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h#L95-L99) retains `#undef USE_GPS`, `#undef USE_GPS_RESCUE`, `#undef USE_ALTITUDE_HOLD`, and `#undef USE_POSITION_HOLD` pending `[PENDING CONFIRMATION 1..3]` ([`CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md)), while `ARIES_FLIGHT_MODE=MAVLINK_ONLY` retains Phase 8's temporary `UART0` (`115200` baud) MAVLink v2 transport routing for USB bench testing. Full combined Phase 9+10 sizing (`218,502 B` SRAM) was verified via a clean auto-reverted dry-run RV32I link.  
> **Implementation Blueprint & Test Plans:** [`opt_phase_10_unit_test_plan.md`](opt_phase_10_unit_test_plan.md), [`opt_phase_10_implementation_guide.md`](opt_phase_10_implementation_guide.md), [`06_10_PHASE_IMPLEMENTATION_PLAN.md`](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md), [`02_HARDWARE_BUSES_PINS_AND_SILICON_CONSTRAINTS.md`](../../knowledgebase/optimization/02_HARDWARE_BUSES_PINS_AND_SILICON_CONSTRAINTS.md)

---

## 1. High-Level Executive Overview & Silicon Context

Optimization Phase 10 implements onboard blackbox-equivalent flight telemetry persistence (`NIDAR §8.39`) on the C-DAC ARIES v3.0 (`THEJAS32` / `VEGA ET1031` RV32I @ `100 MHz`, soft-float, `242 KB` / `247,808 B` SRAM ceiling from `0x00202000`) within four strict physical constraints:

1. **No Bloat or Legacy Storage Stack:** [`aries_target_config_unittest.cc`](../../src/test/unit/aries_target_config_unittest.cc#L178) forbids `USE_SDCARD`, `USE_FLASHFS`, `USE_BLACKBOX`, and `CONFIG_IN_FLASH`. Rather than reviving Betaflight's ~45 KB `flashfs`/`blackbox` tree, Phase 10 implements a dedicated pure-integer logger (`USE_ARIES_SPI3_LOGGER`) consuming **`12,880 B`** additional SRAM in `MAVLINK_ONLY` (`142,906 B` total vs `130,026 B` in Phase 8/9) and **`12,988 B`** delta on top of the full Phase 9 navigation stack (`218,502 B` vs `205,514 B`).
2. **Physical `SPI3` (`0x10200200`) Isolation from `SPI0` (`ICM-42688P`):**
   - [`bus_spi_aries.c`](../../src/platform/ARIES/bus_spi_aries.c) previously aliased any non-SPI0/1/2 controller pointer onto `SPIDEV_1` (`SPI0` IMU). Fixing `thejas32_spi_device_from_hw()` to return `SPIINVALID`, guarding `spiDevice[dev].errorCount++`, and implementing [`spi3_flash_aries.c`](../../src/platform/ARIES/spi3_flash_aries.c) as a standalone Mode 3 / `DIV_8` (`12.5 MHz`) / `CSAAT` polled engine prevents SPI3 NOR faults or timeouts from corrupting IMU bus registers or `SPIDEV_1.errorCount`.
3. **Bootloader/Firmware Floor Protection & Power-Loss-Safe Framing:**
   - All writes and `4 KiB` sector erases are strictly bounded to `[0x080000, 0x200000)` (`1.5 MiB` upper portion of the onboard `2 MiB` `AT25SF161`, JEDEC `1f:86:01`). Whole-chip erase (`0x60`/`0xC7`) is never emitted, and sector erase is blocked whenever armed or actively recording.
   - Each payload slice (`<= 240 B`) is framed with a `16 B` `ARLG` (`crc16_ccitt_update` + `fnv_update`) header, and each closed flight appends a committed `20 B` `COMMIT` trailer so torn mid-write power cuts never promote corrupt sessions or clobber earlier flights. When full, recording halts cleanly instead of overwriting earlier flights.
4. **Non-Blocking Scheduling & MAVLink Post-Flight Extraction:**
   - `TASK_ARIES_LOGGER` runs at `100 Hz` (`TASK_PRIORITY_LOW`), capturing packed `34 B` integer `ariesLogRecord_t` records at `50 Hz` nominally (`20 ms`) and pacing down to `20 Hz` (`50 ms`) when the NOR writer is busy, with zero `float`/`double`/64-bit div operations and strictly bounded `<= 260 B` SPI transactions per service tick.
   - [`mavlink_log.c`](../../src/main/telemetry/mavlink_log.c) exposes standard MAVLink `LOG_REQUEST_LIST` (`#117`), `LOG_ENTRY` (`#118`), `LOG_REQUEST_DATA` (`#119`), `LOG_DATA` (`#120`), `LOG_ERASE` (`#121`), and `LOG_REQUEST_END` (`#122`) with TX queue headroom protection (`reserveUrgent = true`), rival-peer isolation, exact-90-multiple EOF signaling, and armed erase refusal, paired with `--log-list` / `--log-download` / `--log-erase` in [`phase8_mavlink_test.py`](../../scripts/phase8_mavlink_test.py).

---

## 2. Unit Test Design Rationales (Living Documentation)

### A. Focused Logger Unit Suite ([`aries_phase10_logger_unittest.cc`](../../src/test/unit/aries_phase10_logger_unittest.cc) — `22/22` PASS via [`aries_phase10_logger_test_adapter.c`](../../src/test/unit/aries_phase10_logger_test_adapter.c))

All 22 user-authored unit tests in `Phase10LoggerTest` moved from the initial `0/22` RED baseline to `22/22` PASS against real production [`aries_logger.c`](../../src/main/flight/aries_logger.c), removing the temporary `Makefile` exclusion guard:

| Test Group | Key Tests Verified (`22` Total) | Condition & AAA Contract | Real-World Flight / Silicon Failure Consequence |
| :--- | :--- | :--- | :--- |
| **Probe & JEDEC ID** | `ProbeSelectsSpi3AndUsesTheAt25sf161Id`, `InvalidOrIncompleteJedecIdLeavesStorageUnavailable` | Issue `PROBE` across `FakeNor` at `0x10200200`; inject bad manufacturer/capacity (`FF`/`00`) and verify `UNAVAILABLE`. | Misrouted SPI controller or absent U5 NOR would write blindly to floating MISO or corrupt IMU SPI0. |
| **Partition & Input Guards** | `InvalidPartitionsFailBeforeAnySpiTraffic`, `InvalidRangesAndNullBuffersCannotMutateFlash`, `EmptyRequestsIssueNoFlashCommands` | Attempt `< 0x080000`, `> 0x200000`, inverted/unaligned partitions, null buffers, OOB offsets, 0-length ops; assert zero SPI traffic. | Unbounded offsets or `< 0x080000` erases would overwrite the external flash image / bootloader recovery area. |
| **Page Split, Erase, WEL & Readback** | `ProgramsSplitAtEveryPageBoundaryWithoutChangingNeighbors`, `LastPartitionByteReadsAndWritesWithAdjacentBytesIntact`, `SectorEraseRejectsUnalignedOrCrossPartitionRequests`, `WriteEnableDeniedPreventsBothMutatingCommands`, `ProgramReadbackMismatchIsReported` | Cross `256 B` page boundaries, verify last partition byte while guarding adjacent sentinels, refuse unaligned erase, verify `RDSR.WEL` before mutating, inject readback mismatch. | Unsplit page writes wrap at `256 B` page boundaries in `AT25SF161`, silently destroying byte `0` of the page. |
| **Faults, WIP Yield & Clock Wrap** | `SpiFaultDuringProgramAllowsLaterRequest`, `BusyProgramYieldsAcrossClockWrapBeforeCompleting`, `StuckNorTimesOutAcrossWrapAndRecoversWhenReady`, `EraseStaysPendingUntilTheNorReportsReady` | Hold `WIP=1` across `UINT32_MAX -> 0` wrap, simulate stuck busy NOR beyond `timeoutUs`, fail mid-SPI and retry later. | Blocking `while(WIP)` hangs the `100 MHz` FC for `60–300 ms` per sector erase or crashes across `71.58 min` `micros()` wrap. |
| **Session Lifecycle & Power-Loss Cuts** | `DisabledRecorderDoesNotProgramOrErase`, `BlankVolumeAndEmptyStopExposeNoPayload`, `EnqueueOwnsBytesAndClosePublishesOneLog`, `CloseRemainsPendingUntilBusyFlashCanCommitTheLog`, `PartialReadsHonorCommittedLengthAndPreserveOutputCanary`, `CompletedLogsSurviveRebootWithStableIds`, `RecordsSpanningPagesExportInOrderAfterReboot`, `TornFirstProgramOfNewSessionPreservesEarlierCommittedLog` | Disable recording, close empty log, overwrite caller buffer immediately after `append()`, stop under busy flash, test partial offset/canary reads, reboot scan across multiple page-spanning sessions, cut mid-first-frame of Session 2. | Uncommitted torn frames after battery unplug or brownout would wipe all prior blackbox logs on reboot. |

### B. Full Integration, Driver, Scheduler, Schema & Wire Suite ([`aries_phase10_integration_unittest.cc`](../../src/test/unit/aries_phase10_integration_unittest.cc) — `10/10` PASS)

| Test Case | Condition Under Test (AAA) | Expected Outcome | Real-World Flight / Silicon Failure Consequence |
| :--- | :--- | :--- | :--- |
| **`Spi3Driver_InitConfiguresMode3Div8AndLeavesSpi0Untouched`** | Set non-zero `SPI0` control/baud/status and `SPIDEV_1.errorCount = 7`; call `ariesSpi3FlashInit()`. | `thejas32_host_spi[3]` set to `DIV_8` (`12.5 MHz`) Mode 3; `SPI0` registers and `errorCount` untouched. | Shared init side effects would reset IMU SPI0 clock/phase, scrambling gyro samples mid-boot. |
| **`Spi3Driver_TransfersCleanlyClearsCsaatAndIsolatesSpi0Errors`** | Execute 4 B MMIO transfer on `0x10200200`; inject invalid controller `SPI0` base, null TX, and `bus_spi_aries.c` polled timeout on `THEJAS32_SPI3_BASE`. | Valid read populates `rx` and clears `CSAAT`; errors fail cleanly with `spiDevice[SPIDEV_1].errorCount == 0`. | `bus_spi_aries.c` previously incremented `SPIDEV_1` on unknown base addresses, falsely tripping IMU hardware fault heuristics. |
| **`Spi3Driver_BusyRxTimeoutAndOverrunIsolateRecoveryAndCountErrors`** | Inject `BUSY`, missing `RX_COMPLETE`, and `OVERRUN` on `thejas32_host_spi[3]`, then restore healthy flags. | Each fault aborts within timeout, resets SPI3 (`CSAAT = 0`), increments `ariesSpi3FlashErrorCount()` (`1, 2, 3`), then recovers cleanly. | Hung or noisy flash traces would lock SPI3 forever or hold CS asserted across subsequent commands. |
| **`Scheduler_RunsGyroAndRxWithoutStarvationUnderBusyFlash`** | Run real `scheduler()` (`TASK_GYRO`/`FILTER`/`PID` @ `1 kHz`, `TASK_RX` @ `50 Hz`, `TASK_ARIES_LOGGER` @ `100 Hz`, `TASK_TELEMETRY` @ `250 Hz`) for `500 ms` with `nor.busyPollsLeft = 500`. | `gyro >= 480`, `pid >= 480`, `rx >= 24`, `logger >= 40`, then disarmed commit publishes Log 1 cleanly. | Synchronous or unbounded flash polling inside `scheduler()` would drop realtime IMU/PID loops in flight. |
| **`SchemaCapture_ValidFlagsSignedExtremesAnd32BitTimeWrap`** | Probe missing vs configured sensors, then log negative attitude/current/altitude across `0xFFFFFF80 -> 0x00004DA0` (`50 Hz`) and busy `20 Hz` pacing (`0x00011110`); reboot & read raw bytes. | `validFlags` accurately separates real `0` from absent telemetry (`0x00F9`), and all `34 B` integer fields match bit-for-bit across `UINT32_MAX` rollover. | Unmarked zeros or sign/endian mismatches would corrupt post-flight attitude, altitude, and battery diagnostics. |
| **`PowerLoss_MidDataAndMidCommitPreserveCommittedFlights`** | Commit Flight 1 (`102 B`), cut SPI power mid-`DATA` of Flight 2, reboot, verify Flight 1 intact, record Flight 3 and cut mid-`COMMIT`, reboot, record Flight 4. | Uncommitted Flight 2 & Flight 3 torn frames are skipped onto blank pages while Flight 1 & post-cut Flight 4 stay intact (`2` logs). | A crash or battery ejection during the final `COMMIT` frame would lose the earlier healthy flight record. |
| **`PartitionExhaustion_StopsCleanlyAndArmedBlocksErase`** | Use `12 KiB` partition `[0x080000, 0x083000)` with sentinel bytes outside bounds; fill flash past capacity, test erase while armed then disarmed. | Recording halts at `storageFull`, `droppedRecords > 0`, Log 1 stays readable, armed erase returns `BUSY`, disarmed erase clears only `[0x080000, 0x083000)`. | Wraparound overwrite or out-of-partition erase would erase earlier evidence or corrupt lower flash sectors. |
| **`MavlinkWire_ListDownloadExact90EofSlicesUnknownAndCancel`** | Over real `mavlink.c` + `mavlink_log.c`, query empty flash, subrange `[2..3]`, `180 B` exact `2 * 90` log, exact/past EOF, unknown ID `99`, and `LOG_REQUEST_END`. | Empty volume reports `num_logs=0`; `180 B` log emits two `90 B` chunks + trailing `count=0` EOF; cancel halts further `LOG_DATA`. | Offsets multiple of `90 B` without trailing `count=0` hang GCS downloaders waiting for termination. |
| **`MavlinkWire_WrongTargetRivalPeerDuplicateAndArmedErase`** | Send wrong `target_system=2`, duplicate active `LOG_REQUEST_DATA`, rival peer `(254, 190)` cancel/list mid-transfer, then `LOG_ERASE` armed vs disarmed. | Wrong target & rival peer ignored without corrupting the 306 B download; armed `LOG_ERASE` returns `STATUSTEXT` denial; disarmed clears partition. | Multi-GCS RF chatter or accidental GCS erase click while motors spin could interrupt or erase an active flight log. |
| **`MavlinkWire_SevereTxBackpressurePreservesBytesAndAllowsCommandAck`** | Download `450 B` log across `160 B` TX FIFO draining `32 B/tick` while injecting `COMMAND_LONG(UINT16_MAX)` mid-stream. | Zero dropped/corrupted payload bytes across all `450 B + EOF` and `COMMAND_ACK(UNSUPPORTED)` still arrives cleanly. | Unthrottled bulk `LOG_DATA` bursts over `115200` baud would starve command ACKs or overflow TX rings. |

### C. Python Host Extractor Suite ([`aries_phase8_bench_unittest.py`](../../src/test/unit/aries_phase8_bench_unittest.py) — `4/4` new `LogTransferTest`, `23/23` total PASS)

- **`test_log_list_handles_empty_volume_and_sorted_entries`**: Confirms immediate `[]` on `num_logs=0`, wrong-peer filtering, and sorted `id` ordering.
- **`test_log_download_handles_reorder_duplicates_and_dropped_slice_retry`**: Reassembles `210 B` across out-of-order `[180..210)`, duplicate `[180..210)`, and quiet-gap retry of dropped `[90..180)`, ending cleanly with `LOG_REQUEST_END`.
- **`test_log_download_rejects_conflicting_duplicates_and_permanent_truncation`**: Rejects conflicting duplicate bytes and permanently truncated EOFs while sending `LOG_REQUEST_END`.
- **`test_log_download_accepts_zero_length_and_decodes_34_byte_records`**: Verifies `0`-byte download plus exact `<BBHIhhhhhBBiiiBB` (`34 B`) decode across negative fields and `0xFFFFFFFC` timestamps, catching malformed magic/length inputs (and previously caught a missing 5th `h` format field during initial TDD!).

---

## 3. Code Implementation Rationales

1. **SPI0 Error Isolation Fix ([`bus_spi_aries.c`](../../src/platform/ARIES/bus_spi_aries.c#L60-L95)):**
   - Mapped `THEJAS32_SPI3_BASE` and any non-registered controller index to `SPIINVALID` instead of `SPIDEV_1` inside `thejas32_spi_device_from_hw()`.
   - Propagated `bool *timedOut` out of `thejas32_spi_transfer_byte()` so `spiInternalReadWriteBufPolled()` detects hardware timeouts cleanly even when `dev == SPIINVALID`.
2. **Standalone Polled `SPI3` NOR Controller Driver ([`spi3_flash_aries.h`](../../src/platform/ARIES/include/platform/spi3_flash_aries.h), [`spi3_flash_aries.c`](../../src/platform/ARIES/spi3_flash_aries.c)):**
   - Targets explicit `THEJAS32_SPI3_BASE` (`0x10200200UL`), initializes `Baudrate = (1 << 4)` (`DIV_8 = 12.5 MHz`) and `Control = (3 << 4)` (`Mode 3`), holds `CSAAT` (`1UL << 8`) active across complete multi-byte transfers (`<= 260 B`), bounds wait loops to `4096` cycles with RVWMO `fence`, resets controller cleanly on `BUSY`/`OVERRUN`/RX timeout while tracking independent `ariesSpi3Errors`.
3. **Async State Machine & Framed Log Store ([`aries_logger.h`](../../src/main/flight/aries_logger.h), [`aries_logger.c`](../../src/main/flight/aries_logger.c)):**
   - **Partition Bounds:** Enforces `partitionStart >= 0x080000UL`, `partitionEnd <= 0x200000UL`, and `4 KiB` sector alignment on both initialization and every low-level erase request; chip erase is absent by construction.
   - **Write Pipeline:** Non-blocking FSM steps `WAIT_PRE_READY` -> `ISSUE_WREN` (`0x06`) -> `VERIFY_WEL` (`RDSR & 0x02`) -> `PAGE_PROGRAM` (`0x02` split on `256 B` boundaries) -> `WAIT_POST_READY` (`RDSR & 0x01`) -> `VERIFY_READBACK`, yielding with `ARIES_LOG_BUSY` whenever WIP is asserted.
   - **Recovery & Progress Timeout:** Reboot `PROBE` checks JEDEC `1f:86:01`, linearly validates `ARLG` (`crc16_ccitt_update` + `fnv_update`) chunks and `COMMIT` trailers (`max 32` logs), skips torn pages via `PROBE_STEP_SKIP_TORN_PAGE` without risking committed earlier sessions, and resets `opStartUs` on forward scan/read address advancement so multi-megabyte scans never falsely time out at `100 Hz`.
   - **Capture Task & Lifecycle ([`aries_logger_task.c`](../../src/main/flight/aries_logger_task.c), [`tasks.c`](../../src/main/fc/tasks.c), [`init.c`](../../src/main/fc/init.c), [`core.c`](../../src/main/fc/core.c)):** `TASK_ARIES_LOGGER` runs at `100 Hz` (`TASK_PRIORITY_LOW`), populating packed `34 B` integer `ariesLogRecord_t` frames at `50 Hz` (`20000 us`) nominal / `20 Hz` (`50000 us`) busy-flash cadence cleanly across unsigned 32-bit `timeUs` wrap. `tryArm()` arms logger & opens session; `disarm()` closes session cleanly (`COMMIT` async drain) before clearing armed erase lock.
4. **MAVLink Log Transfer Microservice & Build Wiring ([`mavlink_log.c`](../../src/main/telemetry/mavlink_log.c), [`mavlink.c`](../../src/main/telemetry/mavlink.c), [`common_post.h`](../../src/main/target/common_post.h), [`ARIES.mk`](../../src/platform/ARIES/mk/ARIES.mk), [`source.mk`](../../mk/source.mk), [`target.h`](../../src/platform/ARIES/target/ARIESV3/target.h), [`target.mk`](../../src/platform/ARIES/target/ARIESV3/target.mk)):**
   - Added `mavlinkTrySendMessage(msg, reserveUrgent)` in `mavlink.c` so bulk `LOG_ENTRY`/`LOG_DATA` traffic respects the `160 B` `MAVLINK_TX_URGENT_RESERVE`, holds each read `<= 90 B` flash chunk until accepted, emits trailing zero-length `LOG_DATA` on exact `90`-byte multiples, ignores rival peers mid-transfer, deduplicates active duplicate data requests, and denies `LOG_ERASE` while armed (`MAV_SEVERITY_WARNING` `STATUSTEXT`).
   - Added `USE_ARIES_SPI3_LOGGER` in `ARIESV3/target.h`, keeping `telemetry/mavlink_log.c` isolated to `MAVLINK_ONLY` in `ARIESV3/target.mk`.

---

## 4. Expected vs. Actual Outputs

### A. Host C++ & Python Suites

| Suite / Command | Expected Output | Observed Output & Timing |
| :--- | :--- | :--- |
| **`Phase10LoggerTest` (`aries_phase10_logger_unittest`)** | Initially `0/22`; post-binding `22/22` PASS | Baseline RED `0/22`; post-adapter & fix **`22/22` PASS (`92 ms`)**, temporary `Makefile` exclusion removed |
| **`Phase10IntegrationTest` (`aries_phase10_integration_unittest`)** | `10/10` PASS (SPI3 isolation, scheduler, schema, power cuts, MAVLink wire + backpressure) | **`10/10` PASS (`203 ms`)** against real `bus_spi_aries.c`, `spi3_flash_aries.c`, `scheduler.c`, `aries_logger.c`, `aries_logger_task.c`, `mavlink.c`, `mavlink_log.c` |
| **Complete Host C++ Regression Run (`51` suites w/ `CXX="g++ -D_Static_assert=static_assert"`)** | `51/51` `aries_*`, `scheduler_unittest`, `mavlink_mission_unittest`, `flight_plan_*`, `telemetry_mavlink_mission*` PASS | **`51/51` test executables PASSED, `929` GTest assertions/cases PASSED (`0` failures)** (`test_aries_phase10_logger_unittest`, `test_aries_phase10_integration_unittest`, `test_aries_spi_hw_unittest` `28/28`, `test_aries_target_config_unittest` `14/14`, `test_aries_phase8_mavlink_unittest`, `test_aries_phase9_rate_and_nav_unittest`, `test_scheduler_unittest`, `test_mavlink_mission_unittest` `7/7`, `test_flight_plan_*`, `test_telemetry_mavlink_mission*`) |
| **Python Host Extractor & Tooling Suites (`py_compile` + `unittest`)** | Clean bytecode compile & `34/34` PASS | **`py_compile` PASS + `34/34` PASS (`2.282 s`)**: `23/23` `aries_phase8_bench_unittest` (incl. `4/4` new `LogTransferTest`), `7/7` `aries_com_proxy_unittest`, `4/4` `aries_build_verify_script_unittest` |

### B. RISC-V Target (`ARIESV3`) Builds, Opcode Audits & Combined Dry-Run Footprint

| Build Variant | `text` / `data` / `bss` | Total SRAM vs `247,808 B` (`242 KB`) | Free SRAM (`_end`) | `.bin` Size & Audit Verdicts |
| :--- | :---: | :---: | :---: | :--- |
| **`MAVLINK_ONLY` (Release: `PROBE=0, LOG=0`)** *(staged [`betaflight_ARIESV3_mavlink_only.bin`](../../tempfiles/phase_10/betaflight_ARIESV3_mavlink_only.bin))* | `112,902` / `788` / `29,216` | **`142,906 B`** (`+12,880 B` vs Phase 8/9 `130,026 B`) | **`104,902 B`** (`0x00224e40 <= 0x0023E7FF`) | **`113,692 B` `.bin`** · SHA-256 `3c6b493bf05aa4e6b22d330dfb3d95f443eb3a28fbc02ad18b52f0b5ca34aac9` · `build_verify.sh` **10/10** · `aries_elf_invariants` **10/10** · `0` `c.`, `0` M-ext, `0` `__df*`, `0` 64-bit div |
| **`MAVLINK_ONLY` Thin Probe (`PROBE=1, LOG=0`)** *(staged [`betaflight_ARIESV3_mavlink_only_thin_probe.bin`](../../tempfiles/phase_10/betaflight_ARIESV3_mavlink_only_thin_probe.bin))* | `113,838` / `788` / `29,256` | **`143,882 B`** | **`103,926 B`** (`0x00225210 <= 0x0023E7FF`) | **`114,628 B` `.bin`** · SHA-256 `741910919c52fa9b9aa31f63d7575fe95bf7e41e95b26e4ef7f38db8af6c9f0e` · `build_verify.sh` **10/10 PASS** |
| **`LEAN_MSP` (`PROBE=0, LOG=0`)** | `120,054` / `656` / `27,652` | **`148,362 B`** (`+8,684 B` vs `139,678 B`) | **`99,446 B`** (`0x00226390 <= 0x0023E7FF`) | **`120,712 B` `.bin`** · `build_verify.sh` **10/10** · `aries_elf_invariants` **10/10** |
| **`BENCH` (`PROBE=0, LOG=0`)** *(staged [`betaflight_ARIESV3_bench.bin`](../../tempfiles/phase_10/betaflight_ARIESV3_bench.bin))* | `166,822` / `664` / `28,032` | **`195,518 B`** (`+8,728 B` vs `186,790 B`) | **`52,290 B`** (`0x00231bc0 <= 0x0023E7FF`) | **`167,488 B` `.bin`** · SHA-256 `8fdced50f3850deb4953fe12281668b62491525c8b7bbd27e60af2a5bd79a26d` · `build_verify.sh` **10/10** · `aries_elf_invariants` **10/10** |
| **Combined Dry-Run `MAVLINK_ONLY + Phase 9 + Phase 10`** *(auto-reverted cleanly from `target.h`/`target.mk`)* | `182,714` / `1,064` / `34,724` | **`218,502 B`** (`+12,988 B` vs Phase 9 `205,514 B`) | **`29,306 B`** (`0x00237590 <= 0x0023E7FF`) | **`183,780 B` `.bin`** · `build_verify.sh` **10/10** · `aries_elf_invariants` **10/10** · `0` `c.`, `0` M-ext, `0` `__df*`, `0` 64-bit div |

---

## 5. 10-Point Silicon Invariant Audit Results

| Audit Check | Metric / Verification (`MAVLINK_ONLY` Final Build) | Outcome |
| :---: | :--- | :---: |
| **1** | Active Git Branch (`optimization/nidar-v2-2-footprint-and-nav`, never `master`) | **PASS** |
| **2** | Target ELF Present (`obj/main/betaflight_ARIESV3.elf`) | **PASS** |
| **3** | Total Binary Footprint (`142,906 B <= 247,808 B`, `104,902 B` free headroom; `BENCH` `195,518 B`; Phase 9+10 dry-run `218,502 B`) | **PASS** |
| **4** | SRAM Execution Entry Point (`0x00202000`) | **PASS** |
| **5** | Compressed Opcode Audit (`objdump -d` 16-bit `c.` opcodes == `0`; RV32M `mul`/`div`/`rem` == `0`) | **PASS** |
| **6** | Soft-Float & 64-Bit Integer Safety (`nm` `__df*` == `0`, `__udivdi3`/`__divdi3` == `0`) | **PASS** |
| **7** | Trap Vector Address Alignment (`0x00202140` is 64-byte aligned) | **PASS** |
| **8** | Parameter Group Registry Bounds (`.pg_registry = 1,148 B`, `CONFIG_IN_RAM`, `EEPROM_SIZE 8192`) | **PASS** |
| **9** | SRAM Upper Bound Ceiling (`_end = 0x00224e40 <= 0x0023E7FF`, `8 KB` `.stack` preserved) | **PASS** |
| **10** | Output `.bin` Staged ([`obj/main/betaflight_ARIESV3.bin`](../../obj/main/betaflight_ARIESV3.bin) & explicit 4-pair manifest [`SHA256SUMS`](../../tempfiles/phase_10/SHA256SUMS): [`betaflight_ARIESV3_bench.bin`](../../tempfiles/phase_10/betaflight_ARIESV3_bench.bin) = `167,488 B`, [`betaflight_ARIESV3_mavlink_only.bin`](../../tempfiles/phase_10/betaflight_ARIESV3_mavlink_only.bin) = `113,692 B`) | **PASS** |

---

## 6. Retrospective & 0 to 10 Decision Scoring Rubric

| Decision / Action | Score (0-10) | Technical Justification |
| :--- | :---: | :--- |
| **Custom Async SPI3 Logger (`aries_logger.c`) vs `USE_FLASHFS`/`USE_BLACKBOX`** | **9.8 / 10** | Preserves `aries_target_config_unittest` invariants cleanly and keeps full Phase 10 overhead to `+12,880 B` SRAM (`218,502 B` even combined with full Phase 9 nav/holds). |
| **SPI0 / `SPIDEV_1` Error Attribution Isolation** | **9.7 / 10** | Fixing `thejas32_spi_device_from_hw()` -> `SPIINVALID` and isolating `spi3_flash_aries.c` error state ensures SPI3 faults never mask or trip IMU SPI0 health counters. |
| **Commit-Framed Log Storage + Partition Floor `[0x080000, 0x200000)`** | **9.6 / 10** | Dual `crc16` + `fnv` integrity checks plus explicit `COMMIT` frames prevent mid-power-loss corruption of completed flights without erasing `< 0x080000` boot space. |
| **Adaptive `50 Hz / 20 Hz` Integer Record Schema (`34 B`)** | **9.5 / 10** | Zero FPU helpers, explicit `validFlags` separating zeros from absent sensors, `50 Hz -> 20 Hz` backpressure step-down, and `>14 min` raw capacity in `1.5 MiB`. |
| **MAVLink `LOG_*` Microservice & `reserveUrgent` Flow Control** | **9.5 / 10** | Pipelines async SPI3 reads cleanly behind `MAVLINK_TX_URGENT_RESERVE`, emits explicit `count=0` EOF on `90 B` multiples, denies armed erase, and interoperates with `phase8_mavlink_test.py`. |

### Deep-Dive Critique
- **What Went Wrong Early (Caught Immediately by TDD):**
  1. `aries_logger.c` referenced `ARIES_FLASH_PARTITION_FLOOR` before it was exported in `aries_logger.h`.
  2. `scripts/phase8_mavlink_test.py`'s initial `Struct("<BBHIhhhhBBiiiBB")` missed the fifth `h` (`currCa`, `32` vs `34 B`), immediately caught by `LogTransferTest`.
  3. Initial integration tests exposed `mavlink_msg_log_request_data_pack` argument order (`id, ofs, count`), `-DUSE_GPS=1` CLI override cancellation by `target.h`, constant `24 B` UART stub starvation on `109 B` frames, and non-throttled `50 Hz` `rxCheck` monopolizing low-priority scheduler ticks.
- **What Could Have Been Done Better:**
  - `ariesLoggerPopulateFlightRecord` & `ariesLoggerTaskStep` initially sat inside monolithic `fc/tasks.c` (`#ifdef USE_ARIES_SPI3_LOGGER`); factoring them cleanly into [`aries_logger_task.c`](../../src/main/flight/aries_logger_task.c) enabled direct C-level unit testing alongside `scheduler.c` without stubbing unrelated subsystems.
- **Brilliant Engineering Insights:**
  - Resetting `opStartUs = nowUs` inside `ariesLoggerService()` *strictly when `scanAddr` / `readLogScanAddr` makes forward progress* prevents false timeouts when probing `1.5 MiB` of valid frames at `100 Hz` without relaxing real NOR busy-hang detection.
  - Testing both `MAVLINK_ONLY` (`142,906 B`) and combined `Phase 9 + Phase 10` (`218,502 B`) proved `29,306 B` SRAM headroom remains even with GNSS, Baro/Mag, Kalman estimator, AltHold, PosHold, Rescue, Flight Plan, MAVLink Mission, MAVLink Log Transfer, SPI3 Logger, and `8 KB` stack active together.

---

## 7. Historical Initial Bench Instructions (Superseded by Section 5 Below)

> **VM Constraint Reminder:** Firmware must be flashed manually from the host. The unambiguous explicit deliverables in `tempfiles/phase_10/` are [`betaflight_ARIESV3_bench.bin`](../../tempfiles/phase_10/betaflight_ARIESV3_bench.bin) (Configurator MSP/CLI), [`betaflight_ARIESV3_bench_thin_probe.bin`](../../tempfiles/phase_10/betaflight_ARIESV3_bench_thin_probe.bin), [`betaflight_ARIESV3_mavlink_only.bin`](../../tempfiles/phase_10/betaflight_ARIESV3_mavlink_only.bin) (clean MAVLink2 + SPI3 logger), and [`betaflight_ARIESV3_mavlink_only_thin_probe.bin`](../../tempfiles/phase_10/betaflight_ARIESV3_mavlink_only_thin_probe.bin).

1. **Bench Verification Commands (USB `UART0` @ `115200` on `MAVLINK_ONLY`):**
   - Start host proxy: `python3 scripts/com_proxy.py COMx`
   - Verify boot + empty/existing SPI3 logs (`LOG_REQUEST_LIST`):  
     `python3 scripts/phase8_mavlink_test.py --ws ws://127.0.0.1:5761 --log-only --log-list`
   - Arm briefly (`>= 2 s`, props off!), disarm cleanly, then run list + download + CSV decode + optional clean erase:  
     `python3 scripts/phase8_mavlink_test.py --ws ws://127.0.0.1:5761 --log-only --log-list --log-download 1 --log-out tempfiles/phase_10/log_1.csv`  
     `python3 scripts/phase8_mavlink_test.py --ws ws://127.0.0.1:5761 --log-only --log-erase --log-list`
2. **Expected Hardware Indicators:**
   - Heartbeat LED0 (`PA22`) steady toggle; MAVLink v2 `HEARTBEAT`, `ATTITUDE`, `SYS_STATUS`, `MISSION_CURRENT` streaming on `ws://127.0.0.1:5761`.
   - `LOG_REQUEST_LIST` returns committed session sizes (`34 B` integer multiples); `LOG_ERASE` while armed returns `STATUSTEXT` warning (`Log erase denied: armed`) and preserves recorded flights; disarmed `LOG_ERASE` clears `[0x080000, 0x200000)` cleanly.

## Phase 10 Configurator connection forensics

[Configurator implementation plan and acceptance tests](opt_phase_10_configurator_fix_plan.md)

**Confirmed failure mechanism.** COM9 was serving the temporary UART0 `MAVLINK_ONLY` profile at 115200. Betaflight Configurator opened a binary WebSocket and the proxy forwarded valid MSPv1 requests to UART0. The running profile serves MAVLink there and has the MSP handler compiled out. Configurator stopped at the first `MSP_API_VERSION` exchange. The capture's report of using the thin probe is consistent with the staged thin-probe ELF and the observed `[HBHEX]` lines. The host did not record a flashed-image hash in this capture. [Wire capture](../../tempfiles/phase10.log#L1478) · [Target UART routing](../../src/platform/ARIES/target/ARIESV3/target.h#L285) · [MSP API command](../../src/main/msp/msp_protocol.h#L94)

| Client | First MSP request | Further MSP requests | WebSocket closed | MSP replies |
| --- | --- | --- | --- | --- |
| 10415 | 16:22:47.370 | 16:22:48.371 and 16:22:49.373 | 16:22:51.492, code 1001 | 0 |
| 13165 | 16:22:55.057 | 16:22:56.058 and 16:22:57.059 | 16:23:05.059 | 0 |
| 9541 | 16:23:08.170 | 16:23:09.170 and 16:23:10.172 | 16:23:18.170 | 0 |
| 2238 | 16:23:24.006 | 16:23:25.006 and 16:23:26.007 | 16:23:34.007 | 0 |

All 12 requests were `24 4D 3C 00 01 01` (`$M<`, zero payload length, command 1, valid XOR). The three longer sessions match the Configurator's 10-second configuration timeouts. The shorter one closed before that deadline. In the Phase 9 BENCH control capture, the identical request got `24 4D 3E 03 01 00 01 31 32` within 34 ms and Configurator continued with commands 2 and 3. In Phase 10 it never advanced beyond command 1. [Phase 10 TX bytes](../../tempfiles/phase10.log#L1479) · [Configurator timeout log](../../tempfiles/phase10.log#L2565) · [Phase 9 control](../../tempfiles/betaflight_logs_phase9.log#L244)

### Board health and separate observations

- The proxy capture begins with the board already sending MAVLink. The binary RX dump contains 44,175 bytes and 1,683 complete checksum-valid MAVLink 2 frames from `1:1`, including 280 heartbeats. There were zero CRC failures in the decoded frames and zero MSP replies. The ordinary telemetry sequence stayed continuous. At the log-list response, the `LOG_ENTRY` inserted sequence zero between ordinary sequences 175 and 176. The staged ELF has separate MAVLink status arrays, consistent with the log module and the main telemetry module packing through separate file-local status. [Start of RX stream](../../tempfiles/phase10.log#L5) · [Log-list frame](../../tempfiles/phase10.log#L746) · [Log frame packing](../../src/main/telemetry/mavlink_log.c#L307) · [MAVLink channel status](../../lib/main/MAVLink/mavlink_helpers.h#L22)
- At 16:22:05.164 pymavlink selected autopilot `1:1`, requested the log list and received a valid empty `LOG_ENTRY` 30 ms later. The host's one unparsed chunk consisted of the ASCII `[HBHEX]` line between binary frames. This verifies log-list request and response handling. An empty list can also be returned while storage is unavailable. The flash driver's private error count is separate from the thin probe's `spi3` counter in the current source, so `spi3=0` alone cannot prove flash readiness or successful logging. [MAVLink host results](../../tempfiles/phase10.log#L2604) · [Empty-list branch](../../src/main/telemetry/mavlink_log.c#L191) · [SPI3 driver counter](../../src/platform/ARIES/spi3_flash_aries.c#L70) · [Probe counter](../../src/platform/ARIES/aries_probe.c#L102)
- All 28 decoded `[HBHEX]` reports showed advancing uptime, constant `i2c0Err=2`, and `ok=1`. Reports continued during and after the failed handshake. The highest `maxLoopUs` was 3729 µs. That field measures the largest interval between calls to the main-loop probe since boot, so it cannot attribute the interval to an MSP request or serve as the Phase 9 control-task WCET measurement. [Probe during retry](../../tempfiles/phase10.log#L2196) · [Loop interval measurement](../../src/platform/ARIES/aries_probe.c#L126)

### Configurator retest artifact

The staged `betaflight_ARIESV3_thin_probe.bin` is the 114,628-byte MAVLink-only probe. Its SHA-256 is `741910919c52fa9b9aa31f63d7575fe95bf7e41e95b26e4ef7f38db8af6c9f0e`. The staged generic `betaflight_ARIESV3.bin` also uses MAVLink and is byte-identical to `betaflight_ARIESV3_mavlink_only.bin`. The development log records a 167,488-byte Phase 10 `BENCH` build, but the Phase 10 staging directory lacks that artifact. For a Phase 10 Configurator retest, stage a separately named audited `ARIES_FLIGHT_MODE=BENCH` binary. Add `ARIES_PROBE_DEBUG=1 ARIES_DEV_LOGGING=0` when a BENCH thin probe is needed. The first host checkpoint is a valid `$M>` reply to command 1 followed by the firmware and board identity requests. [Phase 10 build matrix](#b-risc-v-target-ariesv3-builds-opcode-audits--combined-dry-run-footprint) · [Build profile defaults](../../src/platform/ARIES/mk/ARIES.mk#L59)


---

## Phase 10 Configurator Handoff Remediation & 4-Pair Verification Signoff

> [!NOTE]
> This section supersedes the earlier generic staging filenames (`betaflight_ARIESV3.bin` and `betaflight_ARIESV3_thin_probe.bin`) and `--transport-only`-only instructions above. Those ambiguous generic filenames were removed from `tempfiles/phase_10/` so every flashable image explicitly names its `UART0` protocol profile (`bench` vs `mavlink_only`) and probe mode.

### 1. Root-Cause Remediation Summary ([`opt_phase_10_configurator_fix_plan.md`](opt_phase_10_configurator_fix_plan.md))

1. **Bench Protocol Mismatch Resolved Without Firmware Protocol Hacks:**
   - The `COM9` capture in [`tempfiles/phase10.log`](../../tempfiles/phase10.log#L2555-L2619) ran `MAVLINK_ONLY` (`ARIES_PROBE_DEBUG=1`), which intentionally compiles out `USE_MSP` and `USE_CLI` so `MAVLINK` owns `UART0`. Configurator received `0` replies to its `MSP_API_VERSION` probes (`24 4D 3C 00 01 01`), while [`phase8_mavlink_test.py`](../../scripts/phase8_mavlink_test.py) observed `1` unparsed `[HBHEX ...]` line (`BAD DATA`) from the thin-probe build.
   - Rebuilt, audited, and staged all **4 explicit `.bin`/`.elf` pairs** (`ARIES_DEV_LOGGING=0` across all builds) plus [`SHA256SUMS`](../../tempfiles/phase_10/SHA256SUMS), and verified the clean `LEAN_MSP` baseline build.
2. **LTO-Aware Protocol Marker Verification in [`aries_phase10_artifact_unittest.py`](../../src/test/unit/aries_phase10_artifact_unittest.py#L70-L78):**
   - Full `-flto` optimization inlines single-caller wrappers `mspSerialProcess`, `mspProcessCommand`, and `cliEnter` in both `BENCH` ELFs while preserving the underlying MSP/CLI implementations (`mspProcessOutCommand.isra.0`, `mspFcProcessReply`, `cliStatus`, `cliMode`).
   - Updated [`test_linked_protocol_and_probe_symbols_match_each_artifact_name`](../../src/test/unit/aries_phase10_artifact_unittest.py#L61-L78) to check `(mspSerialProcess|mspProcessCommand|mspProcessOutCommand*)`, `mspFcProcessReply`, `(cliEnter|cliStatus)`, and `cliMode` (`True` in both `bench*` ELFs, `False` in both `mavlink_only*` ELFs) alongside `mavlinkSendHeartbeat`, `s_mavLog`, and `gThinProbe`.

### 2. Verified 4-Pair Deliverable Matrix & Audit Results

| Variant / Baseline (`ARIES_DEV_LOGGING=0`) | Artifact Prefix / `.bin` Size | SRAM Total (`text + data + bss`) / Headroom | `_end` / PG Registry | SHA-256 (`.bin` / `.elf`) | Audits & Symbol Checks |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **`BENCH` (`PROBE=0`, Configurator Default)** | [`betaflight_ARIESV3_bench.bin`](../../tempfiles/phase_10/betaflight_ARIESV3_bench.bin) (`167,488 B`) | `195,518 B` (`166,822 + 664 + 28,032`) / `52,290 B` | `0x00231bc0` / `1,120 B` | `.bin`: `8fdced50f3850deb4953fe12281668b62491525c8b7bbd27e60af2a5bd79a26d`<br>`.elf`: `2200ff4916a9215b5fe0def5c65eeefb395f879d3af1381eed02fda1755345fd` | `build_verify.sh` `10/10`, `aries_elf_invariants` `10/10`, `0` RVC, `0` FPU, `0` M-ext, `0` double-float `nm` syms, `bin==elf` |
| **`BENCH_THIN_PROBE` (`PROBE=1`)** | [`betaflight_ARIESV3_bench_thin_probe.bin`](../../tempfiles/phase_10/betaflight_ARIESV3_bench_thin_probe.bin) (`168,632 B`) | `196,686 B` (`167,966 + 664 + 28,056`) / `51,122 B` | `0x00232050` / `1,120 B` | `.bin`: `bb73ae632df206f35dc6543febf901c4c1408cc897a49d5780bdc85d61989b8a`<br>`.elf`: `3946eb22d4833cedd7518f5ec61ee7840ef13f8189b894ac178a659f9eac3aa3` | `build_verify.sh` `10/10`, `0` RVC, `0` FPU, `0` M-ext, `0` double-float `nm` syms, `gThinProbe` linked, `bin==elf` |
| **`MAVLINK_ONLY` (`PROBE=0`, Clean Wire)** | [`betaflight_ARIESV3_mavlink_only.bin`](../../tempfiles/phase_10/betaflight_ARIESV3_mavlink_only.bin) (`113,692 B`) | `142,906 B` (`112,902 + 788 + 29,216`) / `104,902 B` | `0x00224e40` / `1,148 B` | `.bin`: `3c6b493bf05aa4e6b22d330dfb3d95f443eb3a28fbc02ad18b52f0b5ca34aac9`<br>`.elf`: `43172b331dfd52a7f7b037e4ec1c2f087d691db299141b81d7b4f3ee18e698a3` | `build_verify.sh` `10/10`, `aries_elf_invariants` `10/10`, `0` RVC, `0` FPU, `0` M-ext, `0` double-float `nm` syms, `bin==elf` |
| **`MAVLINK_ONLY_THIN_PROBE` (`PROBE=1`)** | [`betaflight_ARIESV3_mavlink_only_thin_probe.bin`](../../tempfiles/phase_10/betaflight_ARIESV3_mavlink_only_thin_probe.bin) (`114,628 B`) | `143,882 B` (`113,838 + 788 + 29,256`) / `103,926 B` | `0x00225210` / `1,148 B` | `.bin`: `741910919c52fa9b9aa31f63d7575fe95bf7e41e95b26e4ef7f38db8af6c9f0e`<br>`.elf`: `4392b37fea03db410181cca6aff908143f6aefaffc8d0706abfcd42a67020f40` | `build_verify.sh` `10/10`, `0` RVC, `0` FPU, `0` M-ext, `0` double-float `nm` syms, `gThinProbe` linked, `bin==elf` |
| **`LEAN_MSP` (`PROBE=0`, Audit Baseline)** | `obj/main/betaflight_ARIESV3.bin` (`120,712 B`, not staged in `phase_10/`) | `148,362 B` (`120,054 + 656 + 27,652`) / `99,446 B` | `0x00226390` / `1,120 B` | Clean `obj/main/` verification build | `build_verify.sh` `10/10`, `aries_elf_invariants` `10/10`, `0` RVC, `0` `__adddf3`/`__muldf3`/`__subdf3`/`__divdf3` |

### 3. Expected vs. Actual Verification Runs (Post-Fix)

| Check Command | Expected Result | Observed Output |
| :--- | :--- | :--- |
| `python3 -m unittest src.test.unit.aries_elf_invariants_unittest src.test.unit.aries_phase10_artifact_unittest src.test.unit.aries_phase8_bench_unittest src.test.unit.aries_com_proxy_unittest src.test.unit.aries_build_verify_script_unittest -v` (`RISCV_TOOLCHAIN_PATH` set) | All ELF, artifact, proxy, bench, and `build_verify` checks pass | **51 / 51 PASS** (`1.514 s`; `Phase10ArtifactTest` `5/5`, `AriesElfInvariantsTest` `10/10`, `AriesPhase8BenchTest` `24/24`, `AriesComProxyTest` `8/8`, `AriesBuildVerifyScriptTest` `4/4`) |
| `make -C src/test -j4 CXX="g++ -D_Static_assert=static_assert"` across all `aries*_unittest`, `scheduler_unittest`, and `*mavlink*_unittest` targets | Zero host regressions across full ARIES, scheduler, and MAVLink test suites | **47 / 47 unique targets PASS** (`exit 0`), including `Phase10LoggerTest` (`22/22`) and `Phase10IntegrationTest` (`10/10`) |
| `cd tempfiles/phase_10 && sha256sum -c SHA256SUMS` | All 8 staged `.bin`/`.elf` files match manifest | **8 / 8 OK** |
| `riscv32-esp-elf-nm` full double-float scan (`df2`/`df3`/`fdf2`/`dfsf`/`sfdf`/`fixdf`/`floatdf`/`__adddf`..`__unorddf`) + `objdump -d` (`c.`, `flw`/`fsw`, `mul`/`div`/`rem`) across all 4 staged ELFs | Empty double-float symbol list; 0 RVC, FPU, or M-ext instructions | `double_float_syms=[]`, `rvc=0`, `fpu=0`, `mext=0` on all 4 ELFs |

### 4. Retrospective & 0–10 Decision Scoring Rubric

| Decision / Action | Score | Rationale |
| :--- | :---: | :--- |
| **Explicit 4-Pair Staging + Generic Alias Removal** | **9.5 / 10** | Removing `betaflight_ARIESV3.bin` and `betaflight_ARIESV3_thin_probe.bin` and verifying `SHA256SUMS` prevents accidentally flashing `MAVLINK_ONLY` when targeting Configurator (`BENCH`). |
| **LTO-Aware Protocol Marker Assertions (`aries_phase10_artifact_unittest.py`)** | **9.0 / 10** | Preserves exact MSP+CLI vs MAVLink+Logger discrimination (`mspFcProcessReply`, `mspProcessOutCommand*`, `cliStatus`, `cliMode` absent in both `mavlink_only` ELFs) without adding `-fno-inline` size bloat. |
| **No Firmware Protocol Hacks in `BENCH` or `MAVLINK_ONLY`** | **10 / 10** | Keeps `UART0` cleanly single-protocol per profile inside the `242 KB` SRAM envelope (`BENCH`: `195,518 B`; `MAVLINK_ONLY`: `142,906 B`). |

- **What went wrong:** Generic filenames (`betaflight_ARIESV3.bin`, `betaflight_ARIESV3_thin_probe.bin`) hid that the `MAVLINK_ONLY` thin-probe image had been staged while no `BENCH` `.bin`/`.elf` pair existed in `tempfiles/phase_10/`, causing Configurator to talk MSP to a MAVLink-only `UART0` stream and triggering a `[HBHEX]` `BAD DATA` chunk in the MAVLink run.
- **What could have been done better:** Add `Phase10ArtifactTest` and explicit profile-named staging + `SHA256SUMS` before handing off the first Phase 10 build, and include a thin-probe off-by-default reminder when running wire protocol scripts (`MAVLINK_ONLY` `PROBE=0` for clean wire frames).
- **What worked well:** Cross-verification with `scripts/com_proxy.py` and `phase8_mavlink_test.py` proved `SYS_STATUS`, `SYSTEM_TIME`, `ATTITUDE`, `HEARTBEAT`, `VFR_HUD`, and `LOG_ENTRY` already work on physical silicon, isolating the regression purely to artifact naming/staging and handoff clarity.

### 5. Updated Physical Bench Verification Runbook

1. **Configurator MSP Retest (`BENCH` Build First):**
   - Flash [`tempfiles/phase_10/betaflight_ARIESV3_bench.bin`](../../tempfiles/phase_10/betaflight_ARIESV3_bench.bin) (`167,488 B`, SHA-256 `8fdced50f3850deb4953fe12281668b62491525c8b7bbd27e60af2a5bd79a26d`; use [`betaflight_ARIESV3_bench_thin_probe.bin`](../../tempfiles/phase_10/betaflight_ARIESV3_bench_thin_probe.bin) only if idle-UART0 `[HBHEX]`/stack diagnostics are needed).
   - Start `python3 scripts/com_proxy.py COM9` (`115200` baud).
   - Connect Betaflight Configurator in **`Manual`** mode to **`ws://127.0.0.1:5761`** (Web) or **`tcp://127.0.0.1:5761`** (Desktop) — never `Virtual` — and verify `MSP_API_VERSION` / `Board: ARV3`, CLI (`status`, `version`, `exit`), and motor sliders/persistence.
2. **MAVLink + SPI3 Logger Verification (`MAVLINK_ONLY` Build Second):**
   - Flash [`tempfiles/phase_10/betaflight_ARIESV3_mavlink_only.bin`](../../tempfiles/phase_10/betaflight_ARIESV3_mavlink_only.bin) (`113,692 B`, SHA-256 `3c6b493bf05aa4e6b22d330dfb3d95f443eb3a28fbc02ad18b52f0b5ca34aac9`) for clean MAVLink2 traffic (`0` `[HBHEX]` `BAD DATA` chunks).
   - With `scripts/com_proxy.py COM9` running, run [`scripts/phase8_mavlink_test.py`](../../scripts/phase8_mavlink_test.py):
     - Log list check only: `python3 scripts/phase8_mavlink_test.py --ws ws://localhost:5761 --log-only --log-list`
     - Mission + telemetry + log suite: `python3 scripts/phase8_mavlink_test.py --ws ws://localhost:5761`
     - Download a recorded log (`id=1`): `python3 scripts/phase8_mavlink_test.py --ws ws://localhost:5761 --log-only --log-download 1 --log-out tempfiles/phase_10/log_1.csv`
     - Erase logs (disarmed): `python3 scripts/phase8_mavlink_test.py --ws ws://localhost:5761 --log-only --log-erase`

## Phase 10 follow-up on empty log download

**Expected client behavior.** At 17:12:22.689, the host selected MAVLink autopilot `1:1` and sent `LOG_REQUEST_LIST`. The board replied 21 ms later with a valid `LOG_ENTRY` reporting `num_logs=0`, `id=0`, and `size=0`. This is the empty-catalog reply. The client checked the catalog, rejected the requested ID 1, and sent no `LOG_REQUEST_DATA`. The two earlier failures waiting for `MISSION_COUNT` were mission-plan requests on the temporary profile. [List request and result](<../../tempfiles/p10 mavlink.log#L3807>) · [Earlier mission timeout](<../../tempfiles/p10 mavlink.log#L3361>) · [Downloader catalog check](../../scripts/phase8_mavlink_test.py#L656)

**Recording prerequisite was missing.** The MAVLink boot emitted `Arming disabled: NOGYRO BOOTGRACE`. All 291 checksum-valid heartbeats in the raw capture had `base_mode=64`, with the armed bit clear. The BENCH capture had 283 checksum-valid MSP status replies with both the sensor mask and packed flight-mode flags zero. Its Configurator `Arming Enabled` text corresponds to changing the MSP arming inhibit. Motor-test commands write the disarmed motor outputs. The Phase 10 logger starts on a successful arm, samples while armed, and queues its final commit at disarm. Neither capture demonstrates that lifecycle. The earlier Phase 9 Configurator control capture also had zero sensor masks in its status replies, so the evidence does not date the gyro problem to Phase 10. [MAVLink startup](<../../tempfiles/p10 mavlink.log#L283>) · [BENCH motor commands](<../../tempfiles/p10 betaflight.log#L1335>) · [MSP arming inhibit](../../src/main/msp/msp.c#L4172) · [MSP disarmed motor outputs](../../src/main/msp/msp.c#L3381) · [Arm and log start](../../src/main/fc/core.c#L711) · [Disarm and log close](../../src/main/fc/core.c#L591)

**Configurator uses a different storage service.** The BENCH session successfully fetched API 1.49.0, board identity, and configuration. Its two checksum-valid `MSP_DATAFLASH_SUMMARY` replies contained 13 zero payload bytes, which is the expected legacy FlashFS result with `USE_FLASHFS` disabled. Phase 10 logs are exported through the MAVLink log service. [BENCH handshake](<../../tempfiles/p10 betaflight.log#L244>) · [FlashFS summary reply](<../../tempfiles/p10 betaflight.log#L337>) · [FlashFS feature setting](../../src/platform/ARIES/target/ARIESV3/target.h#L56)

The capture establishes failed gyro detection at boot and an empty catalog. The physical cause of the gyro detection failure remains open. The list handler emits the same zero-count reply for unavailable storage and for healthy storage with no committed logs, so SPI3 readiness and persistence are still unverified. The next useful capture is a verified gyro detection followed by a successful arm, disarm and nonempty log list on the same MAVLink image. Use the advertised ID for the data transfer. [Gyro detection failure path](../../src/main/fc/init.c#L720) · [Catalog readiness check](../../src/main/telemetry/mavlink_log.c#L192)

### Bench Verification Breakdown, Decision Scoring (0–10) & Next Gate

| Session / Outcome | Observed Evidence | Score (0–10) | Technical Rationale |
| :--- | :--- | :---: | :--- |
| **`BENCH` Configurator Retest ([`p10 betaflight.log`](../../tempfiles/p10%20betaflight.log))** | Connected `2` sessions (`Dec 6 2026 16:41:36` = [`betaflight_ARIESV3_bench.bin`](../../tempfiles/phase_10/betaflight_ARIESV3_bench.bin)): API `1.49.0`, `BTFL`, `ARV3`/`ARIESV3`, `68` `MSP_SET_MOTOR` (`cmd=214`), `Aircraft name: biatch` persisted in `.noinit` across `EEPROM saved` reboot; **`0` `[BAD CRC]`**, **`0` `[TRAP]`**, **`0` `[T2FRZ]`**; only `2` benign Configurator `\x02get esc_sensor_uart` CLI probes | **10 / 10** | Eliminated the prior `phase10.log` mismatch completely via explicit 4-pair staging and confirmed full `BENCH` MSP/motor-test/`.noinit` regression health on silicon. |
| **`MAVLINK_ONLY` Wire & Empty Catalog Check ([`p10 mavlink.log`](../../tempfiles/p10%20mavlink.log))** | `8` `[PASS]` wire checks (`COMMAND_ACK`, wrong-system routing, bad-CRC recovery, split frame x2); valid `LOG_ENTRY {id:0, num_logs:0}` in `21 ms`; client cleanly refused `log id 1 not present`; `5` `[FAIL]` (`GLOBAL_POSITION_INT`/`GPS_RAW_INT`/`MISSION_CURRENT` x2, `MISSION_COUNT` x2, `log id 1` x1) all caused by gated `#undef USE_GPS`/`USE_FLIGHT_PLAN` and `NOGYRO BOOTGRACE` | **9.0 / 10** | Proves MAVLink v2 framing and `LOG_REQUEST_LIST` catalog rejection work cleanly; full `--log-only --log-download 1` remains gated on arming with an attached gyro. |
| **Physical `SPI3` Persistence & Armed Lifecycle Gate** | Boot emitted `Arming disabled: NOGYRO BOOTGRACE`; all `291` heartbeats stayed disarmed (`base_mode=64`) and `MSP_STATUS` reported sensor mask `0` (`I2C error detected +1, total 3` on bare board) | **Pending (Gate Open)** | Cannot verify actual `AT25SF161` NOR write/read/erase durability or non-empty `LOG_DATA` transfer until Header J1 IMU is detected so `tryArm()` triggers `ariesLoggerArm()`. |

- **What went wrong in the capture run:** Running [`phase8_mavlink_test.py`](../../scripts/phase8_mavlink_test.py) without an attached/detected IMU left the board in `NOGYRO BOOTGRACE` (disarmed), so `LOG_ENTRY` stayed `num_logs=0` — and because `mavlink_log.c` returns the same zero-count `LOG_ENTRY` whether `SPI3` storage is unavailable or simply empty, the log alone cannot yet distinguish missing NOR flash from an empty partition.
- **What could have been done better:** Verify non-zero gyro detection in Configurator `MSP_STATUS` / sensor tab (`BENCH`) and run `--log-only --log-list` before attempting `--log-download 1`, and consider exposing `ariesLoggerIsStorageReady()` + `ariesSpi3FlashErrorCount()` via thin probe or `STATUSTEXT` on boot diagnostics.
- **What worked brilliantly:** Strict profile separation (`bench` vs `mavlink_only`) and `.noinit` persistence passed physical Configurator testing (`11,758` lines, `0` CRC errors, `68` motor writes, save+reboot preserved), while [`phase8_mavlink_test.py`](../../scripts/phase8_mavlink_test.py) immediately respected `num_logs=0` without hanging or corrupting telemetry.

---

## Phase 10 Audit Batch 1 & Batch 3 Remediation Sign-Off

### 1. Header & Traceability

- **Branch:** `optimization/nidar-v2-2-footprint-and-nav`
- **Target Silicon:** C-DAC ARIES v3.0 (THEJAS32 / VEGA ET1031 RV32IM @ 100 MHz, 242 KB usable firmware ceiling `0x00202000..0x0023E7FF`)
- **Audit Scope:** All 13 findings from [Batch 1 Memory/Runtime/Build Audit](phase_10_audit_batch_1_memory_runtime_build.md) (`RUN-1`..`RUN-5`), [Batch 3 Navigation/Flight-Control/Failsafe Audit](phase_10_audit_batch_3_navigation_flight_control_failsafe.md) (`NAV-1`..`NAV-8`), [Evaluation Node 18](../../knowledgebase/codebase_evaluations/18_EVAL_ARIES_FLIGHT_AND_RUNTIME_AUDIT.md), and [Implementation Guide](opt_phase_10_audit_fix_implementation_guide.md).
- **Triple Reference Verification:** Verified register and subsystem semantics against [VEGA SDK SPI/Timer](../../lib/vega-sdk/vega-sdk/bsp/drivers/spi/spi.c), [STM32 SPI/PWM](../../src/platform/STM32/pwm_output_hw.c), and [ESP32 SPI/PWM](../../src/platform/ESP32/bus_spi_esp32.c) prior to implementation.

### 2. High-Level Executive Overview

All 13 audit findings were remediated, bringing every host C++ regression suite (`62/62` runs, `1,197` assertions including `25 Hz` Phase 9), offline/toolchain Python verification (`54/54` tests + `py_compile`), release verification script checks (`10/10` across all 5 builds), and all 4 staged binary/ELF pairs (`8/8` SHA-256 hashes) cleanly to PASS.

- **`RUN-1` (`<= 1.0 kHz` PID Divider Enforcement):** Clamped persisted/runtime PID divider in [`config.c`](../../src/main/config/config.c) (`validateAndFixGyroConfig()`, independent of `motorConfig()->dev.useContinuousUpdate`) and added a matching floor in [`gyro_init.c`](../../src/main/sensors/gyro_init.c) (`gyroSetTargetLooptime()`).
- **`RUN-2` & `RUN-3` (Verifier Encoding-Width, Opcode & BIN Pairing):** Updated [`build_verify.sh`](../../src/test/unit/aries/build_verify.sh) Audit 5 to flag 16-bit compressed instructions by hex width (`[0-9a-fA-F]{4}`) as well as `c.[a-z0-9_]+` (retaining `(RVC c.*)` in the check header for legacy linker regex tests), forbid M-extension (`mul`/`div`/`rem`) and HW FPU instructions, expand double-float symbol checks in Audit 6, align Audit 9 SRAM ceiling to `0x0023E800`, and require a paired `.bin` matching `objcopy -O binary` bytes in Audit 10.
- **`RUN-4` (`taskStackCheck` LTO Preservation & Low-Margin Arming Gate):** Marked stack watermark accumulators `volatile` in [`stack_check.c`](../../src/main/drivers/stack_check.c), clamped scan limits strictly within `[stackLowMem, stackHighMem]`, added `stackFreeSize()` / `stackCheckIsLow()` (`STACK_LOW_MARGIN_BYTES = 256` B), and wired low-stack arming prevention (`ARMING_DISABLED_LOAD`) in [`core.c`](../../src/main/fc/core.c). Both `bench` (`160` B) and `mavlink_only` (`128` B) now retain non-trivial `taskStackCheck` bodies under `-flto`.
- **`RUN-5` (Warm-Reset Firmware Timebase Epoch):** Recorded `s_cycleBootEpoch = getCycleCounter64()` in [`system.c`](../../src/platform/ARIES/system.c) (`cycleCounterInit()`), rebasing `micros()`/`millis()` to `0` after warm `systemReset()` while keeping `getCycleCounter64()` / `getCycleCounterWords()` monotonically continuous.
- **`NAV-1` (Polled SPI Error Propagation):** Propagated transfer failure from `spiInternalReadWriteBufPolled()` via `bus->transferFailed` in [`bus.h`](../../src/main/drivers/bus.h) and [`bus_spi.c`](../../src/main/drivers/bus_spi.c), releasing CS `IOHi`, halting the active segment chain, freeing `BUS_SPI_FREE`, and returning `false` from `mpuGyroReadSPI()` / `mpuAccReadSPI()` in [`accgyro_mpu.c`](../../src/main/drivers/accgyro/accgyro_mpu.c) without overwriting raw samples.
- **`NAV-2` & `NAV-3` (Rescue Dispatch Sync & Unconsumed Plan Cleanup):** Exported `flightPlanNavHasStagedPlan()` and `flightPlanNavClearStagedPlan()` in [`flight_plan_nav.h`](../../src/main/flight/flight_plan_nav.h) and [`flight_plan_nav.c`](../../src/main/flight/flight_plan_nav.c); synchronized [`core.c`](../../src/main/fc/core.c) `BOXGPSRESCUE` with live executor/GPS state (triggering immediate altitude-only descent on fix loss, avoiding mission mis-engagement on fix recovery, and clearing unconsumed staged plans when rescue ends outside active `FAILSAFE_AUTOPILOT`).
- **`NAV-4` & `NAV-5` (PWM Motor Protocol & Reordering Consistency):** Rejected analog non-PWM protocols (`OneShot125`, `OneShot42`, `MultiShot`, `BRUSHED`) in [`motor.c`](../../src/main/drivers/motor.c) on ARIES/THEJAS32 and before pin reservation in [`pwm_motor_aries.c`](../../src/platform/ARIES/pwm_motor_aries.c); validated `motorConfig()->dev.motorOutputReordering` as a valid `0..3` permutation (preserving zero-initialized default `{0,0,0,0}` identity and packed missing-pin handling).
- **`NAV-6`, `NAV-7`, `NAV-8` (GPS Epoch De-Duplication, Wrap-Safe Auto-Disarm & 1 kHz Frame Ceiling):** Gated repeated `NAV-PVT` `iTOW` epochs in [`gps.c`](../../src/main/io/gps.c) (resetting epoch state on `gpsInit()`/`gpsSetState()` disconnect while still clearing `GPS_FIX` when `!newValidFix`) and switched `FEATURE_MOTOR_STOP` idle auto-disarm in [`core.c`](../../src/main/fc/core.c) to `cmpTimeUs(currentTimeUs, disarmAt) > 0`.

### 3. Implementation & Test Rationales

- **GNSS `WrongPayloadLength_DoesNotPublishStaleFields` Alignment (`aries_phase7_nav_pvt_unittest.cc`):** Pre-remediation, [`aries_phase7_nav_pvt_unittest.cc`](../../src/test/unit/aries_phase7_nav_pvt_unittest.cc) reused identical `priorTow = 123400` across three consecutive invalid-length frame injections. Once `NAV-6` rejected repeated `iTOW` measurement epochs, the second and third iterations legitimately dropped `123400`; advancing `priorTow` (`123400`, `123410`, `123420`) preserves coverage of all three malformed lengths (`24`, `91`, `93` bytes) under genuine epoch progression.
- **Rescue Cleanup Separation from Failsafe Stubs:** Existing failsafe unit suites stub only four `flightPlanNav*` symbols and do not link `flight_plan_nav.c`. Purging unconsumed staged plans from [`core.c`](../../src/main/fc/core.c) whenever `BOXGPSRESCUE` is off and `!failsafeIsActive() || failsafePhase() != FAILSAFE_AUTOPILOT` avoids altering failsafe stub link surfaces while retiring orphaned staged plans on both switch cancellation and autopilot-failsafe expiry.
- **Zero-Initialized `motorOutputReordering` Compatibility:** Existing unit fixtures instantiate zeroed `motorDevConfig_t` structs (`{0,0,0,0}`). Treating all-zero entries as identity `{0,1,2,3}` while rejecting any partial-zero duplicate or out-of-range permutation keeps default configs valid without masking real misconfiguration.

### 4. Expected vs. Actual Verification Outputs

#### C++ & Python Host Suites (Post-Final Edit)

| Check Suite | Command Summary | Expected | Actual Result | Notes |
| :--- | :--- | :--- | :--- | :--- |
| Full ARIES, Nav, Failsafe & Scheduler C++ Suite + 25 Hz Phase 9 | `62` targets (`src/test/unit/aries*_unittest.cc`, `scheduler`, `*mavlink*`, `flight_*`, `position_*`, `poshold`, `arming_prevention`, plus `ARIES_PHASE9_RATE_HZ=25 test_aries_phase9_rate_and_nav_unittest`) | `62/62` PASS | **`62/62` PASS (`1,197/1,197` cases)** | `0` failed, `0` skipped; includes all batch 1 & batch 3 new regression tests and legacy suites (`aries_linker_unittest` `13/13`, `aries_phase7_nav_pvt` `7/7`, `aries_pwm_motor` `31/31`, `aries_spi_hw` `29/29`, `aries_system_time` `25/25`, `flight_plan_rescue` + `arming_prevention` `14/14`). |
| Release Verifier (`build_verify.sh`) | `./src/test/unit/aries/build_verify.sh` on all 5 builds | `10/10` PASS each | **`10/10` PASS across all 5 builds** | Verified `LEAN_MSP`, `BENCH`, `BENCH_THIN_PROBE`, `MAVLINK_ONLY`, `MAVLINK_ONLY_THIN_PROBE` (`0` RVC by hex width + `c.*`, `0` M-ext, `0` FPU, `0` double-float, `_end <= 0x0023E800`, `.bin == objcopy`). |
| ELF Invariant Suite | `python3 src/test/unit/aries_elf_invariants_unittest.py -v` | `10/10` OK | **`10/10` OK** | Re-run after final `BENCH` stage and verifier update. |
| Artifact, Bench, Proxy & Verifier Python Suites | `python3 -m unittest` (`phase10_artifact`, `build_verify_script`, `phase8_bench`, `com_proxy`) + `py_compile` | `44/44` OK | **`44/44` OK** (`7.274 s`) + `py_compile` clean | `test_scheduled_stack_check_has_a_body_in_every_firmware_profile` now PASS on both `mavlink_only` and `mavlink_only_thin_probe`. |
| Manifest Integrity | `cd tempfiles/phase_10 && sha256sum -c SHA256SUMS` | `8/8` OK | **`8/8` OK** | Re-verified post-final edit. |

#### Updated Staged Deliverable Matrix (`tempfiles/phase_10/`)

| Profile | `.bin` (Bytes) | `.elf` (Bytes) | SRAM (`text+data+bss`) | Headroom (`<= 247,808 B`) | `_end` | `taskStackCheck` | `.bin` SHA-256 (`SHA256SUMS`) | `.elf` SHA-256 (`SHA256SUMS`) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- | :--- |
| `bench` | `167,932` | `329,820` | `195,978` (`167,266 + 664 + 28,048`) | `51,830` | `0x00231d90` | `160 B` (`002076cc`) | `c8c3277de97ebb124a811bd8c5ee9bdf6c463caebee10f52211f855b9508b3fc` | `1c753f0d0e65111e649ffe8d5943dbca3464931449673c2ee93f0c452ed51e3f` |
| `bench_thin_probe` | `169,084` | `331,160` | `197,162` (`168,418 + 664 + 28,080`) | `50,646` | `0x00232230` | `160 B` (`002078f4`) | `951f7aeda393910e75efe6dba7ff39fe4ffcd4e86f9916a15f64083112da6065` | `1f75bbc6af1469175b38c90497687c2430cc46511d388a7e242dcc32ceb8b85b` |
| `mavlink_only` | `114,228` | `235,900` | `143,466` (`113,438 + 788 + 29,240`) | `104,342` | `0x00225070` | `128 B` (`00206db4`) | `b6c4c8a94de22b8b04ef82b74d809fac423e8deb61326601561e53921b38c334` | `38b4b2da0c320b938dd515642741963fff8e4bf1b09704cf11f26aa0bea149e1` |
| `mavlink_only_thin_probe` | `115,164` | `237,024` | `144,442` (`114,374 + 788 + 29,280`) | `103,366` | `0x00225440` | `128 B` (`00206fd0`) | `66020f5718b3bdee3fe625b61147d54d6966bbb4b2ee39979992d8becd411974` | `e6bc8be9e0f64738e318c8201d4ec1d32d7260fa2658e6cee595f33a7fb624f8` |
| `LEAN_MSP` *(baseline)* | `121,184` | — | `148,846` (`120,526 + 656 + 27,664`) | `98,962` | `0x00226570` | non-empty | *(verified pre-staging via `build_verify.sh`)* | — |

### 5. 10-Point Silicon Invariant Audit Summary

All 5 compiled builds (`LEAN_MSP`, `BENCH`, `BENCH_THIN_PROBE`, `MAVLINK_ONLY`, `MAVLINK_ONLY_THIN_PROBE`) satisfy all 10 silicon checks: non-`master` branch, entry `0x00202000`, SRAM total `<= 247,808` B, `_end <= 0x0023E800`, 64-byte trap vector alignment (`0x00202140`), PG registry bounds (`1,120` B / `1,148` B), `rvc = 0` (`0` compressed hex widths and `0` `c.*`), `mext = 0`, `fpu = 0`, `df = []` (zero `__*df*` symbols), and `.bin == objcopy -O binary`.

### 6. Retrospective & Decision Scoring Rubric (0 to 10)

| Decision / Fix | Score | Technical Justification |
| :--- | :---: | :--- |
| **`NAV-1` Polled SPI failure flag + CS release** | **9/10** | Uses existing `busDevice_t` without changing DMA ISR paths; immediately aborts queued segments, de-asserts CS, and leaves previous gyro/acc values untouched on timeout. Physical Header J1 attached-gyro bench confirmation remains pending. |
| **`NAV-2` / `NAV-3` Live executor rescue sync** | **9/10** | Eliminates stale shadow boolean desync with `flight_plan_nav`, falls back to descent on GPS fix loss without re-triggering the saved mission, and cleans unconsumed staged plans without breaking unrelated failsafe test stubs. |
| **`NAV-4` / `NAV-5` Motor protocol & permutation guard** | **9/10** | Enforces PWM-only contract at both protocol validation and ARIES hardware init before IO reservation, while validating `motorOutputReordering` without breaking zero-initialized legacy structs. Physical 4-channel oscilloscope/motor-order test pending. |
| **`RUN-1` Runtime PID rate ceiling** | **9/10** | Removes `useContinuousUpdate` bypass cleanly at both PG validation and gyro init so 100 MHz RV32IM loop headroom stays protected across saved CLI overrides. |
| **`RUN-2` / `RUN-3` Verifier width & `.bin` checks** | **10/10** | Eliminates both reproduced false passes (`[0-9a-fA-F]{4}` aliased compressed instructions and stale `.bin` / missing `.bin`) while keeping `aries_linker_unittest` regex expectations intact. |
| **`RUN-4` LTO `taskStackCheck` & low-margin arming** | **9/10** | Preserves real stack scanning in `MAVLINK_ONLY` (`128` B) and `BENCH` (`160` B), prevents out-of-bounds reads, and gates arming on `< 256` B margin. Physical deep-loop peak high-water observation pending. |
| **`RUN-5` Warm-reset cycle epoch rebase** | **9/10** | Rebases firmware `micros()`/`millis()` from `0` across soft reset while keeping `getCycleCounter64()` monotonic for low-level cycle timing; verified via 25 host timebase tests. |

- **What went wrong earlier:** (1) `taskStackCheck` lacked `volatile` sinks so LTO eliminated the scan in `MAVLINK_ONLY`, (2) `build_verify.sh` checked literal `c.` mnemonics rather than 16-bit opcode widths and checked `-s` `.bin` existence without `objcopy` byte comparison or `0x0023E800` match, and (3) initially tightening `build_verify.sh` removed literal `c.` from comments, breaking `aries_linker_unittest`.
- **What could have been done better:** Physical hardware runs on connected ICM-42688P (`WHO_AM_I != 0`), 4-ESC output reordering, warm reset `micros()` rollover, and live stack high-water telemetry are still host/ELF-verified rather than bench-captured inside the VM.
- **What worked brilliantly:** Host-first failing test reproduction caught both the real defects and subtle struct-zero/test-stub edge cases immediately, leaving zero skips and clean 4-pair deliverables well within the SRAM budget.

---

## Phase 10 Audit Batch 2 & Batch 4 Remediation + `I2C2` Step D5 Fix Sign-Off

Full verification details live in [`opt_phase_10_audit_batches_2_4_remediation.md`](opt_phase_10_audit_batches_2_4_remediation.md) and [`phase_10_i2c2_probe_regression_report.md`](phase_10_i2c2_probe_regression_report.md). All 16 findings across [Batch 2 (`DRV-1..DRV-8`)](phase_10_audit_batch_2_drivers_sensors_board_integration.md) and [Batch 4 (`TEL-1..TEL-8`)](phase_10_audit_batch_4_telemetry_configuration_logging.md) plus the Step D4/D5 `I2C2` late-poll ready-phase regression fix ([`bus_i2c_aries.c`](../../src/platform/ARIES/bus_i2c_aries.c), [`adc_aries.c`](../../src/platform/ARIES/adc_aries.c)) are remediated (`74/74` host C++ runs / `73` unique targets / `1,264/1,264` cases including `62/62` focused `I2C`/`ADC`/`Logger` cases and `25 Hz` Phase 9, `54/54` Python tests + `py_compile`, `build_verify.sh` `10/10` across all 6 builds including `tempfiles/phase_10_debug/betaflight_ARIESV3_bench_i2c_probe.bin`, and `8/8` [`SHA256SUMS`](../../tempfiles/phase_10/SHA256SUMS)). Note on physical cold boot: because `DRV-8` caps `SPI3` work at `<= 500 us` per `100 Hz` tick and `TEL-3` scans empty NOR flash in `256 B` chunks across `1.5 MiB`, first empty-flash cold boot takes ~20–30 s before `storageReady` latches true (`TEL-1` defers armed log start cleanly during this window).

### Updated Staged Deliverable Matrix (`tempfiles/phase_10/` & `tempfiles/phase_10_debug/`)

| Profile | `.bin` (B) | `.elf` (B) | SRAM (`text + data + bss`) | Headroom (`<= 247,808 B`) | `_end` | `taskStackCheck` | `.bin` SHA-256 (`SHA256SUMS`) | `.elf` SHA-256 (`SHA256SUMS`) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- | :--- |
| `bench` | `170,844` | `333,072` | `199,270` (`170,178 + 664 + 28,428`) | `48,538` | `0x00232a70` | `160 B` (`00207b68`) | `0a747038ecd59119bdf9ccb92b8a842fa865d4c40ef24d140c0588a20d37d26f` | `4ff8ce9f15c466ae6ef2d280b47eb67f2b319b6660cab59fb6d0aa7fbeb35594` |
| `bench_thin_probe` | `171,908` | `334,324` | `200,358` (`171,242 + 664 + 28,452`) | `47,450` | `0x00232eb0` | `160 B` (`00207574`) | `0fe804c8c64bc724f16841a1c6e18671779b276885f128b4a675584b493a78ed` | `258853c2e51e4719dd4eb22796f1e7f3fb5cf9e0aadadbd54e10d9984f6391af` |
| `bench_i2c_probe` *(debug folder)* | `172,936` | `335,444` | `201,438` (`172,270 + 664 + 28,504`) | `46,370` | `0x002332e0` | `160 B` (`00207f6c`) | `89145b6fea15736677d1234684918d67b27f3720903de0bbec457404c6dd6057` | `30251864646657778c4907c9aa2cec1c67cfa1729f8aef7c09000f2ca48fc963` |
| `mavlink_only` | `117,480` | `239,488` | `147,086` (`116,690 + 788 + 29,608`) | `100,722` | `0x00225e90` | `128 B` (`00207240`) | `e75e877a822691084a4b19aedf04a07f6ce553305e9ba6d17157dd451d04f887` | `1964f2d238f292f349f763c3a2bf6f7af4b2efa602a196f9677ecd656e8c891a` |
| `mavlink_only_thin_probe` | `118,308` | `240,508` | `147,946` (`117,518 + 788 + 29,640`) | `99,862` | `0x002261f0` | `128 B` (`00206c50`) | `87ef9a120352c05d106c67f6be28ab6622a939bea36b3c529e021a5d940bef0b` | `77224e7f55f4deade0018ff8193768cfa63ac09e68e6629e284a8791169c9a3f` |
| `LEAN_MSP` *(baseline)* | `124,144` | — | `152,186` (`123,486 + 656 + 28,044`) | `95,622` | `0x00227280` | — | *(verified via `build_verify.sh` pre-staging)* | — |
