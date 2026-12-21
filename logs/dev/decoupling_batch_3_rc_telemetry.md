# Hardware Decoupling — Batch 3 Verification Log (RC Receiver & Telemetry)

- **Date:** `2026-12-21`
- **Branch:** `optimization/hardware-decoupling` (`master` untouched)
- **Base Commit:** `894d67173` (Batch 2 bare-board capture note)
- **Batch 3 Commits:** `92b788502`, `628d9dc6c`, `74900bc97`, `0963558bc`, `475a67bae`, `b3cb334d5`
- **Scope:** Batch 3 only (`ARIES_RX`, `ARIES_TELEM`, `HD3-01` UART1 conflict gate, `sbus.c`, `mavlink.c`, `device_registry.mk`, `ARIESV3/target.h`, `scripts/build_aries.py`). Batch 4 production code and Batch 5 remain untouched.

---

## 1. High-Level Executive Overview & Silicon Context

Batch 3 adds declarative RC receiver (`ARIES_RX`: `none`, `crsf`) and telemetry (`ARIES_TELEM`: `none`, `mavlink_usb`, `mavlink_uart1`) slot selection to `src/platform/ARIES/mk/device_registry.mk` and `scripts/build_aries.py` (`--rx`, `--telem`), enforces the `HD3-01` fail-fast `UART1` ownership conflict gate at Make parse time, fixes `HD3-03`/`B3-NEW-01` (`sbusInit()` stale frame & `lastByteAtUs`) and `HD3-08` (retained `mavlink_extra2_rate == 0` silencing `HEARTBEAT`), and preserves the already-remediated `HD3-05` wrap-safe failsafe age and `HD3-06` `crsfSubsetFlightMask`.

Triple-reference consultation completed prior to implementation:
- VEGA SDK: `lib/vega-sdk/vega-sdk/bsp/include/uart.h`
- STM32 reference: `src/platform/STM32/serial_uart_stm32f4xx.c`
- ESP32 reference: `src/platform/ESP32/serial_uart_esp32.c`

---

## 2. Unit Test Design Rationales

- **SBUS session reset (`aries_batch3_sbus_handover_unittest.cc`, `2/2 PASS`):** Exercises real `src/main/rx/sbus.c` + `sbus_channels.c`. Verifies `HD3-03` (stale `done`/`position`/frame bytes cleared on reopen) and `B3-NEW-01` (stale `lastByteAtUs` cleared so subsequent frames resync cleanly).
- **MAVLink contract & replay (`aries_batch3_mavlink_contract_unittest.cc`, `25/25 PASS`):** Verifies `HD3-08` (1 Hz `HEARTBEAT` discovery floor when retained `mavlink_extra2_rate == 0`, while keeping `VFR_HUD` disabled), `HD3-09` (`127 B` external UART TX ring boundary vs. `MAVLINK_MAX_PACKET_LEN`), and all `10/10` curated MAVLink/dual-USB replay logs. `0963558bc` defines `ARIES=1` for this target in `src/test/Makefile` so the `#if defined(ARIES)` guard in `mavlink.c` compiles in host testing without affecting upstream non-ARIES targets.
- **CRSF real ER8 replay (`aries_batch3_rx_replay_unittest.cc`, `4/4 PASS`):** Replays both COBS-encoded `576000` baud ER8 captures, guards `HD3-06` (`crsfSubsetFlightMask`) and `HD3-05` (wrap-safe 32-bit `micros()` delta), and checks `HD3-02` (`460800 → 420000` baud clamp & `8E2` `LCR=0x1F` without HW inversion).
- **Build & conflict gates (`aries_batch1_decoupling_unittest.py`, `aries_batch1_build_gate_unittest.py`, `aries_phase8_bench_unittest.py`, `42/42 PASS`):** Plus direct Make check verifying `ARIES_RX=crsf ARIES_TELEM=mavlink_uart1` aborts immediately with `UART1 conflict`.

---

## 3. Code Implementation Rationales (Separate Revertable Commits)

| Commit | Kind | Files | Rationale |
| :--- | :--- | :--- | :--- |
| `92b788502` | Pure refactor | `src/platform/ARIES/mk/device_registry.mk`, `src/platform/ARIES/target/ARIESV3/target.h`, `scripts/build_aries.py` | Declarative `ARIES_RX` (`none`, `crsf`) and `ARIES_TELEM` (`none`, `mavlink_usb`, `mavlink_uart1`) registry with fail-fast `HD3-01` `UART1` conflict gate and flight-mode ownership checks; `--rx`/`--telem` CLI flags. |
| `628d9dc6c` | `BEHAVIOR_FIX(HD3-03/B3-NEW-01)` | `src/main/rx/sbus.c` | Adds `<string.h>` and `memset(&sbusFrameData, 0, sizeof(sbusFrameData))` in `sbusInit()` so stale `position`, `done`, frame bytes, and `lastByteAtUs` cannot survive reopen. |
| `74900bc97` | `BEHAVIOR_FIX(HD3-08)` | `src/main/telemetry/mavlink.c` | On `ARIES`, keeps a `1000 ms` (1 Hz) floor on `MAVLINK_MSG_ID_HEARTBEAT` inside `configureMAVLinkOutputMessagesIntervals()` when `mavlink_extra2_rate == 0` (`VFR_HUD` stays disabled). |
| `0963558bc` | Test build | `src/test/Makefile` | Adds `ARIES=1` to `aries_batch3_mavlink_contract_unittest_DEFINES`. |
| `475a67bae` | Build fix | `src/platform/ARIES/target/ARIESV3/target.h` | Keeps `USE_SERIALRX` framework/PG enabled while undefining `USE_SERIALRX_CRSF`, setting `SERIALRX_PROVIDER = SERIALRX_NONE`, `DEFAULT_RX_FEATURE = 0`, and omitting `SERIALRX_UART` under `ARIES_RX_NONE` (so `src/main/rx/rx.c` stays untouched). |
| `b3cb334d5` | Build fix | `src/platform/ARIES/mk/device_registry.mk` | Emits only `-DARIES_RX_CRSF=1` (not `-DUSE_SERIALRX -DUSE_SERIALRX_CRSF`) because `common_pre.h:228-229` defines them unconditionally under `-Werror`. |

---

## 4. Expected vs. Actual Outputs

### 4.1 Host Verification (`run_host_baseline.py --batch all --cov --jobs 6`)
- **C++ suites:** **`69 / 72` PASS (`951` passing tests, `0` regressions, `make_rc: 0`)**.
- **All 3 Batch 3 suites GREEN:** `aries_batch3_mavlink_contract_unittest` (`25/25`), `aries_batch3_rx_replay_unittest` (`4/4`), `aries_batch3_sbus_handover_unittest` (`2/2`).
- **Remaining `3` failing C++ suites (`9` tests):**
  - `aries_batch2_imu_contract_unittest` (`7/8`, `1` intentional Erratum 6 Bank-0 multi-pin HW-limit RED).
  - Untouched Batch 4 TDD Step 1 expected-RED suites (`aries_batch4_battery_contract_unittest` `1/8`, `aries_batch4_pwm_contract_unittest` `3/4`).
- **Python suites:** `42/42` (`batch1_decoupling`, `batch1_build_gate`, `phase8_bench`) + `5/6` baseline runner (`70` PASS; `aries_phase10_artifact_unittest.py` missing archived `phase_10` deliverables).
- **Make conflict gate:** `ARIES_RX=crsf ARIES_TELEM=mavlink_uart1` exited immediately with `UART1 conflict: ARIES_RX='crsf' and ARIES_TELEM='mavlink_uart1' both claim SERIAL_PORT_USART1 (HD3-01)`.

### 4.2 RISC-V Firmware Matrix (Post-Batch-2 vs. Post-Batch-3)

| Profile | `.bin` Size | SRAM (`text+data+bss`) | Delta vs. B2 (`.bin` / SRAM) | `.pg_registry` | `_end` | Object Check | Audits |
| :--- | ---: | ---: | :---: | ---: | :---: | :--- | :--- |
| **`none + mavlink_uart1`** | `149,008 B` | `184,090 B` | *(new)* | — | `0x0022ef20` | `msp.o` + `mavlink.o`; no `crsf.o` | `10/10` audit |
| **`none + none`** (`RX`/`TELEM`) | `128,060 B` | `160,278 B` | *(new)* | `1,120 B` | `0x00229220` | `msp.o` only; no `crsf.o`/`mavlink.o` | `10/10` audit |
| **`bench_plain`** | `131,288 B` | `163,866 B` | **`0` / `0 B`** | `1,120 B` | `0x0022a020` | Default (`crsf` only) | `10/10` audit |
| **`mavlink_only`** | `121,320 B` | `155,454 B` | `+24` / `+16 B` | `1,148 B` | `0x00227f40` | Default (`crsf` + `mavlink_usb`) | `10/10` audit |
| **`combined_dual_usb_full`** *(shipped)* | **`175,468 B`** | **`213,350 B`** | **`+24` / `+16 B`** (`+236` / `+236 B` vs. base) | `1,176 B` (`0`) | `0x00236170` | Full stack | `12/12` ELF, `10/10` audit |

### 4.3 Combined ELF Symbol Diff (Batch 2 → Batch 3)
- Added symbols: **`[]`** · Removed symbols: **`[]`** (`1,291 -> 1,291`).
- Changed sizes: **only `configureMAVLinkOutputMessagesIntervals` (`72 -> 96 B`, `+24 B`)** — exact match to `.bin` delta!
- Staged artifact: `tempfiles/phase_decoupling_b3/betaflight_ARIESV3.bin` (`175,468 B`, SHA-256 `732550d77b4cdb61dceb62b47e4652c0c1fb3c9e83048e8027cf8d31c7b28045`).

---

## 5. 10-Point Silicon Invariant Audit Results (`combined_dual_usb_full`)

1. Git Branch Check: **PASS** (`optimization/hardware-decoupling`)
2. Target ELF Existence: **PASS** (`obj/main/betaflight_ARIESV3.elf`)
3. Total Binary Footprint: **PASS** (`213,350 / 247,808 B`, headroom `34,458 B`)
4. Execution Origin: **PASS** (`0x00202000`)
5. Compressed Opcode (RVC) / M-ext / FPU: **PASS** (`0` detected)
6. Float Math Precision: **PASS** (`0` double-precision float helpers)
7. Trap Vector Alignment: **PASS** (`0x00202140`, 64-byte aligned)
8. PG Registry Bounds: **PASS** (`1,176 B`, `0 B` delta)
9. SRAM Upper Bound Ceiling: **PASS** (`_end = 0x00236170 <= 0x0023E800`)
10. Binary Output Check: **PASS** (`175,468 B` verified against ELF; `eepromData = 8,192 B`, `_stack_size = 0x2000`)

---

## 6. Retrospective & 0–10 Decision Scoring Rubric

| Decision | Score (0–10) | Technical Justification |
| :--- | :---: | :--- |
| Fail-fast `HD3-01` `UART1` conflict gate in `device_registry.mk` | 10/10 | Prevents silent ER8/SiK pin collision at parse time before compiling a single file. |
| Exact 1-function ELF diff (`+24 B`) for `HD3-08` | 10/10 | Proves zero collateral change across the entire firmware while protecting `HEARTBEAT` discovery. |
| Keeping `USE_SERIALRX` framework on `ARIES_RX=none` | 9.5/10 | Avoided invasive `#ifdef` churn in `src/main/rx/rx.c` while still stripping `rx/crsf.c` completely (`-3.2 KB` `.bin`). |
| Full `sbusFrameData` `memset` (`HD3-03` + `B3-NEW-01`) | 9.5/10 | Eliminates both stale `done`/`position` and stale `lastByteAtUs` in one atomic reset. |

- **What went well:** Cross-compiling `ARIES_RX=none` immediately caught `DEFAULT_RX_FEATURE`, `rxResetLinkMetrics`, and `common_pre.h` `-Werror` redefinition; zero regressions across `69/72` host suites and all 5 firmware builds.
- **What could be better / honest limits:** Live ER8 CRSF (`UART1`), SiK `57600` (`UART1`), and `HD3-08` warm-boot `extra2_rate=0` hardware checks wait until peripherals are attached (bare-board dual-USB MSP + MAVLink v2 heartbeat discovery is testable right now).

---

## 7. Bare-Board Physical Silicon Capture (`com9_20261221_170858_proxy.log`)

- **Capture:** `tempfiles/com9_20261221_170858_proxy.log` (`5,866` lines, `17:08:58.736 → 17:10:31.708`, `93.0 s`, bare ARIES v3.0 board with no external sensors attached).
- **Verified Build:** `MSP_BUILD_INFO` confirmed `Dec 21 2026 17:05:39`, commit `b3cb334` (`ARV3` / `ARIESV3`) across both boots.
- **Health (`43/43` `[DECODED HBHEX]` samples, `ok=1`):**
  - Boot 1 (`ms 4013..49088`, `22` samples): `maxLoopUs = 2,318 µs`, `minSp = 0x00235DF0`, `i2c0Err = 73..1,010`.
  - Boot 2 (`ms 2008..43272`, `21` samples): `maxLoopUs = 2,320 µs`, `minSp = 0x00235DF0`, `i2c0Err = 32..889`.
  - `0` `[BAD CRC]`, `0` `[T2FRZ]`, `0` `[TRAP]`, `0` `[PANIC]`, `0` `[STALL]`, `0` `[STRAY 0x02]`, `u1Err=0`, `u2Err=0`, `i2c2Err=0`, `spi3=0`.
- **Dual-USB & Save/Reboot:** `723` TX MSP commands + `1,100` MAVLink v2 frames (`180` `#0` `HEARTBEAT`, plus `#1`, `#2`, `#22`, `#30`, `#35`, `#74`, `#77`, `#147`, `#148`, `#253`). Aircraft Name `"GregorCantor"` and Pilot Name `"Cantor"` persisted across `MSP_EEPROM_WRITE` (`250`) + `MSP_REBOOT` (`68`).
- **Expected bare-board observations:** `7` normal `[MSP REJECT]` queries, `sensors=0x0` (`114` replies), `[M10]` all zero, `[RX1]` `crsf=0`, `[INA219]` `I2C_ERROR reads_ok=0`. ER8/SiK wire checks remain pending HW.
