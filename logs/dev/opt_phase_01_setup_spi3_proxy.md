# Optimization Phase 01 Verification Log: `SPI3` Base Reconciliation, Branch Guard, `com_proxy.py` & `17m24s` Silicon Soak

## 1. Header & Traceability
- **Phase ID:** Optimization Phase 01 (Setup, `RF-05` `SPI3` Base Fix, Audit Branch Guard & Host-Offloaded Proxy Tooling)
- **Date / Timestamp:** `2026-12-05` (`11:35` – `15:37` IST)
- **Active Branch:** `optimization/nidar-v2-2-footprint-and-nav` (branched from `rebuild-after` @ `6dca1e477`; planning baseline commit `d5eed8161`)
- **Target Silicon:** C-DAC ARIES v3.0 (THEJAS32 SoC / VEGA ET1031 RISC-V RV32IM @ 100 MHz, 242 KB usable SRAM @ `0x00202000..0x0023E7FF`, 0 RVC)
- **Plan & Knowledgebase References:**
  - [`knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md`](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md)
  - [`knowledgebase/optimization/02_HARDWARE_BUSES_PINS_AND_SILICON_CONSTRAINTS.md`](../../knowledgebase/optimization/02_HARDWARE_BUSES_PINS_AND_SILICON_CONSTRAINTS.md)
  - [`knowledgebase/optimization/03_NIDAR_VER_2_2_BOM_AND_SYSTEM_DOSSIER.md`](../../knowledgebase/optimization/03_NIDAR_VER_2_2_BOM_AND_SYSTEM_DOSSIER.md)
  - [`knowledgebase/optimization/05_DEBUG_PROBE_PRUNING_AND_PROXY_OFFLOAD_RECIPE.md`](../../knowledgebase/optimization/05_DEBUG_PROBE_PRUNING_AND_PROXY_OFFLOAD_RECIPE.md)
  - [`knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md`](../../knowledgebase/CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md)
- **Modified / Added Files:**
  - [`src/platform/ARIES/include/platform/bsp_thejas32.h`](../../src/platform/ARIES/include/platform/bsp_thejas32.h)
  - [`src/test/unit/aries/build_verify.sh`](../../src/test/unit/aries/build_verify.sh)
  - [`src/test/unit/aries_config_flash_unittest.cc`](../../src/test/unit/aries_config_flash_unittest.cc)
  - [`src/test/unit/aries_target_config_unittest.cc`](../../src/test/unit/aries_target_config_unittest.cc)
  - [`src/test/unit/aries_build_verify_script_unittest.py`](../../src/test/unit/aries_build_verify_script_unittest.py)
  - [`scripts/com_proxy.py`](../../scripts/com_proxy.py)
  - [`src/test/unit/aries_com_proxy_unittest.py`](../../src/test/unit/aries_com_proxy_unittest.py)

---

## 2. High-Level Executive Overview

Before applying deep SRAM cuts (`Phases 3–5`) or adding NIDAR Ver 2.2 peripherals (`Phases 6–10`), Optimization Phase 01 locked three foundational prerequisites without altering the `229,500 B` flight core footprint (`0 B` delta):
1. **Resolved `RF-05` (`SPI3` vs `SPI2` MMIO Base Ambiguity):** Added explicit per-controller base definitions (`THEJAS32_SPI0_BASE` .. `THEJAS32_SPI3_BASE`) in [`bsp_thejas32.h`](../../src/platform/ARIES/include/platform/bsp_thejas32.h) matching C-DAC's [`lib/vega-bsp/thejas32/include/platform.h`](../../lib/vega-bsp/thejas32/include/platform.h) (`SPI2 = 0x10200100`, `SPI3 = 0x10200200` for onboard `U5` `AT25SF161`).
2. **Enabled Branch-Safe 10-Point Silicon Audits:** Updated [`build_verify.sh`](../../src/test/unit/aries/build_verify.sh) to accept `optimization/nidar-v2-2-footprint-and-nav` while still rejecting `master` and unapproved branches, and verified the clean baseline on physical ARIES v3.0 silicon for **17m24s** (`36,038 / 36,038` MSP frames, `0` CRC errors, `230/230` `MSP_SET_MOTOR`).
3. **Delivered Host-Offloaded Proxy Debugger (`scripts/com_proxy.py`):** Built [`scripts/com_proxy.py`](../../scripts/com_proxy.py) (with per-run `scripts/proxy_logs/<port>_<YYYYMMDD_HHMMSS>/` session folders, stateful chunk-reassembled MSPv1/v2 CRC checks, `> 2.2 s` stall `deque(maxlen=64)` auto-dump, and `MSP_DEBUG` / `[HBHEX]` / `[T2FRZ]` / `mcause` / MAVLink decoders) in preparation for shrinking `aries_probe.c` in Phase 02.

> **Open Hardware Signoff Note:** Motors/ESCs were not wired during the [`com6_proxy_20261205_114405.txt`](../../tempfiles/com6_proxy_20261205_114405.txt) run; [`[PENDING CONFIRMATION 1..5]`](../../knowledgebase/optimization/03_NIDAR_VER_2_2_BOM_AND_SYSTEM_DOSSIER.md) remain open awaiting physical ESC/BOM bench logs.

---

## 3. Unit Test Design Rationales (Living Documentation)

### A. [`src/test/unit/aries_config_flash_unittest.cc`](../../src/test/unit/aries_config_flash_unittest.cc)
1. **`Test_01B_BspHeaderExplicitSpi0To3BaseMacros_MatchVegaBsp`**
   - **Condition Under Test:** Exported `THEJAS32_SPI0_BASE..THEJAS32_SPI3_BASE` macros, `THEJAS32_SPI_0_1_BASE`/`THEJAS32_SPI_2_3_BASE` aliases, `thejas32_spi_from_instance()`, and `THEJAS32_SPI(n)` stride in `bsp_thejas32.h`.
   - **AAA Layout:** Arrange by reading `bsp_thejas32.h` and mapping all 4 exported SPI base constants through `thejas32_spi_from_instance()`; Act by comparing against `0x10000600UL`, `0x10000700UL`, `0x10200100UL`, `0x10200200UL`, and `&THEJAS32_SPI(0..3)`; Assert 1-to-1 host array mapping and explicit `#define THEJAS32_SPI3_BASE 0x10200200UL` with `(((n) % 2) * 0x100)` stride.
   - **Expected Outcome:** Compiled Red before `bsp_thejas32.h` edit; Green after.
   - **Real-World Failure Consequence:** Writing JEDEC flash opcodes (`0x02`/`0x20`/`0x9F`) to `0x10200100` (`SPI2`) instead of `0x10200200` (`SPI3`) targets an unpopulated controller, failing onboard `U5` (`AT25SF161`) §8.39 logging.

2. **`Test_01C_PeripheralBaseNonCollision_I2c2VsTimer0_And_XipAddressBoundary`**
   - **Condition Under Test:** Non-aliasing between `THEJAS32_I2C2_BASE` (`0x10001000UL`), `THEJAS32_TIMER_BASE` (`0x10000A00UL`), unmapped XIP (`0x20000000UL`), and `SPI0` (`thejas32_host_spi[0]`).
   - **AAA Layout:** Arrange BSP bus bases; Act by comparing addresses and `thejas32_spi_from_instance((const void *)THEJAS32_SPI3_BASE)`; Assert disjoint MMIO space (`0x10000000UL <= addr < 0x20000000UL`) and zero fallback onto `SPI0`.
   - **Real-World Failure Consequence:** Prevents `I2CReg(2)` Timer 0 collisions (which corrupt monotonic `micros()` / PWM) and `0x20000000` XIP pointer dereference traps (`mcause = 5/7`).

### B. [`src/test/unit/aries_target_config_unittest.cc`](../../src/test/unit/aries_target_config_unittest.cc)
3. **`Test_OptimizationPhase1_BspBusBasesAndFreeGpioAllocationHeadroom`**
   - **Condition Under Test:** Explicit BSP bus bases, full 32-pin Port A partition (`10` active + `2` `LD1` High-Z `PA23..24` + `20` `OWNER_FREE` `PA9..21, PA25..31`), disjoint virtual Port B UART tags (`PB0..PB5` via `DEFIO_TAG_PIN` / `DEFIO_TAG_GPIOID`), and `build_verify.sh` branch policy.
   - **AAA Layout:** Arrange pin arrays from `io_def_generated.h`; Act by inserting into uniqueness sets and scanning `build_verify.sh`; Assert `32` unique `PA*` lines (`20` `OWNER_FREE`), `6` virtual `PB*` (`gpioid == 1`), `optimization/nidar-v2-2-footprint-and-nav` permitted, and `master` forbidden.
   - **Real-World Failure Consequence:** Protects `J9`/`J10` GPIO headroom (`PA16..21`, `PA25..31`) from accidental pin aliasing prior to Phase 6–7 sensor/RC wiring.

### C. [`src/test/unit/aries_build_verify_script_unittest.py`](../../src/test/unit/aries_build_verify_script_unittest.py)
4. **`test_01` – `test_04` (End-to-End `build_verify.sh` Contract):**
   - **Condition Under Test:** Real bash execution of `build_verify.sh` with mock `git` and RISC-V binutils (`size`, `readelf`, `objdump`) in `PATH`.
   - **AAA Layout:** Arrange temp executables and dummy `.elf`/`.bin` files; Act by running `bash src/test/unit/aries/build_verify.sh` across permitted branches (`rebuild`, `rebuild-after`, `temp/debug-probe-restore`, `optimization/nidar-v2-2-footprint-and-nav`), forbidden branches (`master`, `main`, `feature/random`), boundary sizes (`247,808 B` vs `247,809 B`), `_end` bounds (`0023e7ff` vs `0023e800`), entry points (`0x202000` vs `0x20000000`), and RVC opcodes (`c.li`); Assert exact pass/fail exit codes and audit diagnostics.
   - **Real-World Failure Consequence:** Ensures an accidental `master` build, `248 KB` ROM bootloader overwrite, or single 16-bit RVC instruction (`mcause = 2` trap) cannot pass CI/local build audits.

### D. [`src/test/unit/aries_com_proxy_unittest.py`](../../src/test/unit/aries_com_proxy_unittest.py)
5. **`test_01` – `test_07` (Host-Offloaded Proxy Debugger Contract):**
   - **Condition Under Test:** Per-run folder creation (`prepare_output_files`), split-chunk MSPv1 XOR & MSPv2 `CRC8_DVB_S2` (`0xD5`) reassembly (`cmd=116` `89 B` across 3 chunks), bad-CRC detection, `$M!`/`$X!` rejection naming, stray `0x02` detection (ignoring `0x02` inside valid payloads), `MSP_DEBUG` (`254`), `[HBHEX]`, `[T2FRZ]`, `mcause` trap decoding, MAVLink v1/v2 frame tagging, `> 2.2 s` stall `deque(maxlen=64)` dump + recovery, `--quiet-hex`, and `:stats`/`:ring`/`:debug`/`:clear`.
   - **Real-World Failure Consequence:** Eliminates the stateless chunk-splitting blind spot seen on `cmd=116` in `com9_betaflight_proxy.py` and provides zero-SRAM-cost wire diagnostics for Phase 2 probe slimming.

---

## 4. Code Implementation Rationales

1. **`THEJAS32_SPI0..3_BASE` Definitions ([`bsp_thejas32.h`](../../src/platform/ARIES/include/platform/bsp_thejas32.h)):**
   - Cross-checked [`lib/vega-sdk/vega-sdk/bsp/include/spi.h`](../../lib/vega-sdk/vega-sdk/bsp/include/spi.h), [`lib/vega-sdk/vega-sdk/bsp/include/config.h`](../../lib/vega-sdk/vega-sdk/bsp/include/config.h), [`lib/vega-bsp/thejas32/include/platform.h`](../../lib/vega-bsp/thejas32/include/platform.h), STM32 [`10_STM32_BUS_SPI_HW.md`](../../logs/hardware_inspection/10_STM32_BUS_SPI_HW.md), and ESP32 [`21_ESP32_BUS_SPI_I2C.md`](../../logs/hardware_inspection/21_ESP32_BUS_SPI_I2C.md) prior to editing.
   - Defined `THEJAS32_SPI0_BASE` (`0x10000600UL`), `THEJAS32_SPI1_BASE` (`0x10000700UL`), `THEJAS32_SPI2_BASE` (`0x10200100UL`), and `THEJAS32_SPI3_BASE` (`0x10200200UL`) while aliasing `THEJAS32_SPI_0_1_BASE` -> `SPI0` and `THEJAS32_SPI_2_3_BASE` -> `SPI2` so all existing `THEJAS32_SPI(n)` callers and unit tests stay 100% compatible.
2. **Branch Audit Guard ([`build_verify.sh`](../../src/test/unit/aries/build_verify.sh)):**
   - Added `optimization/nidar-v2-2-footprint-and-nav` explicitly to the Audit 1 allowlist while leaving `master` strictly disallowed.
3. **Host Proxy Offload ([`scripts/com_proxy.py`](../../scripts/com_proxy.py)):**
   - Kept [`scripts/com9_betaflight_proxy.py`](../../scripts/com9_betaflight_proxy.py) untouched for backward compatibility.
   - Built `StreamFrameTracker` with `CRC8_DVB_S2` (`0xD5`, matching [`src/main/common/crc.c`](../../src/main/common/crc.c)) and `MSP_CMD_NAMES` verified against [`msp_protocol.h`](../../src/main/msp/msp_protocol.h) and [`msp_protocol_v2_betaflight.h`](../../src/main/msp/msp_protocol_v2_betaflight.h).
   - Added `prepare_output_files()` creating `scripts/proxy_logs/<port>_<YYYYMMDD_HHMMSS>/` on each run, a `0.25 s` `stall_watchdog_loop()`, `--quiet-hex`, and `:stats`/`:ring`/`:debug`/`:clear`.

---

## 5. Expected vs. Actual Outputs

| Verification Check | Command | Expected Output | Actual Captured Output | Variance |
| :--- | :--- | :--- | :--- | :---: |
| **Phase 1 Build Script Tests** | `python3 -m unittest src/test/unit/aries_build_verify_script_unittest.py -v` | `4/4` PASS | **`4/4` OK** (`2.299s`) | `0` |
| **Host Proxy Tests** | `python3 -m unittest src/test/unit/aries_com_proxy_unittest.py -v` | `7/7` PASS | **`7/7` OK** (`0.012s`) | `0` |
| **Full ARIES + Scheduler C++ Suites** | `make -C src/test -j4 $TARGETS` (`32` suites incl. updated `aries_config_flash` & `aries_target_config` `14/14`) | `32/32` suites PASS | **`32/32` PASS (`exit 0`)** | `0` |
| **RISC-V Clean Firmware Build** | `make TARGET=ARIESV3 clean && make TARGET=ARIESV3 -j4` | `229,500 B` ELF (`0 B` delta), `195,108 B` `.bin` | `text=194,540 data=568 bss=34,392` = **`229,500 B`**, `.bin = 195,108 B` | **`0 B`** |
| **ELF Structural Invariants** | `python3 src/test/unit/aries_elf_invariants_unittest.py -v` | `10/10` OK | **`10/10` OK** (`0.604s`) | `0` |
| **10-Point Silicon Audit** | `./src/test/unit/aries/build_verify.sh` | `10/10` PASS | **`10/10` PASS** (`18,308 B` headroom) | `0` |
| **Physical Silicon Soak (`COM6`)** | Flashed `tempfiles/betaflight_ARIESV3.bin` (`Dec 5 2026 11:35:46`) via Configurator WS proxy | Stable handshake & zero traps | [`com6_proxy_20261205_114405.txt`](../../tempfiles/com6_proxy_20261205_114405.txt): **`17m24s`**, **`36,038 / 36,038` MSP**, **`0` TX/RX bad CRC**, `0.180 s` max RX gap, **`230/230` `MSP_SET_MOTOR`** (`M1..M4` up to `2000 us`), `U5` `1f:86:01` | `0` errors |

---

## 6. 10-Point Silicon Invariant Audit Results

| Audit # | Check | Result | Measured Value |
| :---: | :--- | :---: | :--- |
| **1/10** | Git Branch Check | **PASS** | `optimization/nidar-v2-2-footprint-and-nav` |
| **2/10** | Target ELF Existence | **PASS** | `obj/main/betaflight_ARIESV3.elf` |
| **3/10** | Total Binary Footprint (`<= 247,808 B`) | **PASS** | `229,500 / 247,808 B` (`18,308 B` headroom) |
| **4/10** | Execution Origin Address | **PASS** | `0x00202000` |
| **5/10** | Compressed Opcode (`RVC`) Count | **PASS** | `0` instructions (`grep c. == 0`) |
| **6/10** | Double-Precision Soft-Float Helpers | **PASS** | `0` helpers (`__adddf3`/`__muldf3`/`__subdf3`/`__divdf3`) |
| **7/10** | Trap Vector Alignment | **PASS** | `0x00202140` (`64`-byte aligned) |
| **8/10** | Parameter Group Registry Bounds | **PASS** | `1,092 B` |
| **9/10** | SRAM Upper Bound Ceiling (`<= 0x0023E7FF`) | **PASS** | `_end = 0x0023a080 <= 0x0023E7FF` |
| **10/10** | Binary Output Image | **PASS** | `obj/main/betaflight_ARIESV3.bin` (`195,108 B`, staged in `tempfiles/betaflight_ARIESV3.bin`) |

---

## 7. Retrospective & 0 to 10 Decision Scoring Rubric

| Decision / Action | Score (0–10) | Technical Justification |
| :--- | :---: | :--- |
| **Adding explicit `THEJAS32_SPI0..3_BASE` while keeping `THEJAS32_SPI_2_3_BASE` aliases (`bsp_thejas32.h`)** | **10/10** | Resolves `RF-05` (`0x10200200UL` vs `0x10200100UL`) cleanly with zero churn to existing `THEJAS32_SPI(n)` callers and `0 B` binary delta. |
| **Testing `build_verify.sh` via mocked `PATH` shims (`aries_build_verify_script_unittest.py`)** | **9.5/10** | Exercises the real bash audit logic across branch rules, exact `247,808 B` / `0x0023E7FF` boundaries, and RVC detection instead of fragile regex-only file checks. |
| **Building stateful `StreamFrameTracker` + per-run folders in `scripts/com_proxy.py`** | **9.5/10** | Directly solves the split-chunk `cmd=116` parsing limitation observed in `com6_proxy_20261205_114405.txt`, organizes logs cleanly in `proxy_logs/`, and establishes host-side `MSP_DEBUG` / `[HBHEX]` / `[T2FRZ]` / stall diagnostics ahead of Phase 2. |
| **Refusing to hardcode unconfirmed ESC/BOM parameters (`[PENDING CONFIRMATION 1..5]`)** | **10/10** | Confirmed critical when user clarified motors/ESCs were disconnected during `com6_proxy_20261205_114405.txt`, preventing premature `400 Hz` vs `50 Hz` ESC assumptions. |

### Deep-Dive Critique
- **What Went Wrong Previously:**
  1. `bsp_thejas32.h` lacked `THEJAS32_SPI3_BASE` (`0x10200200UL`), and `aries_target_config_unittest.cc` had an unused stale `GET_PIN_NUM` macro assuming 16-bit port shifts (`<< 16`) instead of `io_def.h`'s `DEFIO_TAG_PIN()` / `DEFIO_TAG_GPIOID()`.
  2. `com9_betaflight_proxy.py`'s stateless per-chunk parser missed MSP frames split across 64 B USB/TEXT boundaries (producing false mismatch counts on `cmd=116` until full-stream reconstruction proved `36,038 / 36,038` parity).
- **What Could Have Been Done Better:**
  - Using `DEFIO_TAG_PIN` / `DEFIO_TAG_GPIOID` in `aries_target_config_unittest.cc` from the start avoids port-bitshift mismatches; additionally, `scripts/proxy_logs/` should be kept clean/gitignored or redirected via `--log-dir tempfiles/` during bench captures.
- **What Were the Good Parts:**
  - Strict TDD caught the missing `THEJAS32_SPI0..3_BASE` declarations and `build_verify.sh` branch failure in Red state first, `0 B` binary parity (`229,500 B`) held cleanly, and physical silicon sustained `36,038` MSP transactions over `17m24s` with zero errors.
