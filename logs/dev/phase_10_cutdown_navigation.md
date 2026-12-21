# Combined navigation cutdown build

## 1. Overview

Branch `optimization/navigation` at base `8a803ee83`. The opt-in ARIES v3 build links Configurator MSP and MAVLink, both assisted holds, waypoint mission upload and execution, RTL, and the SPI3 recorder and download path. CLI, Blackbox, and the thin development probe are off. The image keeps the INA219, M10/IST8310, ICM-42688P, BMP388 and CRSF bench selection, plus its existing ADS1015 paths. Final competition hardware selection and physical verification are pending. [Approved test plan](phase_10_cutdown_test_plan.md) · [Footprint audit](../../knowledgebase/codebase_evaluations/27_EVAL_COMPETITION_FOOTPRINT_FOLLOWUP.md)

## 2. Test design

- The cutdown MSP fixture exercises ordinary and out-of-range failsafe mode values through `MSP_SET_FAILSAFE_CONFIG` and reads them back. The table carries the same numeric bounds with its string pointers removed. Existing Configurator fixtures cover API negotiation, motor and sensor replies, armed save rejection, disarmed save and reboot.
- The barometer contract exercises the production cutdown conversion at every integer pressure from 30,000 through 125,000 Pa and at the standard-pressure zero point. It checks monotonicity and a 2 cm comparison bound against the existing formula. The existing bus fixtures still check rejected reads and invalid samples. A separate host sweep with the firmware math optimization setting measured a 0.531 cm maximum absolute difference over that range.
- Existing mission, capture, hold-rate, transport and logger suites cover protocol/frame handling, failed and partial mission transactions, resume/abort, rescue sequencing and persistent record retrieval logic. None substitutes for physical timing, hold-accuracy, or flight testing.

## 3. Implementation and scope

- `ARIES_CUTDOWN=1` selects six stored mission entries, one MSP port, lean MSP, the existing disabled-target feature gates, and selective out-of-line compilation for streambuf and vector. It preserves existing MAVLink signing behavior.
- CLI lookup catalogs keep their counts and omit unneeded strings in this profile. RC waypoint capture remains available and drops its OSD-only message formatting. The ARIES trap handler replaces the unused generic STM32 fault entry and three unused configuration groups are omitted. The serial DMA group is independent of the ARIES UART device driver.
- Reused the existing paired sine/cosine and atan approximation for heading and braking math. The pressure conversion uses a normalized logarithm series and a reduced exponential series; the BMP388 timing constants use integer powers of two. SPI/I2C register definitions, motor output, shutdown path, stack and retained configuration reservations were preserved.
- The VEGA SDK and STM32/ESP32 SPI and I2C references were consulted for hardware context. The cutdown leaves their peripheral contracts and the ARIES bus ownership unchanged.
- Optional MAVLink metadata pruning, removal of extra mission command families, the dedicated radio topology, and battery-backend replacement remain out of this image.

## 4. Build and measured output

```sh
make TARGET=ARIESV3 ARIES_FLIGHT_MODE=BENCH_DUAL_USB ARIES_INA219_VBAT=1 \
  ARIES_M10_GPS_BENCH=1 ARIES_BENCH_CLI=0 ARIES_DEV_LOGGING=0 ARIES_NAV=1 \
  ARIES_PROBE_DEBUG=0 ARIES_CUTDOWN=1 -j5
./src/test/unit/aries/build_verify.sh tempfiles/phase_10/cutdown.elf
ARIES_EXPECT_M10_MAG=1 python3 src/test/unit/aries_elf_invariants_unittest.py -v
```

| Check | Result |
| --- | --- |
| First source cut, with original pressure conversion | `1,824 B` over the stock SRAM cap |
| Final load payload | [206,832 B BIN](../../tempfiles/phase_10/cutdown.bin), paired [331,904 B ELF](../../tempfiles/phase_10/cutdown.elf) |
| True SRAM placement | `246,656 B` at `0x00202000`; `_end=0x0023E380`; `1,152 B` below `247,808 B` |
| Prior lean combined comparison | `19,248 B` less than its `265,904 B` placement |
| ELF and script tests | `12/12` ELF checks and `10/10` build audits; zero RVC, M-extension, hardware FPU and double-precision helpers |
| Focused C/C++ host regressions | `286` distinct cases passed across 13 suites, including the real numeric-only MSP catalog and the cutdown barometer conversion. The flight-plan regression used the existing GCC C++ compatibility define `-D_Static_assert=static_assert`. |
| Python host regressions | `20/20` build-verifier and COM proxy tests |
| Physical verification | Pending user flash. The default artifact is paired under `obj/main` and the named candidate is under `tempfiles/phase_10`. |

## 5. Ten build checks

| Check | Result |
| --- | --- |
| Branch | Approved named branch `optimization/navigation` |
| ELF | Present and readable |
| Footprint | Linker limit passes, with two additional bytes of placement alignment beyond the section sum |
| Entry | `0x00202000` |
| Opcode audit | Zero compressed and forbidden hardware math instructions |
| Float library | No double helpers |
| Trap alignment | `0x00202140`, 64-byte alignment |
| Parameter-group registry | `1,232 B` registry, original 8 KiB retained store |
| SRAM upper bound | `_end=0x0023E380` at or below `0x0023E800`, original 8 KiB stack |
| Binary consistency | The staged `.bin` matches the ELF load bytes |

## 6. Retrospective and next hardware check

- **9/10, opt-in profile:** Builds the requested features within the static cap while preserving the regular profiles. The remaining static margin is `1,152 B`.
- **9/10, catalog and unused module cuts:** Existing Configurator packet paths are kept. Verify an existing board tune survives save/reboot and the migration of omitted groups.
- **8/10, numeric changes:** Host accuracy and current ELF checks pass. Verify real loop timing, gyro/barometer status and hold/RTL behavior on the board before competition use.

The user flashes manually. On the bench, check the LED heartbeat and absence of fatal trap output, a valid `ARV3` Configurator handshake, Mission Planner heartbeat/telemetry on the shared link, sensor and receiver views, battery reading, mode availability and Save/Reboot. The thin probe emits no `[HBHEX]` marker in this build. Test mission upload and log retrieval before any flight validation.
