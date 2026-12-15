# Phase 10 M10 follow-up: configuration capacity and firmware size

## 1. Traceability

2026-12-13, branch `optimization/m10-gps-betaflight-test`, base commit `d7f8c1a1b`, ARIESV3 THEJAS32 at 100 MHz. See the [approved test plan](m10_size_integrity_unit_test_plan.md), [previous M10 bench build](phase_10_m10_ist8310_compass_bench.md), [size audit](../../knowledgebase/codebase_evaluations/20_EVAL_ARIES_SIZE_OPPORTUNITIES.md), and [optimization phase plan](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md).

## 2. Outcome

The M10 BENCH binary dropped from 188,724 to 184,464 bytes, a saving of 4,260 bytes. The linked footprint dropped from 218,202 to 218,030 bytes after restoring the 8,192-byte configuration store. These figures use the same profile and thin probe flags. The application stack is 8,192 bytes, and the gap above retained configuration is 32 bytes. Physical verification is pending.

## 3. Test rationale

- The CLI test registers real signed and unsigned 32-bit parameter fields and sends valid decimal settings through the public setter. It verifies exact values at the endpoints and exercises a plus sign, whitespace, and leading zeros. Incorrect conversion would change values supplied by the Configurator settings path.
- The same test sends malformed values, signed and unsigned overflow, and negative unsigned input. Rejected writes must leave the prior settings intact. A wrapped setting could otherwise be accepted and retained through boot.
- The configuration test serializes representative names, gains, rates, and a mode setting, resets working parameter groups, and reloads from retained storage. A corrupted record must fail validation. The test exercises persistence without assuming the size of the live parameter payload from the ELF registry size.
- The ELF checks read the size and address of `eepromData`, confirm it lies inside `.noinit`, and check the stack boundary and guard. BSS totals can hide an undersized retained buffer. The ELF must also omit both 64-bit CLI conversion entry points and pass the opcode and ABI checks.

## 4. Implementation rationale

- `CONFIG_IN_RAM` now has an 8 KiB reservation and matching build guard. The parameter group schema, serializer, and linker stack reservation keep their existing contracts. The new link places the retained data at a different address, so the bench operator should save a settings backup before changing images. Warm reset within the same image is covered by tests.
- The shared CLI setter consumes decimal digits into a 32-bit magnitude and checks the overflow threshold before multiplication. It applies the configured signed or unsigned range before writing. The signed field still uses symmetric limits, so `INT32_MIN` falls outside its widest configured range. Negative unsigned input is rejected even with leading whitespace.
- The preceding source review covered the VEGA [startup](../../lib/vega-sdk/vega-sdk/bsp/common/crt.S) and linker layouts for [STM32](../../src/platform/STM32/link/stm32_flash.ld) and [ESP32-C5](../../src/platform/ESP32/link/esp32c5.ld). The ARIES linker already separates the retained region, startup zeroing, and reserved stack.

## 5. Verification and artifact

- Build: `make TARGET=ARIESV3 ARIES_M10_GPS_BENCH=1 ARIES_PROBE_DEBUG=1 ARIES_DEV_LOGGING=0 -j4`. Output is [184,464-byte BIN](../../tempfiles/phase_10/betaflight_ARIESV3_m10_size_integrity.bin) and [319,708-byte ELF](../../tempfiles/phase_10/betaflight_ARIESV3_m10_size_integrity.elf). Binary SHA-256 is `9d6b14a016884a12879c3aff4d495e85ae5d856e08087a7568c2d3da2a454a41`.
- The host run covered every `aries_*_unittest.cc` target plus `test_scheduler_unittest` using `make -C src/test -j4 -k`. Forty-seven suites passed on the first run. The migration suite still expected 4,096 bytes in two assertions. After updating those expectations, the focused rerun passed 13/13, bringing the total to 48/48 suites and 696 cases. The shared `make -C src/test test_cli_unittest` suite passed 25/25.
- `ARIES_EXPECT_M10_PROBE=1 ARIES_EXPECT_M10_MAG=1 python3 -m unittest src/test/unit/aries_elf_invariants_unittest.py src/test/unit/aries_com_proxy_unittest.py src/test/unit/aries_build_verify_script_unittest.py -v` passed 26/26, including 12 ELF checks.
- `bash src/test/unit/aries/build_verify.sh` passed 10/10. Linked `size` output was `183754 708 33568 218030` for text, data, BSS, and total. The map end minus origin is 218,032 bytes, including two bytes of section alignment.
- For the physical check, save a settings backup and flash the staged BIN from the host. Connect Configurator over the serial proxy in Manual mode and check that it identifies `ARV3`. Verify that a harmless setting survives Save and Reboot, that `[HBHEX]` resumes, and that `[M10]` RX and NAV counters climb when the module is streaming. Check the compass readings and share the serial capture, including any trap, stall, or GPS gap. The earlier GPS dropout remains open.

## 6. Ten point silicon audit

| Check | Result |
| --- | --- |
| 1. Branch | `optimization/m10-gps-betaflight-test` accepted |
| 2. ELF existence | Staged ELF present |
| 3. SRAM footprint | 218,030 / 247,808 bytes by `size`, 29,778 bytes free |
| 4. Entry | `0x00202000` |
| 5. Opcode audit | 0 RVC, 0 hardware M, 0 hardware FPU instructions |
| 6. Precision helpers | 0 double precision helpers |
| 7. Trap vector | `0x00202140`, 64-byte aligned |
| 8. Parameter storage | 1,148-byte registry and 8,192-byte `eepromData` inside `.noinit` |
| 9. End and stack | `_end=0x002373b0` within `0x0023e800`. Stack is 8,192 bytes with 32-byte guard |
| 10. ELF and BIN pairing | Extracted ELF image matches the 184,464-byte BIN |

## 7. Retrospective and scoring

| Decision | Score | Rationale |
| --- | --- | --- |
| Restore 8 KiB configuration capacity | 10/10 | Matches the workspace requirement and is verified by the linked symbol as well as host tests. |
| Check the reserved stack with the linker symbols | 10/10 | Directly measures the capacity and guard that startup uses. |
| Replace the CLI conversions while keeping signed and unsigned range checks | 9/10 | The 64-bit parsers and their division and modulo helpers left the image. The remaining physical check covers the serial path and warm reset. |
| Compare the same M10 BENCH profile | 10/10 | Separates code savings from the additional configuration allocation without attributing savings to removed features. |

The prior ELF test inferred EEPROM capacity from BSS size, which could pass with a 4 KiB retained buffer. Checking the named symbol catches that discrepancy. The existing CLI and configuration tests gave a baseline for valid behavior before changing the parser.
