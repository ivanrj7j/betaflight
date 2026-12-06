# ARIESV3 audit batch 1 — Memory, runtime, and build

2026-12-06 · `optimization/nidar-v2-2-footprint-and-nav` · source baseline `792c06633`

## 1. Scope and evidence

Reviewed the linker layout, startup and trap paths, H19 interrupt-state handling, timebase and warm reset, stack monitoring, PID scheduling, and the firmware verification entry points. Inspected the four existing Phase 10 ELF/BIN pairs. The runtime load assumed one ARIESV3 controller with default PWM, its 8 kHz gyro input and 1 kHz requested PID cadence, plus simultaneous scheduler and peripheral service. Target timings were derived from source where no physical measurement was available. [Boot and core plan](../../PLAN/01_BOOT_LINKER_AND_CORE_PRIMITIVES.md) · [Build and memory plan](../../PLAN/02_BUILD_SYSTEM_AND_MEMORY_OPTIMIZATION.md) · [Phase 10 artifact matrix](opt_phase_10_spi3_flight_logger_and_signoff.md#2-verified-4-pair-deliverable-matrix--audit-results)

## 2. Findings

| ID | Priority and evidence | Trigger, behavior, and impact | Remediation and verification case |
| --- | --- | --- | --- |
| RUN-1 | High · current configuration paths · source trace | The 1 kHz guard checks the compile-time default. The BENCH CLI and MSP accept `pid_process_denom=1`, and runtime validation takes the continuous-update branch for default PWM without applying a minimum divider. On reboot, the gyro/PID initialization consumes the configured value. An 8 kHz gyro can therefore request an 8 kHz PID loop on the soft-float target, with a 125 µs interval below the documented PID time budget alone. [Static guard](../../src/platform/ARIES/target/ARIESV3/config.h#L19) · [CLI](../../src/main/cli/settings.c#L1309) · [MSP](../../src/main/msp/msp.c#L3495) · [PWM default](../../src/main/pg/motor.c#L76) · [Runtime validation](../../src/main/config/config.c#L747) · [Gyro/PID init](../../src/main/fc/init.c#L728) | Enforce the cap in startup validation using the runtime gyro rate. Exercise saved values below the cap with continuous PWM and verify the effective scheduled cadence. |
| RUN-2 | High · verifier · host-reproduced | The shell verifier searches for the text `c.` in default disassembly. With the 16-bit encoding `4501` rendered as `li a0,0`, the existing mock-binutils harness returned exit 0 and Audit 5 printed zero compressed instructions. The independent ELF suite checks widths, but the standalone script can give a false pass. [Shell check](../../src/test/unit/aries/build_verify.sh#L77) · [Mock input checks `c.li`](../../src/test/unit/aries_build_verify_script_unittest.py#L166) · [Width-based ELF check](../../src/test/unit/aries_elf_invariants_unittest.py#L164) | Check instruction width and reject prohibited ISA extensions as part of the same release audit. Exercise aliased and explicit renderings of the same opcode. |
| RUN-3 | Medium · verifier · host-reproduced | Audit 10 accepts a missing BIN and validates an existing BIN by reporting only its size. Omitting it in the existing harness returned exit 0. Passing a specific ELF also provides no binding to a same-name stale BIN. The current default and staged BENCH binaries both have 167,488 bytes but different SHA-256 values, so size alone cannot identify either image. The explicit Phase 10 manifest records the staged file identities. [Shell artifact check](../../src/test/unit/aries/build_verify.sh#L142) · [Staged manifest](../../tempfiles/phase_10/SHA256SUMS) | For a release audit, require the matching BIN and verify it against the supplied ELF or a release manifest that binds the pair. Exercise missing and same-size mismatched BINs. |
| RUN-4 | Medium · staged MAVLink profiles · ELF-confirmed | The stack scanner computes usage for CLI or debug consumers and takes no action when the watermark is exhausted. In both staged `MAVLINK_ONLY` ELFs the scheduled task was one `ret` instruction. The 32-byte band protects layout at link time, with no runtime protection against a descending stack reaching `.noinit`. [Stack scanner](../../src/main/drivers/stack_check.c#L65) · [Scheduled task](../../src/main/fc/tasks.c#L630) · [Linker band](../../src/platform/ARIES/link/aries_v3.ld#L133) · [Existing stack audit](../../src/test/unit/aries_elf_invariants_unittest.py#L474) | Define an observable stack high-water threshold for all profiles and a safe response, then validate actual worst-case stack use including the shared trap stack. A post-overflow poll alone cannot contain a stack fault. |
| RUN-5 | Medium · warm reset · source trace | `systemReset()` jumps to `_start`. The ARIES timebase still reads free-running `mcycle`, and `cycleCounterInit()` leaves it alone. A warm reboot after the original grace period sets the boot-grace flag, then clears it on the first arming-status update once other conditions permit. It also lets the failsafe power-on monitoring check see the previous uptime. [Warm reset](../../src/platform/ARIES/system.c#L484) · [Counter initialization](../../src/platform/ARIES/system.c#L85) · [Boot flag](../../src/main/fc/init.c#L1049) · [Grace comparison](../../src/main/fc/core.c#L389) · [Failsafe start](../../src/main/fc/core.c#L909) | Measure startup-specific delays from the current firmware startup epoch. Check warm and cold boots with uptime before and after the thresholds. |

The linker also allows `_end == 0x0023E800` as an exclusive boundary, while Audit 9 rejects it. This is a smaller verification inconsistency. The currently staged images end well below both limits. [Linker assertion](../../src/platform/ARIES/link/aries_v3.ld#L158) · [Shell upper bound](../../src/test/unit/aries/build_verify.sh#L127)

## 3. Verification and silicon invariants

- Ran the existing ARIES scheduler integration, system time, and H19 atomic suites and the shared scheduler suite. All 66 cases passed. These suites check modeled MMIO, counter rollover, and scheduler decisions. Real interrupt timing, on-target stack high-water, and control-loop worst-case time were outside their evidence.
- `python3 -m unittest src.test.unit.aries_build_verify_script_unittest -v` passed all four checked-in cases. Two additional inputs were evaluated through that existing harness without changing it. Aliased 16-bit disassembly and absent BIN both returned exit 0. `sha256sum -c SHA256SUMS` verified eight staged files. Standard `readelf` and a read-only ELF instruction-width scan inspected the four staged pairs.

| Check | Observed result |
| --- | --- |
| Active branch | Permitted optimization branch. |
| ELF architecture and flags | Four ELF32 RISC-V images, all with flags `0x0`. |
| Execution origin | All four `0x00202000`. |
| Bootloader-safe occupied SRAM span | `195,520`, `196,688`, `142,912`, `143,888` bytes in manifest profile order. These spans include alignment through `_end` and leave `52,288`, `51,120`, `104,896`, `103,920` bytes below `247,808`. |
| RVC | Zero 16-bit instruction encodings within the mapped function ranges of all four staged ELFs. |
| RV32I multilib and hardware arithmetic | Active flags select `rv32i_zicsr`. Phase 10 release records report zero M-extension and FPU opcodes and no double-float symbols. |
| Trap alignment | `trap_entry = 0x00202140` in all four. |
| Stack reservation | All four reserve 8,192 bytes, with no on-target high-water reading from this audit. |
| Parameter group storage | Target uses `CONFIG_IN_RAM` and 4,096-byte EEPROM storage. The linker keeps `.noinit` separate and bounds the combined span. |
| Artifact identity | Eight staged files matched their manifest. `obj/main` and the staged BENCH BIN are distinct despite equal size. |

## 4. Decision scores

| Decision | Score | Basis |
| --- | --- | --- |
| In-SRAM linker layout | 8/10 | Sections and reserved stack fit in every staged ELF. The shell script and linker disagree at the exclusive endpoint. |
| H19 interrupt masking and nested state | 8/10 | The focused host suite passed and earlier silicon evidence is recorded. This audit had no physical interrupt captures. |
| Runtime control-loop rate ceiling | 3/10 | The default is constrained, while persisted overrides can bypass the cap. |
| Stack monitoring | 4/10 | Startup paints a dedicated stack, but two profiles remove the runtime observer and the band only establishes spacing. |
| Release verification and artifact identity | 4/10 | The manifest and independent ELF checker provide evidence. The standalone verifier gives false passes on two concrete inputs. |
| Warm reset and boot-relative timing | 5/10 | Reset shuts down PWM and reinitializes runtime state. Boot delays still use time from the original power-on. |

The first remediation priority is the runtime PID ceiling, followed by release verifier correctness. This Phase 10 audit added no firmware, test source, or firmware build and included no physical bench run. [Companion flight audit](phase_10_audit_batch_3_navigation_flight_control_failsafe.md)
