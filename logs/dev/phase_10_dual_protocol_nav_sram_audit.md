# Dual-protocol navigation SRAM audit verification

## 1. Traceability and result

`optimization/navigation` at `4aa2c407d` and the existing working-tree navigation flags. This read-only firmware audit follows the earlier integration and competition navigation work. It makes no change to the development phase or the hardware verification status. [Roadmap](../../knowledgebase/optimization/06_10_PHASE_IMPLEMENTATION_PLAN.md) · [Detailed audit, all build variants, and opportunity ledger](../../knowledgebase/codebase_evaluations/25_EVAL_DUAL_PROTOCOL_NAV_SRAM.md)

## 2. Host test coverage

Seven existing suites passed all 109 tests. They cover profile isolation, lean MSP handshake, saved-profile recovery and dual USB framing, Mission Planner parameter responses, navigation scheduling and data flow, logger recovery, target configuration, and MAVLink mission transfer. The audit reused these tests to check the current working-tree paths. A future firmware patch needs content-level Configurator read/write replay on its new profile and an approved bench test plan before changing compatibility behavior.

## 3. Implementation scope

The changes consist of this verification record, the evaluation node, and cross-references. Firmware code, Makefiles, schemas, drivers, test source and flash outputs stay at their pre-audit versions. All build flags used for comparison were command-line or temporary audit inputs. The normal SRAM limit remained active.

## 4. Expected and observed output

| Check | Expected observation | Observed |
| --- | --- | --- |
| Full USB dual protocol, navigation enabled | Reproduce the previous over-cap reference | **26,192 B** over |
| Lean USB dual protocol with current bench hardware choices | Smaller placement, both transports still compiled | **18,096 B** over, **8,096 B** reduction |
| Combined hardware and profile comparison | Determine the smallest tested USB profile retaining both transports and RC | **16,880 B** over, **9,312 B** reduction. Alternative device settings require validation |
| UART1 telemetry routing | Quantify a transport experiment with UART1 unclaimed by RC | **10,512 B** over with RC excluded, so unsuitable as a complete candidate |
| Existing focused host tests | Pass the seven suites listed in the evaluation | **109/109** cases passed |

## 5. Target invariant status

| Gate | Evidence |
| --- | --- |
| Branch | Actual branch `optimization/navigation`. Legacy `build_verify.sh` has no allowlist entry for it |
| SRAM origin | Map starts at `0x00202000` |
| Linked SRAM cap | **Fail** for all complete combined navigation experiments |
| ROM reserve | Stock linker region and ceiling retained |
| Configuration store | Attribution map and symbol table retain `8,192 B` `eepromData` |
| Stack | Attribution map reserves `8,192 B` and a 32-byte guard |
| Trap entry | Attribution map places it at `0x00202140` |
| RV32I/ILP32 multilib | Stock linker map resolves `rv32i_zicsr_zifencei/ilp32` libraries |
| Opcode and linked-image audit | Release verification is pending a valid linked image |
| Binary and silicon check | No flash package or hardware run produced by this audit |

## 6. Retrospective and scoring

Independent flag links are **10/10** for measuring actual static placement. Attribution-only ELF inspection is **9/10** for locating work, with linked deltas still required for each source change. Counting a receiver-less transport build as a finished flight profile is **0/10**. The [evaluation node](../../knowledgebase/codebase_evaluations/25_EVAL_DUAL_PROTOCOL_NAV_SRAM.md#4-priorities-verification-and-decision-scores) scores the proposed work and lists the corresponding verification gates.
