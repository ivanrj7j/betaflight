#!/usr/bin/env python3
"""
Test Suite: C-DAC ARIES v3.0 build_verify.sh Silicon Audit Script Specification
Target Silicon: C-DAC THEJAS32 SoC (VEGA ET1031 RISC-V RV32IM @ 100 MHz, 242 KB safe SRAM)

Methodology:
  Strict Test-Driven Development (TDD) - Step 1: Living Documentation.
  Exercises the real bash script src/test/unit/aries/build_verify.sh against
  controlled mock toolchain/git shims in PATH to verify:
    1. Audit 1 accepts active rebuild / optimization branches and rejects master/unknown branches.
    2. Audit 3 & Audit 9 enforce 247,808 B and the exclusive 0x0023E800 endpoint.
    3. Audit 5 rejects any 16-bit RVC compressed instruction (mcause=2 prevention).
"""

import os
import stat
import subprocess
import tempfile
from typing import Optional
import unittest


def find_repo_root() -> str:
    cur = os.path.abspath(os.path.dirname(__file__))
    for _ in range(6):
        if os.path.isdir(os.path.join(cur, "src", "platform", "ARIES")):
            return cur
        cur = os.path.dirname(cur)
    return os.path.abspath(".")


REPO_ROOT = find_repo_root()
BUILD_VERIFY_SH = os.path.join(REPO_ROOT, "src", "test", "unit", "aries", "build_verify.sh")


class AriesBuildVerifyScriptTest(unittest.TestCase):
    def _write_exec(self, directory: str, name: str, body: str) -> str:
        path = os.path.join(directory, name)
        with open(path, "w", encoding="utf-8") as f:
            f.write(body)
        os.chmod(path, os.stat(path).st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)
        return path

    def _run_build_verify(
        self,
        branch: str,
        size_bytes: int = 229500,
        entry_addr: str = "0x202000",
        sram_end_hex: str = "0023a080",
        objdump_asm: str = "  202000:\t00000013          \tnop\n",
        binary: Optional[bytes] = bytes(1024),
    ):
        with tempfile.TemporaryDirectory() as tmpdir:
            bin_dir = os.path.join(tmpdir, "bin")
            os.makedirs(bin_dir, exist_ok=True)
            elf_path = os.path.join(tmpdir, "betaflight_ARIESV3.elf")
            bin_path = os.path.join(tmpdir, "betaflight_ARIESV3.bin")
            with open(elf_path, "wb") as f:
                f.write(b"\x7fELFdummy")
            if binary is not None:
                with open(bin_path, "wb") as f:
                    f.write(binary)

            self._write_exec(
                bin_dir,
                "git",
                f"""#!/usr/bin/env bash
if [ "$1" = "branch" ] && [ "$2" = "--show-current" ]; then
    echo "{branch}"
    exit 0
fi
exit 1
""",
            )
            self._write_exec(
                bin_dir,
                "riscv32-esp-elf-size",
                f"""#!/usr/bin/env bash
echo "   text    data     bss     dec     hex filename"
echo " {size_bytes}       0       0  {size_bytes}   3807c $2"
""",
            )
            self._write_exec(
                bin_dir,
                "riscv32-esp-elf-readelf",
                f"""#!/usr/bin/env bash
if [ "$1" = "-h" ]; then
    echo "ELF Header:"
    echo "  Entry point address:               {entry_addr}"
    exit 0
fi
if [ "$1" = "-s" ]; then
    echo "Symbol table '.symtab' contains 4 entries:"
    echo "   Num:    Value  Size Type    Bind   Vis      Ndx Name"
    echo "     1: 00202040    64 FUNC    GLOBAL DEFAULT    1 trap_entry"
    echo "     2: 00220000     0 NOTYPE  GLOBAL DEFAULT    3 __pg_registry_start"
    echo "     3: 00220444     0 NOTYPE  GLOBAL DEFAULT    3 __pg_registry_end"
    echo "     4: {sram_end_hex}     0 NOTYPE  GLOBAL DEFAULT    8 _end"
    exit 0
fi
exit 1
""",
            )
            self._write_exec(
                bin_dir,
                "riscv32-esp-elf-objdump",
                f"""#!/usr/bin/env bash
cat << 'EOF'
{objdump_asm}EOF
""",
            )
            self._write_exec(
                bin_dir,
                "riscv32-esp-elf-objcopy",
                "#!/usr/bin/env bash\n"
                '[[ "$1" == "-O" && "$2" == "binary" && -f "$3" ]] || exit 1\n'
                'head -c 1024 /dev/zero > "$4"\n',
            )

            env = os.environ.copy()
            env["PATH"] = bin_dir + os.pathsep + env.get("PATH", "")
            return subprocess.run(
                ["bash", BUILD_VERIFY_SH, elf_path],
                cwd=REPO_ROOT,
                env=env,
                capture_output=True,
                text=True,
                check=False,
            )

    def test_01_audit1_accepts_permitted_branches_including_optimization_branch(self):
        permitted = (
            "rebuild",
            "rebuild-after",
            "temp/debug-probe-restore",
            "optimization/nidar-v2-2-footprint-and-nav",
            "optimization/m10-gps-betaflight-test",
            "optimization/hardware-decoupling",
            "optimization/navigation",
        )
        for branch in permitted:
            with self.subTest(branch=branch):
                proc = self._run_build_verify(branch=branch)
                self.assertEqual(
                    proc.returncode,
                    0,
                    f"build_verify.sh failed on permitted branch '{branch}':\n{proc.stdout}\n{proc.stderr}",
                )
                self.assertIn(f"[Audit 1/10] Git Branch Check: PASS ({branch})", proc.stdout)

    def test_02_audit1_rejects_master_main_and_unknown_branches(self):
        for branch in ("master", "main", "feature/random"):
            with self.subTest(branch=branch):
                proc = self._run_build_verify(branch=branch)
                self.assertNotEqual(
                    proc.returncode,
                    0,
                    f"build_verify.sh must reject forbidden branch '{branch}'!",
                )
                self.assertIn("[Audit 1/10] Git Branch Check: FAIL", proc.stdout)

    def test_03_audit3_and_audit9_enforce_exact_242kb_ceiling_and_sram_end_bounds(self):
        # Exact 247,808 B ceiling and the exclusive linker endpoint both pass.
        pass_proc = self._run_build_verify(
            branch="optimization/nidar-v2-2-footprint-and-nav",
            size_bytes=247808,
            entry_addr="0x202000",
            sram_end_hex="0023e800",
        )
        self.assertEqual(pass_proc.returncode, 0, pass_proc.stdout + pass_proc.stderr)

        # 1 byte over 242 KB (247,809 B) fails Audit 3
        over_size = self._run_build_verify(
            branch="optimization/nidar-v2-2-footprint-and-nav",
            size_bytes=247809,
        )
        self.assertNotEqual(over_size.returncode, 0)
        self.assertIn("[Audit 3/10] Total Binary Footprint Audit: FAIL", over_size.stdout)

        # The first byte allocated within the ROM workspace fails Audit 9.
        over_end = self._run_build_verify(
            branch="optimization/nidar-v2-2-footprint-and-nav",
            sram_end_hex="0023e801",
        )
        self.assertNotEqual(over_end.returncode, 0)
        self.assertIn("[Audit 9/10] SRAM Upper Bound Ceiling Audit: FAIL", over_end.stdout)

        # Unmapped XIP entry 0x20000000 fails Audit 4
        bad_entry = self._run_build_verify(
            branch="optimization/nidar-v2-2-footprint-and-nav",
            entry_addr="0x20000000",
        )
        self.assertNotEqual(bad_entry.returncode, 0)
        self.assertIn("[Audit 4/10] Execution Origin Address Audit: FAIL", bad_entry.stdout)

    def test_04_audit5_rejects_any_16bit_rvc_instruction_in_disassembly(self):
        bad_rvc_asm = (
            "  202000:\t00000013          \tnop\n"
            "  202004:\t4501                \tc.li\ta0,0\n"
        )
        proc = self._run_build_verify(
            branch="optimization/nidar-v2-2-footprint-and-nav",
            objdump_asm=bad_rvc_asm,
        )
        self.assertNotEqual(proc.returncode, 0)
        self.assertIn("[Audit 5/10] Compressed Opcode (RVC) Audit: FAIL", proc.stdout)

    def test_05_audit5_rejects_an_aliased_16bit_instruction_by_encoding_width(self):
        # The 16-bit li alias can look like a legal 32-bit instruction in the mnemonic column.
        branch = "optimization/nidar-v2-2-footprint-and-nav"
        for mnemonic in ("li\ta0,0", "c.li\ta0,0"):
            with self.subTest(mnemonic=mnemonic):
                proc = self._run_build_verify(branch, objdump_asm=f"  202000:\t4501\t{mnemonic}\n")
                self.assertNotEqual(proc.returncode, 0, proc.stdout)
                self.assertIn("[Audit 5/10] Compressed Opcode (RVC) Audit: FAIL", proc.stdout)

        proc = self._run_build_verify(branch, objdump_asm="  202000:\t00000513\tli\ta0,0\n")
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

    def test_06_audit10_requires_a_binary_matching_the_paired_elf(self):
        # The objcopy shim produces 1024 zero bytes. A mixed-up release image can have exactly that size.
        branch = "optimization/nidar-v2-2-footprint-and-nav"
        for label, binary in (("missing", None), ("same-size wrong image", bytes(1023) + b"\x01")):
            with self.subTest(artifact=label):
                proc = self._run_build_verify(branch, binary=binary)
                self.assertNotEqual(proc.returncode, 0, proc.stdout)
                self.assertIn("[Audit 10/10] Binary Output (.bin) Check: FAIL", proc.stdout)

        proc = self._run_build_verify(branch, binary=bytes(1024))
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)


if __name__ == "__main__":
    unittest.main(verbosity=2)
