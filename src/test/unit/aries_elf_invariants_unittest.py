#!/usr/bin/env python3
"""
Test Suite: C-DAC ARIES v3.0 Built ELF / BIN / MAP Structural Invariants (Wave 2 - Suite 9)
Target Silicon: C-DAC THEJAS32 SoC (VEGA ET1031 RISC-V RV32IM @ 100 MHz, 248 KB SRAM, 0 RVC)

References & Citations:
  - src/platform/ARIES/link/aries_v3.ld
  - src/test/unit/aries/build_verify.sh
  - src/platform/ARIES/mk/ARIES.mk
  - knowledgebase/silicon_facts/ (RV32IM 0-RVC, <= 248 KB SRAM @ 0x00202000, CONFIG_IN_RAM)
"""

import glob
import os
import re
import shutil
import struct
import subprocess
import unittest


def find_repo_root() -> str:
    cur = os.path.abspath(os.path.dirname(__file__))
    for _ in range(6):
        if os.path.isdir(os.path.join(cur, "src", "platform", "ARIES")):
            return cur
        cur = os.path.dirname(cur)
    return os.path.abspath(".")


REPO_ROOT = find_repo_root()
OBJ_MAIN = os.path.join(REPO_ROOT, "obj", "main")
BIN_PATH = os.path.join(OBJ_MAIN, "betaflight_ARIESV3.bin")
ELF_PATH = os.path.join(OBJ_MAIN, "betaflight_ARIESV3.elf")
MAP_PATH = os.path.join(OBJ_MAIN, "betaflight_ARIESV3.map")


def find_riscv_tool(suffix: str):
    env_dir = os.environ.get("RISCV_TOOLCHAIN_PATH")
    candidates = [f"riscv32-esp-elf-{suffix}", f"riscv-none-elf-{suffix}", f"riscv64-unknown-elf-{suffix}"]
    if env_dir:
        for cand in candidates:
            p = os.path.join(env_dir, cand)
            if os.path.isfile(p) and os.access(p, os.X_OK):
                return p
    for cand in candidates:
        found = shutil.which(cand)
        if found:
            return found
    for pattern in [
        os.path.expanduser(f"~/.espressif/tools/riscv32-esp-elf/*/riscv32-esp-elf/bin/riscv32-esp-elf-{suffix}"),
        f"/usr/local/bin/riscv32-esp-elf-{suffix}",
    ]:
        matches = sorted(glob.glob(pattern))
        if matches and os.access(matches[-1], os.X_OK):
            return matches[-1]
    return None


def parse_elf32_header_and_sections(elf_path: str):
    with open(elf_path, "rb") as f:
        data = f.read()
    e_ident = data[:16]
    if e_ident[:4] != b"\x7fELF" or e_ident[4] != 1:  # ELFCLASS32
        raise AssertionError("Not a valid 32-bit ELF file")
    (_, e_machine, _, e_entry, _, e_shoff, e_flags, _, _, _, e_shentsize, e_shnum, e_shstrndx) = struct.unpack(
        "<HHIIIIIHHHHHH", data[16:52]
    )
    sections = []
    shstr_off, shstr_size = struct.unpack("<II", data[e_shoff + e_shstrndx * e_shentsize + 16 : e_shoff + e_shstrndx * e_shentsize + 24])
    shstrtab = data[shstr_off : shstr_off + shstr_size]
    for i in range(e_shnum):
        off = e_shoff + i * e_shentsize
        sh_name, sh_type, sh_flags, sh_addr, sh_offset, sh_size, _, _, sh_addralign, _ = struct.unpack(
            "<IIIIIIIIII", data[off : off + 40]
        )
        end = shstrtab.find(b"\x00", sh_name)
        name = shstrtab[sh_name:end].decode("ascii", errors="replace")
        sections.append({
            "name": name,
            "type": sh_type,
            "flags": sh_flags,
            "addr": sh_addr,
            "offset": sh_offset,
            "size": sh_size,
            "align": sh_addralign,
        })
    return {
        "raw": data,
        "e_machine": e_machine,
        "e_entry": e_entry,
        "e_flags": e_flags,
        "sections": {s["name"]: s for s in sections},
    }


def extract_func_ranges_from_elf(elf_info):
    secs = elf_info["sections"]
    symtab = secs.get(".symtab")
    strtab = secs.get(".strtab")
    text = secs.get(".text")
    if not (symtab and strtab and text):
        return []
    raw = elf_info["raw"]
    t_addr = text["addr"]
    t_off = text["offset"]
    t_end = t_addr + text["size"]
    ranges = []
    for off in range(symtab["offset"], symtab["offset"] + symtab["size"], 16):
        st_name, st_value, st_size, st_info, _, _ = struct.unpack("<IIIBBH", raw[off : off + 16])
        if (st_info & 0xF) == 2 and st_size >= 4 and st_value >= t_addr and (st_value + st_size) <= t_end:
            ranges.append((st_value, st_value + st_size, t_off + (st_value - t_addr)))
    return ranges


def find_elf_symbol(elf_info, name: str):
    """Return a linked ELF32 symbol's address and size without relying on map prose."""
    secs = elf_info["sections"]
    symtab = secs[".symtab"]
    strtab = secs[".strtab"]
    raw = elf_info["raw"]
    names = raw[strtab["offset"] : strtab["offset"] + strtab["size"]]
    for off in range(symtab["offset"], symtab["offset"] + symtab["size"], 16):
        st_name, st_value, st_size, _, _, _ = struct.unpack("<IIIBBH", raw[off : off + 16])
        if names[st_name : names.find(b"\x00", st_name)].decode("ascii", errors="replace") == name:
            return st_value, st_size
    return None


def parse_map_symbols(map_path: str):
    symbols = {}
    with open(map_path, "r", encoding="utf-8", errors="replace") as f:
        content = f.read()
    for match in re.finditer(r"^\s*0x([0-9a-fA-F]+)\s+(?:PROVIDE\s*\(\s*)?([_a-zA-Z][_a-zA-Z0-9$]*)\s*=", content, re.MULTILINE):
        symbols[match.group(2)] = int(match.group(1), 16)
    return symbols, content


class AriesElfInvariantsTest(unittest.TestCase):
    def setUp(self):
        if not (os.path.isfile(ELF_PATH) and os.path.isfile(BIN_PATH) and os.path.isfile(MAP_PATH)):
            self.skipTest("obj/main/betaflight_ARIESV3.{elf,bin,map} not built in workspace")

    def test_01_footprint_sram_origin_and_bootloader_ceiling(self):
        bin_size = os.path.getsize(BIN_PATH)
        self.assertGreater(bin_size, 0)
        self.assertLessEqual(bin_size, 247808, f"Binary {bin_size} B exceeds 242 KB safe limit")

        elf_info = parse_elf32_header_and_sections(ELF_PATH)
        self.assertEqual(elf_info["e_machine"], 243, "ELF e_machine must be EM_RISCV (243)")
        self.assertEqual(elf_info["e_entry"], 0x00202000, f"Entry 0x{elf_info['e_entry']:08x} != 0x00202000")

        symbols, _ = parse_map_symbols(MAP_PATH)
        for req in ("_sdata", "_edata", "_sbss", "_ebss", "_snoinit", "_enoinit", "_sstack", "_estack", "_end", "_stack_size"):
            self.assertIn(req, symbols, f"Missing linker symbol {req} in map")
        self.assertLessEqual(symbols["_end"], 0x0023E800, "_end encroaches on ROM bootloader RAM")
        self.assertEqual(symbols["_stack_size"], 0x2000, "The 8 KB execution stack must not be shrunk or silently enlarged")
        self.assertEqual(symbols["_estack"] & 0xF, 0, "_estack must be 16-byte aligned")

    def test_02_zero_rvc_compressed_opcodes_and_rv32i_multilib(self):
        elf_info = parse_elf32_header_and_sections(ELF_PATH)
        # EF_RISCV_RVC == 0x1, EF_RISCV_FLOAT_ABI == 0x6 (must both be 0 -> RV32IM soft-float)
        self.assertEqual(elf_info["e_flags"] & 0x7, 0, f"Forbidden RVC or HW-FP ELF flags: 0x{elf_info['e_flags']:x}")

        _, map_text = parse_map_symbols(MAP_PATH)
        self.assertIn("rv32i_zicsr_zifencei/ilp32", map_text)
        self.assertNotIn("rv32iac", map_text)
        self.assertNotIn("rv32imac", map_text)
        self.assertNotIn("ilp32f", map_text)

        # Verify .riscv.attributes section carries RV32IM without 'C' or 'F'/'D' extension
        attrs = elf_info["sections"].get(".riscv.attributes")
        self.assertIsNotNone(attrs, "Missing .riscv.attributes section")
        attr_bytes = elf_info["raw"][attrs["offset"] : attrs["offset"] + attrs["size"]]
        self.assertIn(b"rv32i", attr_bytes)
        self.assertNotIn(b"_c", attr_bytes)

        # Direct ELF machine-code scan across all STT_FUNC functions in .text:
        # every RV32IM 32-bit instruction has bits [1:0] == 0b11; 16-bit RVC has bits [1:0] != 0b11.
        func_ranges = extract_func_ranges_from_elf(elf_info)
        self.assertGreater(len(func_ranges), 100, "Expected >100 functions in firmware ELF .symtab")
        rvc_violations = []
        raw = elf_info["raw"]
        for v_start, v_end, f_start in func_ranges:
            cursor = 0
            length = v_end - v_start
            while cursor + 2 <= length:
                hw = struct.unpack("<H", raw[f_start + cursor : f_start + cursor + 2])[0]
                if (hw & 0x3) != 0x3:
                    rvc_violations.append((hex(v_start + cursor), hex(hw)))
                    break
                cursor += 4
        self.assertEqual(len(rvc_violations), 0, f"Detected 16-bit RVC instructions: {rvc_violations[:3]}")

        # Also run external objdump -d if toolchain is accessible in environment
        objdump = find_riscv_tool("objdump")
        if objdump:
            proc = subprocess.run([objdump, "-d", ELF_PATH], capture_output=True, text=True, check=True)
            c_insns = re.findall(r"^\s*[0-9a-f]+:\s+[0-9a-f]{4}\s+.*$", proc.stdout, re.MULTILINE)
            self.assertEqual(len(c_insns), 0, f"Detected {len(c_insns)} forbidden 16-bit RVC instructions: {c_insns[:3]}")
            hw_fp = re.findall(r"^\s*[0-9a-f]+:\s+[0-9a-f]{8}\s+(flw|fsw|fadd\.s|fmul\.s|fdiv\.s)\b", proc.stdout, re.MULTILINE)
            self.assertEqual(len(hw_fp), 0, f"Detected hardware FPU instructions on soft-float core: {hw_fp[:3]}")
            # VEGA ET1031 (imp=0x80000004) erratum: hardware M-extension instructions drop mstatus.MIE and corrupt rd on external IRQ
            m_ext = re.findall(r"^\s*[0-9a-f]+:\s+[0-9a-f]{8}\s+(mul|mulh|mulhu|mulhsu|div|divu|rem|remu)\b", proc.stdout, re.MULTILINE)
            self.assertEqual(len(m_ext), 0, f"Detected hardware M-extension instructions triggering ET1031 IRQ erratum: {m_ext[:5]}")

    def test_03_pg_registry_and_noinit_section_ordering(self):
        elf_info = parse_elf32_header_and_sections(ELF_PATH)
        secs = elf_info["sections"]
        for sname in (".text", ".rodata", ".pg_registry", ".pg_resetdata", ".data", ".bss", ".noinit", ".stack"):
            self.assertIn(sname, secs, f"Missing ELF section {sname}")

        self.assertEqual(secs[".pg_registry"]["addr"] & 3, 0)
        self.assertEqual(secs[".pg_registry"]["size"] % 4, 0)
        self.assertGreater(secs[".pg_registry"]["size"], 0)
        self.assertEqual(secs[".text"]["addr"], 0x00202000)

        symbols, _ = parse_map_symbols(MAP_PATH)
        self.assertEqual(symbols["_sidata"], symbols["_sdata"], "In-SRAM mode requires LMA == VMA for .data")
        self.assertLessEqual(symbols["_ebss"], symbols["_snoinit"])
        self.assertLessEqual(symbols["_enoinit"], symbols["_sstack"])
        # Arrange: the linker places eepromData in the retained .noinit section.
        # Act: inspect the actual symbol size and address, not a rough .bss total.
        # Assert: changing target.h to 4096 must fail before a boot panic can occur.
        eeprom = find_elf_symbol(elf_info, "eepromData")
        self.assertIsNotNone(eeprom, "Linked CONFIG_IN_RAM buffer is missing")
        self.assertEqual(eeprom[1], 8192, "eepromData must reserve the required 8 KB")
        self.assertGreaterEqual(eeprom[0], secs[".noinit"]["addr"])
        self.assertLessEqual(eeprom[0] + eeprom[1], secs[".noinit"]["addr"] + secs[".noinit"]["size"])
        self.assertEqual(secs[".stack"]["size"] - (symbols["_sstack"] - secs[".stack"]["addr"]), 8192)
        self.assertGreaterEqual(symbols["_sstack"] - symbols["_enoinit"], 32)

    def test_03a_cli_direct_32bit_settings_do_not_pull_64bit_strto_parsers(self):
        """
        A same-behavior CLI parser optimization should remove the linked 64-bit
        string-conversion routines. This checks real code reachability after LTO;
        it intentionally does not require __udivdi3 to disappear because another
        sensor or math caller may still need 64-bit division.
        """
        elf_info = parse_elf32_header_and_sections(ELF_PATH)
        for name in ("_strtoll_l", "_strtoull_l", "strtoll", "strtoull"):
            self.assertIsNone(find_elf_symbol(elf_info, name),
                              f"{name} is still linked after 32-bit CLI parsing")

    def test_04_key_aries_symbols_present_and_xip_unreferenced(self):
        _, map_text = parse_map_symbols(MAP_PATH)
        for sym in ("handle_trap", "ariesPwmMotorWrite" if False else "motorPwmDevInit", "uartPollTx", "targetPreInit"):
            self.assertIn(sym, map_text, f"Expected symbol {sym} missing from ELF map")
        # No XIP flash pointer region (0x20000000) placed in any section load address
        elf_info = parse_elf32_header_and_sections(ELF_PATH)
        for sname, s in elf_info["sections"].items():
            if s["addr"] != 0:
                self.assertGreaterEqual(s["addr"], 0x00202000, f"Section {sname} below SRAM origin")
                self.assertLessEqual(s["addr"], 0x00240000, f"Section {sname} above SRAM limit (possible XIP leak)")

    def test_05_trap_entry_async_mpie_repair_and_mret_release_barrier(self):
        objdump = find_riscv_tool("objdump")
        if not objdump:
            self.skipTest("RISC-V objdump tool not available in environment")

        proc = subprocess.run([objdump, "-d", ELF_PATH], capture_output=True, text=True, check=True)
        # Extract <trap_entry>: through mret and verify async IRQ (mcause < 0) skips csrw mepc & ensures MPIE (0x80)
        m = re.search(r"^[0-9a-f]+ <trap_entry>:\n(.*?)(?=\n[0-9a-f]+ <|\Z)", proc.stdout, re.MULTILINE | re.DOTALL)
        self.assertIsNotNone(m, "<trap_entry> disassembly block not found")
        trap_lines = m.group(1).splitlines()
        insns = []
        for line in trap_lines:
            im = re.match(r"^\s*([0-9a-f]+):\s+[0-9a-f]{8}\s+(.*)$", line)
            if im:
                insns.append((int(im.group(1), 16), im.group(2).strip()))

        handle_idx = next((i for i, (_, asm) in enumerate(insns) if "<handle_trap>" in asm), None)
        restore_idx = next((i for i, (_, asm) in enumerate(insns) if re.search(r"\blw\s+ra,4\(sp\)", asm)), None)
        self.assertIsNotNone(handle_idx, "jal handle_trap missing in <trap_entry>")
        self.assertIsNotNone(restore_idx, "lw ra,4(sp) missing in <trap_entry>")

        epilogue = insns[handle_idx + 1 : restore_idx]
        epilogue_text = "\n".join(asm for _, asm in epilogue)
        self.assertRegex(epilogue_text, r"bgez\s+s1,", "Async IRQ mcause < 0 check missing after handle_trap")
        self.assertIn("csrw\tmepc,a0", epilogue_text.replace(" ", ""))
        # Async IRQ epilogue must set mstatus.MPIE (bit 7 = 0x80) before entering the bulk restore/mret
        has_mpie_repair = any("csrs\tmstatus," in asm.replace(" ", "") for _, asm in epilogue) and (
            any(("0x80" in asm or "0x1880" in asm or ",128" in asm or ",-2048" in asm) for _, asm in epilogue)
        )
        # Note: -2048 (0x1800) alone only sets MPP, NOT MPIE (0x80). Require 0x80/0x1880/128/-1920!
        sets_mpie_bit7 = any(
            re.search(r"(?:li|add|addi|or|ori)\b.*(?:\b128\b|0x80\b|0x1880\b|-1920\b)", asm)
            for _, asm in epilogue
        )
        self.assertTrue(
            has_mpie_repair and sets_mpie_bit7,
            f"<trap_entry> async IRQ epilogue does not ensure MPIE (bit 7 = 0x80) before mret:\n{epilogue_text}",
        )

    def test_06_erratum15_h19_mmio_intr_en_atomics_and_zero_runtime_csr_toggling(self):
        """
        ET1031 Erratum 15/16 + Stage 3 H19 Verification:
          1. ZERO `csrc mstatus` / `csrrci mstatus` anywhere in production .text (excluding <labRunTimer1Case>).
          2. ZERO `csrs mstatus, 8` (`0x30046073`) outside one-shot cold-boot <targetPreInit>/<__enable_irq>.
          3. ZERO `csrc mie` / `csrrci mie` outside <handle_trap> and <labRunTimer1Case>.
          4. Core driver functions linked into the ELF (e.g. `uartEnableTxInterrupt`, `thejas32_uart_poll_rx`,
             `thejas32_interrupt_enable`, `thejas32_interrupt_disable`, `EXTIEnable`, `__atomic_fetch_add_4`)
             must contain MMIO `0x20010` (`THEJAS32_INTR_CTRL`) access + `fence` and zero `mstatus` mutations.
          5. Every `mret` (`0x30200073`) in `<trap_entry>` must be preceded immediately by `fence` + 4x `nop`.
        """
        objdump = find_riscv_tool("objdump")
        if not objdump:
            self.skipTest("RISC-V objdump tool not available in environment")

        elf_info = parse_elf32_header_and_sections(ELF_PATH)
        text = elf_info["sections"][".text"]
        raw = elf_info["raw"]
        t_off = text["offset"]
        t_size = text["size"]
        t_addr = text["addr"]

        def is_fence(word: int) -> bool:
            return (word & 0xF00FFFFF) == 0x0000000F  # RV32I fence pred/succ

        proc = subprocess.run([objdump, "-d", ELF_PATH], capture_output=True, text=True, check=True)
        fn_blocks = {}
        for m_fn in re.finditer(r"^([0-9a-f]+) <([^>]+)>:\n(.*?)(?=\n[0-9a-f]+ <|\Z)", proc.stdout, re.MULTILINE | re.DOTALL):
            fn_name = m_fn.group(2)
            fn_start = int(m_fn.group(1), 16)
            fn_insns = re.findall(r"^\s*([0-9a-f]+):\s+([0-9a-f]{8})\s+(.*)$", m_fn.group(3), re.MULTILINE)
            if fn_insns:
                fn_end = int(fn_insns[-1][0], 16) + 4
                fn_blocks[fn_name] = (fn_start, fn_end, m_fn.group(3))

        def in_fn(pc: int, name: str) -> bool:
            blk = fn_blocks.get(name)
            return blk is not None and (blk[0] <= pc < blk[1])

        forbidden_csrc_mstatus = []
        unexpected_csrs_mstatus = []
        cold_boot_csrs_sites = []
        forbidden_mie_clr = []

        for cursor in range(0, t_size, 4):
            pc = t_addr + cursor
            word = struct.unpack("<I", raw[t_off + cursor : t_off + cursor + 4])[0]

            # Any csrc mstatus (0x30047073, 0x30003073) or csrrci mstatus (0x30007073) is FORBIDDEN in production .text
            if word == 0x30047073 or (word & 0xFFF0707F) in (0x30003073, 0x30007073):
                forbidden_csrc_mstatus.append((hex(pc), hex(word)))

            # At most one guarded cold-boot csrs mstatus, 8 (0x30046073) inside <main>/<targetPreInit>/<__enable_irq>
            if word == 0x30046073:
                if not (in_fn(pc, "targetPreInit") or in_fn(pc, "__enable_irq") or in_fn(pc, "main")):
                    unexpected_csrs_mstatus.append((hex(pc), hex(word)))
                else:
                    # Verify a preceding `csrr rd, mstatus` (0x30002073 masked) guard exists within 28 bytes
                    win_start = max(0, cursor - 28)
                    pre_words = [
                        struct.unpack("<I", raw[t_off + p : t_off + p + 4])[0]
                        for p in range(win_start, cursor, 4)
                    ]
                    if not any((w & 0xFFF0707F) == 0x30002073 for w in pre_words):
                        unexpected_csrs_mstatus.append((hex(pc), "unguarded_csrs_mstatus"))
                    else:
                        cold_boot_csrs_sites.append(hex(pc))

            # csrc/csrrci mie outside <handle_trap> is FORBIDDEN
            if not in_fn(pc, "handle_trap"):
                if (word & 0xFFF0707F) in (0x30403073, 0x30407073):
                    forbidden_mie_clr.append((hex(pc), hex(word)))

        self.assertEqual(
            forbidden_csrc_mstatus,
            [],
            f"ET1031 Erratum 15/16: Found forbidden `csrc/csrrci mstatus` in production .text ({len(forbidden_csrc_mstatus)} total): {forbidden_csrc_mstatus[:5]}",
        )
        self.assertEqual(
            unexpected_csrs_mstatus,
            [],
            f"ET1031 Erratum 15/16: Found unguarded/runtime `csrs mstatus, 8` ({len(unexpected_csrs_mstatus)} total): {unexpected_csrs_mstatus[:5]}",
        )
        self.assertLessEqual(
            len(cold_boot_csrs_sites),
            1,
            f"Expected at most 1 cold-boot `csrs mstatus, 8` arm site, found {cold_boot_csrs_sites}",
        )
        self.assertEqual(
            forbidden_mie_clr,
            [],
            f"ET1031 Erratum 15: Found forbidden `csrc/csrrci mie` outside <handle_trap>: {forbidden_mie_clr[:5]}",
        )

        # Verify critical atomic/driver symbols actually use MMIO INTR_EN (0x20010 page) + fence BEFORE unlock and 0 mstatus CSR ops
        checked_prefixes = (
            "thejas32_interrupt_update_bit",
            "uartEnableTxInterrupt",
            "thejas32_uart_poll_rx",
            "thejas32_interrupt_enable",
            "EXTIEnable",
            "__atomic_fetch_add_4",
        )
        present = [
            name for name in fn_blocks
            if any(name == p or name.startswith(p + ".") for p in checked_prefixes)
        ]
        self.assertGreaterEqual(len(present), 2, f"Expected core ARIES interrupt/atomic symbols in ELF, got {present}")
        for fn_name in present:
            asm_body = fn_blocks[fn_name][2]
            self.assertNotIn("mstatus", asm_body, f"<{fn_name}> still touches CSR mstatus instead of H19 MMIO INTR_EN!")
            # GCC -Os may outline shared interrupt helper body into <thejas32_interrupt_update_bit.part.0>
            if (
                fn_name == "thejas32_interrupt_enable"
                and "thejas32_interrupt_update_bit.part.0" in asm_body
                and "thejas32_interrupt_update_bit.part.0" in fn_blocks
            ):
                continue
            self.assertIn("0x20010", asm_body, f"<{fn_name}> missing MMIO THEJAS32_INTR_CTRL base (0x20010000) for H19 masking!")
            self.assertIn("fence", asm_body, f"<{fn_name}> missing `fence` serialization around H19 INTR_EN write!")
            # Critical-2: When restoring INTR_EN (sw reg, 8(intr_base)), at least one `fence` must precede an unlock store
            insns = re.findall(r"^\s*([0-9a-f]+):\s+([0-9a-f]{8})\s+(.*)$", asm_body, re.MULTILINE)
            intr_stores = [i for i, (_, _, asm) in enumerate(insns) if re.search(r"\bsw\s+\w+,8\(", asm)]
            fences = [i for i, (_, w, _) in enumerate(insns) if is_fence(int(w, 16))]
            if len(intr_stores) >= 2:
                # At least one fence must appear before the final unlock sw ...,8(...)
                self.assertTrue(
                    any(f_idx < intr_stores[-1] for f_idx in fences),
                    f"<{fn_name}> missing pre-unlock `fence` before final INTR_EN restore store!",
                )

        # Every mret instruction inside <trap_entry> must be immediately preceded by `fence; 4x nop`
        m_trap = re.search(r"^[0-9a-f]+ <trap_entry>:\n(.*?)(?=\n[0-9a-f]+ <|\Z)", proc.stdout, re.MULTILINE | re.DOTALL)
        self.assertIsNotNone(m_trap)
        trap_words = []
        for line in m_trap.group(1).splitlines():
            im = re.match(r"^\s*([0-9a-f]+):\s+([0-9a-f]{8})\s+(.*)$", line)
            if im:
                trap_words.append((int(im.group(1), 16), int(im.group(2), 16), im.group(3).strip()))
        mret_indices = [i for i, (_, w, _) in enumerate(trap_words) if w == 0x30200073]
        self.assertGreater(len(mret_indices), 0, "Expected at least one mret in <trap_entry>")
        bad_mrets = []
        for idx in mret_indices:
            if idx < 5:
                bad_mrets.append((hex(trap_words[idx][0]), "too_short"))
                continue
            pre5 = [w for _, w, _ in trap_words[idx - 5 : idx]]
            if not (is_fence(pre5[0]) and pre5[1:5] == [0x00000013] * 4):
                bad_mrets.append((hex(trap_words[idx][0]), [asm for _, _, asm in trap_words[idx - 5 : idx + 1]]))
        self.assertEqual(bad_mrets, [], f"<trap_entry> mret lacks preceding `fence; 4x nop` barrier: {bad_mrets}")

    def test_07_baremetal_reent_errno_no_libnosys_null_sink(self):
        """
        Audit 1 Critical-1:
          libnosys.a(getreent.o) returns NULL (0x00000000), turning soft-float sqrtf(x<0)
          or CLI strtoll/strtoull overflow into mcause=7 Store Access Faults at 0x0.
        """
        _, map_text = parse_map_symbols(MAP_PATH)
        self.assertEqual(map_text.count("getreent.o"), 0, "libnosys.a(getreent.o) NULL __getreent stub must not be linked!")

        # Verify __errno is non-NULL whenever linked (needed by sqrtf(x < 0)), and __getreent is
        # non-NULL whenever strtoll/strtoull (CLI) keep it reachable (CLI-free flight builds GC __getreent).
        objdump = find_riscv_tool("objdump")
        if not objdump:
            self.skipTest("RISC-V objdump tool not available in environment")
        proc = subprocess.run([objdump, "-d", ELF_PATH], capture_output=True, text=True, check=True)
        has_strtoll = ("_strtoll_l" in map_text) or ("_strtoull_l" in map_text) or (" strtoll\n" in map_text) or (" strtoull\n" in map_text)
        m_reent = re.search(r"^[0-9a-f]+ <__getreent>:\n(.*?)(?=\n[0-9a-f]+ <|\Z)", proc.stdout, re.MULTILINE | re.DOTALL)
        if has_strtoll:
            self.assertIsNotNone(m_reent, "<__getreent> missing while strtoll/strtoull are linked!")
        if m_reent:
            reent_asm = m_reent.group(1)
            self.assertIsNone(
                re.search(r"\b(?:li\s+a0,0|addi\s+a0,zero,0)\b", reent_asm),
                f"<__getreent> still returns NULL (0x00000000):\n{reent_asm}",
            )
        m_errno = re.search(r"^[0-9a-f]+ <__errno>:\n(.*?)(?=\n[0-9a-f]+ <|\Z)", proc.stdout, re.MULTILINE | re.DOTALL)
        if m_errno:
            self.assertIsNone(
                re.search(r"\b(?:li\s+a0,0|addi\s+a0,zero,0)\b", m_errno.group(1)),
                f"<__errno> returns NULL (0x00000000):\n{m_errno.group(1)}",
            )

    def test_08_global_pointer_covers_sdata_and_sbss_within_12bit_range(self):
        """
        Audit 1 Medium-2:
          Every .sdata and .sbss contribution in betaflight_ARIESV3.map must sit within
          [-2048, +2047] bytes of __global_pointer$ for RV32I GP-relative relaxation.
        """
        symbols, map_text = parse_map_symbols(MAP_PATH)
        self.assertIn("__global_pointer$", symbols)
        gp = symbols["__global_pointer$"]

        # Scan all linked .sdata and .sbss chunks (non-zero size) in .map
        small_spans = []
        for m in re.finditer(r"^\s+\.(sdata|sbss)\S*\s+0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+)\s+", map_text, re.MULTILINE):
            sec, addr_s, size_s = m.group(1), m.group(2), m.group(3)
            addr = int(addr_s, 16)
            sz = int(size_s, 16)
            if sz > 0:
                small_spans.append((sec, addr, addr + sz - 1))

        self.assertGreater(len(small_spans), 0, "Expected non-empty .sdata/.sbss sections in map")
        out_of_range = [
            (sec, hex(s), hex(e), s - gp, e - gp)
            for (sec, s, e) in small_spans
            if (s - gp) < -2048 or (e - gp) > 2047
        ]
        self.assertEqual(
            out_of_range,
            [],
            f".sdata/.sbss outside RV32I 12-bit gp window around 0x{gp:08x}: {out_of_range[:5]}",
        )

    def test_09_stack_check_watermark_and_noinit_guard_band(self):
        """
        Audit 1 Medium-3:
          Enforce >= 32 B guard band between _enoinit (eepromData) and _sstack,
          0xA5A5A5A5 stack painting in <_start>, and USE_STACK_CHECK task symbols linked.
        """
        symbols, map_text = parse_map_symbols(MAP_PATH)
        self.assertGreaterEqual(
            symbols["_sstack"] - symbols["_enoinit"],
            32,
            f"Missing >= 32 B guard band between _enoinit (0x{symbols['_enoinit']:08x}) and _sstack (0x{symbols['_sstack']:08x})",
        )
        for sym in ("taskStackCheck", "stackUsedSize"):
            self.assertIn(sym, map_text, f"USE_STACK_CHECK symbol {sym} missing from ELF map")

        objdump = find_riscv_tool("objdump")
        if not objdump:
            self.skipTest("RISC-V objdump tool not available in environment")
        proc = subprocess.run([objdump, "-d", ELF_PATH], capture_output=True, text=True, check=True)
        m_start = re.search(r"^[0-9a-f]+ <_start>:\n(.*?)(?=\n[0-9a-f]+ <trap_entry>:|\Z)", proc.stdout, re.MULTILINE | re.DOTALL)
        self.assertIsNotNone(m_start, "<_start> disassembly not found")
        self.assertIn("0xa5a5a", m_start.group(1).lower(), "<_start> missing 0xA5A5A5A5 stack watermark fill loop")

    def test_10_no_temporary_probe_symbols_in_elf_or_map(self):
        """
        Audit 2 Cleanup:
          Normal builds exclude temporary probe symbols. The explicitly
          requested M10 bench probe instead must contain its GPS record.
        """
        _, map_text = parse_map_symbols(MAP_PATH)
        if os.environ.get("ARIES_EXPECT_M10_PROBE") == "1":
            self.assertIn("ariesProbeRecordGpsNavFrame", map_text)
            self.assertIn("ariesProbeTickMain", map_text)
            with open(BIN_PATH, "rb") as binary_file:
                self.assertIn(b"[M10 rx=", binary_file.read())
            for forbidden in ("gProbe", "probeTrap", "labRunTimer1Case"):
                self.assertNotIn(forbidden, map_text)
            return
        for forbidden in ("aries_probe", "gProbe", "probeTrap", "labRunTimer1Case"):
            self.assertNotIn(
                forbidden,
                map_text,
                f"Audit 2 violation: temporary debug probe artifact '{forbidden}' still linked in ELF map",
            )

    def test_11_m10_mag_profile_links_ist8310_and_omits_lis3mdl(self):
        # The opt-in SKU12040 test build must contain its actual compass
        # detector while the reusable LIS3MDL source stays out of this ELF.
        if os.environ.get("ARIES_EXPECT_M10_MAG") != "1":
            self.skipTest("M10 IST8310 link audit applies only to its opt-in build")
        _, map_text = parse_map_symbols(MAP_PATH)
        self.assertTrue("ist8310Detect" in map_text, "M10 ELF lacks IST8310 detection")
        self.assertTrue("lis3mdlDetect" not in map_text, "M10 ELF still links LIS3MDL detection")


if __name__ == "__main__":
    unittest.main(verbosity=2)
