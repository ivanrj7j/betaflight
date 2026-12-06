"""Opt-in checks for the actual Phase 10 bench handoff artifacts."""

import hashlib
import os
from pathlib import Path
import re
import struct
import subprocess
import tempfile
import unittest

from src.test.unit.aries_elf_invariants_unittest import find_riscv_tool, parse_elf32_header_and_sections


ROOT = Path(__file__).resolve().parents[3]
ARTIFACT_DIR = Path(os.environ.get("ARIES_PHASE10_ARTIFACT_DIR", ROOT / "tempfiles/phase_10"))
PROFILES = {
    "bench": (True, False),
    "bench_thin_probe": (True, True),
    "mavlink_only": (False, False),
    "mavlink_only_thin_probe": (False, True),
}
SUFFIXES = ("bin", "elf")


def artifact_name(variant, suffix):
    return f"betaflight_ARIESV3_{variant}.{suffix}"


class Phase10ArtifactTest(unittest.TestCase):
    def artifact(self, variant, suffix):
        path = ARTIFACT_DIR / artifact_name(variant, suffix)
        self.assertTrue(path.is_file(), f"Missing Phase 10 artifact: {path}")
        return path

    def test_all_four_variants_have_explicitly_named_pairs(self):
        for variant in PROFILES:
            for suffix in SUFFIXES:
                with self.subTest(variant=variant, suffix=suffix):
                    self.artifact(variant, suffix)

    def test_flashable_names_always_identify_the_protocol_profile(self):
        for stem in ("betaflight_ARIESV3", "betaflight_ARIESV3_thin_probe"):
            with self.subTest(stem=stem):
                self.assertFalse((ARTIFACT_DIR / f"{stem}.bin").exists(),
                                 f"Ambiguous flash choice in Phase 10 staging: {stem}.bin")

    def test_each_bin_matches_loadable_bytes_from_its_paired_elf(self):
        objcopy = find_riscv_tool("objcopy")
        self.assertIsNotNone(objcopy, "Select the project's RISC-V binutils with RISCV_TOOLCHAIN_PATH")
        with tempfile.TemporaryDirectory() as directory:
            extracted = Path(directory) / "from_elf.bin"
            for variant in PROFILES:
                with self.subTest(variant=variant):
                    binary = self.artifact(variant, "bin")
                    elf = self.artifact(variant, "elf")
                    subprocess.run([objcopy, "-O", "binary", str(elf), str(extracted)], check=True,
                                   capture_output=True, text=True)
                    self.assertEqual(hashlib.sha256(binary.read_bytes()).digest(),
                                     hashlib.sha256(extracted.read_bytes()).digest(),
                                     f"{binary.name} does not match its paired ELF")

    def test_linked_protocol_and_probe_symbols_match_each_artifact_name(self):
        readelf = find_riscv_tool("readelf")
        self.assertIsNotNone(readelf, "Select the project's RISC-V binutils with RISCV_TOOLCHAIN_PATH")
        for variant, (bench, probe) in PROFILES.items():
            with self.subTest(variant=variant):
                elf = self.artifact(variant, "elf")
                result = subprocess.run([readelf, "-sW", str(elf)], check=True, capture_output=True, text=True)
                symbols = result.stdout
                for pattern, expected in (
                    (r"\b(?:mspSerialProcess|mspProcessCommand|mspProcessOutCommand(?:\.\S+)?)\b", bench),
                    (r"\bmspFcProcessReply\b", bench),
                    (r"\b(?:cliEnter|cliStatus)\b", bench),
                    (r"\bcliMode\b", bench),
                    (r"\bmavlinkSendHeartbeat\b", not bench),
                    (r"\bs_mavLog\b", not bench),
                    (r"\bgThinProbe\b", probe),
                ):
                    self.assertEqual(bool(re.search(pattern, symbols)), expected, pattern)

    def test_handoff_manifest_lists_the_sha256_of_every_pair(self):
        manifest = ARTIFACT_DIR / "SHA256SUMS"
        self.assertTrue(manifest.is_file(), f"Missing hash manifest: {manifest}")
        expected_names = {artifact_name(variant, suffix) for variant in PROFILES for suffix in SUFFIXES}
        listed = {}
        for line in manifest.read_text(encoding="ascii").splitlines():
            match = re.fullmatch(r"([0-9a-f]{64}) [ *]([^/\\]+)", line)
            self.assertIsNotNone(match, f"Invalid SHA256SUMS line: {line}")
            digest, name = match.groups()
            self.assertNotIn(name, listed, f"Duplicate checksum for {name}")
            listed[name] = digest

        self.assertTrue(expected_names.issubset(listed), sorted(expected_names - listed.keys()))
        for name in sorted(expected_names):
            with self.subTest(name=name):
                self.assertEqual(listed[name], hashlib.sha256((ARTIFACT_DIR / name).read_bytes()).hexdigest())

    def test_scheduled_stack_check_has_a_body_in_every_firmware_profile(self):
        # A retained task symbol alone is insufficient. LTO reduced both MAVLink tasks to ret.
        for variant in PROFILES:
            with self.subTest(variant=variant):
                elf = parse_elf32_header_and_sections(self.artifact(variant, "elf"))
                sections, raw = elf["sections"], elf["raw"]
                symbols = sections[".symtab"]
                strings = sections[".strtab"]["offset"]
                text = sections[".text"]
                for offset in range(symbols["offset"], symbols["offset"] + symbols["size"], 16):
                    name, address, size, kind, _, _ = struct.unpack_from("<IIIBBH", raw, offset)
                    if kind & 0x0F == 2 and raw.startswith(b"taskStackCheck\0", strings + name):
                        start = text["offset"] + address - text["addr"]
                        self.assertGreater(size, 4, f"{variant} stack checker is a single instruction")
                        self.assertNotEqual(raw[start:start + 4], b"\x67\x80\x00\x00",
                                            f"{variant} stack checker returns immediately")
                        break
                else:
                    self.fail(f"{variant} has no scheduled stack checker")
