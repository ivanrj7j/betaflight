#!/usr/bin/env python3
"""Snapshot metrics, nm symbols, build_verify.sh, and ELF invariants for an ARIESV3 profile."""

import glob
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


def find_tool(suffix: str) -> str:
    found = shutil.which(f"riscv32-esp-elf-{suffix}")
    if found:
        return found
    matches = sorted(glob.glob(os.path.expanduser(f"~/.espressif/tools/riscv32-esp-elf/*/riscv32-esp-elf/bin/riscv32-esp-elf-{suffix}")))
    if not matches:
        raise RuntimeError(f"riscv32-esp-elf-{suffix} not found")
    return matches[-1]


def sha256(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def main() -> int:
    if len(sys.argv) < 3:
        print("usage: capture_firmware_profile.py <profile_name> <make_flags_str>", file=sys.stderr)
        return 2
    profile = sys.argv[1]
    make_flags = sys.argv[2]
    expect_m10 = profile == "combined_dual_usb_full"

    elf_src = os.path.join(REPO_ROOT, "obj", "main", "betaflight_ARIESV3.elf")
    map_src = os.path.join(REPO_ROOT, "obj", "main", "betaflight_ARIESV3.map")
    bin_src = os.path.join(REPO_ROOT, "obj", "betaflight_2026.12.0-alpha_ARIESV3.bin")
    bin_main = os.path.join(REPO_ROOT, "obj", "main", "betaflight_ARIESV3.bin")

    shutil.copy2(bin_src, bin_main)

    bin_archive = os.path.join(REPO_ROOT, "tempfiles", "decoupling_baseline", profile)
    out_dir = os.path.join(REPO_ROOT, "src", "test", "unit", "baselines", "firmware", profile)
    os.makedirs(bin_archive, exist_ok=True)
    os.makedirs(out_dir, exist_ok=True)

    shutil.copy2(elf_src, os.path.join(bin_archive, "betaflight_ARIESV3.elf"))
    shutil.copy2(bin_src, os.path.join(bin_archive, "betaflight_ARIESV3.bin"))
    shutil.copy2(map_src, os.path.join(bin_archive, "betaflight_ARIESV3.map"))

    size_tool = find_tool("size")
    nm_tool = find_tool("nm")
    readelf_tool = find_tool("readelf")

    size_out = subprocess.check_output([size_tool, "-B", elf_src], text=True)
    parts = size_out.strip().splitlines()[1].split()
    text_b, data_b, bss_b = int(parts[0]), int(parts[1]), int(parts[2])
    total_sram_b = text_b + data_b + bss_b
    bin_bytes = os.path.getsize(bin_main)

    nm_out = subprocess.check_output([nm_tool, "-S", "--defined-only", elf_src], text=True)
    sym_lines = []
    for line in nm_out.splitlines():
        toks = line.split()
        if len(toks) == 4:
            _addr, sz, stype, name = toks
            sym_lines.append(f"{stype} 0x{sz} {name}")
        elif len(toks) == 3:
            _addr, stype, name = toks
            sym_lines.append(f"{stype} 0x00000000 {name}")
    sym_lines.sort(key=lambda s: s.split()[2])
    with open(os.path.join(out_dir, "nm_symbols.txt"), "w", encoding="utf-8") as fh:
        fh.write("\n".join(sym_lines) + "\n")

    readelf_syms = subprocess.check_output([readelf_tool, "-sW", elf_src], text=True)
    sym_map = {}
    for line in readelf_syms.splitlines():
        m = re.match(r"^\s*\d+:\s+([0-9a-fA-F]+)\s+(\d+)\s+\S+\s+\S+\s+\S+\s+\S+\s+(\S+)$", line)
        if m:
            sym_map[m.group(3)] = (int(m.group(1), 16), int(m.group(2)))

    pg_start = sym_map.get("__pg_registry_start", (0, 0))[0]
    pg_end = sym_map.get("__pg_registry_end", (0, 0))[0]
    sram_end = sym_map.get("_end", (0, 0))[0]
    stack_sz = sym_map.get("_stack_size", (0, 0))[0]
    eeprom_sz = sym_map.get("eepromData", (0, 0))[1]

    bv = subprocess.run(["bash", "./src/test/unit/aries/build_verify.sh"], cwd=REPO_ROOT, capture_output=True, text=True, check=False)
    with open(os.path.join(out_dir, "build_verify.log"), "w", encoding="utf-8") as fh:
        fh.write(bv.stdout + ("\n" + bv.stderr if bv.stderr else ""))

    env = os.environ.copy()
    if expect_m10:
        env["ARIES_EXPECT_M10_MAG"] = "1"
        env["ARIES_EXPECT_M10_PROBE"] = "1"
    ei = subprocess.run(
        ["python3", "src/test/unit/aries_elf_invariants_unittest.py", "-v"],
        cwd=REPO_ROOT,
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )
    with open(os.path.join(out_dir, "elf_invariants.log"), "w", encoding="utf-8") as fh:
        fh.write(ei.stdout + ("\n" + ei.stderr if ei.stderr else ""))

    key_symbols = [
        "gpsUpdate", "ist8310Detect", "lis3mdlDetect", "icm426xxSpiDetect",
        "bmp388BeginForcedMeasurement", "crsfDataReceive", "mavlinkSendHeartbeat",
        "ariesUsbMuxSetPhysicalPort", "thejas32_pwm_timer1_isr",
        "ariesIna219GetSample", "adcState", "ariesProbeTickMain",
    ]
    present_names = {s.split()[2] for s in sym_lines}
    metrics = {
        "profile": profile,
        "make_flags": make_flags,
        "bin_bytes": bin_bytes,
        "bin_sha256": sha256(bin_main),
        "text_bytes": text_b,
        "data_bytes": data_b,
        "bss_bytes": bss_b,
        "total_sram_bytes": total_sram_b,
        "limit_bytes": 247808,
        "headroom_bytes": 247808 - total_sram_b,
        "pg_registry_bytes": pg_end - pg_start,
        "eeprom_data_bytes": eeprom_sz,
        "stack_size_bytes": stack_sz,
        "sram_end_hex": f"0x{sram_end:08x}",
        "defined_symbol_count": len(sym_lines),
        "build_verify_rc": bv.returncode,
        "elf_invariants_rc": ei.returncode,
        "key_symbols_present": {k: (k in present_names) for k in key_symbols},
    }
    with open(os.path.join(out_dir, "metrics.json"), "w", encoding="utf-8") as fh:
        json.dump(metrics, fh, indent=2)

    print(json.dumps(metrics, indent=2))
    return 0 if (bv.returncode == 0 and ei.returncode == 0) else 1


if __name__ == "__main__":
    raise SystemExit(main())
