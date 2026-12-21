#!/usr/bin/env python3
"""Parallel gcov line & branch coverage baseline extractor for Batch 1-4 production files."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import json
import os
import re
import subprocess
from typing import Dict, List, Optional, Tuple

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
DEFAULT_OBJ_DIR = "/tmp/aries-host-obj"
DEFAULT_COV_DIR = "/tmp/aries-host-cov"
DEFAULT_OUT_JSON = os.path.join(REPO_ROOT, "src", "test", "unit", "baselines", "host_tests", "gcov_branch_summary.json")

TARGET_BASENAMES = {
    "gps.c", "compass_ist8310.c", "compass_lis3mdl.c", "compass.c",
    "accgyro_spi_icm426xx.c", "accgyro_mpu.c", "gyro_sync.c", "gyro_init.c",
    "barometer_bmp388.c", "barometer.c",
    "crsf.c", "rx.c", "failsafe.c", "mavlink.c", "telemetry.c", "serial_usb_mux.c",
    "serial_uart_aries.c", "bus_i2c_aries.c", "bus_i2c_busdev.c", "bus_spi_aries.c", "exti_aries.c",
    "adc_aries.c", "ina219_aries.c", "voltage.c", "current.c", "battery.c",
    "pwm_motor_aries.c", "motor.c", "config.c", "serial_feature_map.c", "serial.c",
}


def _run_one(item: Tuple[str, str, str, str]) -> Optional[dict]:
    base, suite, gcno_path, gcda_path = item
    gcno_peer = gcda_path[:-5] + ".gcno"
    if not os.path.isfile(gcno_peer):
        try:
            os.symlink(gcno_path, gcno_peer)
        except FileExistsError:
            pass
    proc = subprocess.run(["gcov", "-b", "-n", gcda_path], cwd=REPO_ROOT, capture_output=True, text=True, check=False)
    cur_file = None
    lines_pct = branches_pct = None
    lines_total = branches_total = 0
    for line in proc.stdout.splitlines():
        mf = re.match(r"^File '(.+)'$", line)
        if mf:
            cur_file = os.path.basename(mf.group(1))
            lines_pct = branches_pct = None
            lines_total = branches_total = 0
        elif cur_file == base:
            ml = re.match(r"^Lines executed:([\d.]+)% of (\d+)$", line)
            if ml:
                lines_pct, lines_total = float(ml.group(1)), int(ml.group(2))
            mb = re.match(r"^Branches executed:([\d.]+)% of (\d+)$", line)
            if mb:
                branches_pct, branches_total = float(mb.group(1)), int(mb.group(2))
            mt = re.match(r"^Taken at least once:([\d.]+)% of (\d+)$", line)
            if mt:
                return {
                    "file": base,
                    "suite": suite,
                    "best_suite_line_pct": lines_pct or 0.0,
                    "lines_total": lines_total,
                    "best_suite_branch_exec_pct": branches_pct or 0.0,
                    "best_suite_branch_taken_pct": float(mt.group(1)),
                    "branches_total": branches_total,
                }
    return None


def main() -> int:
    ap = argparse.ArgumentParser(description="Extract parallel gcov branch coverage summary.")
    ap.add_argument("--obj-dir", default=DEFAULT_OBJ_DIR)
    ap.add_argument("--cov-dir", default=DEFAULT_COV_DIR)
    ap.add_argument("--out", default=DEFAULT_OUT_JSON)
    ap.add_argument("--jobs", type=int, default=(os.cpu_count() or 4))
    args = ap.parse_args()

    work: List[Tuple[str, str, str, str]] = []
    for root, _, files in os.walk(args.obj_dir):
        for fn in files:
            if not fn.endswith(".gcno"):
                continue
            stem_name = fn[:-5]
            base = os.path.basename(stem_name if stem_name.endswith(".c") else stem_name + ".c")
            if base not in TARGET_BASENAMES:
                continue
            gcno_path = os.path.join(root, fn)
            gcda_path = os.path.join(args.cov_dir, gcno_path.lstrip("/")[:-5] + ".gcda")
            if os.path.isfile(gcda_path):
                work.append((base, os.path.relpath(root, args.obj_dir), gcno_path, gcda_path))

    best: Dict[str, dict] = {}
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        for fut in as_completed([pool.submit(_run_one, item) for item in work]):
            rec = fut.result()
            if rec is None:
                continue
            prev = best.get(rec["file"])
            if prev is None or rec["best_suite_line_pct"] > prev["best_suite_line_pct"]:
                best[rec["file"]] = rec

    ordered = [best[k] for k in sorted(best)]
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    with open(args.out, "w", encoding="utf-8") as fh:
        json.dump({
            "note": "Per-file best single-suite gcov coverage (not union across suites); baseline floor before decoupling.",
            "files_covered": len(ordered),
            "files_requested": len(TARGET_BASENAMES),
            "missing_gcda_files": sorted(TARGET_BASENAMES - set(best)),
            "coverage": ordered,
        }, fh, indent=2)
    print(f"Captured gcov branch baseline for {len(ordered)} / {len(TARGET_BASENAMES)} files -> {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
