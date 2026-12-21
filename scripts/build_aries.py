#!/usr/bin/env python3
"""Thin CLI build wrapper for ARIES v3.0 backed directly by device_registry.mk."""

import argparse
import os
import re
import shlex
import subprocess
import sys

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
REGISTRY_MK = os.path.join(REPO_ROOT, "src", "platform", "ARIES", "mk", "device_registry.mk")


def load_registry_choices():
    choices = {}
    with open(REGISTRY_MK, "r", encoding="utf-8") as fh:
        for line in fh:
            match = re.match(r"^(ARIES_[A-Z0-9_]+)_CHOICES\s*:=\s*(.+?)\s*$", line)
            if match:
                choices[match.group(1)] = match.group(2).split()
    return choices


def main():
    choices = load_registry_choices()
    parser = argparse.ArgumentParser(
        description="Build Betaflight for ARIES v3.0 with declarative per-slot hardware selection."
    )
    parser.add_argument("--list", action="store_true", help="List available hardware slot options and exit.")
    parser.add_argument("--dry-run", action="store_true", help="Print the resolved make command without executing.")
    parser.add_argument("--clean", action="store_true", help="Run clean before building.")
    parser.add_argument("-j", "--jobs", type=int, default=4, help="Parallel make jobs (default: 4).")
    parser.add_argument("--flight-mode", default="BENCH_DUAL_USB",
                        choices=["BENCH", "LEAN_MSP", "MAVLINK_ONLY", "BENCH_DUAL_USB"])
    parser.add_argument("--ina219", choices=["0", "1"], default=None)
    parser.add_argument("--cli", choices=["0", "1"], default="0")
    parser.add_argument("--probe", choices=["0", "1"], default="1")
    parser.add_argument("--dev-log", choices=["0", "1"], default="0")
    if "ARIES_GPS" in choices:
        parser.add_argument("--gps", choices=choices["ARIES_GPS"], default=None)
    if "ARIES_MAG" in choices:
        parser.add_argument("--mag", choices=choices["ARIES_MAG"], default=None)
    if "ARIES_IMU" in choices:
        parser.add_argument("--imu", choices=choices["ARIES_IMU"], default=None)
    if "ARIES_BARO" in choices:
        parser.add_argument("--baro", choices=choices["ARIES_BARO"], default=None)
    if "ARIES_RX" in choices:
        parser.add_argument("--rx", choices=choices["ARIES_RX"], default=None)
    if "ARIES_TELEM" in choices:
        parser.add_argument("--telem", choices=choices["ARIES_TELEM"], default=None)
    if "ARIES_VBAT" in choices:
        parser.add_argument("--vbat", choices=choices["ARIES_VBAT"], default=None)
    if "ARIES_CURR" in choices:
        parser.add_argument("--curr", choices=choices["ARIES_CURR"], default=None)
    if "ARIES_ESC" in choices:
        parser.add_argument("--esc", choices=choices["ARIES_ESC"], default=None)
    args = parser.parse_args()

    if args.list:
        for var in sorted(choices):
            print(f"{var}: {' '.join(choices[var])}")
        return 0

    make_vars = [
        "TARGET=ARIESV3",
        f"ARIES_FLIGHT_MODE={args.flight_mode}",
        f"ARIES_BENCH_CLI={args.cli}",
        f"ARIES_PROBE_DEBUG={args.probe}",
        f"ARIES_DEV_LOGGING={args.dev_log}",
    ]
    vbat_arg = getattr(args, "vbat", None)
    if vbat_arg is None:
        make_vars.append(f"ARIES_INA219_VBAT={args.ina219 if args.ina219 is not None else '1'}")
    elif args.ina219 is not None:
        make_vars.append(f"ARIES_INA219_VBAT={args.ina219}")
    for slot_arg, make_var in (
        ("gps", "ARIES_GPS"),
        ("mag", "ARIES_MAG"),
        ("imu", "ARIES_IMU"),
        ("baro", "ARIES_BARO"),
        ("rx", "ARIES_RX"),
        ("telem", "ARIES_TELEM"),
        ("vbat", "ARIES_VBAT"),
        ("curr", "ARIES_CURR"),
        ("esc", "ARIES_ESC"),
    ):
        val = getattr(args, slot_arg, None)
        if val is not None:
            make_vars.append(f"{make_var}={val}")

    # Default combined build alias when neither --gps nor --mag overrides it.
    if getattr(args, "gps", None) is None and getattr(args, "mag", None) is None:
        make_vars.append("ARIES_M10_GPS_BENCH=1")

    cmd = ["make"] + make_vars + [f"-j{args.jobs}"]
    if args.dry_run:
        if args.clean:
            print(" ".join(shlex.quote(t) for t in (["make"] + make_vars + ["clean"])))
        print(" ".join(shlex.quote(t) for t in cmd))
        return 0

    if args.clean:
        rc = subprocess.run(["make"] + make_vars + ["clean"], cwd=REPO_ROOT, check=False).returncode
        if rc != 0:
            return rc
    return subprocess.run(cmd, cwd=REPO_ROOT, check=False).returncode


if __name__ == "__main__":
    sys.exit(main())
