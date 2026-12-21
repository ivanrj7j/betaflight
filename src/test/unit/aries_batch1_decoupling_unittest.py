#!/usr/bin/env python3
"""
Batch 1 TDD Step 1 — Decoupling Boundary & CLI-Wrapper Contract Tests.
ALL tests in this file test the TARGET decoupled architecture (EXPECTED RED
on the unmodified coupled codebase before Batch 1 implementation turns them GREEN).

Covers:
  - GNSS-MAG-01: Independent ARIES_GPS and ARIES_MAG selection + invalid-name fail-fast
  - GNSS-MAG-02: Zero ARIES_M10_GPS_BENCH vendor leakage inside src/main/io/gps.c & pg/gps.c
                 + generic DEFAULT_GPS_BAUD / DEFAULT_GPS_AUTOCONFIG support
  - CLI wrapper contract: scripts/build_aries.py (--list and --gps/--mag mapping)
"""

import os
import subprocess
import tempfile
import unittest

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
TARGET_MK = os.path.join(REPO_ROOT, "src", "platform", "ARIES", "target", "ARIESV3", "target.mk")
ARIES_MK = os.path.join(REPO_ROOT, "src", "platform", "ARIES", "mk", "ARIES.mk")
BUILD_WRAPPER = os.path.join(REPO_ROOT, "scripts", "build_aries.py")


def eval_aries_make(extra_vars):
    driver = f"""
TARGET := ARIESV3
FORKNAME := betaflight
ROOT := {REPO_ROOT}
SRC_DIR := {REPO_ROOT}/src/main
OBJECT_DIR := /tmp/aries-make-decouple-eval
ARIES_DIR := {REPO_ROOT}/src/platform/ARIES
TARGET_DIR := $(ARIES_DIR)/target/ARIESV3
LINKER_DIR := $(ARIES_DIR)/link
CC := true
CXX := true
include {TARGET_MK}
include {ARIES_MK}
dump_eval:
\t@echo "EXCLUDES=$(MCU_EXCLUDES)"
\t@echo "DEVFLAGS=$(DEVICE_FLAGS)"
\t@echo "ARIES_GPS=$(ARIES_GPS)"
\t@echo "ARIES_MAG=$(ARIES_MAG)"
"""
    with tempfile.NamedTemporaryFile("w", suffix=".mk", delete=False) as tf:
        tf.write(driver)
        mk_path = tf.name
    try:
        cmd = ["make", "-s", "-f", mk_path, "dump_eval"] + [f"{k}={v}" for k, v in extra_vars.items()]
        proc = subprocess.run(cmd, cwd=REPO_ROOT, capture_output=True, text=True, check=False)
        excludes = set()
        devflags = ""
        vals = {}
        for line in proc.stdout.splitlines():
            if line.startswith("EXCLUDES="):
                excludes = set(line[len("EXCLUDES="):].split())
            elif line.startswith("DEVFLAGS="):
                devflags = line[len("DEVFLAGS="):]
            elif "=" in line:
                k, v = line.split("=", 1)
                vals[k] = v
        return proc.returncode, excludes, devflags, vals, proc.stdout + proc.stderr
    finally:
        os.unlink(mk_path)


class Batch1DecouplingContractTest(unittest.TestCase):
    def test_defect_gnss_mag_02_src_main_gps_files_must_not_reference_vendor_m10_macro(self):
        # Common code in src/main/ must depend on generic capability macros, never PCB/bench names.
        for rel in ("src/main/io/gps.c", "src/main/pg/gps.c"):
            with self.subTest(file=rel):
                with open(os.path.join(REPO_ROOT, rel), "r", encoding="utf-8") as fh:
                    content = fh.read()
                self.assertNotIn(
                    "ARIES_M10_GPS_BENCH",
                    content,
                    f"GNSS-MAG-02: {rel} still leaks bench/module macro ARIES_M10_GPS_BENCH",
                )

    def test_defect_gnss_mag_01_gps_m10_can_pair_independently_with_mag_lis3mdl(self):
        # Swapping only compass to lis3mdl must leave GPS enabled and omit IST8310.
        rc, excludes, devflags, vals, out = eval_aries_make({
            "ARIES_FLIGHT_MODE": "BENCH",
            "ARIES_GPS": "m10_ubx",
            "ARIES_MAG": "lis3mdl",
        })
        self.assertEqual(rc, 0, out)
        self.assertEqual(vals.get("ARIES_GPS"), "m10_ubx", f"ARIES_GPS not supported yet: {vals}")
        self.assertEqual(vals.get("ARIES_MAG"), "lis3mdl", f"ARIES_MAG not supported yet: {vals}")
        self.assertNotIn("io/gps.c", excludes)
        self.assertNotIn("common/gps_conversion.c", excludes)
        self.assertNotIn("drivers/compass/compass_lis3mdl.c", excludes)
        self.assertIn("drivers/compass/compass_ist8310.c", excludes)
        self.assertIn("USE_MAG_LIS3MDL", devflags)
        self.assertNotIn("USE_MAG_IST8310", devflags)

    def test_defect_gnss_mag_01_gps_none_can_pair_independently_with_mag_ist8310(self):
        # Disabling GPS must not force IST8310 out of the build.
        rc, excludes, devflags, vals, out = eval_aries_make({
            "ARIES_FLIGHT_MODE": "BENCH",
            "ARIES_GPS": "none",
            "ARIES_MAG": "ist8310",
        })
        self.assertEqual(rc, 0, out)
        self.assertEqual(vals.get("ARIES_GPS"), "none")
        self.assertEqual(vals.get("ARIES_MAG"), "ist8310")
        self.assertIn("io/gps.c", excludes)
        self.assertNotIn("drivers/compass/compass_ist8310.c", excludes)
        self.assertIn("drivers/compass/compass_lis3mdl.c", excludes)
        self.assertIn("USE_MAG_IST8310", devflags)

    def test_defect_gnss_mag_02_ublox_auto_omits_fixed_stream_flag_and_keeps_mag(self):
        # Same UBX parser, bidirectional auto-config policy: must NOT set fixed-stream bypass.
        rc, excludes, devflags, vals, out = eval_aries_make({
            "ARIES_FLIGHT_MODE": "BENCH",
            "ARIES_GPS": "ublox_auto",
            "ARIES_MAG": "ist8310",
        })
        self.assertEqual(rc, 0, out)
        self.assertEqual(vals.get("ARIES_GPS"), "ublox_auto")
        self.assertNotIn("io/gps.c", excludes)
        self.assertNotIn("drivers/compass/compass_ist8310.c", excludes)
        self.assertNotIn("GPS_FIXED_STREAM_NO_AUTOCONFIG", devflags)

    def test_defect_gnss_mag_01_invalid_gps_or_mag_profile_name_fails_fast(self):
        # Unknown component names must abort Make loudly instead of silently falling back.
        for var, val in (("ARIES_GPS", "unknown_gnss"), ("ARIES_MAG", "unknown_mag")):
            with self.subTest(var=var, val=val):
                rc, _, _, _, out = eval_aries_make({"ARIES_FLIGHT_MODE": "BENCH", var: val})
                self.assertNotEqual(rc, 0, f"Expected Make to reject {var}={val}:\n{out}")

    def test_defect_cli_wrapper_build_aries_supports_list_and_dry_run_flags(self):
        # Thin CLI wrapper mapping --gps/--mag to Make variables from the single registry.
        self.assertTrue(os.path.isfile(BUILD_WRAPPER), f"Missing CLI wrapper: {BUILD_WRAPPER}")
        proc_list = subprocess.run(["python3", BUILD_WRAPPER, "--list"], cwd=REPO_ROOT, capture_output=True, text=True, check=False)
        self.assertEqual(proc_list.returncode, 0, proc_list.stderr)
        for token in ("m10_ubx", "ublox_auto", "none", "ist8310", "lis3mdl"):
            self.assertIn(token, proc_list.stdout)

        proc_dry = subprocess.run(
            ["python3", BUILD_WRAPPER, "--gps", "m10_ubx", "--mag", "lis3mdl", "--dry-run"],
            cwd=REPO_ROOT,
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc_dry.returncode, 0, proc_dry.stderr)
        self.assertIn("ARIES_GPS=m10_ubx", proc_dry.stdout)
        self.assertIn("ARIES_MAG=lis3mdl", proc_dry.stdout)

    def test_defect_gnss_mag_02_pg_gps_honors_generic_defaults_without_m10_macro(self):
        # Generic DEFAULT_GPS_BAUD / DEFAULT_GPS_AUTOCONFIG must control pgResetTemplate_gpsConfig
        # without defining ARIES_M10_GPS_BENCH.
        with open(os.path.join(REPO_ROOT, "src", "main", "pg", "gps.c"), "r", encoding="utf-8") as fh:
            src = fh.read()
        self.assertIn("DEFAULT_GPS_BAUD", src, "pg/gps.c does not honor generic DEFAULT_GPS_BAUD yet")
        self.assertIn("DEFAULT_GPS_AUTOCONFIG", src, "pg/gps.c does not honor generic DEFAULT_GPS_AUTOCONFIG yet")


if __name__ == "__main__":
    unittest.main(verbosity=2)
