#!/usr/bin/env python3
"""
Batch 1 TDD Step 1 — Real GNU Make build-gate & source-exclusion contract tests.
Evaluates the ACTUAL src/platform/ARIES/target/ARIESV3/target.mk and
src/platform/ARIES/mk/ARIES.mk (no hardcoded exclusion copies).

Audit IDs covered:
  - GNSS-MAG-01: Make exact '=1' vs C '>0' drift on ARIES_M10_GPS_BENCH
  - Baseline parity: M10=0 (LIS3MDL, no GPS/IST8310) vs M10=1 (GPS+IST8310, no LIS3MDL)
  - Mode guard: M10=1 rejects LEAN_MSP; invalid ARIES_INA219_VBAT fails fast
"""

import os
import subprocess
import tempfile
import unittest

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
TARGET_MK = os.path.join(REPO_ROOT, "src", "platform", "ARIES", "target", "ARIESV3", "target.mk")
ARIES_MK = os.path.join(REPO_ROOT, "src", "platform", "ARIES", "mk", "ARIES.mk")


def eval_aries_make(extra_vars):
    """Evaluate real target.mk -> ARIES.mk ordering and return (rc, excludes, device_flags, output)."""
    driver = f"""
TARGET := ARIESV3
FORKNAME := betaflight
ROOT := {REPO_ROOT}
SRC_DIR := {REPO_ROOT}/src/main
OBJECT_DIR := /tmp/aries-make-eval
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
"""
    with tempfile.NamedTemporaryFile("w", suffix=".mk", delete=False) as tf:
        tf.write(driver)
        mk_path = tf.name
    try:
        cmd = ["make", "-s", "-f", mk_path, "dump_eval"] + [f"{k}={v}" for k, v in extra_vars.items()]
        proc = subprocess.run(cmd, cwd=REPO_ROOT, capture_output=True, text=True, check=False)
        excludes = set()
        devflags = ""
        for line in proc.stdout.splitlines():
            if line.startswith("EXCLUDES="):
                excludes = set(line[len("EXCLUDES="):].split())
            elif line.startswith("DEVFLAGS="):
                devflags = line[len("DEVFLAGS="):]
        return proc.returncode, excludes, devflags, proc.stdout + proc.stderr
    finally:
        os.unlink(mk_path)


class Batch1BuildGateTest(unittest.TestCase):
    def test_default_m10_0_selects_lis3mdl_and_excludes_gps_and_ist8310(self):
        # Characterization (must pass today and after decoupling alias preservation)
        rc, excludes, devflags, out = eval_aries_make({"ARIES_FLIGHT_MODE": "BENCH", "ARIES_M10_GPS_BENCH": "0"})
        self.assertEqual(rc, 0, out)
        self.assertIn("io/gps.c", excludes)
        self.assertIn("common/gps_conversion.c", excludes)
        self.assertIn("drivers/compass/compass_ist8310.c", excludes)
        self.assertNotIn("drivers/compass/compass_lis3mdl.c", excludes)
        self.assertIn("-DARIES_M10_GPS_BENCH=0", devflags)

    def test_m10_1_combined_preset_selects_gps_and_ist8310_only(self):
        # Characterization (exact default full combined preset)
        rc, excludes, devflags, out = eval_aries_make({
            "ARIES_FLIGHT_MODE": "BENCH_DUAL_USB",
            "ARIES_M10_GPS_BENCH": "1",
            "ARIES_INA219_VBAT": "1",
            "ARIES_BENCH_CLI": "0",
            "ARIES_PROBE_DEBUG": "1",
            "ARIES_DEV_LOGGING": "0",
        })
        self.assertEqual(rc, 0, out)
        self.assertNotIn("io/gps.c", excludes)
        self.assertNotIn("common/gps_conversion.c", excludes)
        self.assertNotIn("drivers/compass/compass_ist8310.c", excludes)
        self.assertIn("drivers/compass/compass_lis3mdl.c", excludes)
        self.assertIn("-DARIES_M10_GPS_BENCH=1", devflags)
        self.assertIn("-DARIES_FLIGHT_MODE_BENCH_DUAL_USB=1", devflags)

    def test_m10_1_rejects_lean_msp_and_invalid_ina219_value(self):
        # Characterization: existing fail-fast guards must stay enforced.
        rc_lean, _, _, out_lean = eval_aries_make({"ARIES_FLIGHT_MODE": "LEAN_MSP", "ARIES_M10_GPS_BENCH": "1"})
        self.assertNotEqual(rc_lean, 0, out_lean)
        rc_ina, _, _, out_ina = eval_aries_make({"ARIES_FLIGHT_MODE": "BENCH", "ARIES_INA219_VBAT": "2"})
        self.assertNotEqual(rc_ina, 0, out_ina)

    def test_defect_gnss_mag_01_m10_value_2_must_be_rejected_by_make(self):
        # Contract test (EXPECTED RED before fixing GNSS-MAG-01):
        # Currently ARIES.mk/target.mk only check '=1' while C headers check '>0'.
        # Passing ARIES_M10_GPS_BENCH=2 leaves GPS and IST8310 excluded in Make
        # while enabling USE_GPS/USE_MAG_IST8310 in target.h -> broken link/drift!
        rc, excludes, devflags, out = eval_aries_make({
            "ARIES_FLIGHT_MODE": "BENCH",
            "ARIES_M10_GPS_BENCH": "2",
        })
        self.assertNotEqual(
            rc,
            0,
            f"GNSS-MAG-01: ARIES_M10_GPS_BENCH=2 was silently accepted! "
            f"devflags={devflags} gps_excluded={'io/gps.c' in excludes} "
            f"ist_excluded={'drivers/compass/compass_ist8310.c' in excludes}\n{out}",
        )


if __name__ == "__main__":
    unittest.main(verbosity=2)
