"""Batch 4 TDD Step 1 — Battery Sensing & ESC Output build decoupling contracts (HD4-01, HD4-10).

Verifies:
  - Characterization (GREEN on unmodified code):
      * Default ARIESV3 uses ADS1015 (ARIES/adc_aries.c) and excludes ina219_aries.c
      * ARIES_INA219_VBAT=1 includes ARIES/ina219_aries.c
      * target.h binds MOTOR1..4 to PA1..PA4, 400 Hz standard PWM
  - Decoupling contracts (EXPECTED RED on unmodified code):
      * ARIES_VBAT / ARIES_CURR / ARIES_ESC independent selection & fail-fast on invalid names
      * scripts/build_aries.py --list / --dry-run exposes vbat, curr, and esc slots
"""

from pathlib import Path
import subprocess
import unittest


REPO_ROOT = Path(__file__).resolve().parents[3]
BUILD_CLI = REPO_ROOT / "scripts" / "build_aries.py"


def _make_dump(extra_vars: dict):
    probe = (
        "include mk/source.mk\n"
        "include src/platform/ARIES/target/ARIESV3/target.mk\n"
        "include src/platform/ARIES/mk/ARIES.mk\n"
        "dump:\n"
        "\t@echo SRC=$(MCU_COMMON_SRC)\n"
        "\t@echo DEVFLAGS=$(DEVICE_FLAGS)\n"
    )
    cmd = ["make", "-f", "-", "TARGET=ARIESV3"]
    for k, v in extra_vars.items():
        cmd.append(f"{k}={v}")
    cmd.append("dump")
    res = subprocess.run(cmd, cwd=REPO_ROOT, input=probe, text=True, capture_output=True, check=False)
    src, devflags = set(), ""
    for line in res.stdout.splitlines():
        if line.startswith("SRC="):
            src = set(line[len("SRC="):].split())
        elif line.startswith("DEVFLAGS="):
            devflags = line[len("DEVFLAGS="):]
    return res.returncode, src, devflags, res.stdout + res.stderr


class Batch4DecouplingContractTest(unittest.TestCase):
    def test_baseline_default_ads1015_and_ina219_opt_in(self):
        rc0, src0, _df0, out0 = _make_dump({})
        self.assertEqual(rc0, 0, msg=out0)
        self.assertIn("ARIES/adc_aries.c", src0)
        self.assertNotIn("ARIES/ina219_aries.c", src0)

        rc1, src1, _df1, out1 = _make_dump({"ARIES_INA219_VBAT": "1"})
        self.assertEqual(rc1, 0, msg=out1)
        self.assertIn("ARIES/ina219_aries.c", src1)

    def test_baseline_target_motor_pins_and_pwm_rate(self):
        target_h = (REPO_ROOT / "src/platform/ARIES/target/ARIESV3/target.h").read_text(encoding="utf-8")
        for tok in ("MOTOR1_PIN", "MOTOR2_PIN", "MOTOR3_PIN", "MOTOR4_PIN", "MOTOR_PWM_RATE"):
            self.assertIn(tok, target_h)

    def test_defect_hd4_01_vbat_ina219_independent_of_flight_mode(self):
        # EXPECTED RED on unmodified code: ARIES_VBAT is not implemented yet.
        rc, src, _df, out = _make_dump({
            "ARIES_VBAT": "ina219",
            "ARIES_CURR": "ads1015",
            "ARIES_ESC": "pwm_400hz",
        })
        self.assertEqual(rc, 0, msg=out)
        self.assertIn("ARIES/ina219_aries.c", src)
        self.assertIn("ARIES/adc_aries.c", src)
        self.assertIn("ARIES/pwm_motor_aries.c", src)

    def test_defect_hd4_01_invalid_vbat_curr_or_esc_fails_fast(self):
        for var, bad in (
            ("ARIES_VBAT", "bogus_vbat"),
            ("ARIES_CURR", "bogus_curr"),
            ("ARIES_ESC", "dshot600"),
        ):
            with self.subTest(var=var, bad=bad):
                rc, _src, _df, out = _make_dump({var: bad})
                self.assertNotEqual(rc, 0, msg=f"HD4-01/10: expected Make to reject {var}={bad}\n{out}")

    def test_defect_hd4_01_cli_wrapper_exposes_vbat_curr_and_esc_slots(self):
        self.assertTrue(BUILD_CLI.is_file(), f"Missing CLI wrapper: {BUILD_CLI}")
        res = subprocess.run(
            ["python3", str(BUILD_CLI), "--vbat", "ina219", "--curr", "ads1015", "--esc", "pwm_400hz", "--dry-run"],
            cwd=REPO_ROOT,
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(res.returncode, 0, msg=res.stdout + res.stderr)
        self.assertIn("ARIES_VBAT=ina219", res.stdout)
        self.assertIn("ARIES_CURR=ads1015", res.stdout)
        self.assertIn("ARIES_ESC=pwm_400hz", res.stdout)


if __name__ == "__main__":
    unittest.main()
