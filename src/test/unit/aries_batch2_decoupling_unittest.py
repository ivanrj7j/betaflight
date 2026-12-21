"""Batch 2 TDD Step 1 — Build & selection decoupling contracts (HD2-01, HD2-03, HD2-04).

Verifies:
  - Characterization (GREEN on unmodified code): current ARIESV3 defaults link ICM-42688P + BMP388
    with BMI270/BMP280 excluded, DEFAULT_PID_PROCESS_DENOM=8, GYRO_1_ALIGN=CW0_DEG,
    and BARO_I2C_INSTANCE=I2CDEV_0.
  - Decoupling contracts (EXPECTED RED on unmodified code):
      * ARIES_IMU / ARIES_BARO independent selection & fail-fast on invalid names
      * scripts/build_aries.py --list / --dry-run exposes imu and baro slots
      * ARIES_BARO=none cleanly excludes barometer_bmp388.c without breaking IMU
"""

from pathlib import Path
import subprocess
import unittest


REPO_ROOT = Path(__file__).resolve().parents[3]
BUILD_CLI = REPO_ROOT / "scripts" / "build_aries.py"


def _make_dump_excludes(extra_vars: dict):
    probe = (
        "include mk/source.mk\n"
        "include src/platform/ARIES/target/ARIESV3/target.mk\n"
        "include src/platform/ARIES/mk/ARIES.mk\n"
        "dump:\n"
        "\t@echo EXCLUDES=$(MCU_EXCLUDES)\n"
        "\t@echo DEVFLAGS=$(DEVICE_FLAGS)\n"
    )
    cmd = ["make", "-f", "-", "TARGET=ARIESV3"]
    for k, v in extra_vars.items():
        cmd.append(f"{k}={v}")
    cmd.append("dump")
    res = subprocess.run(cmd, cwd=REPO_ROOT, input=probe, text=True, capture_output=True, check=False)
    excludes = set()
    devflags = ""
    for line in res.stdout.splitlines():
        if line.startswith("EXCLUDES="):
            excludes = set(line[len("EXCLUDES="):].split())
        elif line.startswith("DEVFLAGS="):
            devflags = line[len("DEVFLAGS="):]
    return res.returncode, excludes, devflags, res.stdout + res.stderr


class Batch2DecouplingContractTest(unittest.TestCase):
    def test_baseline_default_keeps_icm426xx_and_bmp388_only(self):
        rc, excludes, _devflags, out = _make_dump_excludes({})
        self.assertEqual(rc, 0, msg=out)
        self.assertNotIn("drivers/accgyro/accgyro_spi_icm426xx.c", excludes)
        self.assertNotIn("drivers/barometer/barometer_bmp388.c", excludes)
        self.assertIn("drivers/accgyro/accgyro_spi_bmi270.c", excludes)
        self.assertIn("drivers/barometer/barometer_bmp280.c", excludes)

    def test_baseline_target_defaults_match_silicon_ground_truths(self):
        target_h = (REPO_ROOT / "src/platform/ARIES/target/ARIESV3/target.h").read_text(encoding="utf-8")
        self.assertIn("#define USE_BARO_BMP388", target_h)
        self.assertIn("#define BARO_I2C_INSTANCE", target_h)
        self.assertIn("I2CDEV_0", target_h)
        self.assertIn("#define USE_GYRO_SPI_ICM42688P", target_h)
        self.assertIn("#define USE_ACC_SPI_ICM42688P", target_h)
        self.assertIn("#define DEFAULT_PID_PROCESS_DENOM 8", target_h)
        self.assertIn("#define GYRO_1_ALIGN", target_h)
        self.assertIn("CW0_DEG", target_h)

    def test_defect_hd2_01_baro_none_excludes_bmp388_while_keeping_imu(self):
        # EXPECTED RED on unmodified code: ARIES_BARO is not implemented yet.
        rc, excludes, devflags, out = _make_dump_excludes({"ARIES_IMU": "icm42688p", "ARIES_BARO": "none"})
        self.assertEqual(rc, 0, msg=out)
        self.assertNotIn("drivers/accgyro/accgyro_spi_icm426xx.c", excludes)
        self.assertIn("drivers/barometer/barometer_bmp388.c", excludes)
        self.assertNotIn("ARIES_BARO_BMP388", devflags)

    def test_defect_hd2_01_invalid_imu_or_baro_name_fails_fast(self):
        # EXPECTED RED on unmodified code: Make silently ignores unknown ARIES_IMU / ARIES_BARO.
        for var, bad_val in (("ARIES_IMU", "bogus_imu"), ("ARIES_BARO", "bogus_baro")):
            with self.subTest(var=var, bad_val=bad_val):
                rc, _excludes, _devflags, out = _make_dump_excludes({var: bad_val})
                self.assertNotEqual(rc, 0, msg=f"HD2-01: expected Make to reject {var}={bad_val}\n{out}")

    def test_defect_hd2_01_cli_wrapper_exposes_imu_and_baro_slots(self):
        # EXPECTED RED on unmodified code: scripts/build_aries.py does not exist yet.
        self.assertTrue(BUILD_CLI.is_file(), f"Missing CLI wrapper: {BUILD_CLI}")
        res_list = subprocess.run(
            ["python3", str(BUILD_CLI), "--list"],
            cwd=REPO_ROOT,
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(res_list.returncode, 0, msg=res_list.stdout + res_list.stderr)
        self.assertIn("icm42688p", res_list.stdout)
        self.assertIn("bmp388", res_list.stdout)

        res_dry = subprocess.run(
            ["python3", str(BUILD_CLI), "--imu", "icm42688p", "--baro", "none", "--dry-run"],
            cwd=REPO_ROOT,
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(res_dry.returncode, 0, msg=res_dry.stdout + res_dry.stderr)
        self.assertIn("ARIES_IMU=icm42688p", res_dry.stdout)
        self.assertIn("ARIES_BARO=none", res_dry.stdout)


if __name__ == "__main__":
    unittest.main()
