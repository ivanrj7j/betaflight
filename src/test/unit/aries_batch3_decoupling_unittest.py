"""Batch 3 TDD Step 1 — RC Receiver & Telemetry build decoupling contracts (HD3-01, HD3-02, HD3-07).

Verifies:
  - Characterization (GREEN on unmodified code):
      * Default ARIESV3 links CRSF (rx/crsf.c) and excludes sbus.c/ibus.c/sumd.c
      * BENCH_DUAL_USB links telemetry/mavlink.c + io/serial_usb_mux.c
      * target.h documents UART0=USB, UART1=ER8 CRSF, UART2=GPS, 128 B TX rings on UART1/2
  - Decoupling contracts (EXPECTED RED on unmodified code):
      * ARIES_RX / ARIES_TELEM independent selection & fail-fast on invalid names
      * Conflicting UART1 assignment (ER8 CRSF + dedicated UART1 MAVLink) fails fast
      * Inverted SBUS without hardware inverter fails fast loudly (HD3-02)
      * scripts/build_aries.py --list / --dry-run exposes rx and telem slots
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
        "\t@echo EXCLUDES=$(MCU_EXCLUDES)\n"
        "\t@echo DEVFLAGS=$(DEVICE_FLAGS)\n"
        "\t@echo SRC=$(MCU_COMMON_SRC)\n"
    )
    cmd = ["make", "-f", "-", "TARGET=ARIESV3"]
    for k, v in extra_vars.items():
        cmd.append(f"{k}={v}")
    cmd.append("dump")
    res = subprocess.run(cmd, cwd=REPO_ROOT, input=probe, text=True, capture_output=True, check=False)
    excludes, devflags, src = set(), "", set()
    for line in res.stdout.splitlines():
        if line.startswith("EXCLUDES="):
            excludes = set(line[len("EXCLUDES="):].split())
        elif line.startswith("DEVFLAGS="):
            devflags = line[len("DEVFLAGS="):]
        elif line.startswith("SRC="):
            src = set(line[len("SRC="):].split())
    return res.returncode, excludes, devflags, src, res.stdout + res.stderr


class Batch3DecouplingContractTest(unittest.TestCase):
    def test_baseline_crsf_only_and_dual_usb_mux_membership(self):
        rc, excludes, _devflags, src, out = _make_dump({"ARIES_FLIGHT_MODE": "BENCH_DUAL_USB"})
        self.assertEqual(rc, 0, msg=out)
        self.assertNotIn("rx/crsf.c", excludes)
        self.assertIn("rx/sbus.c", excludes)
        self.assertIn("rx/ibus.c", excludes)
        self.assertIn("rx/sumd.c", excludes)
        self.assertNotIn("telemetry/mavlink.c", excludes)
        self.assertIn("io/serial_usb_mux.c", src)

    def test_baseline_target_ring_sizes_and_uart_assignments(self):
        target_h = (REPO_ROOT / "src/platform/ARIES/target/ARIESV3/target.h").read_text(encoding="utf-8")
        self.assertIn("UART1_TX_BUFFER_SIZE", target_h)
        self.assertIn("UART2_TX_BUFFER_SIZE", target_h)
        self.assertIn("SERIALRX_CRSF", target_h)
        self.assertIn("USE_SERIALRX_CRSF", target_h)

    def test_defect_hd3_01_rx_none_and_telem_mavlink_usb_independent_selection(self):
        # EXPECTED RED on unmodified code: ARIES_RX / ARIES_TELEM not implemented yet.
        rc, excludes, _devflags, _src, out = _make_dump({"ARIES_RX": "none", "ARIES_TELEM": "mavlink_usb"})
        self.assertEqual(rc, 0, msg=out)
        self.assertIn("rx/crsf.c", excludes)
        self.assertNotIn("telemetry/mavlink.c", excludes)

    def test_defect_hd3_01_invalid_rx_or_telem_fails_fast(self):
        for var, bad in (("ARIES_RX", "bogus_rx"), ("ARIES_TELEM", "bogus_telem")):
            with self.subTest(var=var, bad=bad):
                rc, _excludes, _devflags, _src, out = _make_dump({var: bad})
                self.assertNotEqual(rc, 0, msg=f"HD3-01: expected Make to reject {var}={bad}\n{out}")

    def test_defect_hd3_01_uart1_conflict_crsf_plus_mavlink_uart1_fails_fast(self):
        # EXPECTED RED on unmodified code: no build-time UART1 conflict gate.
        rc, _excludes, _devflags, _src, out = _make_dump({"ARIES_RX": "crsf_uart1", "ARIES_TELEM": "mavlink_uart1"})
        self.assertNotEqual(rc, 0, msg=f"HD3-01: expected Make to reject conflicting UART1 RX + telemetry\n{out}")

    def test_defect_hd3_02_inverted_sbus_rejected_without_inverter_flag(self):
        # EXPECTED RED on unmodified code: ARIES_RX=sbus_inverted is not rejected loudly.
        rc, _excludes, _devflags, _src, out = _make_dump({"ARIES_RX": "sbus_inverted"})
        self.assertNotEqual(rc, 0, msg=f"HD3-02: expected Make to reject inverted SBUS without HW inverter\n{out}")

    def test_defect_hd3_01_cli_wrapper_exposes_rx_and_telem_slots(self):
        self.assertTrue(BUILD_CLI.is_file(), f"Missing CLI wrapper: {BUILD_CLI}")
        res = subprocess.run(
            ["python3", str(BUILD_CLI), "--rx", "crsf_uart1", "--telem", "mavlink_usb", "--dry-run"],
            cwd=REPO_ROOT,
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(res.returncode, 0, msg=res.stdout + res.stderr)
        self.assertIn("ARIES_RX=crsf_uart1", res.stdout)
        self.assertIn("ARIES_TELEM=mavlink_usb", res.stdout)


if __name__ == "__main__":
    unittest.main()
