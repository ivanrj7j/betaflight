#!/usr/bin/env python3
"""Fast parallel host unit-test runner & baseline recorder for ARIES Batches 1-4.

Optimizations:
  1. Single parallel `make -j<nproc> -k` build across all selected suite binaries.
  2. Parallel test execution via ThreadPoolExecutor with deterministic sorted logging.
  3. Warm incremental OBJECT_DIR by default (--clean forces a fresh rebuild).
  4. Auto-detected `ccache` across suites (unless --no-ccache).
  5. Opt-in gcov instrumentation (--cov); disabled by default for rapid TDD loops.
  6. Affected-batch filtering (--batch 1|2|3|4|all).
"""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import glob
import json
import os
import re
import shutil
import subprocess
import time
from typing import Dict, List, Tuple

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
DEFAULT_OBJ_DIR = "/tmp/aries-host-obj"
DEFAULT_COV_DIR = "/tmp/aries-host-cov"
DEFAULT_OUT_DIR = os.path.join(REPO_ROOT, "src", "test", "unit", "baselines", "host_tests")

EXTRA_CPP = [
    "scheduler_unittest",
    "gps_conversion_unittest",
    "compass_ist8310_unittest",
    "baro_bmp388_unittest",
    "baro_bmp280_unittest",
]

HOST_PY = [
    "src/test/unit/aries_build_verify_script_unittest.py",
    "src/test/unit/aries_com_proxy_unittest.py",
    "src/test/unit/aries_er8_capture_unittest.py",
    "src/test/unit/aries_phase10_artifact_unittest.py",
    "src/test/unit/aries_phase8_bench_unittest.py",
    "src/test/unit/aries_replay_fake_bytes_unittest.py",
]

BATCH_PATTERNS: Dict[str, Tuple[str, ...]] = {
    "1": ("gps", "compass", "ist8310", "i2c_sensors", "ina219", "uart_hw", "replay_loader"),
    "2": ("imu", "icm42688", "baro", "bmp", "spi_hw", "exti", "gyro", "i2c_sensors", "scheduler"),
    "3": ("rx_", "crsf", "er8", "dual_usb", "mavlink", "uart", "msp", "phase8", "replay_loader"),
    "4": ("pwm", "motor", "battery", "adc", "ina219", "i2c_sensors", "phase10_integration", "scheduler"),
}


def parse_gtest_counts(text: str) -> Tuple[int, int, int]:
    m_pass = re.search(r"\[\s+PASSED\s+\]\s+(\d+)\s+test", text)
    m_fail = re.search(r"\[\s+FAILED\s+\]\s+(\d+)\s+test", text)
    m_skip = re.search(r"\[\s+SKIPPED\s+\]\s+(\d+)\s+test", text)
    return (
        int(m_pass.group(1)) if m_pass else 0,
        int(m_fail.group(1)) if m_fail else 0,
        int(m_skip.group(1)) if m_skip else 0,
    )


def parse_unittest_counts(text: str) -> Tuple[int, int, int]:
    m_ran = re.search(r"Ran\s+(\d+)\s+test", text)
    ran = int(m_ran.group(1)) if m_ran else 0
    m_sk = re.search(r"skipped=(\d+)", text)
    sk = int(m_sk.group(1)) if m_sk else 0
    m_fa = re.search(r"failures=(\d+)", text)
    m_er = re.search(r"errors=(\d+)", text)
    bad = (int(m_fa.group(1)) if m_fa else 0) + (int(m_er.group(1)) if m_er else 0)
    return max(0, ran - bad - sk), bad, sk


def select_suites(batch: str) -> Tuple[List[str], List[str]]:
    aries_cpp = sorted(
        os.path.splitext(os.path.basename(p))[0]
        for p in glob.glob(os.path.join(REPO_ROOT, "src", "test", "unit", "aries_*_unittest.cc"))
    )
    all_cpp = aries_cpp + EXTRA_CPP
    if batch == "all":
        return all_cpp, list(HOST_PY)
    keys = BATCH_PATTERNS[batch]
    sel_cpp = [s for s in all_cpp if any(k in s for k in keys)]
    sel_py = [p for p in HOST_PY if any(k in p for k in keys) or "replay_fake_bytes" in p]
    return sel_cpp, sel_py


def run_cpp_binary(name: str, bin_path: str, cov_dir: str, shuffle: bool) -> Tuple[dict, str]:
    if not os.path.isfile(bin_path):
        return (
            {"suite": name, "status": "BUILD_FAIL", "rc": -1, "passed": 0, "failed": 0, "skipped": 0, "duration_s": 0.0},
            f"Binary missing after make: {bin_path}\n",
        )
    cmd = [bin_path]
    if shuffle:
        cmd.append("--gtest_shuffle")
    env = os.environ.copy()
    env["GCOV_PREFIX"] = cov_dir
    env["GCOV_PREFIX_STRIP"] = "0"
    t0 = time.monotonic()
    proc = subprocess.run(cmd, cwd=os.path.join(REPO_ROOT, "src", "test"), env=env, capture_output=True, text=True, check=False)
    dt = round(time.monotonic() - t0, 3)
    combined = proc.stdout + ("\n" + proc.stderr if proc.stderr else "")
    passed, failed, skipped = parse_gtest_counts(combined)
    status = "PASS" if proc.returncode == 0 else "FAIL"
    return (
        {"suite": name, "status": status, "rc": proc.returncode, "passed": passed, "failed": failed, "skipped": skipped, "duration_s": dt},
        combined,
    )


def run_py_suite(rel: str) -> Tuple[dict, str]:
    t0 = time.monotonic()
    proc = subprocess.run(["python3", "-m", "unittest", rel, "-v"], cwd=REPO_ROOT, capture_output=True, text=True, check=False)
    dt = round(time.monotonic() - t0, 3)
    combined = proc.stdout + ("\n" + proc.stderr if proc.stderr else "")
    passed, failed, skipped = parse_unittest_counts(combined)
    status = "PASS" if proc.returncode == 0 else "FAIL"
    return (
        {"suite": rel, "status": status, "rc": proc.returncode, "passed": passed, "failed": failed, "skipped": skipped, "duration_s": dt},
        combined,
    )


def main() -> int:
    ap = argparse.ArgumentParser(description="Parallel ARIES host unit test runner & baseline recorder.")
    ap.add_argument("--batch", choices=("all", "1", "2", "3", "4"), default="all")
    ap.add_argument("--clean", action="store_true", help="Wipe OBJECT_DIR before building")
    ap.add_argument("--cov", action="store_true", help="Enable gcov instrumentation (USE_COVERAGE=YES)")
    ap.add_argument("--no-ccache", action="store_true", help="Disable auto-detected ccache")
    ap.add_argument("--shuffle", action="store_true", help="Pass --gtest_shuffle to C++ binaries")
    ap.add_argument("--jobs", type=int, default=(os.cpu_count() or 4), help="Parallel make/exec jobs")
    ap.add_argument("--obj-dir", default=DEFAULT_OBJ_DIR)
    ap.add_argument("--cov-dir", default=DEFAULT_COV_DIR)
    ap.add_argument("--out-dir", default=DEFAULT_OUT_DIR)
    ap.add_argument("--write-baseline", action="store_true", help="Save summary.json & host_suite_output.log")
    args = ap.parse_args()

    cpp_suites, py_suites = select_suites(args.batch)
    if args.clean and os.path.isdir(args.obj_dir):
        shutil.rmtree(args.obj_dir)
    os.makedirs(args.obj_dir, exist_ok=True)
    if args.cov and os.path.isdir(args.cov_dir):
        shutil.rmtree(args.cov_dir)
    os.makedirs(args.cov_dir, exist_ok=True)

    wall_t0 = time.monotonic()
    targets = [f"{args.obj_dir}/{name}/{name}" for name in cpp_suites]
    make_cmd = [
        "make", "-C", "src/test", f"-j{args.jobs}", "-k",
        f"OBJECT_DIR={args.obj_dir}",
        f"USE_COVERAGE={'YES' if args.cov else ''}",
    ]
    make_env = os.environ.copy()
    use_ccache = (not args.no_ccache) and (shutil.which("ccache") is not None)
    if use_ccache:
        ccache_dir = make_env.get("CCACHE_DIR", "/tmp/aries-ccache")
        os.makedirs(ccache_dir, exist_ok=True)
        make_env["CCACHE_DIR"] = ccache_dir
        make_cmd.extend(["CC=ccache gcc", "CXX=ccache g++"])
    make_cmd.extend(targets)

    build_t0 = time.monotonic()
    build_proc = subprocess.run(make_cmd, cwd=REPO_ROOT, env=make_env, capture_output=True, text=True, check=False)
    build_s = round(time.monotonic() - build_t0, 2)

    # Execute all compiled C++ suites and Python suites concurrently.
    exec_t0 = time.monotonic()
    cpp_results: Dict[str, Tuple[dict, str]] = {}
    py_results: Dict[str, Tuple[dict, str]] = {}
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        futs_cpp = {
            pool.submit(run_cpp_binary, name, f"{args.obj_dir}/{name}/{name}", args.cov_dir, args.shuffle): name
            for name in cpp_suites
        }
        futs_py = {pool.submit(run_py_suite, rel): rel for rel in py_suites}
        for fut in as_completed(futs_cpp):
            cpp_results[futs_cpp[fut]] = fut.result()
        for fut in as_completed(futs_py):
            py_results[futs_py[fut]] = fut.result()
    exec_s = round(time.monotonic() - exec_t0, 2)
    wall_s = round(time.monotonic() - wall_t0, 2)

    cpp_list = [cpp_results[n][0] for n in cpp_suites]
    py_list = [py_results[r][0] for r in py_suites]
    totals = {
        "batch": args.batch,
        "jobs": args.jobs,
        "ccache": use_ccache,
        "coverage": args.cov,
        "shuffle": args.shuffle,
        "build_s": build_s,
        "exec_s": exec_s,
        "wall_s": wall_s,
        "make_rc": build_proc.returncode,
        "cpp_suites_total": len(cpp_list),
        "cpp_suites_pass": sum(1 for r in cpp_list if r["status"] == "PASS"),
        "cpp_suites_fail": sum(1 for r in cpp_list if r["status"] != "PASS"),
        "cpp_tests_pass": sum(r["passed"] for r in cpp_list),
        "cpp_tests_fail": sum(r["failed"] for r in cpp_list),
        "cpp_tests_skip": sum(r["skipped"] for r in cpp_list),
        "py_suites_total": len(py_list),
        "py_suites_pass": sum(1 for r in py_list if r["status"] == "PASS"),
        "py_suites_fail": sum(1 for r in py_list if r["status"] != "PASS"),
        "py_tests_pass": sum(r["passed"] for r in py_list),
        "py_tests_fail": sum(r["failed"] for r in py_list),
        "py_tests_skip": sum(r["skipped"] for r in py_list),
    }

    for r in cpp_list:
        if r["status"] != "PASS":
            print(f"[{r['status']}] {r['suite']} (rc={r['rc']})")
    for r in py_list:
        if r["status"] != "PASS":
            print(f"[{r['status']}] {r['suite']} (rc={r['rc']})")
    print(json.dumps(totals, indent=2))

    if args.write_baseline:
        os.makedirs(args.out_dir, exist_ok=True)
        with open(os.path.join(args.out_dir, "summary.json"), "w", encoding="utf-8") as jf:
            json.dump({"totals": totals, "cpp": cpp_list, "python": py_list}, jf, indent=2)
        with open(os.path.join(args.out_dir, "host_suite_output.log"), "w", encoding="utf-8") as lf:
            lf.write(f"=== ARIES Fast Host Run (batch={args.batch}, jobs={args.jobs}, ccache={use_ccache}, cov={args.cov}) ===\n")
            lf.write(f"build_s={build_s} exec_s={exec_s} wall_s={wall_s} make_rc={build_proc.returncode}\n\n")
            if build_proc.returncode != 0:
                lf.write("--- MAKE STDERR/STDOUT ---\n" + build_proc.stdout + "\n" + build_proc.stderr + "\n\n")
            for n in cpp_suites:
                r, txt = cpp_results[n]
                lf.write(f"--- C++ {n}: {r['status']} (pass={r['passed']} fail={r['failed']} skip={r['skipped']}, {r['duration_s']}s) ---\n")
                if r["status"] != "PASS":
                    lf.write(txt + "\n")
            for rel in py_suites:
                r, txt = py_results[rel]
                lf.write(f"--- PY {rel}: {r['status']} (pass={r['passed']} fail={r['failed']} skip={r['skipped']}, {r['duration_s']}s) ---\n")
                if r["status"] != "PASS":
                    lf.write(txt + "\n")
            lf.write("\n=== TOTALS ===\n" + json.dumps(totals, indent=2) + "\n")

    return 0 if (totals["cpp_suites_fail"] == 0 and totals["py_suites_fail"] == 0) else 1


if __name__ == "__main__":
    raise SystemExit(main())
