#!/usr/bin/env python3
"""Run ZCU102 300MHz full board verification using repo-local assets only."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import shutil
import statistics
import struct
import subprocess
import time
from pathlib import Path
import sys

FLOW_DIR = Path(__file__).resolve().parent
REPO_ROOT = FLOW_DIR.parents[3]
BENCH_DIR = REPO_ROOT / "scripts/zcu102/bench"
QUICK_DIR = BENCH_DIR / "20261111_quick_screen_v4"
P4_DIR = BENCH_DIR / "20261111_p4"
V4_DIR = P4_DIR / "steady_v4"
RAIL_AUDIT_PATH = BENCH_DIR / "20261111_binary_time/power_rails_audit/rail_audit.json"

GOLDEN_RESULTS_SHA256 = "1f8578ca6eb17e41685954bfb47712c5887880544430e617eb068f37970c0926"
DENSE_GOP_PER_IMG = 3.823092736


def compute_pl_only_summary(summary: dict, pl_rails: list[str]) -> dict:
    rounds_out = []
    for r in summary["rounds"]:
        uw = r["rail_mean_uW"]
        fps = r["steady_fps"]
        gops = r["dense_equivalent_gops"]
        p_pl7 = sum(uw[k] for k in pl_rails) / 1e6
        p_vccint = uw["VCCINT"] / 1e6
        rounds_out.append({
            "P_PL7_W": p_pl7,
            "GOPS_W_PL7": gops / p_pl7,
            "mJ_image_PL7": 1000.0 * p_pl7 / fps,
            "P_VCCINT_W": p_vccint,
            "GOPS_W_VCCINT": gops / p_vccint,
            "mJ_image_VCCINT": 1000.0 * p_vccint / fps,
        })
    n = len(rounds_out)
    agg = {}
    for key in rounds_out[0]:
        vals = [x[key] for x in rounds_out]
        agg[key] = {
            "mean": statistics.mean(vals),
            "sample_stddev": statistics.stdev(vals) if n > 1 else None,
        }
    agg["pl7_rails"] = pl_rails
    agg["pl7_rail_mean_W"] = {
        k: statistics.mean(r["rail_mean_uW"][k] / 1e6 for r in summary["rounds"])
        for k in pl_rails
    }
    return agg


def find_xsct() -> str:
    vitis_env = os.environ.get("XILINX_VITIS", "")
    candidates = [
        os.environ.get("XSCT_BIN", ""),
        shutil.which("xsct.bat") or "",
        shutil.which("xsct") or "",
        str(Path(vitis_env) / "bin/xsct.bat") if vitis_env else "",
        str(Path(vitis_env) / "bin/xsct") if vitis_env else "",
        r"C:\Xilinx\2025.1\Vitis\bin\xsct.bat",
        r"D:\Xilinx\2025.1\Vitis\bin\xsct.bat",
        r"D:\App\Xilinx\Vitis_2025.1\2025.1\Vitis\bin\xsct.bat",
        r"C:\Xilinx\Vitis\2025.1\bin\xsct.bat",
        r"D:\Xilinx\Vitis\2025.1\bin\xsct.bat",
        "/tools/Xilinx/2025.1/Vitis/bin/xsct",
        "/tools/Xilinx/Vitis/2025.1/bin/xsct",
        "/opt/Xilinx/2025.1/Vitis/bin/xsct",
        "/opt/Xilinx/Vitis/2025.1/bin/xsct",
    ]
    for c in candidates:
        if c and Path(c).is_file():
            return c
    raise FileNotFoundError("Could not locate xsct executable; set XSCT_BIN or add Vitis/bin to PATH.")


def run_cmd(cmd, log_path: Path, env: dict, expect_marker: str | None = None):
    t0 = time.perf_counter()
    with log_path.open("w", encoding="utf-8") as f:
        proc = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT, env=env, text=True)
    dt = time.perf_counter() - t0
    out = log_path.read_text(encoding="utf-8", errors="replace")
    print(f"[{log_path.name}] rc={proc.returncode} elapsed={dt:.1f}s", flush=True)
    if proc.returncode != 0 or (expect_marker and expect_marker not in out):
        print(out[-3000:], flush=True)
        raise RuntimeError(
            f"Command failed (rc={proc.returncode}, missing_marker={expect_marker!r}): {cmd}"
        )
    return out, dt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bit", required=True, type=Path, help="Path to implemented 300MHz .bit file")
    ap.add_argument("--build-id", required=True, help="Expected REG_BUILD_ID hex, e.g. 0x26111402")
    ap.add_argument("--out-dir", required=True, type=Path, help="Directory for board logs and JSON reports")
    args = ap.parse_args()

    bitfile = args.bit.resolve()
    if not bitfile.is_file():
        raise FileNotFoundError(f"Bitstream not found: {bitfile}")
    out_dir = args.out_dir.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    temp_dir = out_dir / "temp"
    temp_dir.mkdir(exist_ok=True)

    sys.path.insert(0, str(QUICK_DIR))
    sys.path.insert(0, str(V4_DIR))
    sys.path.insert(0, str(P4_DIR))
    import summarize_quick
    import summarize_v4

    xsct = find_xsct()
    env = os.environ.copy()
    env["TEMP"] = str(temp_dir)
    env["TMP"] = str(temp_dir)

    print("=== STEP 1: PROGRAMMING BITSTREAM & VERIFYING DDR PAYLOADS ===")
    run_cmd([xsct, str(FLOW_DIR / "program_and_stage.tcl"), str(bitfile), args.build_id],
            out_dir / "01_program_and_stage.log", env, expect_marker="STAGE_READY")

    quick_elf = FLOW_DIR / "fw_r6" / "quick_screen_r6.elf"
    v4_elf = FLOW_DIR / "fw_r6" / "steady_diag_v4_r6.elf"

    print(f"=== STEP 2: RUNNING QUICK SCREEN V4 (16-IMAGE PROFILE + 10-IMAGE GOLDEN, elf={quick_elf.name}) ===")
    quick_bin = out_dir / "quick_screen.bin"
    if quick_bin.exists():
        quick_bin.unlink()
    run_cmd([xsct, str(QUICK_DIR / "run_quick.tcl"), args.build_id, str(quick_elf), str(quick_bin)],
            out_dir / "02_quick_screen.log", env, expect_marker="QUICK_SCREEN_TRANSPORT_PASS")
    quick_summary = summarize_quick.summarize(quick_bin.read_bytes())
    (out_dir / "quick_summary.json").write_text(json.dumps(quick_summary, indent=2), encoding="utf-8")

    print(f"=== STEP 3: RUNNING FORMAL V4 STEADY-STATE FPS / GOPS / 18-RAIL POWER (elf={v4_elf.name}) ===")
    v4_bin = out_dir / "steady_v4.bin"
    v4_rb = out_dir / "steady_v4_readback_sample80.bin"
    for p in (v4_bin, v4_rb):
        if p.exists():
            p.unlink()
    run_cmd([xsct, str(P4_DIR / "run_representative_steady.tcl"), args.build_id,
             str(v4_elf), str(v4_bin), str(REPO_ROOT / "weights/campaign64_plus16.bin")],
            out_dir / "03_steady_v4.log", env, expect_marker="AUDIT_DIAGNOSTIC_PASS")
    v4_summary = summarize_v4.summarize(v4_bin.read_bytes())
    (out_dir / "steady_v4_summary.json").write_text(json.dumps(v4_summary, indent=2), encoding="utf-8")

    print("=== STEP 4: RUNNING FULL 50,000-IMAGE IMAGENET JTAG VALIDATION ===")
    out_50k, dt_50k = run_cmd([xsct, str(FLOW_DIR / "run_full50k.tcl"), args.build_id, str(out_dir)],
                              out_dir / "04_full50k.log", env, expect_marker="DUMPED_50K_ARTIFACTS")

    res_bin = out_dir / "full50k_results.bin"
    cyc_bin = out_dir / "full50k_cycles.bin"
    res_sha = hashlib.sha256(res_bin.read_bytes()).hexdigest()
    cyc_bytes = cyc_bin.read_bytes()
    n_chunks = len(cyc_bytes) // 4
    if n_chunks <= 0 or 50000 % n_chunks != 0:
        raise RuntimeError(f"Unexpected full50k_cycles.bin byte length: {len(cyc_bytes)} (n_chunks={n_chunks})")
    imgs_per_chunk = 50000 // n_chunks
    chunks = list(struct.unpack(f"<{n_chunks}I", cyc_bytes))
    total_50k_cycles = sum(chunks)
    mean_cyc_per_img_50k = total_50k_cycles / 50000.0
    m_hits = re.search(r"FULL50K_DONE\s+.*?\bhits=(\d+)", out_50k)
    if not m_hits:
        raise RuntimeError("Missing FULL50K_DONE hits=<N> in 04_full50k.log")
    top1_hits = int(m_hits.group(1))
    assert res_sha == GOLDEN_RESULTS_SHA256, f"50k SHA256 mismatch: {res_sha} != {GOLDEN_RESULTS_SHA256}"

    steady_fps_mean = v4_summary["aggregate"]["steady_fps"]["mean"]
    steady_gops_mean = v4_summary["aggregate"]["dense_equivalent_gops"]["mean"]
    steady_cyc_nom = 300_000_000.0 / steady_fps_mean
    rail_audit = json.loads(RAIL_AUDIT_PATH.read_text(encoding="utf-8"))
    pl_rails = [r["rail"] for r in rail_audit["rails"] if r["current_domain"] == "PL"]
    pl_only_quick = compute_pl_only_summary(quick_summary, pl_rails)
    pl_only_v4 = compute_pl_only_summary(v4_summary, pl_rails)

    final_report = {
        "build_id": args.build_id,
        "bitstream": str(bitfile),
        "bitstream_sha256": hashlib.sha256(bitfile.read_bytes()).hexdigest(),
        "quick_screen_16img": quick_summary["aggregate"],
        "steady_v4_formal": v4_summary["aggregate"],
        "pl_only_quick_16img": pl_only_quick,
        "pl_only_v4_formal": pl_only_v4,
        "steady_derived": {
            "steady_cycles_per_img_nominal_300mhz": steady_cyc_nom,
            "p3_baseline_steady_fps": 201.708,
            "p3_baseline_gops": 771.148,
            "p3_baseline_gopsw_18rails": 76.729,
            "r1b_baseline_steady_fps": 203.4195136191418,
            "r1b_baseline_gops": 777.6916648779941,
            "r1b_baseline_gopsw_18rails": 75.84357027405706,
            "r1b_baseline_gopsw_pl7": 94.08343018581951,
            "delta_vs_p3_fps": steady_fps_mean - 201.708,
            "delta_vs_p3_fps_pct": (steady_fps_mean - 201.708) * 100.0 / 201.708,
            "delta_vs_p3_gops": steady_gops_mean - 771.148,
            "delta_vs_r1b_fps": steady_fps_mean - 203.4195136191418,
            "delta_vs_r1b_fps_pct": (steady_fps_mean - 203.4195136191418) * 100.0 / 203.4195136191418,
            "delta_vs_r1b_gops": steady_gops_mean - 777.6916648779941,
            "delta_vs_r1b_gopsw_pl7": pl_only_v4["GOPS_W_PL7"]["mean"] - 94.08343018581951,
            "delta_vs_r1b_steady_cycles_per_img": steady_cyc_nom - 1474784.767019372,
        },
        "full50k": {
            "images": 50000,
            "chunks": n_chunks,
            "images_per_chunk": imgs_per_chunk,
            "top1_hits": top1_hits,
            "top1_accuracy_pct": round(top1_hits * 100.0 / 50000.0, 4),
            "results_bin_sha256": res_sha,
            "golden_sha256_exact_match": True,
            "total_pl_cycles_50k": total_50k_cycles,
            "p3_total_pl_cycles_50k": 80321257328,
            "r1b_total_pl_cycles_50k": 79316650895,
            "delta_vs_p3_total_pl_cycles_50k": total_50k_cycles - 80321257328,
            "delta_vs_r1b_total_pl_cycles_50k": total_50k_cycles - 79316650895,
            "mean_pl_cycles_per_img_10img_chunks": mean_cyc_per_img_50k,
            "median_chunk_pl_cycles_per_img": statistics.median(chunks) / float(imgs_per_chunk),
            "min_chunk_cycles": min(chunks),
            "max_chunk_cycles": max(chunks),
            "pl_compute_fps_300mhz_50k": 300_000_000.0 / mean_cyc_per_img_50k,
            "pl_compute_gops_300mhz_50k": (300_000_000.0 / mean_cyc_per_img_50k) * DENSE_GOP_PER_IMG,
            "wall_seconds_incl_sd_io": dt_50k,
        },
    }
    (out_dir / "board_final.json").write_text(json.dumps(final_report, indent=2), encoding="utf-8")
    print(json.dumps(final_report["steady_v4_formal"], indent=2))
    print(json.dumps(final_report["full50k"], indent=2))


if __name__ == "__main__":
    main()
