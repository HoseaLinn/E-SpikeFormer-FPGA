#!/usr/bin/env python3
"""Run 4x V4_CLASS64_START_ANCHORED (12 thermally-settled rounds, 2,304 steady windows) on ZCU102."""

from __future__ import annotations

import argparse
import datetime
import json
import math
import os
import shutil
import statistics
import subprocess
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[4]
BENCH_DIR = REPO_ROOT / "scripts/zcu102/bench"
P4_DIR = BENCH_DIR / "20261111_p4"
V4_DIR = P4_DIR / "steady_v4"
RAIL_AUDIT_PATH = BENCH_DIR / "20261111_binary_time/power_rails_audit/rail_audit.json"
T_CRIT_DF11_95 = 2.200985160082949


def find_xsct() -> str:
    vitis_env = os.environ.get("XILINX_VITIS", "")
    for c in [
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
    ]:
        if c and Path(c).is_file():
            return c
    raise FileNotFoundError("Could not locate Xilinx XSCT executable; set XSCT_BIN or add Vitis/bin to PATH.")


def stats_12(vals: list[float]) -> dict:
    n = len(vals)
    m = statistics.mean(vals)
    sd = statistics.stdev(vals)
    sem = sd / math.sqrt(n)
    return {
        "mean": m,
        "sample_stddev": sd,
        "sem": sem,
        "ci95_halfwidth": T_CRIT_DF11_95 * sem,
        "min": min(vals),
        "max": max(vals),
    }


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--build-id", required=True)
    ap.add_argument("--out-dir", required=True, type=Path)
    ap.add_argument("--bit", required=True, type=Path)
    args = ap.parse_args()

    out_dir = args.out_dir.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    temp_dir = out_dir / "temp_12r"
    temp_dir.mkdir(exist_ok=True)
    env = dict(os.environ, TEMP=str(temp_dir), TMP=str(temp_dir))

    sys.path.insert(0, str(V4_DIR))
    sys.path.insert(0, str(P4_DIR))
    import summarize_v4

    rail_audit = json.loads(RAIL_AUDIT_PATH.read_text(encoding="utf-8"))
    pl_rails = [r["rail"] for r in rail_audit["rails"] if r["current_domain"] == "PL"]
    ps_rails = [r["rail"] for r in rail_audit["rails"] if r["current_domain"] == "PS"]

    xsct = find_xsct()
    stage_tcl = REPO_ROOT / "scripts/zcu102/round_flow/board/program_and_stage.tcl"
    stage_log = out_dir / "05_pre_12r_stage.log"
    with stage_log.open("w", encoding="utf-8") as sf:
        sproc = subprocess.run(
            [xsct, str(stage_tcl), str(args.bit.resolve()), args.build_id],
            stdout=sf,
            stderr=subprocess.STDOUT,
            env=env,
            text=True,
        )
    stxt = stage_log.read_text(encoding="utf-8", errors="replace")
    print(f"[12r pre-stage] rc={sproc.returncode}", flush=True)
    if sproc.returncode != 0 or "STAGE_READY" not in stxt:
        print(stxt[-3000:], flush=True)
        raise RuntimeError("Pre-12r DDR stage failed")

    t0_all = time.perf_counter()
    run_times: list[float] = []
    all_rounds: list[dict] = []
    per_run_means: list[dict] = []

    v4_elf = Path(__file__).resolve().parent / "fw_r6" / "steady_diag_v4_r6.elf"

    for run_idx in range(1, 5):
        v4_bin = out_dir / f"steady_v4_12r_run{run_idx}.bin"
        v4_rb = out_dir / f"steady_v4_12r_run{run_idx}_readback_sample80.bin"
        for p in (v4_bin, v4_rb):
            if p.exists():
                p.unlink()
        log_p = out_dir / f"05_steady_v4_12r_run{run_idx}.log"
        t0 = time.perf_counter()
        with log_p.open("w", encoding="utf-8") as lf:
            proc = subprocess.run(
                [
                    xsct,
                    str(P4_DIR / "run_representative_steady.tcl"),
                    args.build_id,
                    str(v4_elf),
                    str(v4_bin),
                    str(REPO_ROOT / "weights/campaign64_plus16.bin"),
                ],
                stdout=lf,
                stderr=subprocess.STDOUT,
                env=env,
                text=True,
            )
        dt = time.perf_counter() - t0
        run_times.append(dt)
        txt = log_p.read_text(encoding="utf-8", errors="replace")
        print(f"[12r run {run_idx}/4] rc={proc.returncode} elapsed={dt:.1f}s", flush=True)
        if proc.returncode != 0 or "AUDIT_DIAGNOSTIC_PASS" not in txt:
            print(txt[-3000:], flush=True)
            raise RuntimeError(f"12-round run {run_idx} failed")

        s = summarize_v4.summarize(v4_bin.read_bytes())
        run_pl7 = []
        for r in s["rounds"]:
            uw = r["rail_mean_uW"]
            fps = r["steady_fps"]
            gops = r["dense_equivalent_gops"]
            p_pl7 = sum(uw[k] for k in pl_rails) / 1e6
            p_vccint = uw["VCCINT"] / 1e6
            p_ps10 = sum(uw[k] for k in ps_rails) / 1e6
            rec = {
                "run": run_idx,
                "round_in_run": r["round"],
                "global_round": len(all_rounds) + 1,
                "steady_fps": fps,
                "dense_equivalent_gops": gops,
                "P_PL7_W": p_pl7,
                "GOPS_W_PL7": gops / p_pl7,
                "mJ_image_PL7": 1000.0 * p_pl7 / fps,
                "P_VCCINT_W": p_vccint,
                "GOPS_W_VCCINT": gops / p_vccint,
                "mJ_image_VCCINT": 1000.0 * p_vccint / fps,
                "P_PS10_W": p_ps10,
                "P_17rails_W": r["P_17rails_W"],
                "P_18rails_W": r["P_18rails_W"],
                "GOPS_W_17rails": r["GOPS_W_17rails"],
                "GOPS_W_18rails": r["GOPS_W_18rails"],
                "rail_mean_uW": uw,
            }
            all_rounds.append(rec)
            run_pl7.append(rec)
        per_run_means.append({
            "run": run_idx,
            "steady_fps": statistics.mean(x["steady_fps"] for x in run_pl7),
            "P_PL7_W": statistics.mean(x["P_PL7_W"] for x in run_pl7),
            "GOPS_W_PL7": statistics.mean(x["GOPS_W_PL7"] for x in run_pl7),
            "P_VCCINT_W": statistics.mean(x["P_VCCINT_W"] for x in run_pl7),
            "GOPS_W_VCCINT": statistics.mean(x["GOPS_W_VCCINT"] for x in run_pl7),
        })

    keys = [
        "steady_fps",
        "dense_equivalent_gops",
        "P_PL7_W",
        "GOPS_W_PL7",
        "mJ_image_PL7",
        "P_VCCINT_W",
        "GOPS_W_VCCINT",
        "mJ_image_VCCINT",
        "P_PS10_W",
        "P_17rails_W",
        "P_18rails_W",
        "GOPS_W_17rails",
        "GOPS_W_18rails",
    ]
    agg12 = {k: stats_12([r[k] for r in all_rounds]) for k in keys}
    pl7_rails_detail = {}
    for k in pl_rails:
        pl7_rails_detail[k] = stats_12([r["rail_mean_uW"][k] / 1e6 for r in all_rounds])

    out_json = {
        "build_id": args.build_id,
        "completed_at": datetime.datetime.now().isoformat(timespec="seconds"),
        "total_elapsed_seconds": time.perf_counter() - t0_all,
        "step_elapsed_seconds": {"steady_v4_runs": run_times},
        "protocol": "4x V4_CLASS64_START_ANCHORED (12 thermally-settled rounds, 2,304 validated steady windows, 36,864 images)",
        "aggregate_12rounds": agg12,
        "pl7_rails_12rounds_W": pl7_rails_detail,
        "ratio_of_means_12rounds": {
            "GOPS_W_PL7": agg12["dense_equivalent_gops"]["mean"] / agg12["P_PL7_W"]["mean"],
            "GOPS_W_VCCINT": agg12["dense_equivalent_gops"]["mean"] / agg12["P_VCCINT_W"]["mean"],
            "GOPS_W_17rails": agg12["dense_equivalent_gops"]["mean"] / agg12["P_17rails_W"]["mean"],
            "GOPS_W_18rails": agg12["dense_equivalent_gops"]["mean"] / agg12["P_18rails_W"]["mean"],
        },
        "per_run_3round_means": per_run_means,
        "rounds": all_rounds,
    }
    dst = out_dir / "remeasure_12rounds_summary.json"
    dst.write_text(json.dumps(out_json, indent=2), encoding="utf-8")
    print(json.dumps(out_json["aggregate_12rounds"], indent=2))


if __name__ == "__main__":
    main()
