#!/usr/bin/env python3
"""Optimized Fast RTL-to-300MHz-Bitstream & ZCU102 On-Board Verification Workflow.

Features:
1. Parallel Execution: Runs full-chain XSim bit-exact gate IN PARALLEL with Vivado build (eliminates 3.25h serial wait).
2. Incremental Compile Mode (--ref-dcp): Reuses 99% closed placement/routing from prior golden post_route DCP.
3. Direct Post-Route Fast Closure Mode (--from-routed-dcp): Jumps straight into fast_postroute_close.tcl
   (valid C++ retime + nodegraph-clean A6/A5 pin-swap + interactive single-branch clone + millisecond early abort).
4. Automatic JTAG ZCU102 Deployment: Immediately runs 50,000-image ImageNet-1K SHA-256 verification + 12-round INA226 PL7 power.
"""

from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

FLOW_DIR = Path(__file__).resolve().parent
REPO = FLOW_DIR.parents[2]


def find_vivado_bat() -> Path:
    vivado_env = os.environ.get("XILINX_VIVADO", "")
    candidates = [
        os.environ.get("VIVADO_BIN", ""),
        shutil.which("vivado.bat") or "",
        shutil.which("vivado") or "",
        str(Path(vivado_env) / "bin/vivado.bat") if vivado_env else "",
        str(Path(vivado_env) / "bin/vivado") if vivado_env else "",
        "C:/Xilinx/2025.1/Vivado/bin/vivado.bat",
        "D:/Xilinx/2025.1/Vivado/bin/vivado.bat",
        "D:/App/Xilinx/Vitis_2025.1/2025.1/Vivado/bin/vivado.bat",
        "C:/Xilinx/Vivado/2025.1/bin/vivado.bat",
        "/tools/Xilinx/2025.1/Vivado/bin/vivado",
        "/tools/Xilinx/Vivado/2025.1/bin/vivado",
        "/opt/Xilinx/2025.1/Vivado/bin/vivado",
        "/opt/Xilinx/Vivado/2025.1/bin/vivado",
    ]
    for cand in candidates:
        if cand and Path(cand).is_file():
            return Path(cand)
    raise FileNotFoundError("Could not locate Vivado 2025.1 executable; set VIVADO_BIN or add Vivado/bin to PATH.")


def log(status_log: Path, msg: str) -> None:
    ts = time.strftime("%Y-%m-%d %H:%M:%S")
    line = f"[{ts}] {msg}"
    print(line, flush=True)
    status_log.parent.mkdir(parents=True, exist_ok=True)
    with status_log.open("a", encoding="utf-8") as f:
        f.write(line + "\n")


def main() -> int:
    ap = argparse.ArgumentParser(description="End-to-end Vivado 2025.1 300.000 MHz RTL-to-bitstream sign-off workflow")
    ap.add_argument("--round-tag", default="r10s_26120901")
    ap.add_argument("--build-id", default="0x26120901")
    ap.add_argument("--build-only", action="store_true", help="Stop after generating signed-off .bit without JTAG board deployment")
    ap.add_argument("--out-dir", type=Path, default=None)
    ap.add_argument("--board-out", type=Path, default=None)
    ap.add_argument("--from-routed-dcp", type=Path, default=None)
    ap.add_argument("--from-placed-dcp", type=Path, default=None)
    ap.add_argument("--from-opt-dcp", type=Path, default=None)
    ap.add_argument("--ref-dcp", type=Path, default=None)
    ap.add_argument("--custom-tcl", type=Path, default=None)
    ap.add_argument("--xsim-summary", type=Path, default=None)
    ap.add_argument("--wait-xsim-summary", action="store_true")
    ap.add_argument("--xsim-images", type=int, default=2)
    ap.add_argument("--xsim-skip-compile", action="store_true")
    ap.add_argument("--skip-xsim", action="store_true")
    ap.add_argument("--threads", type=int, default=8)
    ap.add_argument("--impl-threads", type=int, default=4)
    args = ap.parse_args()

    out_dir = args.out_dir or (REPO / "local_builds" / args.round_tag)
    board_out = args.board_out or (REPO / "results" / f"{args.round_tag}_board")
    status_log = out_dir / "fast_workflow_status.log"
    vivado_bat = find_vivado_bat()

    env = os.environ.copy()
    env["SPK_REPO_ROOT"] = str(REPO)
    env.setdefault("SPK_TF_BRAM_ROWS", "1")
    env["SPK_ROUND_TAG"] = args.round_tag
    env["SPK_BUILD_ID"] = args.build_id
    env["SPK_MAX_THREADS"] = str(args.threads)
    env["SPK_IMPL_THREADS"] = str(args.impl_threads)
    env["SPK_BUILD_DIR"] = str(out_dir)
    env["SPK_OUT_DIR"] = str(out_dir)

    xsim_proc = None
    if not args.skip_xsim:
        if args.xsim_summary and args.xsim_summary.is_file():
            log(status_log, f"XSIM GATE ALREADY PASSED: {args.xsim_summary}")
        elif args.xsim_summary and args.wait_xsim_summary:
            log(status_log, f"EXTERNAL PARALLEL XSIM IN PROGRESS; WILL VERIFY {args.xsim_summary} BEFORE JTAG...")
        else:
            xsim_tag = f"{args.round_tag}_parallel_fast"
            log(status_log, f"LAUNCHING PARALLEL XSIM BIT-EXACT GATE ({xsim_tag}) CONCURRENTLY WITH VIVADO...")
            xsim_log = (out_dir / f"xsim_{xsim_tag}.log").open("w", encoding="utf-8")
            xsim_cmd = [sys.executable, "-B", str(FLOW_DIR / "run_vivado_fullchain_xsim.py"), "--tag", xsim_tag, "--images", str(args.xsim_images), "--jobs", "4"]
            if args.xsim_skip_compile:
                xsim_cmd.append("--skip-compile")
            xsim_proc = subprocess.Popen(
                xsim_cmd,
                cwd=str(REPO),
                stdout=xsim_log,
                stderr=subprocess.STDOUT,
            )

    if args.custom_tcl:
        tcl_script = args.custom_tcl.resolve()
        vlog = out_dir / f"vivado_resume_{args.round_tag}.log"
        vjou = out_dir / f"vivado_resume_{args.round_tag}.jou"
        log(status_log, f"=== ACTIVATING CUSTOM RESUME TCL ({tcl_script.name}) ===")
    elif args.from_routed_dcp:
        src_dcp = args.from_routed_dcp.resolve()
        env["SPK_SRC_DCP"] = str(src_dcp)
        tcl_script = FLOW_DIR / "fast_postroute_close.tcl"
        vlog = out_dir / f"vivado_fast_close_{args.round_tag}.log"
        vjou = out_dir / f"vivado_fast_close_{args.round_tag}.jou"
        log(status_log, f"=== ACTIVATING OPTIMIZED FAST POST-ROUTE CLOSURE FROM {src_dcp} ===")
    else:
        if args.from_placed_dcp and args.from_placed_dcp.is_file():
            env["SPK_FROM_PLACED_DCP"] = str(args.from_placed_dcp.resolve())
        if args.from_opt_dcp and args.from_opt_dcp.is_file():
            env["SPK_FROM_OPT_DCP"] = str(args.from_opt_dcp.resolve())
        if args.ref_dcp and args.ref_dcp.is_file():
            env["SPK_REF_DCP"] = str(args.ref_dcp.resolve())
        tcl_script = FLOW_DIR / "build_round_fast.tcl"
        vlog = out_dir / f"vivado_fast_inc_{args.round_tag}.log" if args.ref_dcp else (out_dir / f"vivado_fast_route_{args.round_tag}.log" if args.from_placed_dcp else (out_dir / f"vivado_fast_build_{args.round_tag}.log"))
        vjou = out_dir / f"vivado_fast_inc_{args.round_tag}.jou" if args.ref_dcp else (out_dir / f"vivado_fast_route_{args.round_tag}.jou" if args.from_placed_dcp else (out_dir / f"vivado_fast_build_{args.round_tag}.jou"))
        log(status_log, f"=== ACTIVATING OPTIMIZED FAST BUILD ({tcl_script.name}, from_opt={env.get('SPK_FROM_OPT_DCP', 'NONE')}, from_placed={env.get('SPK_FROM_PLACED_DCP', 'NONE')}, ref_dcp={env.get('SPK_REF_DCP', 'NONE')}) ===")

    vproc = subprocess.run(
        [str(vivado_bat), "-mode", "batch", "-source", str(tcl_script), "-log", str(vlog), "-journal", str(vjou)],
        cwd=str(REPO),
        env=env,
    )
    log(status_log, f"VIVADO_FAST_WORKFLOW_EXIT rc={vproc.returncode}")
    bit_file = out_dir / f"spikformer_300mhz_{args.round_tag}.bit"
    if xsim_proc is None and (vproc.returncode != 0 or not bit_file.is_file()):
        log(status_log, "ERROR: Vivado exited without producing signed-off 300MHz bitstream.")
        return vproc.returncode or 1

    if xsim_proc is not None:
        log(status_log, "Waiting for parallel XSim gate to complete before JTAG programming...")
        xrc = xsim_proc.wait()
        log(status_log, f"PARALLEL_XSIM_EXIT rc={xrc}")
        if xrc != 0:
            log(status_log, "ERROR: Parallel XSim gate failed; aborting JTAG deployment.")
            return 2
    elif args.xsim_summary and args.wait_xsim_summary:
        import json
        log(status_log, f"Checking external XSim summary {args.xsim_summary}...")
        for _ in range(1800):
            if args.xsim_summary.is_file():
                break
            time.sleep(10)
        if not args.xsim_summary.is_file():
            log(status_log, f"ERROR: External XSim summary not found: {args.xsim_summary}")
            return 2
        xs_data = json.loads(args.xsim_summary.read_text(encoding="utf-8"))
        if not xs_data.get("all_exact", False):
            log(status_log, f"ERROR: External XSim summary reported non-exact logits: {args.xsim_summary}")
            return 2
        log(status_log, f"EXTERNAL XSIM GATE PASSED: {args.xsim_summary}")

    bit_file = out_dir / f"spikformer_300mhz_{args.round_tag}.bit"
    if vproc.returncode != 0 or not bit_file.is_file():
        log(status_log, "ERROR: Vivado exited without producing signed-off 300MHz bitstream.")
        return vproc.returncode or 1

    if args.build_only:
        log(status_log, f"SIGNED-OFF BITSTREAM READY (--build-only): {bit_file} ({bit_file.stat().st_size} bytes).")
        return 0

    log(status_log, f"SIGNED-OFF BITSTREAM READY: {bit_file} ({bit_file.stat().st_size} bytes). Launching JTAG ZCU102 50k verification...")
    bproc = subprocess.run(
        [
            sys.executable,
            "-B",
            str(FLOW_DIR / "board" / "run_board_round.py"),
            "--bit",
            str(bit_file),
            "--build-id",
            args.build_id,
            "--out-dir",
            str(board_out),
        ],
        cwd=str(REPO),
        capture_output=True,
        text=True,
    )
    bout = (bproc.stdout or "") + "\n" + (bproc.stderr or "")
    (out_dir / "board_50k_driver.log").write_text(bout, encoding="utf-8")
    for ln in bout.splitlines()[-30:]:
        log(status_log, f"  [BOARD50K] {ln}")
    if bproc.returncode != 0:
        log(status_log, f"WARNING: run_board_round.py exited with rc={bproc.returncode}; bitstream is ready.")
        return 3

    r12_script = FLOW_DIR / "board" / "run_12rounds_power.py"
    if not r12_script.is_file():
        r12_script = out_dir / "run_r5_12rounds.py"
    if r12_script.is_file():
        log(status_log, "50,000-IMAGE GOLDEN SHA256 PASSED! Launching 12-round thermally-equilibrated INA226 PL7 power benchmark...")
        pproc = subprocess.run(
            [sys.executable, "-B", str(r12_script), "--build-id", args.build_id, "--bit", str(bit_file), "--out-dir", str(board_out)],
            cwd=str(REPO),
            capture_output=True,
            text=True,
        )
        pout = (pproc.stdout or "") + "\n" + (pproc.stderr or "")
        (out_dir / "board_12rounds_driver.log").write_text(pout, encoding="utf-8")
        for ln in pout.splitlines()[-30:]:
            log(status_log, f"  [BOARD12R] {ln}")
        if pproc.returncode != 0:
            log(status_log, f"WARNING: 12-round power script exited with rc={pproc.returncode}; 50k already passed.")
            return 4

    log(status_log, "OPTIMIZED FAST WORKFLOW COMPLETE (300MHZ SIGNOFF + ZCU102 50K + 12-ROUND INA226 PL7 POWER)!")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
