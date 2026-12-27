#!/usr/bin/env python3
"""Single-command Verilator 300.000 MHz fullchain simulation & bit-exact golden Q6 logit verifier
for the E-SpikeFormer (0x26122611) RTL across all 8 runtime ablation modes.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

GOP_PER_IMAGE = 3.823092736
CORE_HZ = 300_000_000

REPO_ROOT = Path(__file__).resolve().parents[1]
RTL_DIR = REPO_ROOT / "rtl"
SIM_DIR = REPO_ROOT / "sim"
WEIGHTS_DIR = REPO_ROOT / "weights"

ABLATION_MODES: dict[str, tuple[str, int, int]] = {
    # mode: (schedule, WINO_MASK, V8_WINO_ABL_CTRL)
    "P_WD": ("pipelined", 31, 0),
    "P_WS": ("pipelined", 31, 1),
    "P_DD": ("pipelined", 0, 4),
    "P_DS": ("pipelined", 0, 0),
    "S_WD": ("serial", 31, 0),
    "S_WS": ("serial", 31, 1),
    "S_DD": ("serial", 0, 4),
    "S_DS": ("serial", 0, 0),
}

FORBIDDEN_TOKENS = [
    "%Error:",
    "%Fatal:",
    "Assertion failed",
    "MISMATCH",
    "FULL_LOGIT_ORACLE_",
    "HP128_PHYSICAL_WORD_RANGE",
    "HP128_CORE_STALLED_DATA",
    "HP128_CORE_BYTE_ORDER",
    "HP128_CORE_LOGICAL_RANGE",
    "HP128_ATTRIBUTES",
    "HP128_MISSING_COVERAGE",
    "NATIVE_HP_FULLCHAIN_BOUNDARY_NOT_DRAINED",
    "PAIRED_COMPUTE_WITHOUT_SHARED_GRANT",
    "V8 distinct campaign DUT fault",
    "V8 distinct campaign final accounting mismatch",
    "V8 distinct campaign timeout",
    "V8 distinct campaign no-progress watchdog",
    "V8 distinct campaign result identity/top1 mismatch",
    "V8 distinct campaign Top5 mismatch",
    "V8 distinct campaign invalid DDR AR",
    "V8 DDR read window did not drain",
    "ZCU102 result contains unknown bits",
    "ABLATION_PROFILE_ERROR",
    "STATIC_C1_ACTIVE_VIOLATION",
    "SHARED_SEL_RGB_ON_PROVIDER",
    "SHARED_SEL_RECORD_SELECT_CONFLICT",
]


def win_to_wsl(p: Path) -> str:
    s = p.resolve().as_posix()
    m = re.match(r"^([A-Za-z]):/(.*)$", s)
    if m:
        return f"/mnt/{m.group(1).lower()}/{m.group(2)}"
    return s


def find_vivado_root() -> Path:
    which = shutil.which("xvlog.bat") or shutil.which("xvlog")
    candidates = [
        Path(os.environ["XILINX_VIVADO"]) if "XILINX_VIVADO" in os.environ else None,
        Path(which).resolve().parent.parent if which else None,
        Path(r"D:\App\Xilinx\Vitis_2025.1\2025.1\Vivado"),
        Path(r"C:\Xilinx\2025.1\Vivado"),
        Path(r"D:\Xilinx\2025.1\Vivado"),
        Path("/tools/Xilinx/2025.1/Vivado"),
        Path("/opt/Xilinx/2025.1/Vivado"),
    ]
    for c in candidates:
        if c and (c / "data/verilog/src/glbl.v").is_file():
            return c
    raise FileNotFoundError("Set XILINX_VIVADO to locate Xilinx AXI simulation IP (glbl.v / axi_infrastructure_v1_1).")


def collect_rtl_files() -> list[Path]:
    seen: set[str] = set()
    ordered: list[Path] = []
    flist = RTL_DIR / "v5_p24_spikformer_production.f"
    for raw in flist.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#") or line.startswith("//"):
            continue
        p = (REPO_ROOT / line).resolve()
        if p.name not in seen:
            seen.add(p.name)
            ordered.append(p)
    return ordered


def adapt_rtl_for_verilator(rtl_files: list[Path], dst_dir: Path) -> list[Path]:
    if dst_dir.exists():
        shutil.rmtree(dst_dir)
    dst_dir.mkdir(parents=True, exist_ok=True)
    port_pat = re.compile(r"\binput\s+tri([01])(\s*\[[^\]]+\])?\s+([A-Za-z_][A-Za-z0-9_]*)")
    staged: list[Path] = []
    for src in rtl_files:
        txt = src.read_text(encoding="utf-8")
        if src.suffix == ".sv" and ("tri0" in txt or "tri1" in txt):
            out_lines: list[str] = []
            for ln in txt.splitlines():
                if not ln.lstrip().startswith("//"):
                    ln = port_pat.sub(lambda m: f"input logic{m.group(2) or ''} {m.group(3)} = '{m.group(1)}", ln)
                out_lines.append(ln)
            txt = "\n".join(out_lines) + "\n"
        dst = dst_dir / src.name
        dst.write_text(txt, encoding="utf-8")
        staged.append(dst)
    return staged


def run_shell(script: str, log_path: Path) -> tuple[str, float]:
    t0 = time.perf_counter()
    cmd = ["wsl", "-e", "bash", "-lc", script] if os.name == "nt" else ["bash", "-lc", script]
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with log_path.open("w", encoding="utf-8") as lf:
        proc = subprocess.run(cmd, stdout=lf, stderr=subprocess.STDOUT, text=True)
    dt = time.perf_counter() - t0
    txt = log_path.read_text(encoding="utf-8", errors="replace")
    if proc.returncode != 0:
        print(txt[-3000:], file=sys.stderr)
        raise RuntimeError(f"Command failed (rc={proc.returncode}, log={log_path})")
    return txt, dt


def parse_kv(line: str) -> dict[str, int | str]:
    out: dict[str, int | str] = {}
    for k, v in re.findall(r"([A-Za-z0-9_]+)=([^\s]+)", line):
        try:
            out[k] = int(v)
        except ValueError:
            out[k] = v
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description="Run Verilator 300.000 MHz fullchain simulation for E-SpikeFormer.")
    ap.add_argument("--mode", choices=tuple(ABLATION_MODES), default="P_WD", help="Runtime ablation configuration (default: P_WD)")
    ap.add_argument("--shared-tf-port", action="store_true", help="Route Transformer weights over HP0 instead of dedicated HP1 (ctrl bit 3)")
    ap.add_argument("--delayed-ce", action="store_true", help="Exercise BUFGCE clock-enable domains with delayed sampling")
    ap.add_argument("--tile-test", action="store_true", help="Check signed packed Winograd tiles against independent scalar MACs")
    ap.add_argument("--images", type=int, default=6, help="Number of campaign images from weights/campaign10.bin (1..10)")
    ap.add_argument("--ddr-lat", type=int, default=18, help="DDR first-beat latency cycles")
    ap.add_argument("--ddr-depth", type=int, default=8, help="HP0 outstanding read burst depth")
    ap.add_argument("--asserts", action="store_true", help="Enable -DV5_SIM_ASSERTS internal RTL checks")
    ap.add_argument("--jobs", type=int, default=8, help="Parallel C++ build jobs")
    ap.add_argument("--skip-compile", action="store_true", help="Reuse cached binary for matching schedule/flags")
    ap.add_argument(
        "--verilator-root",
        default=os.environ.get("VERILATOR_ROOT", ""),
        help="Optional VERILATOR_ROOT directory (Verilator >= 5.028 recommended)",
    )
    args = ap.parse_args()

    if not (1 <= args.images <= 10):
        raise ValueError("--images must be in 1..10")

    vivado_root = find_vivado_root()
    to_path = win_to_wsl if os.name == "nt" else (lambda p: str(p.resolve()))

    vroot_cands = [
        args.verilator_root,
        "/opt/vbuild",
    ]
    vroot_setup = "\n".join(
        f'if [ -z "${{VERILATOR_FOUND:-}}" ] && [ -x "{vr}/bin/verilator" ]; then export VERILATOR_ROOT="{vr}"; export PATH="$VERILATOR_ROOT/bin:$PATH"; VERILATOR_FOUND=1; fi'
        for vr in vroot_cands
        if vr
    )

    if args.tile_test:
        work = REPO_ROOT / "local_sim_out" / "tile_test"
        source = adapt_rtl_for_verilator([RTL_DIR / "v5_spike_replay_pe_cluster.sv"], work / "rtl")[0]
        script = f"""
set -euo pipefail
ulimit -c 0
{vroot_setup}
obj=$(mktemp -d)
verilator --binary --timing --assert -DV5_SIM_ASSERTS -Wno-fatal -j {args.jobs} --top tb_tile_pair --Mdir "$obj" \
    "{to_path(vivado_root / 'data/verilog/src/glbl.v')}" "{to_path(SIM_DIR / 'fast_dsp48e2.sv')}" \
    "{to_path(source)}" "{to_path(SIM_DIR / 'tb_tile_pair.sv')}"
"$obj/Vtb_tile_pair"
"""
        out, _ = run_shell(script, work / "tile.log")
        if "F23_TILE_PAIR_PASS outputs=4096" not in out:
            raise RuntimeError("Missing tile-pair pass token")
        print("F23_TILE_PAIR_PASS outputs=4096")
        return 0

    schedule, wino_mask, base_ctrl = ABLATION_MODES[args.mode]
    abl_ctrl = base_ctrl | (8 if args.shared_tf_port else 0)
    is_serial = schedule == "serial"

    build_key = ("serial" if is_serial else "pipelined") + ("_assert" if args.asserts else "") + ("_ce" if args.delayed_ce else "")
    out_dir = REPO_ROOT / "local_sim_out" / f"dual_engine_{build_key}"
    out_dir.mkdir(parents=True, exist_ok=True)
    wsl_work = f"$HOME/.cache/e_spikeformer_dual_engine_{build_key}"

    if not args.skip_compile:
        adapted_rtl = adapt_rtl_for_verilator(collect_rtl_files(), out_dir / "adapted_rtl")
        axi_inc = to_path(vivado_root / "data/ip/xilinx/axi_infrastructure_v1_1/hdl")
        ip_files = [
            vivado_root / "data/verilog/src/glbl.v",
            vivado_root / "data/ip/xilinx/axi_infrastructure_v1_1/hdl/axi_infrastructure_v1_1_vl_rfs.v",
            vivado_root / "data/ip/xilinx/generic_baseblocks_v2_1/hdl/generic_baseblocks_v2_1_vl_rfs.v",
            vivado_root / "data/ip/xilinx/axi_register_slice_v2_1/hdl/axi_register_slice_v2_1_vl_rfs.v",
            vivado_root / "data/ip/xilinx/axi_data_fifo_v2_1/hdl/axi_data_fifo_v2_1_vl_rfs.v",
            vivado_root / "data/ip/xilinx/axi_dwidth_converter_v2_1/hdl/axi_dwidth_converter_v2_1_vl_rfs.v",
        ]
        tb_file = SIM_DIR / ("tb_ten_serial.sv" if is_serial else "tb_ten.sv")
        top_file = SIM_DIR / ("simulation_top_serial.sv" if is_serial else "simulation_top.sv")
        all_sources = [*adapted_rtl, SIM_DIR / "fast_dsp48e2.sv", tb_file, top_file, *ip_files]

        if args.delayed_ce:
            gated = 0
            for path in adapted_rtl:
                src = path.read_text(encoding="utf-8")
                if re.search(r"u_bufgce_(stem|attn|tf_priv|post|c1_op)\s*\(", src):
                    if src.count("`ifdef SYNTHESIS") != 1:
                        raise RuntimeError(f"Check gating guards in {path}")
                    path.write_text(src.replace("`ifdef SYNTHESIS", "`ifdef MODEL_DELAYED_CE"), encoding="utf-8")
                    gated += 1
            if gated < 4:
                raise RuntimeError(f"Expected >= 4 gated module definitions, found {gated}")
            all_sources.append(SIM_DIR / "delayed_bufgce.sv")

        sources_f = out_dir / "sources.f"
        sources_f.write_text("\n".join(f'"{to_path(p)}"' for p in all_sources) + "\n", encoding="utf-8")

        assert_flag = "-DV5_SIM_ASSERTS" if args.asserts else ""
        if args.delayed_ce:
            assert_flag += " -DMODEL_DELAYED_CE"
        assert_flag += " -DTRAFFIC_MON"

        compile_script = f"""
set -euo pipefail
rm -rf "{wsl_work}"
mkdir -p "{wsl_work}/tmp"
cd "{wsl_work}"
{vroot_setup}
export TMPDIR="{wsl_work}/tmp"
ulimit -c 0
verilator --version
verilator --binary --timing --assert --timescale-override 1ns/1ps \\
    --top-module simulation_top {assert_flag} -Wno-fatal \\
    --unroll-count 2048 --unroll-stmts 200000 \\
    --output-split 20000 --output-split-cfuncs 500 \\
    -j {args.jobs} \\
    -I"{axi_inc}" \\
    -f "{to_path(sources_f)}"
"""
        print(f"[COMPILE] Verilating Dual_Engine ({schedule}, {len(all_sources)} files, asserts={int(args.asserts)}, -j {args.jobs})...", flush=True)
        _, t_comp = run_shell(compile_script, out_dir / "compile.log")
        print(f"          Compile finished in {t_comp:.1f}s", flush=True)

    mode_tag = f"{args.mode}{'_hp0only' if args.shared_tf_port else ''}"
    run_log = out_dir / f"sim_{mode_tag}_N{args.images}.log"
    timeout_cycles = max(40_000_000, args.images * 8_000_000)
    run_script = f"""
set -euo pipefail
cd "{wsl_work}"
ulimit -c 0
./obj_dir/Vsimulation_top \\
    +V5_ASSET_ROOT="{to_path(WEIGHTS_DIR)}" \\
    +V8_CAMPAIGN_IMAGE_COUNT={args.images} \\
    +WINO_MASK={wino_mask} \\
    +V8_WINO_ABL_CTRL={abl_ctrl} \\
    +V8_PROXY_CORE_MHZ=300 \\
    +V8_PROXY_CORE_HZ=300000000 \\
    +V8_PROXY_FIXED_TIME=1 \\
    +V8_DDR_READ_OUTSTANDING_DEPTH={args.ddr_depth} \\
    +V8_DDR_FIRST_BEAT_LATENCY_CYCLES={args.ddr_lat} \\
    +V5_TIMEOUT_CYCLES={timeout_cycles} \\
    +V8_PROGRESS_INTERVAL=1000000
"""
    print(f"[RUN]     Simulating Dual_Engine mode={mode_tag} (mask={wino_mask}, ctrl={abl_ctrl}), N={args.images} images @ 300 MHz...", flush=True)
    sim_out, t_sim = run_shell(run_script, run_log)
    print(f"          Simulation finished in {t_sim:.1f}s", flush=True)

    return verify(sim_out, args, mode_tag, is_serial, wino_mask, abl_ctrl, out_dir, run_log)


def verify(sim_out: str, args: argparse.Namespace, mode_tag: str, is_serial: bool, wino_mask: int, abl_ctrl: int, out_dir: Path, run_log: Path) -> int:
    for bad in FORBIDDEN_TOKENS:
        if bad in sim_out:
            lines = [ln for ln in sim_out.splitlines() if bad in ln][:10]
            raise RuntimeError(f"Forbidden token '{bad}' in {run_log}:\n" + "\n".join(lines))

    for req in [
        "BACKEND_PROFILE_PASS",
        "FRESH_PROFILE_MATCH_PASS",
        "CLOCK_PERIOD_MATCH_PASS",
        "HP128_FULLCHAIN_BYTE_CHECK_PASS",
        "ZCU102_NATIVE_AXI_READ_BOUNDARY_FULLCHAIN_PASS",
        "ZCU102_FULLCHAIN_EXACT_PASS",
        f"FULL_LOGIT_INTEGER_COVERAGE images={args.images} compared={args.images * 1000}",
    ]:
        if req not in sim_out:
            raise RuntimeError(f"Missing pass token '{req}' in {run_log}")

    windows = [parse_kv(ln) for ln in sim_out.splitlines() if ln.startswith("SPK_IMAGE_WINDOW ")]
    if [w["image"] for w in windows] != list(range(args.images)):
        raise RuntimeError("Incomplete/out-of-order window coverage")
    dsp = [parse_kv(ln) for ln in sim_out.splitlines() if ln.startswith("DSP_WINDOW ")]
    if [w["image"] for w in dsp] != list(range(args.images)):
        raise RuntimeError("Missing DSP activity counters")
    pair_act = [parse_kv(ln) for ln in sim_out.splitlines() if ln.startswith("PAIR_ACTIVITY ")]

    for w in windows:
        if int(w["c1_grant"]) != 0 or int(w["c1_busy"]) != 0:
            raise RuntimeError(f"Unexpected C1 activity in decoupled dual-engine mode: {w}")

    if args.mode.endswith("WD") and sum(int(w["pairs"]) for w in dsp) == 0:
        raise RuntimeError("Winograd dual-tile pairing was never exercised in *_WD mode")
    if args.mode.endswith("WS") and sum(int(w["single"]) for w in dsp) == 0:
        raise RuntimeError("Winograd single-tile path was never exercised in *_WS mode")
    if args.mode.endswith("DD") and sum(int(p.get("direct_dual", 0)) for p in pair_act) == 0:
        raise RuntimeError("Direct dual-position path was never exercised in *_DD mode")

    if is_serial:
        steady = windows[1:] if args.images >= 2 else windows[0:1]
    elif args.images >= 5:
        steady = windows[2 : args.images - 1]
    elif args.images >= 4:
        steady = windows[1 : args.images - 1]
    elif args.images == 3:
        steady = windows[1:2]
    elif args.images == 2:
        steady = windows[1:2]
    else:
        steady = windows[0:1]

    cyc = sum(float(w["window_cycles"]) for w in steady) / len(steady)
    fps = CORE_HZ / cyc
    gops = fps * GOP_PER_IMAGE
    ovlp = 100.0 * sum(float(w["dual_overlap"]) for w in steady) / sum(float(w["window_cycles"]) for w in steady)

    summary = {
        "version": "zcu102_300mhz",
        "build_id": "0x26122611",
        "mode": mode_tag,
        "wino_mask": wino_mask,
        "wino_abl_ctrl": abl_ctrl,
        "images": args.images,
        "oracle_logits_exact": args.images * 1000,
        "static_c1_zero_verified": True,
        "steady_window_indices": [int(w["image"]) for w in steady],
        "steady_cycles_per_image": round(cyc, 2),
        "steady_latency_ms_300mhz": round(cyc / 300_000.0, 4),
        "steady_fps_300mhz": round(fps, 2),
        "steady_gops_300mhz": round(gops, 2),
        "dual_overlap_pct": round(ovlp, 2),
        "all_window_cycles": [int(w["window_cycles"]) for w in windows],
        "dsp_windows": dsp,
    }
    (out_dir / f"summary_{mode_tag}_N{args.images}.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(
        f"[PASS]    Dual_Engine ({mode_tag}): {cyc:,.1f} cyc/img | {fps:.2f} FPS | {gops:.2f} GOPS | ovlp={ovlp:.1f}% | logits={args.images*1000}/{args.images*1000} EXACT",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
