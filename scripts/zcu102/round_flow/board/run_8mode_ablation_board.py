#!/usr/bin/env python3
"""Controlled 300.000 MHz single-bitstream 8-mode ZCU102 board ablation runner.
All 8 configurations execute on ONE signed 300.000 MHz bitstream
(bitstream/spikformer_zcu102_300mhz.bit, BUILD_ID=0x26122811, WNS=+0.010ns, WHS=+0.010ns,
DRC=0, 1,441 DSPs, HP0+HP1) in ONE continuous thermal session with zero FPGA reprogramming mid-session:
  Row 1: Direct, 1 position   -> S_DS (cnt=1,  mask=0,  ctrl=0), P_DS (cnt=24, mask=0,  ctrl=0)
  Row 2: Direct, 2 positions  -> S_DD (cnt=1,  mask=0,  ctrl=4), P_DD (cnt=24, mask=0,  ctrl=4)
  Row 3: Winograd, 1 tile     -> S_WS (cnt=1,  mask=31, ctrl=1), P_WS (cnt=24, mask=31, ctrl=1)
  Row 4: Winograd, 2 tiles    -> S_WD (cnt=1,  mask=31, ctrl=0), P_WD (cnt=24, mask=31, ctrl=0)

Pipelined modes use batch_cnt=24 (20 steady intervals img1..img21 -> >=58 ms even at 340 FPS),
preserving the exact 20.8 ms INA226 settling lead-in + 20.8 ms 18-rail I2C sweep + 2.0 ms tail guard.
"""
from __future__ import annotations

import argparse
import csv
import datetime
import hashlib
import json
import math
import os
import re
import shutil
import statistics
import subprocess
import time
from pathlib import Path

BOARD_DIR = Path(__file__).resolve().parent
REPO = BOARD_DIR.parents[3]
WORK = REPO / "results/ablation_300mhz_8mode"
FW_DIR = BOARD_DIR / "fw_8mode_ablation"
ELF_PATH = FW_DIR / "steady_diag_v4_ablation.elf"
LEG_TCL = FW_DIR / "run_ablation_leg.tcl"
STAGE_TCL = BOARD_DIR / "program_and_stage.tcl"
SAMPLE80 = REPO / "weights/campaign64_plus16.bin"
DEFAULT_BIT = REPO / "bitstream/spikformer_zcu102_300mhz.bit"
BUILD_ID = "0x26122811"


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
        "/tools/Xilinx/2025.1/Vitis/bin/xsct",
        "/opt/Xilinx/2025.1/Vitis/bin/xsct",
    ]:
        if c and Path(c).is_file():
            return c
    raise FileNotFoundError("Xilinx XSCT not found; set XSCT_BIN or add Vitis/bin to PATH.")

CORE_HZ = 300_000_000.0
GOP_PER_IMAGE = 3.823092736
T_CRIT_95 = {1: 12.706204736432095, 2: 4.302652729911275, 3: 3.182446305284263}

# Canonical 8 configurations (~12.0 s/round in full8, ~3-8 s/round in smoke8)
CONFIGS = {
    "S_DS": dict(label="Serial Direct 1-pos",       schedule="serial",    conv="Direct, 1 position",  mode=1, batch_cnt=1,  f23_mask=0,  abl_ctrl=0, full_param=12,  smoke_param=6),
    "P_DS": dict(label="Pipelined Direct 1-pos",    schedule="pipelined", conv="Direct, 1 position",  mode=0, batch_cnt=32, f23_mask=0,  abl_ctrl=0, full_param=60,  smoke_param=16),
    "S_DD": dict(label="Serial Direct 2-pos",       schedule="serial",    conv="Direct, 2 positions", mode=1, batch_cnt=1,  f23_mask=0,  abl_ctrl=4, full_param=12,  smoke_param=6),
    "P_DD": dict(label="Pipelined Direct 2-pos",    schedule="pipelined", conv="Direct, 2 positions", mode=0, batch_cnt=32, f23_mask=0,  abl_ctrl=4, full_param=104, smoke_param=24),
    "S_WS": dict(label="Serial Winograd 1-tile",    schedule="serial",    conv="Winograd, 1 tile",    mode=1, batch_cnt=1,  f23_mask=31, abl_ctrl=1, full_param=12,  smoke_param=6),
    "P_WS": dict(label="Pipelined Winograd 1-tile", schedule="pipelined", conv="Winograd, 1 tile",    mode=0, batch_cnt=32, f23_mask=31, abl_ctrl=1, full_param=112, smoke_param=24),
    "S_WD": dict(label="Serial Winograd 2-tiles",   schedule="serial",    conv="Winograd, 2 tiles",   mode=1, batch_cnt=1,  f23_mask=31, abl_ctrl=0, full_param=12,  smoke_param=6),
    "P_WD": dict(label="Pipelined Winograd 2-tiles",schedule="pipelined", conv="Winograd, 2 tiles",   mode=0, batch_cnt=32, f23_mask=31, abl_ctrl=0, full_param=168, smoke_param=36),
}

# Thermally smooth counterbalanced order: groups P_* and S_* so adjacent Conv contrasts share similar die temp
FWD_ORDER = ["P_DS", "P_DD", "P_WS", "P_WD", "S_WD", "S_WS", "S_DD", "S_DS"]
REV_ORDER = list(reversed(FWD_ORDER))

METRICS = [
    "cyc_per_img", "duty_cycle", "fps", "pl_fps", "gops",
    "P_PL7_W", "P_VCCINT_W", "P_17rails_W", "P_18rails_W",
    "GOPS_W_PL7", "GOPS_W_17rails",
    "mJ_img_PL7", "mJ_img_VCCINT", "mJ_img_17rails",
    "PL_temp_C", "PS_temp_C",
]


def parse_kv(line: str) -> dict[str, str]:
    return dict(re.findall(r"([A-Za-z0-9_]+)=([^\s]+)", line))


def parse_report_bin(raw_bytes: bytes) -> dict:
    txt = raw_bytes.decode("ascii", errors="replace").rstrip("\0")
    lines = txt.splitlines()

    temps_by_r: dict[int, dict[str, float]] = {}
    rails_by_r: dict[int, dict[str, float]] = {}
    steady_rounds: list[dict] = []
    serial_rounds: list[dict] = []
    verify10_lines: list[str] = []
    rep_exact: dict[str, int] = {}
    header: dict[str, str] = {}

    for ln in lines:
        if ln.startswith("ABL300_FW_START "):
            header = parse_kv(ln)
        elif ln.startswith("VERIFY10["):
            verify10_lines.append(ln)
        elif ln.startswith("REPRESENTATIVE_EXACT "):
            kv = parse_kv(ln)
            rep_exact = {"checks": int(kv["checks"]), "mismatch": int(kv["mismatch"])}
        elif ln.startswith("DIE_TEMP "):
            kv = parse_kv(ln)
            r = int(kv["r"])
            ph = kv["phase"]
            temps_by_r.setdefault(r, {})
            temps_by_r[r][f"{ph}_ps_C"] = int(kv["ps_mdegc"]) / 1000.0
            temps_by_r[r][f"{ph}_pl_C"] = int(kv["pl_mdegc"]) / 1000.0
        elif ln.startswith("SRAIL "):
            kv = parse_kv(ln)
            r = int(kv["r"])
            rails_by_r.setdefault(r, {})[kv["name"]] = int(kv["mean_uw"]) / 1e6
        elif ln.startswith("STEADY_SUMMARY "):
            kv = parse_kv(ln)
            r = int(kv["r"])
            w = int(kv["warmup"])
            cyc = int(kv["cycles"])
            inter = int(kv["intervals"])
            cyc_img = cyc / float(inter) if inter > 0 else 0.0
            fps = int(kv["fps_u"]) / 1e6
            gops = int(kv["gops_u"]) / 1e6
            p_pl7 = int(kv["pl7_uw"]) / 1e6
            p_vcc = int(kv["vccint_uw"]) / 1e6
            p_17 = int(kv["pspl_uw"]) / 1e6
            p_18 = int(kv["all18_uw"]) / 1e6
            td = temps_by_r.get(r, {})
            pl_c = 0.5 * (td.get("ROUND_START_pl_C", 0.0) + td.get("ROUND_END_pl_C", 0.0))
            ps_c = 0.5 * (td.get("ROUND_START_ps_C", 0.0) + td.get("ROUND_END_ps_C", 0.0))
            steady_rounds.append({
                "round": r,
                "warmup": w,
                "mode": "steady_N32",
                "accepted": int(kv["accepted"]),
                "rejected": int(kv["rejected"]),
                "f23_req": int(kv["f23_req"]),
                "f23_act": int(kv["f23_act"]),
                "abl_req": int(kv["abl_req"]),
                "abl_act": int(kv["abl_act"]),
                "cyc_per_img": round(cyc_img, 2),
                "duty_cycle": 1.0,
                "fps": fps,
                "pl_fps": fps,
                "gops": gops,
                "P_PL7_W": p_pl7,
                "P_VCCINT_W": p_vcc,
                "P_17rails_W": p_17,
                "P_18rails_W": p_18,
                "GOPS_W_PL7": gops / p_pl7 if p_pl7 > 0 else 0.0,
                "GOPS_W_17rails": gops / p_17 if p_17 > 0 else 0.0,
                "mJ_img_PL7": 1000.0 * p_pl7 / fps if fps > 0 else 0.0,
                "mJ_img_VCCINT": 1000.0 * p_vcc / fps if fps > 0 else 0.0,
                "mJ_img_17rails": 1000.0 * p_17 / fps if fps > 0 else 0.0,
                "PL_temp_C": round(pl_c, 3),
                "PS_temp_C": round(ps_c, 3),
                "temp_detail": td,
            })
        elif ln.startswith("SERIAL_SUMMARY "):
            kv = parse_kv(ln)
            r = int(kv["r"])
            w = int(kv["warmup"])
            imgs = int(kv["imgs"])
            pl_cyc = int(kv["pl_cycles"])
            wticks = int(kv["wall_ticks"])
            cntfrq = int(kv["cntfrq"])
            wall_s = wticks / float(cntfrq)
            cyc_img = pl_cyc / float(imgs) if imgs > 0 else 0.0
            duty = (pl_cyc / CORE_HZ) / wall_s if wall_s > 0 else 0.0
            wall_fps = imgs / wall_s if wall_s > 0 else 0.0
            pl_fps = (CORE_HZ * imgs) / float(pl_cyc) if pl_cyc > 0 else 0.0
            wall_gops = wall_fps * GOP_PER_IMAGE
            p_pl7 = int(kv["pl7_uw"]) / 1e6
            p_vcc = int(kv["vccint_uw"]) / 1e6
            p_17 = int(kv["pspl_uw"]) / 1e6
            p_18 = int(kv["all18_uw"]) / 1e6
            td = temps_by_r.get(r, {})
            pl_c = 0.5 * (td.get("ROUND_START_pl_C", 0.0) + td.get("ROUND_END_pl_C", 0.0))
            ps_c = 0.5 * (td.get("ROUND_START_ps_C", 0.0) + td.get("ROUND_END_ps_C", 0.0))
            serial_rounds.append({
                "round": r,
                "warmup": w,
                "mode": "serial_N1",
                "imgs": imgs,
                "sweeps": int(kv["sweeps"]),
                "cmp_err": int(kv["cmp_err"]),
                "f23_req": int(kv["f23_req"]),
                "f23_act": int(kv["f23_act"]),
                "abl_req": int(kv["abl_req"]),
                "abl_act": int(kv["abl_act"]),
                "pl_cycles": pl_cyc,
                "wall_s": round(wall_s, 4),
                "cyc_per_img": round(cyc_img, 2),
                "duty_cycle": round(duty, 6),
                "fps": wall_fps,
                "pl_fps": pl_fps,
                "gops": wall_gops,
                "P_PL7_W": p_pl7,
                "P_VCCINT_W": p_vcc,
                "P_17rails_W": p_17,
                "P_18rails_W": p_18,
                "GOPS_W_PL7": wall_gops / p_pl7 if p_pl7 > 0 else 0.0,
                "GOPS_W_17rails": wall_gops / p_17 if p_17 > 0 else 0.0,
                "mJ_img_PL7": 1000.0 * p_pl7 * wall_s / imgs if imgs > 0 else 0.0,
                "mJ_img_VCCINT": 1000.0 * p_vcc * wall_s / imgs if imgs > 0 else 0.0,
                "mJ_img_17rails": 1000.0 * p_17 * wall_s / imgs if imgs > 0 else 0.0,
                "PL_temp_C": round(pl_c, 3),
                "PS_temp_C": round(ps_c, 3),
                "temp_detail": td,
            })

    all_r = steady_rounds if steady_rounds else serial_rounds
    for r in all_r:
        if r["round"] in rails_by_r:
            r["rail_W"] = rails_by_r[r["round"]]
    return {
        "header": header,
        "verify10": verify10_lines,
        "representative_exact": rep_exact,
        "all_rounds": all_r,
        "warmup_rounds": [r for r in all_r if r["warmup"] == 1],
        "measured_rounds": [r for r in all_r if r["warmup"] == 0],
    }


def program_and_stage(bit: Path, build_id: str, log_path: Path, env: dict) -> None:
    print(f"[STAGE] Programming {bit.name} (BUILD_ID={build_id}) + staging DDR payloads...", flush=True)
    t0 = time.perf_counter()
    with log_path.open("w", encoding="utf-8") as sf:
        proc = subprocess.run([find_xsct(), str(STAGE_TCL), str(bit.resolve()), build_id], stdout=sf, stderr=subprocess.STDOUT, env=env, text=True)
    stxt = log_path.read_text(encoding="utf-8", errors="replace")
    if proc.returncode != 0 or "STAGE_READY" not in stxt:
        print(stxt[-3000:], flush=True)
        raise RuntimeError(f"program_and_stage failed for {bit.name} (rc={proc.returncode})")
    print(f"[STAGE] Ready in {time.perf_counter()-t0:.1f}s", flush=True)


def run_leg(
    leg_id: str,
    cfg_key: str,
    warmup: int,
    meas: int,
    round_param: int,
    flags: int,
    stage_s80: int,
    out_dir: Path,
    env: dict,
) -> dict:
    c = CONFIGS[cfg_key]
    rep_bin = out_dir / f"{leg_id}.bin"
    log_p = out_dir / f"{leg_id}.log"
    if rep_bin.exists():
        rep_bin.unlink()
    t0 = time.perf_counter()
    with log_p.open("w", encoding="utf-8") as lf:
        proc = subprocess.run(
            [
                find_xsct(), str(LEG_TCL), BUILD_ID, str(ELF_PATH), str(rep_bin), str(SAMPLE80),
                str(c["mode"]), str(c["batch_cnt"]), str(c["f23_mask"]), str(c["abl_ctrl"]),
                str(warmup), str(meas), str(round_param), str(flags), str(stage_s80),
            ],
            stdout=lf, stderr=subprocess.STDOUT, env=env, text=True,
        )
    dt = time.perf_counter() - t0
    ltxt = log_p.read_text(encoding="utf-8", errors="replace")
    if proc.returncode != 0 or "ABL300_LEG_PASS" not in ltxt:
        print(ltxt[-3000:], flush=True)
        if rep_bin.exists():
            print(rep_bin.read_bytes().decode("ascii", errors="replace")[-2000:], flush=True)
        raise RuntimeError(f"Leg {leg_id} ({cfg_key}) failed (rc={proc.returncode})")

    parsed = parse_report_bin(rep_bin.read_bytes())
    mr = parsed["measured_rounds"]
    assert len(mr) == meas, f"{leg_id}: expected {meas} measured rounds, got {len(mr)}"
    assert parsed["representative_exact"].get("mismatch", 1) == 0, f"{leg_id}: Top-1 mismatch!"
    for r in mr:
        assert r["f23_act"] == c["f23_mask"], f"{leg_id}: f23 mismatch!"
        assert r["abl_act"] == c["abl_ctrl"], f"{leg_id}: abl mismatch!"

    leg_mean = {k: round(statistics.mean(float(r[k]) for r in mr), 6) for k in METRICS}
    print(
        f"[{leg_id:12s}] {dt:5.1f}s | cyc={leg_mean['cyc_per_img']:10,.1f} duty={leg_mean['duty_cycle']*100:5.2f}% | "
        f"FPS={leg_mean['fps']:6.2f} ({leg_mean['gops']:7.1f} GOPS) | PL7={leg_mean['P_PL7_W']:.4f}W VCC={leg_mean['P_VCCINT_W']:.4f}W | "
        f"mJ(PL7)={leg_mean['mJ_img_PL7']:.3f} mJ(17R)={leg_mean['mJ_img_17rails']:.3f} | T_PL={leg_mean['PL_temp_C']:.2f}C",
        flush=True,
    )
    return {
        "leg_id": leg_id,
        "cfg_key": cfg_key,
        "build_id": BUILD_ID,
        "cfg": dict(mode=c["mode"], batch_cnt=c["batch_cnt"], f23_mask=c["f23_mask"], abl_ctrl=c["abl_ctrl"], warmup=warmup, meas=meas, round_param=round_param),
        "elapsed_s": round(dt, 2),
        "bin_path": str(rep_bin),
        "log_path": str(log_p),
        "verify10": parsed["verify10"],
        "representative_exact": parsed["representative_exact"],
        "leg_mean": leg_mean,
        "measured_rounds": mr,
        "warmup_rounds": parsed["warmup_rounds"],
    }


def write_csvs(out_dir: Path, legs: list[dict]) -> None:
    leg_csv = out_dir / "legs_summary.csv"
    with leg_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["leg_idx", "block", "leg_id", "cfg_key", "schedule", "conv", "f23_mask", "abl_ctrl", "checks", "mismatch", *METRICS])
        for idx, lg in enumerate(legs):
            c = CONFIGS[lg["cfg_key"]]
            w.writerow([
                idx, lg.get("block", -1), lg["leg_id"], lg["cfg_key"], c["schedule"], c["conv"],
                c["f23_mask"], c["abl_ctrl"],
                lg["representative_exact"].get("checks", 0), lg["representative_exact"].get("mismatch", 0),
                *[lg["leg_mean"][k] for k in METRICS],
            ])
    rnd_csv = out_dir / "rounds_measured.csv"
    with rnd_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["leg_idx", "block", "leg_id", "cfg_key", "round", "f23_act", "abl_act", *METRICS])
        for idx, lg in enumerate(legs):
            for r in lg["measured_rounds"]:
                w.writerow([idx, lg.get("block", -1), lg["leg_id"], lg["cfg_key"], r["round"], r["f23_act"], r["abl_act"], *[r[k] for k in METRICS]])


def analyze_blocks(legs_by_block: list[dict[str, dict]]) -> dict:
    n_blk = len(legs_by_block)
    df = n_blk - 1
    t_crit = T_CRIT_95[df] if df in T_CRIT_95 else 3.182446305284263

    per_mode = {}
    for key in FWD_ORDER:
        group = [blk[key] for blk in legs_by_block]
        st = {}
        for m in METRICS:
            vals = [float(x["leg_mean"][m]) for x in group]
            mean_v = statistics.mean(vals)
            sd_v = statistics.stdev(vals) if len(vals) > 1 else 0.0
            sem_v = sd_v / math.sqrt(len(vals))
            st[m] = {
                "leg_values": [round(v, 6) for v in vals],
                "mean": round(mean_v, 6),
                "sd": round(sd_v, 6),
                "sem": round(sem_v, 6),
                "ci95_halfwidth": round(t_crit * sem_v, 6),
            }
        per_mode[key] = {
            "label": CONFIGS[key]["label"],
            "schedule": CONFIGS[key]["schedule"],
            "conv": CONFIGS[key]["conv"],
            "f23_mask": CONFIGS[key]["f23_mask"],
            "abl_ctrl": CONFIGS[key]["abl_ctrl"],
            "n_legs": n_blk,
            "stats": st,
        }

    contrast_pairs = [
        ("P_WD_vs_P_WS", "P_WD", "P_WS", "Winograd dual-tile + raster vs single-tile (pipelined)"),
        ("S_WD_vs_S_WS", "S_WD", "S_WS", "Winograd dual-tile + raster vs single-tile (serial)"),
        ("P_WD_vs_P_DD", "P_WD", "P_DD", "Winograd 2-tile + raster vs Direct 2-pos (pipelined)"),
        ("P_WD_vs_P_DS", "P_WD", "P_DS", "Winograd 2-tile + raster vs Direct 1-pos (pipelined)"),
        ("P_WS_vs_P_DD", "P_WS", "P_DD", "Winograd 1-tile vs Direct 2-pos (pipelined)"),
        ("P_DD_vs_P_DS", "P_DD", "P_DS", "Direct 2-pos vs Direct 1-pos (pipelined)"),
        ("S_WD_vs_S_DD", "S_WD", "S_DD", "Winograd 2-tile + raster vs Direct 2-pos (serial)"),
        ("S_WD_vs_S_DS", "S_WD", "S_DS", "Winograd 2-tile + raster vs Direct 1-pos (serial)"),
        ("S_DD_vs_S_DS", "S_DD", "S_DS", "Direct 2-pos vs Direct 1-pos (serial)"),
        ("P_WD_vs_S_WD", "P_WD", "S_WD", "Pipelined vs Serial (Winograd 2-tiles)"),
        ("P_WS_vs_S_WS", "P_WS", "S_WS", "Pipelined vs Serial (Winograd 1-tile)"),
        ("P_DD_vs_S_DD", "P_DD", "S_DD", "Pipelined vs Serial (Direct 2-positions)"),
        ("P_DS_vs_S_DS", "P_DS", "S_DS", "Pipelined vs Serial (Direct 1-position)"),
        ("P_WD_vs_S_DS", "P_WD", "S_DS", "Combined end-to-end: Pipelined Winograd 2-tiles vs Serial Direct 1-pos"),
    ]

    contrasts = {}
    for cid, key_a, key_b, desc in contrast_pairs:
        cdict = {"description": desc, "A": key_a, "B": key_b, "n_blocks": n_blk, "df": df, "t_crit_95": round(t_crit, 4), "deltas_A_minus_B": {}}
        for m in ["cyc_per_img", "fps", "P_PL7_W", "P_VCCINT_W", "P_17rails_W", "mJ_img_PL7", "mJ_img_VCCINT", "mJ_img_17rails", "GOPS_W_PL7", "PL_temp_C", "PS_temp_C"]:
            diffs = [float(blk[key_a]["leg_mean"][m]) - float(blk[key_b]["leg_mean"][m]) for blk in legs_by_block]
            mean_d = statistics.mean(diffs)
            sd_d = statistics.stdev(diffs) if len(diffs) > 1 else 0.0
            sem_d = sd_d / math.sqrt(len(diffs))
            ci95 = t_crit * sem_d
            base_b = per_mode[key_b]["stats"][m]["mean"]
            pct = (100.0 * mean_d / base_b) if base_b != 0 else 0.0
            cdict["deltas_A_minus_B"][m] = {
                "block_diffs": [round(x, 6) for x in diffs],
                "mean_delta": round(mean_d, 6),
                "sd_delta": round(sd_d, 6),
                "ci95_halfwidth": round(ci95, 6),
                "ci95_lo": round(mean_d - ci95, 6),
                "ci95_hi": round(mean_d + ci95, 6),
                "pct_vs_B": round(pct, 3),
                "ratio_B_over_A": round(base_b / per_mode[key_a]["stats"][m]["mean"], 4) if per_mode[key_a]["stats"][m]["mean"] != 0 else 0.0,
            }
        dt_pl = abs(cdict["deltas_A_minus_B"]["PL_temp_C"]["mean_delta"])
        cdict["temp_flag_gt_1C"] = dt_pl > 1.0
        if dt_pl > 1.0:
            cdict["temp_note"] = f"|delta_T_PL|={dt_pl:.2f} C > 1 C; raw values reported without correction (28.68 mW/C reference slope -> ~{dt_pl*28.68:.1f} mW leakage drift)."
        contrasts[cid] = cdict

    return {"per_mode": per_mode, "contrasts": contrasts}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--exp", choices=["smoke8", "full8"], required=True)
    ap.add_argument("--bit", type=Path, default=DEFAULT_BIT, help="Path to signed 300 MHz bitstream")
    ap.add_argument("--program", action="store_true", help="Program bitstream and stage DDR before running")
    ap.add_argument("--blocks", type=int, default=4, choices=[2, 4], help="Number of counterbalanced 8-mode blocks for full8 (default 4 = 32 legs)")
    ap.add_argument("--warmup", type=int, default=5, help="Warmup rounds per leg in full8 (default 5)")
    ap.add_argument("--meas", type=int, default=6, help="Measured rounds per leg in full8 (default 6)")
    args = ap.parse_args()

    bit_path = args.bit
    assert bit_path.is_file(), f"Missing bitstream: {bit_path}"
    assert ELF_PATH.is_file(), f"Missing firmware: {ELF_PATH}"
    env = os.environ.copy()
    env.pop("PYTHONPATH", None)
    env.pop("PYTHONHOME", None)

    bit_sha = hashlib.sha256(bit_path.read_bytes()).hexdigest()
    elf_sha = hashlib.sha256(ELF_PATH.read_bytes()).hexdigest()

    if args.exp == "smoke8":
        out_dir = WORK / "board_smoke8"
        out_dir.mkdir(parents=True, exist_ok=True)
        if args.program:
            program_and_stage(bit_path, BUILD_ID, out_dir / "stage.log", env)
        legs = []
        for idx, key in enumerate(["P_WD", "P_WS", "P_DD", "P_DS", "S_WD", "S_WS", "S_DD", "S_DS"]):
            c = CONFIGS[key]
            lg = run_leg(
                f"SMK{idx}_{key}", key, warmup=1, meas=1,
                round_param=c["smoke_param"], flags=0,
                stage_s80=(1 if (args.program and idx == 0) else 0),
                out_dir=out_dir, env=env,
            )
            lg["block"] = 0
            legs.append(lg)
        write_csvs(out_dir, legs)
        summary = {
            "experiment": "smoke8_zcu102_300mhz",
            "timestamp_utc": datetime.datetime.utcnow().isoformat() + "Z",
            "core_mhz": 300.0,
            "build_id": BUILD_ID,
            "bitstream": str(bit_path),
            "bitstream_sha256": bit_sha,
            "elf_sha256": elf_sha,
            "legs": legs,
        }
        (out_dir / "smoke8_summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        print("=== SMOKE8_300MHZ_ALL_8_MODES_PASS ===", flush=True)
        return 0

    out_dir = WORK / "board_full8"
    out_dir.mkdir(parents=True, exist_ok=True)
    if args.program:
        program_and_stage(bit_path, BUILD_ID, out_dir / "stage.log", env)

    print(f"=== FULL8 ZCU102 300-MHz 8-Mode Session ({args.blocks} blocks = {args.blocks*8} legs, {args.warmup}w+{args.meas}m) ===", flush=True)
    t_sess0 = time.perf_counter()

    print("[PRESOAK] Running 1 thermal pre-soak leg (P_DS, 8w+1m, discarded from analysis)...", flush=True)
    presoak = run_leg(
        "PRESOAK_PDS", "P_DS", warmup=8, meas=1,
        round_param=60, flags=0, stage_s80=(1 if args.program else 0),
        out_dir=out_dir, env=env,
    )

    all_legs: list[dict] = []
    legs_by_block: list[dict[str, dict]] = []
    for b in range(args.blocks):
        order = FWD_ORDER if (b % 2 == 0) else REV_ORDER
        print(f"--- Block {b} ({'FWD' if b % 2 == 0 else 'REV'}): {' -> '.join(order)} ---", flush=True)
        blk_map: dict[str, dict] = {}
        for pos, key in enumerate(order):
            c = CONFIGS[key]
            leg_id = f"B{b}_L{pos}_{key}"
            lg = run_leg(
                leg_id, key, warmup=args.warmup, meas=args.meas,
                round_param=c["full_param"], flags=0, stage_s80=0,
                out_dir=out_dir, env=env,
            )
            lg["block"] = b
            lg["block_dir"] = "FWD" if b % 2 == 0 else "REV"
            lg["pos_in_block"] = pos
            all_legs.append(lg)
            blk_map[key] = lg
        legs_by_block.append(blk_map)
        write_csvs(out_dir, all_legs)

    analysis = analyze_blocks(legs_by_block)
    total_s = time.perf_counter() - t_sess0

    result = {
        "experiment": "zcu102_8mode_300mhz_single_bitstream_board_ablation",
        "timestamp_utc": datetime.datetime.utcnow().isoformat() + "Z",
        "core_mhz": 300.0,
        "build_id": BUILD_ID,
        "dsp_count": 1441,
        "bitstream": str(bit_path),
        "bitstream_sha256": bit_sha,
        "elf": str(ELF_PATH),
        "elf_sha256": elf_sha,
        "design": {
            "blocks": args.blocks,
            "total_legs": len(all_legs),
            "reprogramming_mid_session": False,
            "warmup_rounds_per_leg": args.warmup,
            "measured_rounds_per_leg": args.meas,
            "pipelined_batch_cnt": 32,
            "pipelined_steady_intervals_per_campaign": 28,
            "order_even_blocks": FWD_ORDER,
            "order_odd_blocks": REV_ORDER,
            "presoak_leg": presoak["leg_mean"],
            "session_elapsed_s": round(total_s, 1),
        },
        "per_mode": analysis["per_mode"],
        "contrasts": analysis["contrasts"],
        "legs": all_legs,
    }
    out_json = WORK / "ablation_8mode_300mhz_board.json"
    out_json.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")

    print(f"\n=== ZCU102 300 MHz 8-MODE BOARD ABLATION SUMMARY ({total_s/60.0:.1f} min) ===", flush=True)
    for k in FWD_ORDER:
        st = analysis["per_mode"][k]["stats"]
        print(
            f"  {k:4s} | cyc={st['cyc_per_img']['mean']:10,.1f} | FPS={st['fps']['mean']:6.2f} ({st['gops']['mean']:7.1f} GOPS) | "
            f"PL7={st['P_PL7_W']['mean']:.4f}±{st['P_PL7_W']['ci95_halfwidth']:.4f}W | "
            f"VCC={st['P_VCCINT_W']['mean']:.4f}W | "
            f"mJ/inf(PL7)={st['mJ_img_PL7']['mean']:6.3f}±{st['mJ_img_PL7']['ci95_halfwidth']:.3f} | "
            f"T_PL={st['PL_temp_C']['mean']:.2f}C",
            flush=True,
        )
    print("\n--- KEY PAIRED CONTRASTS (df=3, t=3.182) ---", flush=True)
    for cid in ["P_WD_vs_P_WS", "P_WD_vs_P_DD", "P_WS_vs_P_DD", "P_WD_vs_S_WD", "P_WD_vs_S_DS"]:
        c = analysis["contrasts"][cid]["deltas_A_minus_B"]
        fps_r = analysis["per_mode"][analysis["contrasts"][cid]["A"]]["stats"]["fps"]["mean"] / analysis["per_mode"][analysis["contrasts"][cid]["B"]]["stats"]["fps"]["mean"]
        print(
            f"  {cid:14s} | FPSx={fps_r:.4f}x | dPL7={c['P_PL7_W']['mean_delta']:+.4f}±{c['P_PL7_W']['ci95_halfwidth']:.4f}W ({c['P_PL7_W']['pct_vs_B']:+.2f}%) | "
            f"dmJ={c['mJ_img_PL7']['mean_delta']:+.3f}±{c['mJ_img_PL7']['ci95_halfwidth']:.3f} ({c['mJ_img_PL7']['pct_vs_B']:+.2f}%) | "
            f"dT_PL={c['PL_temp_C']['mean_delta']:+.2f}C",
            flush=True,
        )
    print(f"Wrote {out_json}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
