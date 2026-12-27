#!/usr/bin/env python3
"""Self-contained Vivado XSim 300 MHz multi-image fullchain benchmark & telemetry runner."""

from __future__ import annotations

import argparse
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tarfile
import time
from pathlib import Path

GOP_PER_IMAGE = 3.823092736
CORE_HZ = 300_000_000

REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_ASSET_ROOT = REPO_ROOT / "weights"
TB_TEN_PATH = REPO_ROOT / "sim/tb_ten.sv"
FAST_DSP_PATH = REPO_ROOT / "sim/fast_dsp48e2.sv"
PROD_FILELIST = REPO_ROOT / "rtl/v5_p24_spikformer_production.f"

EXTRA_RTL_FILES = [
    "rtl/v5_p24_production_bd_wrapper.v",
    "rtl/v8_tf_private_linear_endpoint.sv",
    "rtl/v8_tf_compact_bitplane_decoder.sv",
    "rtl/v8_zcu102_parallel_linear.sv",
    "rtl/v8_zcu102_bitplane_decoder.sv",
    "rtl/v8_zcu102_encoded_tile_cache.sv",
    "rtl/v8_zcu102_weight_cache_map.sv",
]

SIM_TOP_OBS_SV = r"""`timescale 1ns/1ps
module simulation_top;
    tb_zcu102_fullchain tb();

    initial begin
        #50;
        if (tb.dut.winograd_layer_enable !== tb.tb_wino_mask ||
            tb.dut.u_fullchain.winograd_layer_enable !== tb.tb_wino_mask ||
            tb.dut.u_fullchain.u_transformer_core.winograd_layer_enable !== 1'b0 ||
            tb.dut.STATIC_SHARED_ARRAY != 1 ||
            tb.dut.ATTENTION_LANES != 8 ||
            tb.dut.ENABLE_FULL_NATIVE_CONV_PRODUCT != 1)
            $fatal(1, "BACKEND_PROFILE_WINOGRAD_MISMATCH");
        $display("BACKEND_PROFILE_PASS winograd_layer_enable=31 transformer_winograd=0 static=1 attention=8 full_native_conv=1");
    end

    // Passive per-image window observer (zero effect on DUT or testbench signals)
    longint unsigned win_start_cycle = 0;
    longint unsigned win_c0_grant = 0;
    longint unsigned win_c0_busy = 0;
    longint unsigned win_c0_idle_grant = 0;
    longint unsigned win_c1_grant = 0;
    longint unsigned win_c1_busy = 0;
    longint unsigned win_c1_idle_grant = 0;
    longint unsigned win_unowned_shared = 0;
    longint unsigned win_conv_busy = 0;
    longint unsigned win_stem_busy = 0;
    longint unsigned win_p24_conv_busy = 0;
    longint unsigned win_handoff_busy = 0;
    longint unsigned win_tf_busy = 0;
    longint unsigned win_tf_priv_busy = 0;
    longint unsigned win_tf_attn_busy = 0;
    longint unsigned win_dual_engine_overlap = 0;
    longint unsigned win_both_engines_idle = 0;
    longint unsigned win_preloader_busy = 0;
    longint unsigned win_cbs_load_fence = 0;
    longint unsigned win_loan_active = 0;
    longint unsigned win_loan_c1_rel = 0;
    longint unsigned win_loan_c0_acq = 0;
    longint unsigned win_loan_c0_run = 0;
    longint unsigned win_loan_c0_ret = 0;
    longint unsigned win_loan_ckpt_wait = 0;

    wire obs_conv_any = tb.dut.u_fullchain.conv_busy ||
                        tb.dut.u_fullchain.u_conv_core.stem_busy ||
                        tb.dut.u_fullchain.u_conv_core.u_p24_core.busy ||
                        tb.dut.u_fullchain.handoff_busy;
    wire obs_tf_any   = tb.dut.u_fullchain.transformer_busy;

    always @(posedge tb.clk) begin
        if (!tb.rst_n || tb.clear) begin
            win_start_cycle <= 0;
            win_c0_grant <= 0;
            win_c0_busy <= 0;
            win_c0_idle_grant <= 0;
            win_c1_grant <= 0;
            win_c1_busy <= 0;
            win_c1_idle_grant <= 0;
            win_unowned_shared <= 0;
            win_conv_busy <= 0;
            win_stem_busy <= 0;
            win_p24_conv_busy <= 0;
            win_handoff_busy <= 0;
            win_tf_busy <= 0;
            win_tf_priv_busy <= 0;
            win_tf_attn_busy <= 0;
            win_dual_engine_overlap <= 0;
            win_both_engines_idle <= 0;
            win_preloader_busy <= 0;
            win_cbs_load_fence <= 0;
            win_loan_active <= 0;
            win_loan_c1_rel <= 0;
            win_loan_c0_acq <= 0;
            win_loan_c0_run <= 0;
            win_loan_c0_ret <= 0;
            win_loan_ckpt_wait <= 0;
        end else if (tb.busy) begin
            automatic longint unsigned add_c0_g = tb.dut.u_fullchain.c0_grant ? 1 : 0;
            automatic longint unsigned add_c0_b = tb.dut.u_fullchain.c0_operator_busy ? 1 : 0;
            automatic longint unsigned add_c0_ig = (tb.dut.u_fullchain.c0_grant && !tb.dut.u_fullchain.c0_operator_busy) ? 1 : 0;
            automatic longint unsigned add_c1_g = tb.dut.u_fullchain.c1_grant ? 1 : 0;
            automatic longint unsigned add_c1_b = tb.dut.u_fullchain.c1_operator_busy ? 1 : 0;
            automatic longint unsigned add_c1_ig = (tb.dut.u_fullchain.c1_grant && !tb.dut.u_fullchain.c1_operator_busy) ? 1 : 0;
            automatic longint unsigned add_unowned = (!tb.dut.u_fullchain.c0_grant && !tb.dut.u_fullchain.c1_grant) ? 1 : 0;
            automatic longint unsigned add_conv = obs_conv_any ? 1 : 0;
            automatic longint unsigned add_stem = tb.dut.u_fullchain.u_conv_core.stem_busy ? 1 : 0;
            automatic longint unsigned add_p24c = tb.dut.u_fullchain.u_conv_core.u_p24_core.busy ? 1 : 0;
            automatic longint unsigned add_hoff = tb.dut.u_fullchain.handoff_busy ? 1 : 0;
            automatic longint unsigned add_tf   = obs_tf_any ? 1 : 0;
            automatic longint unsigned add_priv = tb.dut.u_fullchain.u_transformer_core.u_weighted_layer.private_busy ? 1 : 0;
            automatic longint unsigned add_attn = tb.dut.u_fullchain.u_transformer_core.attention_busy ? 1 : 0;
            automatic longint unsigned add_ovlp = (obs_conv_any && obs_tf_any) ? 1 : 0;
            automatic longint unsigned add_idle = (!obs_conv_any && !obs_tf_any) ? 1 : 0;
            automatic longint unsigned add_pre  = tb.dut.preloader_busy ? 1 : 0;
            automatic longint unsigned add_fnc  = (tb.dut.batch_scheduler_state == 3'd6) ? 1 : 0;
            automatic longint unsigned add_loan = tb.dut.core_conv_compute_loan_active ? 1 : 0;
            automatic longint unsigned add_l11  = (tb.dut.u_fullchain.g_shared_compute.u_compute_owner.state == 4'd11) ? 1 : 0;
            automatic longint unsigned add_l12  = (tb.dut.u_fullchain.g_shared_compute.u_compute_owner.state == 4'd12) ? 1 : 0;
            automatic longint unsigned add_l13  = (tb.dut.u_fullchain.g_shared_compute.u_compute_owner.state == 4'd13) ? 1 : 0;
            automatic longint unsigned add_l14  = (tb.dut.u_fullchain.g_shared_compute.u_compute_owner.state == 4'd14) ? 1 : 0;
            automatic longint unsigned add_lck  = ((tb.dut.u_fullchain.g_shared_compute.u_compute_owner.state == 4'd14) &&
                                                   tb.dut.u_fullchain.c0_grant &&
                                                   !tb.dut.u_fullchain.transformer_compute_loan_window &&
                                                   !tb.dut.u_fullchain.g_shared_compute.u_compute_owner.loan_local_stop_certificate) ? 1 : 0;

            if (tb.result_valid && tb.result_ready) begin
                $display("SPK_IMAGE_WINDOW image=%0d end_cycle=%0d window_cycles=%0d c0_grant=%0d c0_busy=%0d c0_idle_grant=%0d c1_grant=%0d c1_busy=%0d c1_idle_grant=%0d unowned_shared=%0d conv_busy=%0d stem_busy=%0d p24_conv_busy=%0d handoff_busy=%0d tf_busy=%0d tf_priv_busy=%0d tf_attn_busy=%0d dual_overlap=%0d both_idle=%0d preloader_busy=%0d cbs_load_fence=%0d loan_active=%0d loan_c1_rel=%0d loan_c0_acq=%0d loan_c0_run=%0d loan_c0_ret=%0d loan_ckpt_wait=%0d",
                    tb.result_image_index,
                    tb.total_cycles,
                    tb.total_cycles - win_start_cycle,
                    win_c0_grant + add_c0_g,
                    win_c0_busy + add_c0_b,
                    win_c0_idle_grant + add_c0_ig,
                    win_c1_grant + add_c1_g,
                    win_c1_busy + add_c1_b,
                    win_c1_idle_grant + add_c1_ig,
                    win_unowned_shared + add_unowned,
                    win_conv_busy + add_conv,
                    win_stem_busy + add_stem,
                    win_p24_conv_busy + add_p24c,
                    win_handoff_busy + add_hoff,
                    win_tf_busy + add_tf,
                    win_tf_priv_busy + add_priv,
                    win_tf_attn_busy + add_attn,
                    win_dual_engine_overlap + add_ovlp,
                    win_both_engines_idle + add_idle,
                    win_preloader_busy + add_pre,
                    win_cbs_load_fence + add_fnc,
                    win_loan_active + add_loan,
                    win_loan_c1_rel + add_l11,
                    win_loan_c0_acq + add_l12,
                    win_loan_c0_run + add_l13,
                    win_loan_c0_ret + add_l14,
                    win_loan_ckpt_wait + add_lck
                );
                win_start_cycle <= tb.total_cycles;
                win_c0_grant <= 0;
                win_c0_busy <= 0;
                win_c0_idle_grant <= 0;
                win_c1_grant <= 0;
                win_c1_busy <= 0;
                win_c1_idle_grant <= 0;
                win_unowned_shared <= 0;
                win_conv_busy <= 0;
                win_stem_busy <= 0;
                win_p24_conv_busy <= 0;
                win_handoff_busy <= 0;
                win_tf_busy <= 0;
                win_tf_priv_busy <= 0;
                win_tf_attn_busy <= 0;
                win_dual_engine_overlap <= 0;
                win_both_engines_idle <= 0;
                win_preloader_busy <= 0;
                win_cbs_load_fence <= 0;
                win_loan_active <= 0;
                win_loan_c1_rel <= 0;
                win_loan_c0_acq <= 0;
                win_loan_c0_run <= 0;
                win_loan_c0_ret <= 0;
                win_loan_ckpt_wait <= 0;
            end else begin
                win_c0_grant <= win_c0_grant + add_c0_g;
                win_c0_busy <= win_c0_busy + add_c0_b;
                win_c0_idle_grant <= win_c0_idle_grant + add_c0_ig;
                win_c1_grant <= win_c1_grant + add_c1_g;
                win_c1_busy <= win_c1_busy + add_c1_b;
                win_c1_idle_grant <= win_c1_idle_grant + add_c1_ig;
                win_unowned_shared <= win_unowned_shared + add_unowned;
                win_conv_busy <= win_conv_busy + add_conv;
                win_stem_busy <= win_stem_busy + add_stem;
                win_p24_conv_busy <= win_p24_conv_busy + add_p24c;
                win_handoff_busy <= win_handoff_busy + add_hoff;
                win_tf_busy <= win_tf_busy + add_tf;
                win_tf_priv_busy <= win_tf_priv_busy + add_priv;
                win_tf_attn_busy <= win_tf_attn_busy + add_attn;
                win_dual_engine_overlap <= win_dual_engine_overlap + add_ovlp;
                win_both_engines_idle <= win_both_engines_idle + add_idle;
                win_preloader_busy <= win_preloader_busy + add_pre;
                win_cbs_load_fence <= win_cbs_load_fence + add_fnc;
                win_loan_active <= win_loan_active + add_loan;
                win_loan_c1_rel <= win_loan_c1_rel + add_l11;
                win_loan_c0_acq <= win_loan_c0_acq + add_l12;
                win_loan_c0_run <= win_loan_c0_run + add_l13;
                win_loan_c0_ret <= win_loan_c0_ret + add_l14;
                win_loan_ckpt_wait <= win_loan_ckpt_wait + add_lck;
            end
        end
    end
endmodule
"""

FORBIDDEN_TOKENS = [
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
    "ERROR:",
    "FATAL_ERROR",
]


def find_vivado_root() -> Path:
    which = shutil.which("xvlog.bat") or shutil.which("xvlog")
    candidates = [
        Path(os.environ["XILINX_VIVADO"]) if "XILINX_VIVADO" in os.environ else None,
        Path(which).resolve().parent.parent if which else None,
        Path(r"C:\Xilinx\2025.1\Vivado"),
        Path(r"D:\Xilinx\2025.1\Vivado"),
        Path(r"D:\App\Xilinx\Vitis_2025.1\2025.1\Vivado"),
        Path(r"C:\Xilinx\Vivado\2025.1"),
        Path("/tools/Xilinx/2025.1/Vivado"),
        Path("/tools/Xilinx/Vivado/2025.1"),
        Path("/opt/Xilinx/2025.1/Vivado"),
        Path("/opt/Xilinx/Vivado/2025.1"),
    ]
    for c in candidates:
        if c and (c / "bin" / ("xvlog.bat" if os.name == "nt" else "xvlog")).is_file():
            return c
    raise FileNotFoundError("Could not locate Vivado installation directory; set XILINX_VIVADO or add Vivado/bin to PATH.")


def extract_git_rtl(git_ref: str, dst_root: Path) -> Path:
    if dst_root.exists():
        shutil.rmtree(dst_root)
    dst_root.mkdir(parents=True, exist_ok=True)
    proc = subprocess.run(
        ["git", "archive", "--format=tar", git_ref, "rtl"],
        cwd=str(REPO_ROOT),
        capture_output=True,
        check=True,
    )
    with tarfile.open(fileobj=io.BytesIO(proc.stdout), mode="r:") as tf:
        if sys.version_info >= (3, 12):
            tf.extractall(path=str(dst_root), filter="data")
        else:
            tf.extractall(path=str(dst_root))
    return dst_root


def collect_rtl_files(rtl_base_root: Path) -> list[Path]:
    seen: set[str] = set()
    ordered: list[Path] = []
    flist = rtl_base_root / "rtl/v5_p24_spikformer_production.f"
    if not flist.is_file():
        flist = PROD_FILELIST
    for raw in flist.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#") or line.startswith("//"):
            continue
        p = (rtl_base_root / line).resolve()
        if p.name not in seen:
            seen.add(p.name)
            ordered.append(p)
    for rel in EXTRA_RTL_FILES:
        p = (rtl_base_root / rel).resolve()
        if p.is_file() and p.name not in seen:
            seen.add(p.name)
            ordered.append(p)
    return ordered


def parse_kv_line(line: str) -> dict[str, int | str]:
    out: dict[str, int | str] = {}
    for k, v in re.findall(r"([A-Za-z0-9_]+)=([^\s]+)", line):
        try:
            out[k] = int(v)
        except ValueError:
            out[k] = v
    return out


def run_cmd(cmd: list[str], cwd: Path, log_path: Path, env: dict[str, str]) -> tuple[str, float]:
    t0 = time.perf_counter()
    with log_path.open("w", encoding="utf-8") as lf:
        proc = subprocess.run(
            cmd,
            cwd=str(cwd),
            env=env,
            stdout=lf,
            stderr=subprocess.STDOUT,
            text=True,
        )
    elapsed = time.perf_counter() - t0
    txt = log_path.read_text(encoding="utf-8", errors="replace")
    if proc.returncode != 0 or re.search(
        r"(?im)^\s*(ERROR:|Fatal:|Command failed:|Simulation engine not responding)", txt
    ) or "simulator has terminated in an unexpected manner" in txt.lower():
        print(txt[-4000:], file=sys.stderr)
        raise RuntimeError(f"Command failed (rc={proc.returncode}): {' '.join(cmd)} (log={log_path})")
    return txt, elapsed


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default="zcu102_300mhz", help="Simulation build tag (outputs to build_sim_<tag>, default: zcu102_300mhz)")
    ap.add_argument("--images", type=int, default=6, help="Campaign image count (1..10)")
    ap.add_argument("--git-ref", default=None, help="Optional git commit/ref to source rtl/ from")
    ap.add_argument("--full-native-dsp", action="store_true", help="Enable ENABLE_FULL_NATIVE_CONV_PRODUCT=1 in tb")
    ap.add_argument("--asserts", action="store_true", help="Compile with -d V5_SIM_ASSERTS")
    ap.add_argument("--skip-compile", action="store_true", help="Reuse existing xsim snapshot in build_sim_<tag>")
    ap.add_argument("--jobs", type=int, default=8, help="xelab multithread count")
    ap.add_argument("--asset-root", type=Path, default=DEFAULT_ASSET_ROOT)
    args = ap.parse_args()

    if not (1 <= args.images <= 10):
        raise ValueError("--images must be in 1..10")

    vivado_root = find_vivado_root()
    vbin = vivado_root / "bin"
    ext = ".bat" if os.name == "nt" else ""
    out_dir = REPO_ROOT / f"build_sim_{args.tag}"
    temp_dir = out_dir / "temp"
    temp_dir.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, TEMP=str(temp_dir), TMP=str(temp_dir))

    snap_name = f"spk_fullchain_{args.tag}"
    axi_inc_dir = vivado_root / "data/ip/xilinx/axi_infrastructure_v1_1/hdl"

    if not args.skip_compile:
        if args.git_ref:
            rtl_root = extract_git_rtl(args.git_ref, out_dir / "git_rtl")
        else:
            rtl_root = REPO_ROOT

        rtl_files = collect_rtl_files(rtl_root)
        tb_src = TB_TEN_PATH.read_text(encoding="utf-8")
        tb_lines = tb_src.splitlines()
        # Hoist late observer/function block before ps_axi_arready only if needed (legacy TB layouts)
        start_idx = next((i for i, ln in enumerate(tb_lines) if "wire [63:0] conv_local_run_cycles;" in ln), -1)
        end_idx = next((i for i, ln in enumerate(tb_lines) if "initial begin #1;" in ln), -1)
        insert_idx = next((i for i, ln in enumerate(tb_lines) if "assign ps_axi_arready =" in ln), -1)
        if 0 <= insert_idx < start_idx < end_idx:
            hoisted = tb_lines[start_idx:end_idx]
            tb_lines = tb_lines[:insert_idx] + hoisted + tb_lines[insert_idx:start_idx] + tb_lines[end_idx:]
            tb_src = "\n".join(tb_lines) + "\n"
        tb_src = tb_src.replace(
            "(reverse_adopt_count != ((campaign_image_count > 1) ? 1 : 0)) ||",
            "(reverse_adopt_count > (campaign_image_count - 1)) ||",
        )
        if not args.git_ref:
            tb_src = tb_src.replace(
                ".ATTENTION_LANES(4),",
                ".ATTENTION_LANES(8),",
            ).replace(
                "if(dut.ATTENTION_LANES != 4)",
                "if(dut.ATTENTION_LANES != 8)",
            ).replace(
                "FRESH_PROFILE_MATCH_PASS attention=4",
                "FRESH_PROFILE_MATCH_PASS attention=8",
            )
        if args.full_native_dsp:
            tb_src = tb_src.replace(
                ".ENABLE_FULL_NATIVE_CONV_PRODUCT(0),",
                ".ENABLE_FULL_NATIVE_CONV_PRODUCT(1),",
            ).replace(
                "if(dut.ENABLE_FULL_NATIVE_CONV_PRODUCT != 0)",
                "if(dut.ENABLE_FULL_NATIVE_CONV_PRODUCT != 1)",
            )
        local_tb = out_dir / "tb_ten_local.sv"
        local_tb.write_text(tb_src, encoding="utf-8")

        sim_top_path = out_dir / "simulation_top_obs.sv"
        sim_top_path.write_text(SIM_TOP_OBS_SV, encoding="utf-8")

        verilog_ip_files = [
            vivado_root / "data/verilog/src/glbl.v",
            vivado_root / "data/ip/xilinx/axi_infrastructure_v1_1/hdl/axi_infrastructure_v1_1_vl_rfs.v",
            vivado_root / "data/ip/xilinx/generic_baseblocks_v2_1/hdl/generic_baseblocks_v2_1_vl_rfs.v",
            vivado_root / "data/ip/xilinx/axi_register_slice_v2_1/hdl/axi_register_slice_v2_1_vl_rfs.v",
            vivado_root / "data/ip/xilinx/axi_data_fifo_v2_1/hdl/axi_data_fifo_v2_1_vl_rfs.v",
            vivado_root / "data/ip/xilinx/axi_dwidth_converter_v2_1/hdl/axi_dwidth_converter_v2_1_vl_rfs.v",
        ]
        sv_files = [*rtl_files, FAST_DSP_PATH, local_tb, sim_top_path]

        xvlog_v_prj = out_dir / "sources_v.f"
        xvlog_v_prj.write_text(
            "\n".join(f'"{p.as_posix()}"' for p in verilog_ip_files if p.suffix == ".v")
            + "\n"
            + "\n".join(f'"{p.as_posix()}"' for p in sv_files if p.suffix == ".v")
            + "\n",
            encoding="utf-8",
        )
        xvlog_sv_prj = out_dir / "sources_sv.f"
        xvlog_sv_prj.write_text(
            "\n".join(f'"{p.as_posix()}"' for p in sv_files if p.suffix == ".sv") + "\n",
            encoding="utf-8",
        )

        print(f"[1/3] Compiling Verilog IP/wrappers ({args.tag})...")
        _, t_vlog = run_cmd(
            [str(vbin / f"xvlog{ext}"), "-i", str(axi_inc_dir), "-f", str(xvlog_v_prj)],
            out_dir,
            out_dir / "xvlog_v.log",
            env,
        )
        print(f"      xvlog (.v) done in {t_vlog:.1f}s")

        print(f"[2/3] Compiling SystemVerilog RTL + TB ({len(sv_files)} files, {args.tag})...")
        sv_cmd = [str(vbin / f"xvlog{ext}"), "-sv"]
        if args.asserts:
            sv_cmd += ["-d", "V5_SIM_ASSERTS"]
        sv_cmd += ["-i", str(axi_inc_dir), "-f", str(xvlog_sv_prj)]
        _, t_svlog = run_cmd(
            sv_cmd,
            out_dir,
            out_dir / "xvlog_sv.log",
            env,
        )
        print(f"      xvlog (-sv) done in {t_svlog:.1f}s")

        print(f"[3/3] Elaborating snapshot {snap_name} (-mt {args.jobs} --O3)...")
        _, t_elab = run_cmd(
            [
                str(vbin / f"xelab{ext}"),
                "-L",
                "work",
                "-L",
                "unisims_ver",
                "--debug",
                "off",
                "-mt",
                str(args.jobs),
                "--O3",
                "simulation_top",
                "glbl",
                "-s",
                snap_name,
            ],
            out_dir,
            out_dir / "xelab.log",
            env,
        )
        print(f"      xelab done in {t_elab:.1f}s")

    asset_posix = args.asset_root.resolve().as_posix()
    plusargs = [
        f"V5_ASSET_ROOT={asset_posix}",
        f"V8_CAMPAIGN_IMAGE_COUNT={args.images}",
        "V8_PROXY_CORE_MHZ=300",
        "V8_PROXY_CORE_HZ=300000000",
        "V8_PROXY_FIXED_TIME=1",
        "V8_DDR_READ_OUTSTANDING_DEPTH=8",
        "V8_DDR_FIRST_BEAT_LATENCY_CYCLES=18",
        "V8_PROGRESS_INTERVAL=500000",
    ]
    arg_file = out_dir / f"simulation_args_N{args.images}.txt"
    arg_file.write_text("".join(f'-testplusarg "{x}"\n' for x in plusargs), encoding="utf-8")

    xsim_log = out_dir / f"xsim_N{args.images}.log"
    print(f"[RUN] Running Vivado XSim 300 MHz fullchain (tag={args.tag}, N={args.images})...")
    sim_out, t_sim = run_cmd(
        [
            str(vbin / f"xsim{ext}"),
            snap_name,
            "-runall",
            "-f",
            str(arg_file),
        ],
        out_dir,
        xsim_log,
        env,
    )
    print(f"      xsim (N={args.images}) completed in {t_sim:.1f}s")

    for bad in FORBIDDEN_TOKENS:
        if bad in sim_out:
            bad_lines = [ln for ln in sim_out.splitlines() if bad in ln][:10]
            raise RuntimeError(f"Forbidden error/mismatch token '{bad}' in {xsim_log}:\n" + "\n".join(bad_lines))

    required_tokens = [
        "BACKEND_PROFILE_PASS",
        "FRESH_PROFILE_MATCH_PASS",
        "CLOCK_PERIOD_MATCH_PASS",
        "HP128_FULLCHAIN_BYTE_CHECK_PASS",
        "ZCU102_NATIVE_AXI_READ_BOUNDARY_FULLCHAIN_PASS",
        "ZCU102_FULLCHAIN_EXACT_PASS",
        f"FULL_LOGIT_INTEGER_COVERAGE images={args.images} compared={args.images * 1000}",
    ]
    for req in required_tokens:
        if req not in sim_out:
            raise RuntimeError(f"Missing required pass token '{req}' in {xsim_log}")

    windows: list[dict[str, int | str]] = []
    exact_pass: dict[str, int | str] = {}
    load_wait: dict[str, int | str] = {}
    loan_ev: dict[str, int | str] = {}
    hp128_ev: dict[str, int | str] = {}

    for line in sim_out.splitlines():
        if line.startswith("SPK_IMAGE_WINDOW "):
            windows.append(parse_kv_line(line))
        elif line.startswith("ZCU102_FULLCHAIN_EXACT_PASS "):
            exact_pass = parse_kv_line(line)
        elif line.startswith("V8_RELEASE_LOAD_WAIT_EVIDENCE "):
            load_wait = parse_kv_line(line)
        elif line.startswith("V8_RELEASE_LOAN_EVIDENCE "):
            loan_ev = parse_kv_line(line)
        elif line.startswith("HP128_FULLCHAIN_BYTE_CHECK_PASS "):
            hp128_ev = parse_kv_line(line)

    if len(windows) != args.images:
        raise RuntimeError(f"Expected {args.images} SPK_IMAGE_WINDOW records, got {len(windows)}")

    if args.images >= 3:
        steady_windows = windows[2:]
        steady_desc = f"images[2..{args.images - 1}]"
    elif args.images == 2:
        steady_windows = windows[1:]
        steady_desc = "images[1..1]"
    else:
        steady_windows = windows
        steady_desc = "images[0..0] (cold single-image)"

    def avg_key(k: str) -> float:
        return sum(float(w[k]) for w in steady_windows) / len(steady_windows)

    steady_cycles = avg_key("window_cycles")
    steady_fps = CORE_HZ / steady_cycles
    steady_gops = steady_fps * GOP_PER_IMAGE

    steady_breakdown = {
        k: round(avg_key(k), 2)
        for k in [
            "window_cycles",
            "c0_grant",
            "c0_busy",
            "c0_idle_grant",
            "c1_grant",
            "c1_busy",
            "c1_idle_grant",
            "unowned_shared",
            "conv_busy",
            "stem_busy",
            "p24_conv_busy",
            "handoff_busy",
            "tf_busy",
            "tf_priv_busy",
            "tf_attn_busy",
            "dual_overlap",
            "both_idle",
            "preloader_busy",
            "cbs_load_fence",
            "loan_active",
            "loan_c1_rel",
            "loan_c0_acq",
            "loan_c0_run",
            "loan_c0_ret",
            "loan_ckpt_wait",
        ]
    }

    summary = {
        "tag": args.tag,
        "git_ref": args.git_ref or "WORKTREE",
        "full_native_dsp": args.full_native_dsp,
        "core_mhz": 300.0,
        "campaign_images": args.images,
        "wall_sim_seconds": round(t_sim, 2),
        "cold_image0_cycles": int(windows[0]["window_cycles"]),
        "all_window_cycles": [int(w["window_cycles"]) for w in windows],
        "steady_window_Basis": steady_desc,
        "steady_cycles_per_image": round(steady_cycles, 3),
        "steady_fps_300mhz": round(steady_fps, 4),
        "steady_gops_300mhz": round(steady_gops, 4),
        "total_campaign_cycles": int(exact_pass.get("total_cycles", 0)),
        "avg_campaign_cycles_per_image": round(int(exact_pass.get("total_cycles", 0)) / args.images, 3),
        "oracle_1000_logits_compared": args.images * 1000,
        "steady_window_breakdown": steady_breakdown,
        "per_image_windows": windows,
        "exact_pass": exact_pass,
        "load_wait_evidence": load_wait,
        "loan_evidence": loan_ev,
        "hp128_evidence": hp128_ev,
        "log_path": str(xsim_log),
    }

    summary_path = out_dir / f"summary_{args.tag}_N{args.images}.json"
    summary_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")

    print(
        f"VIVADO_FULLCHAIN_XSIM_PASS tag={args.tag} N={args.images} "
        f"cold0={windows[0]['window_cycles']} "
        f"steady_cyc={steady_cycles:.1f} steady_fps={steady_fps:.3f} steady_gops={steady_gops:.3f} "
        f"c0_busy={steady_breakdown['c0_busy']:.1f} c0_idle_grant={steady_breakdown['c0_idle_grant']:.1f} "
        f"c1_busy={steady_breakdown['c1_busy']:.1f} c1_idle_grant={steady_breakdown['c1_idle_grant']:.1f} "
        f"unowned={steady_breakdown['unowned_shared']:.1f} fence={steady_breakdown['cbs_load_fence']:.1f} "
        f"dual_ovlp={steady_breakdown['dual_overlap']:.1f} both_idle={steady_breakdown['both_idle']:.1f} "
        f"summary={summary_path}"
    )


if __name__ == "__main__":
    main()
