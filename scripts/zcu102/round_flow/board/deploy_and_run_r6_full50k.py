#!/usr/bin/env python3
"""ZCU102 300.000 MHz universal circuit deployment, 50,000-image inference & live PL power/efficiency runner.

Supports seamless circuit version iteration and dual-mode image delivery:
- Ethernet mode (`python run_eth.py`): single-campaign 50,000-image 1GbE ring streaming.
- SD-card mode (`python run_sd.py`): 5,000 x 10-image FAT32 SD-card local batch inference.
- Named version (`python run_eth.py --version <tag>`): loads from `bitstream/circuit_versions.json` or auto-discovers `*<tag>*.bit`.
- Arbitrary new bitstream (`python run_eth.py --bit <path.bit>`): auto-reads live hardware `REG_BUILD_ID` (`--build-id auto`).
- Latest build (`python run_eth.py --latest`): auto-discovers the newest `.bit` across `bitstream/` & `local_builds/`.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
import re
import shutil
import statistics
import struct
import subprocess
import sys
import time
import unicodedata
from datetime import datetime
from pathlib import Path

BOARD_DIR = Path(__file__).resolve().parent
REPO_ROOT = BOARD_DIR.parents[3]

VERSIONS_JSON = (
    REPO_ROOT / "bitstream/circuit_versions.json"
    if (REPO_ROOT / "bitstream/circuit_versions.json").is_file()
    else REPO_ROOT / "circuit_versions.json"
)
TCL_WORKER = BOARD_DIR / "r6_full50k_jtag.tcl"
ETH_TCL_WORKER = BOARD_DIR / "eth_stream_jtag.tcl"
PAYLOADS_DIR = REPO_ROOT / "weights"
LABELS_TXT = REPO_ROOT / "weights/labels.txt"

BENCH_DIR = REPO_ROOT / "scripts/zcu102/bench"
P4_DIR = BENCH_DIR / "20261111_p4"
V4_DIR = P4_DIR / "steady_v4"
RAIL_AUDIT_PATH = BENCH_DIR / "20261111_binary_time/power_rails_audit/rail_audit.json"

GOLDEN_RESULTS_SHA256 = "1f8578ca6eb17e41685954bfb47712c5887880544430e617eb068f37970c0926"
DENSE_GOP_PER_IMG = 3.823092736
DEFAULT_PL_CLOCK_MHZ = 300.0

TABLE_WIDTH = 88
SEP = "=" * TABLE_WIDTH
SUBSEP = "-" * TABLE_WIDTH


def configure_console() -> None:
    if hasattr(sys.stdout, "reconfigure"):
        try:
            enc = sys.stdout.encoding or "utf-8"
            sys.stdout.reconfigure(encoding=enc, errors="replace", line_buffering=True)
        except Exception:
            pass


def disp_width(text: str) -> int:
    """Return exact monospace terminal column width (wide/fullwidth = 2, ASCII = 1)."""
    w = 0
    for ch in text:
        w += 2 if unicodedata.east_asian_width(ch) in ("W", "F") else 1
    return w


def pad_disp(text: str, width: int, align: str = "<") -> str:
    """Pad string to exact terminal display column width."""
    pad = max(0, width - disp_width(text))
    if align == ">":
        return (" " * pad) + text
    if align == "^":
        left = pad // 2
        return (" " * left) + text + (" " * (pad - left))
    return text + (" " * pad)


def format_prog_row(col1: str, col2: str, col3: str, col4: str) -> str:
    """Format an 88-column aligned progress row: 2 + 26 + 24 + 28 + 8 = 88 chars."""
    return (
        "  "
        + pad_disp(col1, 26, "<")
        + pad_disp(col2, 24, "<")
        + pad_disp(col3, 28, "<")
        + pad_disp(col4, 8, ">")
    )


def kv_line(label: str, value: str) -> str:
    """Format an aligned key-value report line with colon at column 23."""
    return f"  {label:<20}: {value}"


def format_rail_lines(rails_w: dict[str, float]) -> list[str]:
    """Format 7-rail PL power values cleanly across two aligned lines (<= 88 cols)."""
    items = [f"{k}={v:.3f}W" for k, v in rails_w.items()]
    if len(items) <= 4:
        return [kv_line("PL7 Rail Breakdown", ", ".join(items))]
    line1 = kv_line("PL7 Rail Breakdown", ", ".join(items[:4]) + ",")
    line2 = (" " * 24) + ", ".join(items[4:])
    return [line1, line2]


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
            return str(Path(c))
    raise FileNotFoundError(
        "Xilinx XSCT executable not found; set XSCT_BIN or add Vitis/bin to PATH."
    )


def parse_kv(line: str) -> dict[str, str]:
    out: dict[str, str] = {}
    for tok in line.strip().split()[1:]:
        if "=" in tok:
            k, v = tok.split("=", 1)
            out[k] = v
    return out


def fmt_mmss(seconds: float) -> str:
    if seconds < 0 or seconds != seconds:
        return "--:--"
    s = int(round(seconds))
    m, sec = divmod(s, 60)
    if m >= 60:
        h, m = divmod(m, 60)
        return f"{h:d}:{m:02d}:{sec:02d}"
    return f"{m:02d}:{sec:02d}"


def fmt_exp_span(start_dt: datetime, end_dt: datetime, total_s: float, run_label: str, run_s: float, pwr_s: float | None, extra_label: str = "pwr") -> str:
    """Format experiment timestamp span compactly within 88 columns."""
    s0 = start_dt.strftime("%Y-%m-%d %H:%M:%S")
    s1 = end_dt.strftime("%H:%M:%S") if start_dt.date() == end_dt.date() else end_dt.strftime("%Y-%m-%d %H:%M:%S")
    detail = f"all {fmt_mmss(total_s)}, {run_label} {fmt_mmss(run_s)}"
    if pwr_s is not None:
        detail += f", {extra_label} {fmt_mmss(pwr_s)}"
    return f"{s0} - {s1} ({detail})"


def disp_rel_path(path: Path) -> str:
    """Return compact repo-relative path if inside REPO_ROOT, else full path."""
    try:
        return path.resolve().relative_to(REPO_ROOT.resolve()).as_posix()
    except Exception:
        return str(path)


def decode_ascii_u32(hex_str: str) -> str:
    try:
        val = int(hex_str, 0) & 0xFFFFFFFF
        bs = val.to_bytes(4, byteorder="big")
        if all(32 <= b <= 126 for b in bs):
            return bs.decode("ascii")
    except Exception:
        pass
    return ""


def translate_spk_error(err: str) -> str:
    """Translate Tcl worker error codes into clear English diagnostics."""
    e = err.strip()
    if e == "DAP_NOT_READY_NEEDS_POR":
        return (
            "ZCU102 ARM JTAG DAP is locked (0x30000021) and requires a cold power cycle: "
            "turn off SW1, wait 3 seconds, turn SW1 back on, and rerun"
        )
    if e == "DAP_NOT_READY_AFTER_JTAG_BOOT_RST":
        return "ARM DAP did not come ready after JTAG boot-mode reset; power-cycle ZCU102 (SW1) and retry"
    if e.startswith("DDR_FSBL_INIT_FAILED:"):
        detail = e.split(":", 1)[1]
        return f"On-board 64-bit DDR4 FSBL SPD calibration failed [{detail}]; power-cycle SW1 and retry"
    if e.startswith("PL_BUILD_MISMATCH:"):
        detail = e.split(":", 1)[1]
        return f"PL REG_BUILD_ID mismatch ({detail}); pass --build-id auto when testing custom bitstreams"
    if e.startswith("PL_REG_INVALID:"):
        detail = e.split(":", 1)[1]
        return f"PL AXI-Lite control register or 300 MHz clock status invalid ({detail})"
    if e.startswith("MISSING_BITFILE:"):
        return f"Bitstream file not found: {e.split(':', 1)[1]}"
    if e.startswith("MISSING_ASSET:") or e.startswith("MISSING_POWER_ASSET:"):
        return f"Missing required firmware or payload asset: {e.split(':', 1)[1]}"
    if e.startswith("ELF_VEC0_MISMATCH:") or e.startswith("ELF_BOOT_VERIFY_MISMATCH:"):
        return f"Cortex-A53 ELF download verification failed ({e})"
    if e == "DDR_POLL_TIMEOUT":
        return "JTAG DDR status polling timed out repeatedly; verify USB-JTAG (J83) and board power"
    if e.startswith("INFERENCE_STALLED:"):
        return f"On-board inference made no progress for >120s ({e.split(':', 1)[1]}); check FAT32 SD card in J100"
    if e.startswith("FULL50K_VERIFICATION_FAILED:"):
        return f"Full 50,000-image result integrity verification failed ({e.split(':', 1)[1]})"
    if e.startswith("STEADY_POWER_FAILED:"):
        return f"On-board TI INA226 steady-state cycle & PL7 power stage failed ({e.split(':', 1)[1]})"
    if e.startswith("ETH_LINK_DOWN:") or e.startswith("ETH_LINK_TIMEOUT:"):
        detail = e.split(":", 1)[1] if ":" in e else e
        return (
            f"ZCU102 Gigabit Ethernet RJ45 (J73 / PS GEM3 TI DP83867) physical link is down [{detail}]; "
            "verify that a CAT5e/CAT6 cable connects the host PC NIC and ZCU102 RJ45 (J73)"
        )
    return e


def load_version_registry() -> dict:
    if VERSIONS_JSON.is_file():
        try:
            return json.loads(VERSIONS_JSON.read_text(encoding="utf-8"))
        except Exception as exc:
            print(
                f"[WARN] Failed to read {VERSIONS_JSON} ({exc}); falling back to bitstream auto-discovery.",
                file=sys.stderr,
            )
    return {"default": "zcu102_300mhz", "versions": {}}


def discover_bitstreams() -> list[Path]:
    search_roots = [
        REPO_ROOT / "bitstream",
        REPO_ROOT / "local_builds",
    ]
    found: list[Path] = []
    for root in search_roots:
        if root.is_dir():
            for p in root.rglob("*.bit"):
                if "screen" not in p.name.lower():
                    found.append(p.resolve())
    found.sort(key=lambda p: p.stat().st_mtime, reverse=True)
    return found


def infer_meta_from_bit_name(bit_path: Path) -> tuple[str, str]:
    """Infer (version_tag, build_id_or_auto) from bitstream filename like spikformer_zcu102_300mhz.bit."""
    stem = bit_path.stem
    m = re.match(r"^spikformer_(?:\d+mhz_)?(.+)_([0-9a-fA-F]{8})$", stem, flags=re.I)
    if m:
        return m.group(1), f"0x{m.group(2).lower()}"
    m2 = re.search(r"_([0-9a-fA-F]{8})$", stem)
    if m2:
        return stem, f"0x{m2.group(1).lower()}"
    return stem, "auto"


def resolve_target_circuit(args: argparse.Namespace) -> dict:
    reg = load_version_registry()
    versions: dict = reg.get("versions", {})

    if args.bit is not None:
        bit_path = args.bit.resolve()
        inf_tag, _inf_bid = infer_meta_from_bit_name(bit_path)
        ver_name = args.version or inf_tag
        build_id = args.build_id if args.build_id is not None else "auto"
        desc = f"Custom bitstream ({bit_path.name})"
        reg_transport = "eth"
        for k, meta in versions.items():
            cand = (REPO_ROOT / meta.get("bitstream", "")).resolve()
            if cand == bit_path:
                if not args.version:
                    ver_name = k
                desc = meta.get("description", desc)
                reg_transport = meta.get("transport", reg_transport)
                break
        clock_mhz = args.clock_mhz if args.clock_mhz is not None else DEFAULT_PL_CLOCK_MHZ
        return {
            "version_name": ver_name,
            "description": desc,
            "bitstream": bit_path,
            "build_id": build_id,
            "clock_mhz": clock_mhz,
            "transport": reg_transport,
        }

    if args.latest:
        cands = discover_bitstreams()
        if not cands:
            raise FileNotFoundError("No .bit bitstream files discovered under bitstream/ or local_builds/.")
        bit_path = cands[0]
        inf_tag, _ = infer_meta_from_bit_name(bit_path)
        ver_name = args.version or inf_tag
        build_id = args.build_id if args.build_id is not None else "auto"
        clock_mhz = args.clock_mhz if args.clock_mhz is not None else DEFAULT_PL_CLOCK_MHZ
        return {
            "version_name": ver_name,
            "description": f"Latest auto-discovered signed-off bitstream ({bit_path.name})",
            "bitstream": bit_path,
            "build_id": build_id,
            "clock_mhz": clock_mhz,
            "transport": "eth",
        }

    if args.version:
        key = args.version
        meta = versions.get(key)
        if meta is None:
            norm = key.lower().replace("-", "").replace("_", "")
            for k, v in versions.items():
                if k.lower().replace("-", "").replace("_", "") == norm:
                    key = k
                    meta = v
                    break
        if meta is not None:
            bit_path = (REPO_ROOT / meta["bitstream"]).resolve()
            build_id = args.build_id if args.build_id is not None else meta.get("build_id", "auto")
            clock_mhz = args.clock_mhz if args.clock_mhz is not None else float(meta.get("clock_mhz", DEFAULT_PL_CLOCK_MHZ))
            return {
                "version_name": key,
                "description": meta.get("description", key),
                "bitstream": bit_path,
                "build_id": build_id,
                "clock_mhz": clock_mhz,
                "transport": meta.get("transport", "eth"),
            }
        norm = key.lower().replace("-", "")
        for p in discover_bitstreams():
            pnorm = p.name.lower().replace("-", "")
            if norm in pnorm or norm in p.parent.name.lower().replace("-", ""):
                build_id = args.build_id if args.build_id is not None else "auto"
                clock_mhz = args.clock_mhz if args.clock_mhz is not None else DEFAULT_PL_CLOCK_MHZ
                return {
                    "version_name": key,
                    "description": f"Auto-discovered circuit iteration ({p.name})",
                    "bitstream": p,
                    "build_id": build_id,
                    "clock_mhz": clock_mhz,
                    "transport": "eth",
                }
        raise ValueError(
            f"Circuit version '{args.version}' not found; register it in bitstream/circuit_versions.json or pass --bit <path>."
        )

    default_key = reg.get("default", "zcu102_300mhz") if args.best else "zcu102_300mhz"
    if default_key in versions:
        meta = versions[default_key]
        bit_path = (REPO_ROOT / meta["bitstream"]).resolve()
        build_id = args.build_id if args.build_id is not None else meta.get("build_id", "auto")
        clock_mhz = args.clock_mhz if args.clock_mhz is not None else float(meta.get("clock_mhz", DEFAULT_PL_CLOCK_MHZ))
        return {
            "version_name": default_key,
            "description": meta.get("description", default_key),
            "bitstream": bit_path,
            "build_id": build_id,
            "clock_mhz": clock_mhz,
            "transport": meta.get("transport", "eth"),
        }

    cands = discover_bitstreams()
    if not cands:
        raise FileNotFoundError("No bitstream available; pass --bit <path> explicitly.")
    bit_path = cands[0]
    inf_tag, _ = infer_meta_from_bit_name(bit_path)
    return {
        "version_name": inf_tag,
        "description": f"Auto-discovered bitstream ({bit_path.name})",
        "bitstream": bit_path,
        "build_id": args.build_id or "auto",
        "clock_mhz": args.clock_mhz or DEFAULT_PL_CLOCK_MHZ,
        "transport": "eth",
    }


def load_host_labels(path: Path) -> list[int]:
    if not path.is_file():
        return []
    labels: list[int] = []
    for tok in path.read_text(encoding="utf-8", errors="ignore").splitlines():
        t = tok.strip()
        if t.isdigit():
            labels.append(int(t))
    return labels


def verify_results_records(res_bytes: bytes, host_labels: list[int], expected_count: int) -> dict:
    rec_size = 12  # struct { uint32_t img_idx; uint32_t top1_index; int32_t top1_logit; }
    if len(res_bytes) != expected_count * rec_size:
        raise RuntimeError(
            f"Unexpected full50k_results.bin byte size: got {len(res_bytes)} B, expected {expected_count * rec_size} B"
        )
    hits = 0
    order_ok = True
    for i, (img_idx, top1_idx, _top1_logit) in enumerate(struct.iter_unpack("<IIi", res_bytes)):
        if img_idx != i:
            order_ok = False
        if i < len(host_labels) and top1_idx == host_labels[i]:
            hits += 1
    return {
        "records": expected_count,
        "index_sequence_exact": order_ok,
        "host_verified_hits": hits if len(host_labels) >= expected_count else None,
        "host_verified_top1_pct": round(hits * 100.0 / expected_count, 4)
        if len(host_labels) >= expected_count and expected_count > 0
        else None,
    }


def parse_steady_and_pl_power(v4_raw: bytes, pl_clock_hz: float) -> dict:
    """Parse steady_v4.bin for exact steady-state single-image cycles, FPS/GOPS, and PL7/VCCINT power & GOPS/W."""
    pl_rails = ["VCCINT", "VCCBRAM", "VCCAUX", "VCC1V2", "VADJ_FMC", "MGTAVCC", "MGTAVTT"]
    if RAIL_AUDIT_PATH.is_file():
        try:
            ra = json.loads(RAIL_AUDIT_PATH.read_text(encoding="utf-8"))
            pl_rails = [r["rail"] for r in ra.get("rails", []) if r.get("current_domain") == "PL"] or pl_rails
        except Exception:
            pass

    rounds_parsed: list[dict] = []
    protocol_status = "VALIDATED_V4_START_ANCHORED"

    try:
        sys.path.insert(0, str(V4_DIR))
        sys.path.insert(0, str(P4_DIR))
        import summarize_v4  # type: ignore

        v4_sum = summarize_v4.summarize(v4_raw)
        protocol_status = v4_sum.get("status", protocol_status)
        text = v4_raw.decode("ascii", errors="replace").rstrip("\0")
        cyc_by_r: dict[int, tuple[int, int]] = {}
        for m in re.finditer(r"^STEADY_SUMMARY\s+r=(\d+)\s+.*?cycles=(\d+)\s+intervals=(\d+)", text, flags=re.M):
            cyc_by_r[int(m.group(1))] = (int(m.group(2)), int(m.group(3)))

        for r in v4_sum["rounds"]:
            rno = int(r["round"])
            uw = r["rail_mean_uW"]
            if rno in cyc_by_r and cyc_by_r[rno][1] > 0:
                steady_cyc = cyc_by_r[rno][0] / float(cyc_by_r[rno][1])
                fps = pl_clock_hz / steady_cyc
            else:
                fps = float(r["steady_fps"]) * (pl_clock_hz / 300_000_000.0)
                steady_cyc = pl_clock_hz / fps
            gops = fps * DENSE_GOP_PER_IMG
            p_pl7 = sum(uw[k] for k in pl_rails) / 1e6
            p_vccint = uw["VCCINT"] / 1e6
            rounds_parsed.append({
                "round": rno,
                "steady_cycles_per_img": steady_cyc,
                "steady_fps": fps,
                "steady_gops": gops,
                "P_PL7_W": p_pl7,
                "GOPS_W_PL7": gops / p_pl7 if p_pl7 > 0 else 0.0,
                "mJ_img_PL7": 1000.0 * p_pl7 / fps if fps > 0 else 0.0,
                "P_VCCINT_W": p_vccint,
                "GOPS_W_VCCINT": gops / p_vccint if p_vccint > 0 else 0.0,
                "mJ_img_VCCINT": 1000.0 * p_vccint / fps if fps > 0 else 0.0,
                "pl_rails_W": {k: uw[k] / 1e6 for k in pl_rails},
            })
    except Exception as exc:
        protocol_status = f"DIRECT_PARSED ({exc})"
        text = v4_raw.decode("ascii", errors="replace").rstrip("\0")
        rails_by_r: dict[int, dict[str, int]] = {}
        for m in re.finditer(r"^SRAIL\s+r=(\d+)\s+i=\d+\s+name=(\S+)\s+domain=\S+\s+n=\d+\s+err=\d+\s+mean_uw=(\d+)", text, flags=re.M):
            rails_by_r.setdefault(int(m.group(1)), {})[m.group(2)] = int(m.group(3))
        for m in re.finditer(r"^STEADY_SUMMARY\s+r=(\d+)\s+accepted=(\d+).*?cycles=(\d+)\s+intervals=(\d+)", text, flags=re.M):
            rno = int(m.group(1))
            cycs = int(m.group(3))
            intv = int(m.group(4))
            uw = rails_by_r.get(rno, {})
            if intv <= 0 or not all(k in uw for k in pl_rails):
                continue
            steady_cyc = cycs / float(intv)
            fps = pl_clock_hz / steady_cyc
            gops = fps * DENSE_GOP_PER_IMG
            p_pl7 = sum(uw[k] for k in pl_rails) / 1e6
            p_vccint = uw["VCCINT"] / 1e6
            rounds_parsed.append({
                "round": rno,
                "steady_cycles_per_img": steady_cyc,
                "steady_fps": fps,
                "steady_gops": gops,
                "P_PL7_W": p_pl7,
                "GOPS_W_PL7": gops / p_pl7 if p_pl7 > 0 else 0.0,
                "mJ_img_PL7": 1000.0 * p_pl7 / fps if fps > 0 else 0.0,
                "P_VCCINT_W": p_vccint,
                "GOPS_W_VCCINT": gops / p_vccint if p_vccint > 0 else 0.0,
                "mJ_img_VCCINT": 1000.0 * p_vccint / fps if fps > 0 else 0.0,
                "pl_rails_W": {k: uw[k] / 1e6 for k in pl_rails},
            })

    if not rounds_parsed:
        raise RuntimeError("Failed to parse valid steady-state cycle and TI INA226 PL7 power records from steady_v4.bin.")

    n = len(rounds_parsed)

    def mean_sd(key: str) -> tuple[float, float | None]:
        vals = [x[key] for x in rounds_parsed]
        return statistics.mean(vals), (statistics.stdev(vals) if n > 1 else None)

    cyc_m, cyc_sd = mean_sd("steady_cycles_per_img")
    fps_m, fps_sd = mean_sd("steady_fps")
    gops_m, gops_sd = mean_sd("steady_gops")
    pl7_m, pl7_sd = mean_sd("P_PL7_W")
    eff_pl7_m, eff_pl7_sd = mean_sd("GOPS_W_PL7")
    mj_pl7_m, _ = mean_sd("mJ_img_PL7")
    vcc_m, vcc_sd = mean_sd("P_VCCINT_W")
    eff_vcc_m, eff_vcc_sd = mean_sd("GOPS_W_VCCINT")
    mj_vcc_m, _ = mean_sd("mJ_img_VCCINT")

    rail_means_w = {
        k: round(statistics.mean(r["pl_rails_W"][k] for r in rounds_parsed), 6)
        for k in pl_rails
    }

    return {
        "protocol_status": protocol_status,
        "measured_rounds": n,
        "pl7_rails": pl_rails,
        "steady_cycles_per_img_mean": cyc_m,
        "steady_cycles_per_img_std": cyc_sd,
        "steady_fps_mean": fps_m,
        "steady_fps_std": fps_sd,
        "steady_gops_mean": gops_m,
        "steady_gops_std": gops_sd,
        "P_PL7_W_mean": pl7_m,
        "P_PL7_W_std": pl7_sd,
        "GOPS_W_PL7_mean": eff_pl7_m,
        "GOPS_W_PL7_std": eff_pl7_sd,
        "mJ_per_img_PL7_mean": mj_pl7_m,
        "P_VCCINT_W_mean": vcc_m,
        "P_VCCINT_W_std": vcc_sd,
        "GOPS_W_VCCINT_mean": eff_vcc_m,
        "GOPS_W_VCCINT_std": eff_vcc_sd,
        "mJ_per_img_VCCINT_mean": mj_vcc_m,
        "pl7_rail_mean_W": rail_means_w,
        "rounds": rounds_parsed,
    }


def _ols_slope_and_t(xs: list[float], ys: list[float]) -> tuple[float | None, float | None]:
    """Return OLS linear slope (dy/dx) and two-sided Student t-statistic."""
    n = len(xs)
    if n < 3:
        return None, None
    mx = sum(xs) / n
    my = sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    if sxx <= 0.0:
        return 0.0, 0.0
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    slope = sxy / sxx
    intercept = my - slope * mx
    sse = sum((y - (intercept + slope * x)) ** 2 for x, y in zip(xs, ys))
    s2 = sse / (n - 2)
    se = math.sqrt(s2 / sxx) if s2 > 0.0 else 0.0
    t_stat = (slope / se) if se > 0.0 else 0.0
    return slope, t_stat


def summarize_sync_power(
    hdr,
    recs: list[dict],
    total_images: int,
    interior_fps: float,
    interior_gops: float,
    full_cont_fps: float,
    full_cont_gops: float,
) -> dict | None:
    """Compute exact full-dataset synchronous INA226 + SYSMON power & efficiency statistics."""
    if hdr is None or not recs:
        return None

    pl_rails = ["VCCINT", "VCCBRAM", "VCCAUX", "VCC1V2", "VADJ_FMC", "MGTAVCC", "MGTAVTT"]
    all_rail_names = [
        "VCCPSINTFP", "VCCPSINTLP", "VCCPSAUX", "VCCPSPLL", "MGTRAVCC",
        "MGTRAVTT", "VCCO_PSDDR_504", "VCCOPS", "VCCOPS3", "VCCPSDDRPLL",
        "VCCINT", "VCCBRAM", "VCCAUX", "VCC1V2", "VCC3V3",
        "VADJ_FMC", "MGTAVCC", "MGTAVTT",
    ]

    valid_all = [r for r in recs if r["pl_state"] == 2 and r["i2c_err_mask"] == 0]
    if not valid_all:
        return None

    # Strict interior filter: with INA226 0x4B27 (256x avg = 563.2 ms hardware window, worst-case
    # lookback <= 1,126.4 ms), require sweep_start_ms >= 1,500 ms after PL START and sweep commit
    # <= total_images - 16 so 100% of ADC conversions lie strictly inside full-load steady execution.
    if total_images >= 1500:
        interior = [
            r for r in valid_all
            if r["sweep_start_ms"] >= 1500 and r["popped_images"] <= (total_images - 16)
        ]
    else:
        interior = [r for r in valid_all if r["sweep_start_ms"] >= 50]
    if not interior:
        interior = valid_all

    n = len(interior)
    t_min = [((r["sweep_start_ms"] + r["elapsed_ms"]) * 0.5) / 60000.0 for r in interior]

    def stats_of(key: str, slope_scale: float = 1.0) -> dict:
        vals = [float(r[key]) for r in interior]
        m = statistics.mean(vals)
        sd = statistics.stdev(vals) if n > 1 else 0.0
        ci95 = (1.96 * sd / math.sqrt(n)) if n > 1 else 0.0
        sl, ts = _ols_slope_and_t(t_min, vals)
        return {
            "mean": m,
            "std": sd,
            "ci95": ci95,
            "min": min(vals),
            "max": max(vals),
            "first": vals[0],
            "last": vals[-1],
            "slope_per_min": (sl * slope_scale) if sl is not None else None,
            "slope_t_stat": ts,
        }

    st_pl7 = stats_of("pl7_w", slope_scale=1000.0)      # slope in mW/min
    st_vcc = stats_of("vccint_w", slope_scale=1000.0)   # slope in mW/min
    st_ps10 = stats_of("ps10_w", slope_scale=1000.0)    # slope in mW/min
    st_pspl = stats_of("pspl17_w", slope_scale=1000.0)  # slope in mW/min
    st_all18 = stats_of("all18_w", slope_scale=1000.0)  # slope in mW/min
    st_tpl = stats_of("pl_temp_c", slope_scale=1.0)     # slope in C/min
    st_tps = stats_of("ps_temp_c", slope_scale=1.0)     # slope in C/min

    pl7_m = st_pl7["mean"]
    vcc_m = st_vcc["mean"]
    pspl_m = st_pspl["mean"]

    pl7_rail_mean_w = {k: round(statistics.mean(r["rails_w"][k] for r in interior), 6) for k in pl_rails}
    all18_rail_mean_w = {k: round(statistics.mean(r["rails_w"][k] for r in interior), 6) for k in all_rail_names}
    all18_rail_mean_v = {k: round(statistics.mean(r["rails_v"][k] for r in interior), 6) for k in all_rail_names}
    all18_rail_mean_a = {k: round(statistics.mean(r["rails_a"][k] for r in interior), 6) for k in all_rail_names}

    # Efficiency standard deviation across samples (holding constant interior GOPS)
    eff_pl7_vals = [interior_gops / r["pl7_w"] for r in interior if r["pl7_w"] > 0.0]
    eff_pl7_sd = statistics.stdev(eff_pl7_vals) if len(eff_pl7_vals) > 1 else 0.0

    # Mark interior flags on records for CSV export
    interior_ids = {r["idx"] for r in interior}
    for r in recs:
        r["is_interior"] = 1 if r["idx"] in interior_ids else 0

    return {
        "protocol_status": "SYNCHRONOUS_1GBE_FULL_DATASET_INA226_SYSMON",
        "ina_cfg_reg": "0x4b27",
        "ina_cfg_ok_mask": f"0x{hdr.ina_cfg_ok_mask:05x}",
        "all_18_rails_configured": (hdr.ina_cfg_ok_mask == 0x3FFFF),
        "i2c_ok_reads": int(hdr.i2c_ok_reads),
        "i2c_err_reads": int(hdr.i2c_err_reads),
        "sample_period_ms": int(hdr.sample_period_ms),
        "total_records": len(recs),
        "valid_records": len(valid_all),
        "interior_samples": n,
        "interior_span_ms": [interior[0]["sweep_start_ms"], interior[-1]["elapsed_ms"]],
        "interior_popped_span": [interior[0]["popped_images"], interior[-1]["popped_images"]],
        "max_starve_cycles_in_samples": max(r["starve_cycles"] for r in interior),
        "max_result_bp_in_samples": max(r["result_bp_cycles"] for r in interior),
        "pl7_rails": pl_rails,
        "P_PL7_W_mean": pl7_m,
        "P_PL7_W_std": st_pl7["std"],
        "P_PL7_W_ci95": st_pl7["ci95"],
        "P_PL7_W_min": st_pl7["min"],
        "P_PL7_W_max": st_pl7["max"],
        "P_PL7_slope_mW_per_min": st_pl7["slope_per_min"],
        "P_PL7_slope_t_stat": st_pl7["slope_t_stat"],
        "GOPS_W_PL7_interior": (interior_gops / pl7_m) if pl7_m > 0 else 0.0,
        "GOPS_W_PL7_full_dataset": (full_cont_gops / pl7_m) if pl7_m > 0 else 0.0,
        "GOPS_W_PL7_std": eff_pl7_sd,
        "mJ_per_img_PL7_interior": (1000.0 * pl7_m / interior_fps) if interior_fps > 0 else 0.0,
        "mJ_per_img_PL7_full_dataset": (1000.0 * pl7_m / full_cont_fps) if full_cont_fps > 0 else 0.0,
        "P_VCCINT_W_mean": vcc_m,
        "P_VCCINT_W_std": st_vcc["std"],
        "P_VCCINT_W_ci95": st_vcc["ci95"],
        "GOPS_W_VCCINT": (interior_gops / vcc_m) if vcc_m > 0 else 0.0,
        "mJ_per_img_VCCINT": (1000.0 * vcc_m / interior_fps) if interior_fps > 0 else 0.0,
        "P_PS10_W_mean": st_ps10["mean"],
        "P_PS10_W_std": st_ps10["std"],
        "P_PSPL17_W_mean": pspl_m,
        "P_PSPL17_W_std": st_pspl["std"],
        "P_PSPL17_W_ci95": st_pspl["ci95"],
        "GOPS_W_PSPL17": (interior_gops / pspl_m) if pspl_m > 0 else 0.0,
        "mJ_per_img_PSPL17": (1000.0 * pspl_m / interior_fps) if interior_fps > 0 else 0.0,
        "P_ALL18_W_mean": st_all18["mean"],
        "P_ALL18_W_std": st_all18["std"],
        "T_PL_C_mean": st_tpl["mean"],
        "T_PL_C_std": st_tpl["std"],
        "T_PL_C_min": st_tpl["min"],
        "T_PL_C_max": st_tpl["max"],
        "T_PL_C_first": st_tpl["first"],
        "T_PL_C_last": st_tpl["last"],
        "T_PL_slope_C_per_min": st_tpl["slope_per_min"],
        "T_PL_slope_t_stat": st_tpl["slope_t_stat"],
        "T_PS_C_mean": st_tps["mean"],
        "T_PS_C_std": st_tps["std"],
        "T_PS_C_min": st_tps["min"],
        "T_PS_C_max": st_tps["max"],
        "pl7_rail_mean_W": pl7_rail_mean_w,
        "all18_rail_mean_W": all18_rail_mean_w,
        "all18_rail_mean_V": all18_rail_mean_v,
        "all18_rail_mean_A": all18_rail_mean_a,
    }


def write_sync_power_csv(path: Path, recs: list[dict], include_pass: bool = False) -> None:
    """Export 1 Hz INA226 + SYSMON records to a clean CSV for plotting & audit."""
    pl_rails = ["VCCINT", "VCCBRAM", "VCCAUX", "VCC1V2", "VADJ_FMC", "MGTAVCC", "MGTAVTT"]
    cols = []
    if include_pass:
        cols.extend(["pass_idx", "wall_elapsed_s"])
    cols.extend([
        "sample_idx", "is_interior", "sweep_start_ms", "elapsed_ms",
        "popped_images", "write_seq", "pl_state", "pl_cycles",
        "starve_cycles", "result_bp_cycles", "i2c_err_mask",
        "pl_temp_c", "ps_temp_c",
        "pl7_w", "vccint_w", "ps10_w", "pspl17_w", "board_3v3_w", "all18_w",
        *[f"rail_{r}_w" for r in pl_rails],
        "vccint_v", "vccint_a",
    ])
    with path.open("w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols)
        for r in recs:
            row = []
            if include_pass:
                row.extend([r.get("pass_idx", 0), f"{r.get('wall_elapsed_s', 0.0):.3f}"])
            row.extend([
                r["idx"], r.get("is_interior", 1), r["sweep_start_ms"], r["elapsed_ms"],
                r["popped_images"], r["write_seq"], r["pl_state"], r["pl_cycles"],
                r["starve_cycles"], r["result_bp_cycles"], f"0x{r['i2c_err_mask']:05x}",
                f"{r['pl_temp_c']:.4f}", f"{r['ps_temp_c']:.4f}",
                f"{r['pl7_w']:.6f}", f"{r['vccint_w']:.6f}", f"{r['ps10_w']:.6f}",
                f"{r['pspl17_w']:.6f}", f"{r['board_3v3_w']:.6f}", f"{r['all18_w']:.6f}",
                *[f"{r['rails_w'][rn]:.6f}" for rn in pl_rails],
                f"{r['rails_v']['VCCINT']:.6f}", f"{r['rails_a']['VCCINT']:.6f}",
            ])
            w.writerow(row)


def print_version_list() -> int:
    reg = load_version_registry()
    default_k = reg.get("default", "")
    versions = reg.get("versions", {})
    print("Registered Circuit Versions (bitstream/circuit_versions.json):")
    for k, m in versions.items():
        tag = " [DEFAULT]" if k == default_k else ""
        tr = m.get("transport", "eth" if "300mhz" in k.lower() else "sd").upper()
        bp = (REPO_ROOT / m.get("bitstream", "")).resolve()
        ok = "READY" if bp.is_file() else "MISSING"
        print(f"  - {k:<8}{tag:<10} | BUILD_ID={m.get('build_id', 'auto'):<10} | {tr:<3} | {ok:<7} | {m.get('description', '')}")
        print(f"                       Path: {bp}")
    print("\nAuto-Discovered Local Signed-Off Bitstreams (run via --bit <path> or --latest):")
    for p in discover_bitstreams()[:10]:
        mtime = datetime.fromtimestamp(p.stat().st_mtime).strftime("%Y-%m-%d %H:%M")
        print(f"  - [{mtime}] {p}")
    return 0


def _run_xsct_lines(cmd: list[str], env: dict[str, str], log_f, on_line) -> tuple[int, str | None, list[str]]:
    """Run an XSCT worker command while streaming events cleanly."""
    recent: list[str] = []
    spk_err: str | None = None
    proc = subprocess.Popen(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        env=env,
        text=True,
        bufsize=1,
        encoding="utf-8",
        errors="replace",
    )
    try:
        assert proc.stdout is not None
        for raw_line in iter(proc.stdout.readline, ""):
            log_f.write(raw_line)
            log_f.flush()
            line = raw_line.strip()
            if not line:
                continue
            recent.append(line)
            if len(recent) > 40:
                recent.pop(0)
            if line.startswith("SPK_ERROR "):
                spk_err = line[len("SPK_ERROR "):].strip()
            else:
                on_line(line)
        rc = proc.wait()
    except KeyboardInterrupt:
        print("\n[INTERRUPTED] Ctrl+C received; terminating XSCT JTAG session...", file=sys.stderr, flush=True)
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
        raise
    return rc, spk_err, recent


def _make_table_printer(total_images: int, pl_clock_mhz: float):
    throughput_hdr = f"PL Throughput ({pl_clock_mhz:g}MHz)"
    state = {"printed": False}

    def ensure_header(print_zero_row: bool) -> None:
        if not state["printed"]:
            print(SUBSEP)
            print(
                format_prog_row(
                    "Progress [Done / Total]",
                    "Cumulative Top-1 Acc",
                    throughput_hdr,
                    "Elapsed",
                )
            )
            print(SUBSEP, flush=True)
            state["printed"] = True
            if print_zero_row:
                zero_prog = f"{0.0:5.1f}% [{0:>5d} / {total_images:>5d}]"
                print(
                    format_prog_row(
                        zero_prog,
                        "    0/0     (   --  )",
                        "    -- FPS /     -- GOPS",
                        "00:00",
                    ),
                    flush=True,
                )

    return state, ensure_header


def run_ethernet_flow(
    args: argparse.Namespace,
    target_cfg: dict,
    xsct: str,
    total_images: int,
    bit_sha256: str,
    tcl_build_arg: str,
    disp_target_build: str,
    out_dir: Path,
) -> int:
    """Execute the Gigabit Ethernet RJ45 (GEM3) + 1024-slot DDR4 Ring-Buffer zero-bubble continuous flow."""
    from eth_stream_client import (
        CyclingDatasetView,
        EthernetCableDisconnectedError,
        SPK_IMGCYC64_DDR_ADDR,
        SPK_RESULTS_DDR_ADDR,
        SPK_SUMMARY_DDR_ADDR,
        SpikformerEthClient,
        detect_wired_nic_and_ips,
        locate_packed_dataset,
    )

    bitfile: Path = target_cfg["bitstream"]
    ver_name: str = target_cfg["version_name"]
    ver_desc: str = target_cfg["description"]
    pl_clock_mhz: float = float(target_cfg["clock_mhz"])
    pl_clock_hz: float = pl_clock_mhz * 1_000_000.0

    if not ETH_TCL_WORKER.is_file():
        print(f"[ERROR] Missing Ethernet JTAG worker script: {ETH_TCL_WORKER}", file=sys.stderr)
        return 1

    try:
        dataset = locate_packed_dataset(total_images, args.dataset_dir, REPO_ROOT)
    except Exception as exc:
        print(f"[ERROR] {exc}", file=sys.stderr)
        return 1

    try:
        link = detect_wired_nic_and_ips(
            explicit_pc_ip=args.pc_ip,
            explicit_board_ip=args.board_ip,
            udp_port=args.udp_port,
        )
    except EthernetCableDisconnectedError as exc:
        print(f"[ERROR] {exc}.", file=sys.stderr)
        return 1
    except Exception as exc:
        print(f"[ERROR] Gigabit Ethernet detection failed: {exc}", file=sys.stderr)
        return 1

    prefill_images = max(1, min(args.prefill, total_images, 992))
    temp_dir = out_dir / "temp"
    temp_dir.mkdir(parents=True, exist_ok=True)
    raw_log_path = out_dir / "full50k_eth_jtag_raw.log"

    exp_start_dt = datetime.now()
    t_launch = time.perf_counter()
    preheat_min = max(0.0, float(getattr(args, "preheat_min", 0.0) or 0.0))
    use_legacy_v4 = bool(getattr(args, "legacy_v4_power", False)) and not args.skip_power
    total_phases = 3 + (1 if preheat_min > 0.0 else 0) + (1 if use_legacy_v4 else 0)

    print(SEP)
    print(f"  E-SpikeFormer ZCU102 On-Board Deployment & Inference Runner [{ver_name} | 1GbE Stream]")
    print(SUBSEP)
    print(kv_line("Launch Time", exp_start_dt.strftime("%Y-%m-%d %H:%M:%S")))
    print(kv_line("Circuit Version", f"{ver_name} ({ver_desc})"))
    print(kv_line("Bitstream File", disp_rel_path(bitfile)))
    print(kv_line("Bitstream SHA-256", f"{bit_sha256[:16]}...{bit_sha256[-8:]}"))
    print(kv_line("Target BUILD_ID", f"{disp_target_build} | PL Clock: {pl_clock_mhz:.3f} MHz"))
    print(
        kv_line(
            "Ethernet Link",
            f"{link.nic_name} ({link.pc_ip} -> {link.board_ip}:{link.udp_port}, {link.link_speed})",
        )
    )
    preheat_note = f", preheat={preheat_min:g} min" if preheat_min > 0.0 else ""
    print(
        kv_line(
            "Campaign Config",
            f"{total_images:,} images (1GbE ring, prefill={prefill_images}, step={args.every:,}{preheat_note})",
        )
    )
    print(kv_line("Dataset Source", dataset.root_desc))
    print(kv_line("Output Directory", disp_rel_path(out_dir)))
    print(SEP, flush=True)

    env = os.environ.copy()
    env["TEMP"] = str(temp_dir)
    env["TMP"] = str(temp_dir)

    live_build_hex = tcl_build_arg
    live_ver_hex = "0x56355032"
    live_pl0_hex = "0x01010f00"
    live_stream_magic = "0x00000000"
    eth_hw_ring = 1
    eth_speed_mbps = 1000

    boot_cmd = [
        xsct,
        str(ETH_TCL_WORKER),
        "boot_eth",
        str(bitfile),
        tcl_build_arg,
        str(total_images),
        str(prefill_images),
        f"0x{link.board_ip_u32:08x}",
        str(link.udp_port),
    ]

    print(f"[Stage 1/{total_phases}] Connecting to ZCU102 JTAG and initializing PS DDR4, PL & GEM3 1GbE...", flush=True)

    def on_boot_line(line: str) -> None:
        nonlocal live_build_hex, live_ver_hex, live_pl0_hex, live_stream_magic, eth_hw_ring, eth_speed_mbps
        if line.startswith("SPK_EVENT "):
            kv = parse_kv(line)
            phase = kv.get("phase", "")
            if phase == "CONNECT_OK":
                print(f"[Stage 1/{total_phases}] JTAG handshake OK; preparing 64-bit DDR4 and PL bitstream...", flush=True)
            elif phase == "PROGRAMMING_PL":
                print(f"[Stage 1/{total_phases}] Programming PL bitstream ({bitfile.name})...", flush=True)
            elif phase == "DDR_READY":
                ddr_mode = kv.get("mode", "")
                mstr_hex = kv.get("mstr", "")
                pg_hex = kv.get("pgsr0", "")
                if ddr_mode == "warm_reuse":
                    extra = f" (MSTR={mstr_hex}, PGSR0={pg_hex})" if mstr_hex else ""
                    print(f"[Stage 1/{total_phases}] On-board 64-bit 4GB DDR4 ready [warm calibration reused]{extra}", flush=True)
                else:
                    extra = f" (MSTR={mstr_hex}, PGSR0={pg_hex}, 0 errors)" if mstr_hex else ""
                    print(f"[Stage 1/{total_phases}] On-board 64-bit 4GB DDR4 SPD calibration & memory test PASS{extra}", flush=True)
            elif phase == "PL_VERIFIED":
                live_build_hex = kv.get("build", live_build_hex)
                live_ver_hex = kv.get("version", live_ver_hex)
                live_pl0_hex = kv.get("pl0", live_pl0_hex)
                live_stream_magic = kv.get("stream_magic", live_stream_magic)
                ring_tag = "RING=STRM" if live_stream_magic.lower() == "0x5354524d" else "RING=LEGACY16"
                print(
                    f"[Stage 1/{total_phases}] PL verified: BUILD={live_build_hex} | VER={live_ver_hex} | "
                    f"CLK={pl_clock_mhz:.3f} MHz | {ring_tag}",
                    flush=True,
                )
            elif phase == "ETH_FW_BOOTING":
                print(
                    f"[Stage 1/{total_phases}] A53 Ethernet firmware booted; negotiating RJ45 J73 1000BASE-T...",
                    flush=True,
                )
        elif line.startswith("SPK_ETH_READY "):
            kv = parse_kv(line)
            eth_speed_mbps = int(kv.get("speed_mbps", "1000"))
            eth_hw_ring = int(kv.get("hw_ring", "1"))
            phy_addr = kv.get("phy_addr", "12")
            print(
                f"[Stage 1/{total_phases}] ZCU102 1GbE ready: {eth_speed_mbps} Mbps full-duplex "
                f"(PHY={phy_addr}, IP={link.board_ip}:{link.udp_port})",
                flush=True,
            )

    try:
        with raw_log_path.open("w", encoding="utf-8") as log_f:
            rc, spk_err, recent = _run_xsct_lines(boot_cmd, env, log_f, on_boot_line)
    except KeyboardInterrupt:
        return 130

    if rc != 0 or spk_err:
        err_title = translate_spk_error(spk_err) if spk_err else f"XSCT JTAG Ethernet bring-up failed (rc={rc})"
        print(f"\n[FAILED] {err_title}.", file=sys.stderr)
        if spk_err != "DAP_NOT_READY_NEEDS_POR":
            for l in recent[-20:]:
                print(f"  {l}", file=sys.stderr)
        print(f"Raw JTAG log saved to: {raw_log_path}", file=sys.stderr)
        return rc if rc != 0 else 1

    host_labels = load_host_labels(LABELS_TXT)
    tbl_state, ensure_table_header = _make_table_printer(total_images, pl_clock_mhz)

    preheat_recs: list[dict] = []
    preheat_wall_s = 0.0
    preheat_passes = 0
    preheat_total_images = 0
    sync_hdr = None
    sync_raw_blob = b""
    sync_recs: list[dict] = []
    initial_pwr_hdr = None

    client = SpikformerEthClient(link)
    try:
        print(
            f"[Stage 2/{total_phases}] Verifying/staging 8 model payloads and {len(host_labels):,} ground-truth labels over 1GbE...",
            flush=True,
        )
        staged_cnt, stage_s = client.ensure_payloads_and_labels(PAYLOADS_DIR, host_labels, total_images)
        stage_note = "reused all 8 warm DDR payloads" if staged_cnt == 0 else f"loaded {staged_cnt}/8 payloads"

        initial_pwr_hdr = client.read_pwr_header()
        if initial_pwr_hdr is not None:
            idle_detail = (
                f"idle PL7={initial_pwr_hdr.latest_pl7_mw / 1000.0:.3f} W, "
                f"T_PL={initial_pwr_hdr.latest_pl_temp_mc / 1000.0:.2f} C, "
                f"T_PS={initial_pwr_hdr.latest_ps_temp_mc / 1000.0:.2f} C"
                if initial_pwr_hdr.total_sweeps > 0
                else "0x4B27 (256x avg, 563.2 ms hw window), 1 Hz sampling armed"
            )
            print(
                f"[Stage 2/{total_phases}] Sync INA226+SYSMON telemetry ready: cfg_mask=0x{initial_pwr_hdr.ina_cfg_ok_mask:05x} "
                f"({'18/18 OK' if initial_pwr_hdr.ina_cfg_ok_mask == 0x3FFFF else 'PARTIAL'}), {idle_detail}",
                flush=True,
            )

        if preheat_min > 0.0:
            preheat_stage_idx = 3
            preheat_target_s = preheat_min * 60.0
            est_fps = pl_clock_hz / 1_131_500.0
            cyc_dataset = CyclingDatasetView(dataset)
            print(
                f"[Stage {preheat_stage_idx}/{total_phases}] Running continuous {preheat_min:g}-min 1GbE full-load thermal preheat "
                f"(target {fmt_mmss(preheat_target_s)}, zero JTAG pause before measured run)...",
                flush=True,
            )
            t_pre0 = time.perf_counter()
            while True:
                el_pre = time.perf_counter() - t_pre0
                rem_s = preheat_target_s - el_pre
                if rem_s <= 3.0 and preheat_passes > 0:
                    break
                pass_imgs = min(50000, max(512, int(round(max(rem_s, 5.0) * est_fps))))
                pass_prefill = min(256, pass_imgs)
                preheat_passes += 1
                pass_t0 = time.perf_counter()

                def _noop_start(_a) -> None:
                    pass

                def _noop_ms(_n, _h, _c, _a) -> None:
                    pass

                p_ack = client.stream_dataset_continuous(
                    dataset=cyc_dataset,
                    total_images=pass_imgs,
                    prefill_images=pass_prefill,
                    step_images=pass_imgs + 1,
                    on_sweep_started=_noop_start,
                    on_milestone=_noop_ms,
                )
                pass_wall_base = pass_t0 - t_pre0
                preheat_total_images += pass_imgs
                p_hdr, _p_blob, p_recs = client.read_pwr_telemetry_blob()
                for r in p_recs:
                    r["pass_idx"] = preheat_passes
                    r["wall_elapsed_s"] = pass_wall_base + (r["elapsed_ms"] / 1000.0)
                    r["is_interior"] = 1 if (r["pl_state"] == 2 and r["i2c_err_mask"] == 0 and r["sweep_start_ms"] >= 1500) else 0
                    preheat_recs.append(r)

                el_now = time.perf_counter() - t_pre0
                if p_recs:
                    valid_p = [r for r in p_recs if r["i2c_err_mask"] == 0] or p_recs
                    tail_p = valid_p[-min(20, len(valid_p)) :]
                    pl7_tail = statistics.mean(r["pl7_w"] for r in tail_p)
                    tpl_tail = statistics.mean(r["pl_temp_c"] for r in tail_p)
                    tps_tail = statistics.mean(r["ps_temp_c"] for r in tail_p)
                    print(
                        f"  -> Preheat pass {preheat_passes}: {fmt_mmss(el_now)} / {fmt_mmss(preheat_target_s)} | "
                        f"imgs={pass_imgs:,} (cum {preheat_total_images:,}) | "
                        f"tail PL7={pl7_tail:.3f} W | T_PL={tpl_tail:.2f} C | T_PS={tps_tail:.2f} C | "
                        f"starve={p_ack.starve_cycles} | i2c_err={p_hdr.i2c_err_reads if p_hdr else -1}",
                        flush=True,
                    )
                else:
                    print(
                        f"  -> Preheat pass {preheat_passes}: {fmt_mmss(el_now)} / {fmt_mmss(preheat_target_s)} | "
                        f"imgs={pass_imgs:,} | starve={p_ack.starve_cycles}",
                        flush=True,
                    )
                if el_now >= preheat_target_s - 3.0:
                    break
            preheat_wall_s = time.perf_counter() - t_pre0
            print(
                f"[Stage {preheat_stage_idx}/{total_phases}] Continuous thermal preheat complete "
                f"({fmt_mmss(preheat_wall_s)}, {preheat_total_images:,} imgs, {len(preheat_recs)} 1Hz samples); "
                f"launching measured {total_images:,}-image run immediately:",
                flush=True,
            )
        else:
            print(
                f"[Stage 2/{total_phases}] DDR4 model payloads ready ({stage_note} in {stage_s:.2f}s); "
                f"prefilling {prefill_images} ring slots and starting continuous inference:",
                flush=True,
            )

        def on_sweep_started(_ack) -> None:
            ensure_table_header(print_zero_row=True)

        def on_milestone(rep_n: int, m_hits: int, m_cyc64: int, cur_ack) -> None:
            ensure_table_header(print_zero_row=True)
            pct = (rep_n * 100.0 / float(total_images)) if total_images > 0 else 0.0
            if len(host_labels) >= rep_n and rep_n > 0:
                cum_acc_str = f"{m_hits:>5d}/{rep_n:<5d} ({m_hits * 100.0 / rep_n:6.2f}%)"
            else:
                cum_acc_str = "pending host verify"

            if m_cyc64 > 0 and rep_n > 0:
                avg_cyc = m_cyc64 / float(rep_n)
                pl_fps = pl_clock_hz / avg_cyc
                pl_gops = pl_fps * DENSE_GOP_PER_IMG
                perf_str = f"{pl_fps:6.2f} FPS / {pl_gops:6.2f} GOPS"
                el_s = m_cyc64 / pl_clock_hz
            else:
                perf_str = "    -- FPS /     -- GOPS"
                el_s = cur_ack.fw_elapsed_ms / 1000.0

            prog_col = f"{pct:5.1f}% [{rep_n:>5d} / {total_images:>5d}]"
            row_txt = format_prog_row(
                prog_col,
                cum_acc_str,
                perf_str,
                fmt_mmss(el_s),
            )
            live_hdr = client.read_pwr_header() if initial_pwr_hdr is not None else None
            if live_hdr is not None and live_hdr.total_sweeps > 0:
                row_txt += (
                    f"  | PL7={live_hdr.latest_pl7_mw / 1000.0:5.3f}W "
                    f"T_PL={live_hdr.latest_pl_temp_mc / 1000.0:5.2f}C (n={live_hdr.count})"
                )
            print(row_txt, flush=True)

        t_stream0 = time.perf_counter()
        final_ack = client.stream_dataset_continuous(
            dataset=dataset,
            total_images=total_images,
            prefill_images=prefill_images,
            step_images=args.every,
            on_sweep_started=on_sweep_started,
            on_milestone=on_milestone,
        )
        stream_wall_s = time.perf_counter() - t_stream0

        if tbl_state["printed"]:
            print(SUBSEP, flush=True)

        res_bytes = client.read_ddr_bytes(SPK_RESULTS_DDR_ADDR, total_images * 12)
        cyc64_bytes = client.read_ddr_bytes(SPK_IMGCYC64_DDR_ADDR, total_images * 8)
        sum_bytes = client.read_ddr_bytes(SPK_SUMMARY_DDR_ADDR, 240)
        sync_hdr, sync_raw_blob, sync_recs = client.read_pwr_telemetry_blob()
    except KeyboardInterrupt:
        print("\n[INTERRUPTED] Ctrl+C received; Gigabit Ethernet streaming stopped.", file=sys.stderr, flush=True)
        return 130
    except Exception as exc:
        print(f"\n[FAILED] Gigabit Ethernet continuous inference error: {exc}", file=sys.stderr)
        return 1
    finally:
        client.close()

    res_bin = out_dir / "full50k_results.bin"
    cyc64_bin = out_dir / "full50k_img_cycles64.bin"
    res_bin.write_bytes(res_bytes)
    cyc64_bin.write_bytes(cyc64_bytes)

    preheat_csv_path = out_dir / "preheat_power_trace.csv"
    if preheat_recs:
        write_sync_power_csv(preheat_csv_path, preheat_recs, include_pass=True)

    sync_raw_bin = out_dir / "full50k_sync_power_raw.bin"
    sync_csv_path = out_dir / "full50k_sync_power_trace.csv"
    if sync_raw_blob:
        sync_raw_bin.write_bytes(sync_raw_blob)

    (f23_mask_u32,) = struct.unpack_from("<I", sum_bytes, 0xAC)

    # Only run legacy JTAG 3-round steady_diag_v4 if explicitly requested OR if sync telemetry was unavailable
    need_legacy_v4 = (not args.skip_power) and (use_legacy_v4 or (sync_hdr is None or len(sync_recs) == 0))
    power_done_meta: dict[str, str] = {}
    if need_legacy_v4:
        pwr_cmd = [xsct, str(ETH_TCL_WORKER), "measure_power", str(out_dir)]

        def on_pwr_line(line: str) -> None:
            nonlocal power_done_meta
            if line.startswith("SPK_EVENT "):
                kv = parse_kv(line)
                ph = kv.get("phase", "")
                if ph == "POWER_PREP":
                    print(
                        f"[Stage {total_phases - 1}/{total_phases}] Predictions read back over 1GbE; preparing legacy TI INA226 7-rail PL steady-state power test...",
                        flush=True,
                    )
                elif ph == "POWER_RUNNING":
                    print(
                        f"[Stage {total_phases - 1}/{total_phases}] Running 3-round steady-state workload (576 windows) & TI INA226 PMBus PL7 sampling...",
                        flush=True,
                    )
            elif line.startswith("SPK_POWER_STAGE "):
                kv = parse_kv(line)
                pst = int(kv.get("stage", "0"))
                if pst in (21, 22, 23):
                    r_idx = pst - 20
                    el_s = int(kv.get("elapsed_ms", "0")) / 1000.0
                    print(f"  -> Steady-state & PL7 power round {r_idx}/3 in progress (elapsed {fmt_mmss(el_s)})...", flush=True)
            elif line.startswith("SPK_POWER_DONE "):
                power_done_meta = parse_kv(line)

        try:
            with raw_log_path.open("a", encoding="utf-8") as log_f:
                prc, p_err, p_recent = _run_xsct_lines(pwr_cmd, env, log_f, on_pwr_line)
        except KeyboardInterrupt:
            return 130

        if prc != 0 or p_err or not power_done_meta:
            err_title = translate_spk_error(p_err) if p_err else f"TI INA226 steady-state power session failed (rc={prc})"
            print(f"\n[FAILED] {err_title}.", file=sys.stderr)
            for l in p_recent[-20:]:
                print(f"  {l}", file=sys.stderr)
            return prc if prc != 0 else 1

    exp_end_dt = datetime.now()
    total_wall_s = time.perf_counter() - t_launch

    res_sha256 = hashlib.sha256(res_bytes).hexdigest()
    img_cyc64 = list(struct.unpack(f"<{total_images}Q", cyc64_bytes))
    total_pl_cycles = int(final_ack.latest_pl_cycles) if final_ack.latest_pl_cycles > 0 else int(img_cyc64[-1])
    full_cont_mean_cyc = total_pl_cycles / float(total_images)
    full_cont_fps = pl_clock_hz / full_cont_mean_cyc
    full_cont_gops = full_cont_fps * DENSE_GOP_PER_IMG

    if total_images >= 4:
        interior_intervals = total_images - 3
        interior_steady_cyc = (img_cyc64[-2] - img_cyc64[1]) / float(interior_intervals)
    elif total_images >= 2:
        interior_intervals = total_images - 1
        interior_steady_cyc = (img_cyc64[-1] - img_cyc64[0]) / float(interior_intervals)
    else:
        interior_steady_cyc = full_cont_mean_cyc

    interior_fps = pl_clock_hz / interior_steady_cyc
    interior_gops = interior_fps * DENSE_GOP_PER_IMG

    rec_check = verify_results_records(res_bytes, host_labels, total_images)
    final_hits = rec_check["host_verified_hits"] if rec_check["host_verified_hits"] is not None else int(final_ack.top1_hits)
    final_acc_pct = final_hits * 100.0 / float(total_images)

    is_full_50k = (total_images == 50000)
    golden_match = (res_sha256 == GOLDEN_RESULTS_SHA256) if is_full_50k else None

    sync_power = (
        summarize_sync_power(
            hdr=sync_hdr,
            recs=sync_recs,
            total_images=total_images,
            interior_fps=interior_fps,
            interior_gops=interior_gops,
            full_cont_fps=full_cont_fps,
            full_cont_gops=full_cont_gops,
        )
        if not args.skip_power
        else None
    )
    if sync_recs:
        write_sync_power_csv(sync_csv_path, sync_recs, include_pass=False)

    steady_power: dict | None = None
    v4_bin = out_dir / "steady_v4.bin"
    if need_legacy_v4 and v4_bin.is_file():
        steady_power = parse_steady_and_pl_power(v4_bin.read_bytes(), pl_clock_hz)

    actual_build = f"0x{final_ack.pl_build_id:08x}"
    ver_ascii = decode_ascii_u32(live_ver_hex)
    ver_reg_disp = f'{live_ver_hex} ("{ver_ascii}")' if ver_ascii else live_ver_hex
    actual_fault = f"0x{final_ack.pl_fault:08x}"
    sweep_s = final_ack.fw_elapsed_ms / 1000.0 if final_ack.fw_elapsed_ms > 0 else stream_wall_s
    power_s = int(power_done_meta.get("wall_ms", "0")) / 1000.0 if power_done_meta else 0.0
    mode_label = (
        f"1024-Slot DDR4 Ring (1 x {total_images:,} stream)"
        if final_ack.mode == 1
        else "16-Image Sliding Window Fallback"
    )

    print(f"[Stage {total_phases}/{total_phases}] Evaluation complete; generating circuit performance report:", flush=True)

    exp_span = fmt_exp_span(
        exp_start_dt,
        exp_end_dt,
        total_wall_s,
        "run",
        sweep_s,
        power_s if need_legacy_v4 else (preheat_wall_s if preheat_min > 0.0 else None),
        extra_label="pwr" if need_legacy_v4 else "preheat",
    )
    report_lines: list[str] = [
        SEP,
        "  E-SpikeFormer ZCU102 On-Board Inference & Circuit Performance Report [1GbE Stream]",
        SUBSEP,
        kv_line("Experiment Time", exp_span),
        kv_line("Circuit Version", f"{ver_name} ({ver_desc})"),
        kv_line(
            "Hardware Registers",
            f"BUILD_ID={actual_build} | VER={ver_reg_disp} | CLK={pl_clock_mhz:.3f} MHz",
        ),
        kv_line("Bitstream File", f"{bitfile.name} (SHA256: {bit_sha256[:8]}..{bit_sha256[-8:]})"),
        kv_line("Transport Mode", f"{eth_speed_mbps} Mbps RJ45 (GEM3) | {mode_label}"),
        kv_line(
            "Stream Diagnostics",
            f"STARVE_CYCLES = {final_ack.starve_cycles} | RESULT_BP = {final_ack.result_bp_cycles} | FAULT = {actual_fault}",
        ),
    ]
    if preheat_min > 0.0:
        report_lines.append(
            kv_line(
                "Thermal Preheat",
                f"{preheat_wall_s / 60.0:.2f} min continuous ({preheat_passes} passes, {preheat_total_images:,} imgs, 0 JTAG gap)",
            )
        )
    report_lines.extend([
        SUBSEP,
        kv_line(
            "Top-1 Accuracy",
            f"{final_hits:,} / {total_images:,} ({final_acc_pct:.2f}%) | Index Sequence Exact = {rec_check['index_sequence_exact']}",
        ),
    ])

    if is_full_50k:
        sha_verdict = (
            f"PASS (100% byte-exact match: {GOLDEN_RESULTS_SHA256[:16]}...{GOLDEN_RESULTS_SHA256[-8:]})"
            if golden_match
            else f"DIFF (got {res_sha256[:16]}...; expected for Pillow-packed inputs, MATLAB gives exact match)"
        )
        report_lines.append(kv_line("Golden SHA-256", sha_verdict))
    else:
        report_lines.append(kv_line("Subset SHA-256", f"{res_sha256} ({total_images:,} images)"))

    report_lines.extend([
        SUBSEP,
        kv_line(
            "End-to-End Cycles",
            f"{full_cont_mean_cyc:,.1f} cycles/img ({full_cont_fps:.3f} FPS / {full_cont_gops:.2f} GOPS, {total_images:,} imgs)",
        ),
        kv_line(
            "Steady-State Cycles",
            f"{interior_steady_cyc:,.1f} cycles/img ({interior_fps:.3f} FPS / {interior_gops:.2f} GOPS, interior)",
        ),
    ])

    if sync_power is not None:
        sl_p = sync_power["P_PL7_slope_mW_per_min"]
        sl_t = sync_power["T_PL_slope_C_per_min"]
        sl_p_str = f"{sl_p:+.1f} mW/min (t={sync_power['P_PL7_slope_t_stat']:.2f})" if sl_p is not None else "n/a"
        sl_t_str = f"{sl_t:+.3f} C/min (t={sync_power['T_PL_slope_t_stat']:.2f})" if sl_t is not None else "n/a"
        report_lines.extend([
            SUBSEP,
            kv_line(
                "Sync Power Samples",
                f"n={sync_power['interior_samples']} interior ({sync_power['total_records']} total @ 1 Hz) | "
                f"INA226 cfg={sync_power['ina_cfg_ok_mask']} | i2c_err={sync_power['i2c_err_reads']}",
            ),
            kv_line(
                "Measured PL7 Power",
                f"{sync_power['P_PL7_W_mean']:.3f} +/- {sync_power['P_PL7_W_std']:.3f} W "
                f"(95% CI +/- {sync_power['P_PL7_W_ci95']:.3f} W) | {sync_power['mJ_per_img_PL7_interior']:.2f} mJ/img",
            ),
            kv_line(
                "Measured PL7 Eff.",
                f"{sync_power['GOPS_W_PL7_interior']:.2f} GOPS/W (interior) | "
                f"{sync_power['GOPS_W_PL7_full_dataset']:.2f} GOPS/W (full {total_images:,}-img mean)",
            ),
            kv_line(
                "Core VCCINT Power",
                f"{sync_power['P_VCCINT_W_mean']:.3f} +/- {sync_power['P_VCCINT_W_std']:.3f} W | "
                f"{sync_power['GOPS_W_VCCINT']:.2f} GOPS/W | {sync_power['mJ_per_img_VCCINT']:.2f} mJ/img",
            ),
            kv_line(
                "PS+PL 17-Rail Power",
                f"{sync_power['P_PSPL17_W_mean']:.3f} W (PS10={sync_power['P_PS10_W_mean']:.3f}W + PL7={sync_power['P_PL7_W_mean']:.3f}W) | "
                f"{sync_power['GOPS_W_PSPL17']:.2f} GOPS/W",
            ),
            kv_line(
                "SYSMON Die Temp",
                f"T_PL={sync_power['T_PL_C_mean']:.2f} +/- {sync_power['T_PL_C_std']:.2f} C "
                f"({sync_power['T_PL_C_first']:.2f}->{sync_power['T_PL_C_last']:.2f} C) | T_PS={sync_power['T_PS_C_mean']:.2f} C",
            ),
            kv_line("Thermal Drift", f"PL7: {sl_p_str} | T_PL: {sl_t_str}"),
            *format_rail_lines(sync_power["pl7_rail_mean_W"]),
        ])
    elif steady_power is not None:
        pl7_m = steady_power["P_PL7_W_mean"]
        pl7_sd = steady_power["P_PL7_W_std"]
        live_eff_pl7 = interior_gops / pl7_m if pl7_m > 0 else 0.0
        live_mj_pl7 = 1000.0 * pl7_m / interior_fps if interior_fps > 0 else 0.0
        eff_pl7_sd = steady_power["GOPS_W_PL7_std"]

        pl7_sd_str = f" +/- {pl7_sd:.3f}" if pl7_sd is not None else ""
        eff_sd_str = f" +/- {eff_pl7_sd:.2f}" if eff_pl7_sd is not None else ""

        report_lines.extend([
            kv_line("Measured PL7 Power", f"{pl7_m:.3f}{pl7_sd_str} W (TI INA226 7-rail PL) | {live_mj_pl7:.2f} mJ/img"),
            kv_line("Measured PL7 Eff.", f"{live_eff_pl7:.2f}{eff_sd_str} GOPS/W (all 7 PL rails)"),
        ])

    report_json_path = out_dir / "circuit_performance_report.json"
    report_txt_path = out_dir / "circuit_performance_report.txt"

    report_lines.extend([
        SUBSEP,
        kv_line("Report JSON", disp_rel_path(report_json_path)),
        kv_line("Report Text", disp_rel_path(report_txt_path)),
    ])
    if sync_csv_path.is_file():
        report_lines.append(kv_line("Sync Power CSV", disp_rel_path(sync_csv_path)))
    if preheat_csv_path.is_file():
        report_lines.append(kv_line("Preheat Power CSV", disp_rel_path(preheat_csv_path)))
    report_lines.append(SEP)

    report_block = "\n".join(report_lines)
    print(report_block, flush=True)
    report_txt_path.write_text(report_block + "\n", encoding="utf-8")

    summary_payload = {
        "experiment_start_time": exp_start_dt.strftime("%Y-%m-%d %H:%M:%S"),
        "experiment_end_time": exp_end_dt.strftime("%Y-%m-%d %H:%M:%S"),
        "total_wall_seconds": round(total_wall_s, 2),
        "preheat": {
            "target_minutes": preheat_min,
            "actual_seconds": round(preheat_wall_s, 2),
            "passes": preheat_passes,
            "total_images": preheat_total_images,
            "samples": len(preheat_recs),
        }
        if preheat_min > 0.0
        else None,
        "transport": {
            "mode": "gigabit_ethernet_ring_stream" if final_ack.mode == 1 else "gigabit_ethernet_16img_fallback",
            "nic_name": link.nic_name,
            "pc_ip": link.pc_ip,
            "board_ip": link.board_ip,
            "udp_port": link.udp_port,
            "link_speed_mbps": eth_speed_mbps,
            "ring_slots": 1024,
            "prefill_images": prefill_images,
            "starve_cycles": int(final_ack.starve_cycles),
            "result_bp_cycles": int(final_ack.result_bp_cycles),
        },
        "circuit_version": {
            "version_name": ver_name,
            "description": ver_desc,
            "build_id": actual_build,
            "reg_version": live_ver_hex,
            "reg_version_ascii": ver_ascii,
            "pl_clock_mhz": pl_clock_mhz,
            "pl0_ref_ctrl": live_pl0_hex,
            "stream_magic": live_stream_magic,
            "f23_active_mask": f"0x{f23_mask_u32:08x}",
            "bitstream": str(bitfile),
            "bitstream_sha256": bit_sha256,
        },
        "dataset_accuracy": {
            "images": total_images,
            "continuous_campaigns": 1 if final_ack.mode == 1 else (total_images + 15) // 16,
            "top1_hits": final_hits,
            "top1_accuracy_pct": round(final_acc_pct, 4),
            "index_sequence_exact": rec_check["index_sequence_exact"],
            "fault_code": actual_fault,
            "results_bin_sha256": res_sha256,
            "golden_results_sha256": GOLDEN_RESULTS_SHA256 if is_full_50k else None,
            "golden_sha256_exact_match": golden_match,
            "sweep_wall_seconds": round(sweep_s, 3),
            "total_pl_cycles": total_pl_cycles,
            "full_continuous_mean_cycles_per_img": round(full_cont_mean_cyc, 2),
            "full_continuous_fps": round(full_cont_fps, 4),
            "full_continuous_gops": round(full_cont_gops, 4),
            "interior_steady_cycles_per_img": round(interior_steady_cyc, 2),
            "interior_steady_fps": round(interior_fps, 4),
            "interior_steady_gops": round(interior_gops, 4),
        },
        "synchronous_full_dataset_power": sync_power,
        "steady_state_performance_and_pl_power": (
            {
                "steady_cycles_per_img": round(interior_steady_cyc, 2),
                "steady_fps": round(interior_fps, 4),
                "steady_gops": round(interior_gops, 4),
                "pl_power_PL7_W": round(sync_power["P_PL7_W_mean"], 4),
                "pl_power_PL7_W_std": round(sync_power["P_PL7_W_std"], 4),
                "pl_power_PL7_W_ci95": round(sync_power["P_PL7_W_ci95"], 4),
                "GOPS_per_W_PL7": round(sync_power["GOPS_W_PL7_interior"], 4),
                "GOPS_per_W_PL7_full_dataset": round(sync_power["GOPS_W_PL7_full_dataset"], 4),
                "GOPS_per_W_PL7_std": round(sync_power["GOPS_W_PL7_std"], 4),
                "mJ_per_image_PL7": round(sync_power["mJ_per_img_PL7_interior"], 4),
                "pl_core_power_VCCINT_W": round(sync_power["P_VCCINT_W_mean"], 4),
                "GOPS_per_W_VCCINT": round(sync_power["GOPS_W_VCCINT"], 4),
                "mJ_per_image_VCCINT": round(sync_power["mJ_per_img_VCCINT"], 4),
                "ps_power_PS10_W": round(sync_power["P_PS10_W_mean"], 4),
                "ps_pl_power_17rail_W": round(sync_power["P_PSPL17_W_mean"], 4),
                "GOPS_per_W_PSPL17": round(sync_power["GOPS_W_PSPL17"], 4),
                "T_PL_C_mean": round(sync_power["T_PL_C_mean"], 3),
                "T_PS_C_mean": round(sync_power["T_PS_C_mean"], 3),
                "pl7_rail_mean_W": sync_power["pl7_rail_mean_W"],
                "interior_samples": sync_power["interior_samples"],
                "protocol_status": sync_power["protocol_status"],
            }
            if sync_power is not None
            else (
                {
                    "steady_cycles_per_img": round(interior_steady_cyc, 2),
                    "ina226_window_steady_cycles_per_img": round(steady_power["steady_cycles_per_img_mean"], 2),
                    "steady_fps": round(interior_fps, 4),
                    "steady_gops": round(interior_gops, 4),
                    "pl_power_PL7_W": round(steady_power["P_PL7_W_mean"], 4),
                    "pl_power_PL7_W_std": round(steady_power["P_PL7_W_std"], 4)
                    if steady_power["P_PL7_W_std"] is not None
                    else None,
                    "GOPS_per_W_PL7": round(interior_gops / steady_power["P_PL7_W_mean"], 4),
                    "GOPS_per_W_PL7_ina226_window": round(steady_power["GOPS_W_PL7_mean"], 4),
                    "GOPS_per_W_PL7_std": round(steady_power["GOPS_W_PL7_std"], 4)
                    if steady_power["GOPS_W_PL7_std"] is not None
                    else None,
                    "mJ_per_image_PL7": round(1000.0 * steady_power["P_PL7_W_mean"] / interior_fps, 4),
                    "pl_core_power_VCCINT_W": round(steady_power["P_VCCINT_W_mean"], 4),
                    "GOPS_per_W_VCCINT": round(interior_gops / steady_power["P_VCCINT_W_mean"], 4),
                    "mJ_per_image_VCCINT": round(1000.0 * steady_power["P_VCCINT_W_mean"] / interior_fps, 4),
                    "pl7_rail_mean_W": steady_power["pl7_rail_mean_W"],
                    "measured_rounds": steady_power["measured_rounds"],
                    "protocol_status": steady_power["protocol_status"],
                    "power_measurement_wall_seconds": power_s,
                }
                if steady_power is not None
                else None
            )
        ),
        "artifacts": {
            "report_json": str(report_json_path),
            "report_txt": str(report_txt_path),
            "results_bin": str(res_bin),
            "img_cycles64_bin": str(cyc64_bin),
            "sync_power_raw_bin": str(sync_raw_bin) if sync_raw_bin.is_file() else None,
            "sync_power_csv": str(sync_csv_path) if sync_csv_path.is_file() else None,
            "preheat_power_csv": str(preheat_csv_path) if preheat_csv_path.is_file() else None,
            "steady_v4_bin": str(v4_bin) if v4_bin.is_file() else None,
            "raw_jtag_log": str(raw_log_path),
        },
    }
    report_json_path.write_text(json.dumps(summary_payload, indent=2, ensure_ascii=False), encoding="utf-8")

    if is_full_50k and not golden_match and args.strict_golden and not args.allow_non_golden:
        return 3
    return 0


def main() -> int:
    configure_console()
    ap = argparse.ArgumentParser(
        description="ZCU102 E-SpikeFormer 300.000 MHz universal deployment, 50,000-image inference & TI INA226 PL7 power runner"
    )
    ap.add_argument("--best", action="store_true", help="Select the default circuit version in bitstream/circuit_versions.json")
    ap.add_argument("--version", default=None, help="Select a named circuit version (e.g., zcu102_300mhz)")
    ap.add_argument("--latest", action="store_true", help="Auto-select the most recent signed-off .bit bitstream on disk")
    ap.add_argument("--bit", type=Path, default=None, help="Path to an explicit .bit bitstream file (auto-reads REG_BUILD_ID)")
    ap.add_argument("--build-id", default=None, help="Expected hardware REG_BUILD_ID (e.g., 0x26120901, or 'auto')")
    ap.add_argument("--clock-mhz", type=float, default=None, help="PL core clock frequency in MHz (default: 300.0)")
    ap.add_argument("--every", type=int, default=5000, help="Progress print interval in images (default: 5000, includes 0/N row)")
    ap.add_argument(
        "--transport",
        choices=["auto", "eth", "sd"],
        default="auto",
        help="Image delivery mode: auto=from version registry, eth=1GbE ring stream, sd=FAT32 SD card chunks",
    )
    ap.add_argument("--eth", action="store_true", help="Use Gigabit Ethernet RJ45 (J73/GEM3) zero-bubble ring streaming")
    ap.add_argument("--sd", action="store_true", help="Use on-board FAT32 SD card (J100) 10-image chunked evaluation")
    ap.add_argument("--images", type=int, default=None, help="Total number of images to evaluate (default: 50000)")
    ap.add_argument("--prefill", type=int, default=512, help="[ETH] DDR4 ring slots prefilled before start (default: 512)")
    ap.add_argument("--dataset-dir", type=Path, default=None, help="[ETH] Host directory containing packed ImageNet-1K chunks")
    ap.add_argument("--pc-ip", default=None, help="[ETH] Explicit host wired NIC IPv4 address (auto-detected by default)")
    ap.add_argument("--board-ip", default=None, help="[ETH] Explicit ZCU102 IPv4 address (auto-assigned in same subnet by default)")
    ap.add_argument("--udp-port", type=int, default=9999, help="[ETH] ZCU102 UDP streaming port (default: 9999)")
    ap.add_argument("--chunks", type=int, default=5000, help="[SD] Number of chunks to evaluate (default: 5000 x 10 = 50,000)")
    ap.add_argument("--per-chunk", type=int, default=10, help="[SD] Images per chunk (default: 10)")
    ap.add_argument("--out-dir", type=Path, default=None, help="Output directory for prediction & power reports")
    ap.add_argument("--preheat-min", type=float, default=0.0, help="[ETH] Continuous full-load thermal preheat duration in minutes before measured inference (default: 0)")
    ap.add_argument("--legacy-v4-power", action="store_true", help="[ETH] Also run legacy 3-round JTAG steady_diag_v4_r6.elf power sweep after Ethernet run")
    ap.add_argument("--skip-power", action="store_true", help="Skip power measurement/reporting")
    ap.add_argument("--allow-non-golden", action="store_true", help="Do not fail exit code if predictions differ from MATLAB golden SHA-256 (default behavior)")
    ap.add_argument("--strict-golden", action="store_true", help="Exit with code 3 if 50,000-image predictions differ from MATLAB golden SHA-256")
    ap.add_argument("--list-versions", action="store_true", help="List registered circuit versions and auto-discovered bitstreams")
    args = ap.parse_args()

    if args.list_versions:
        return print_version_list()

    if args.eth and args.sd:
        raise ValueError("--eth and --sd cannot be specified together")

    if args.every <= 0:
        raise ValueError("--every must be a positive integer (e.g., 5000)")

    target_cfg = resolve_target_circuit(args)
    bitfile: Path = target_cfg["bitstream"]
    ver_name: str = target_cfg["version_name"]
    ver_desc: str = target_cfg["description"]
    cfg_build_id: str = str(target_cfg["build_id"]).strip()
    pl_clock_mhz: float = float(target_cfg["clock_mhz"])
    pl_clock_hz: float = pl_clock_mhz * 1_000_000.0

    if args.eth or args.transport == "eth":
        transport_mode = "eth"
    elif args.sd or args.transport == "sd":
        transport_mode = "sd"
    else:
        transport_mode = str(target_cfg.get("transport", "sd")).lower()

    if not bitfile.is_file():
        print(f"[ERROR] Bitstream file not found: {bitfile}", file=sys.stderr)
        return 1

    xsct = find_xsct()
    if transport_mode == "eth":
        if args.images is not None:
            total_images = args.images
        else:
            total_images = args.chunks * args.per_chunk
        if not (1 <= total_images <= 55000):
            raise ValueError("--images must be between 1 and 55000")
    else:
        if args.images is not None:
            if not (1 <= args.images <= 55000):
                raise ValueError("--images must be between 1 and 55000")
            if args.images <= 16 and args.images % args.per_chunk != 0:
                args.per_chunk = args.images
                args.chunks = 1
            elif args.images % args.per_chunk == 0:
                args.chunks = args.images // args.per_chunk
            else:
                raise ValueError(
                    f"In SD chunked mode, --images ({args.images}) must be a multiple of --per-chunk ({args.per_chunk})"
                )
        if args.chunks <= 0 or not (1 <= args.per_chunk <= 16):
            raise ValueError("--chunks must be > 0 and --per-chunk must be in 1..16")
        total_images = args.chunks * args.per_chunk
        if not TCL_WORKER.is_file():
            print(f"[ERROR] Missing SD JTAG worker script: {TCL_WORKER}", file=sys.stderr)
            return 1

    bit_sha256 = hashlib.sha256(bitfile.read_bytes()).hexdigest()

    if cfg_build_id.lower() in ("auto", "0", "0x0", "0x00000000", ""):
        tcl_build_arg = "auto"
        disp_target_build = "AUTO (read live from PL REG_BUILD_ID)"
    else:
        expected_build_int = int(cfg_build_id, 0) & 0xFFFFFFFF
        tcl_build_arg = f"0x{expected_build_int:08x}"
        disp_target_build = tcl_build_arg

    slug = re.sub(r"[^a-zA-Z0-9_-]+", "_", ver_name).strip("_") or "circuit"
    if args.out_dir is not None:
        out_dir = args.out_dir.resolve()
    else:
        mode_tag = "eth_" if transport_mode == "eth" else "sd_"
        suffix = f"{mode_tag}full50k_live" if total_images == 50000 else f"{mode_tag}test_{total_images}img_live"
        out_dir = (REPO_ROOT / "results" / f"{slug}_{suffix}").resolve()

    out_dir.mkdir(parents=True, exist_ok=True)
    if transport_mode == "eth":
        return run_ethernet_flow(
            args=args,
            target_cfg=target_cfg,
            xsct=xsct,
            total_images=total_images,
            bit_sha256=bit_sha256,
            tcl_build_arg=tcl_build_arg,
            disp_target_build=disp_target_build,
            out_dir=out_dir,
        )

    temp_dir = out_dir / "temp"
    temp_dir.mkdir(exist_ok=True)
    raw_log_path = out_dir / "full50k_jtag_raw.log"

    exp_start_dt = datetime.now()
    t_launch = time.perf_counter()
    total_phases = 3 if args.skip_power else 4

    print(SEP)
    print(f"  E-SpikeFormer ZCU102 On-Board Deployment & Inference Runner [{ver_name} | SD Storage]")
    print(SUBSEP)
    print(kv_line("Launch Time", exp_start_dt.strftime("%Y-%m-%d %H:%M:%S")))
    print(kv_line("Circuit Version", f"{ver_name} ({ver_desc})"))
    print(kv_line("Bitstream File", disp_rel_path(bitfile)))
    print(kv_line("Bitstream SHA-256", f"{bit_sha256[:16]}...{bit_sha256[-8:]}"))
    print(kv_line("Target BUILD_ID", f"{disp_target_build} | PL Clock: {pl_clock_mhz:.3f} MHz"))
    print(kv_line("Transport Mode", "On-board FAT32 SD Card (J100 local chunked storage)"))
    print(
        kv_line(
            "Campaign Config",
            f"{total_images:,} images ({args.chunks} chunks x {args.per_chunk} imgs/chunk, step={args.every:,})",
        )
    )
    print(kv_line("Output Directory", disp_rel_path(out_dir)))
    print(SEP, flush=True)

    env = os.environ.copy()
    env["TEMP"] = str(temp_dir)
    env["TMP"] = str(temp_dir)

    cmd = [
        xsct,
        str(TCL_WORKER),
        str(bitfile),
        tcl_build_arg,
        str(out_dir),
        str(args.every),
        str(args.chunks),
        str(args.per_chunk),
        "0" if args.skip_power else "1",
    ]

    live_build_hex = tcl_build_arg
    live_ver_hex = "0x56355032"
    live_pl0_hex = "0x01010f00"
    done_meta: dict[str, str] = {}
    power_done_meta: dict[str, str] = {}
    dumped_ok = False
    power_ok = args.skip_power
    spk_error_msg: str | None = None
    recent_lines: list[str] = []

    tbl_state, ensure_table_header = _make_table_printer(total_images, pl_clock_mhz)

    print(f"[Stage 1/{total_phases}] Connecting to ZCU102 JTAG and checking PS DDR4 status...", flush=True)

    proc = subprocess.Popen(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        env=env,
        text=True,
        bufsize=1,
        encoding="utf-8",
        errors="replace",
    )

    try:
        with raw_log_path.open("w", encoding="utf-8") as log_f:
            assert proc.stdout is not None
            for raw_line in iter(proc.stdout.readline, ""):
                log_f.write(raw_line)
                log_f.flush()
                line = raw_line.strip()
                if not line:
                    continue
                recent_lines.append(line)
                if len(recent_lines) > 40:
                    recent_lines.pop(0)

                if line.startswith("SPK_EVENT "):
                    kv = parse_kv(line)
                    phase = kv.get("phase", "")
                    if phase == "CONNECT_OK":
                        print(f"[Stage 1/{total_phases}] JTAG handshake OK; preparing 64-bit DDR4 and PL bitstream...", flush=True)
                    elif phase == "PROGRAMMING_PL":
                        print(f"[Stage 1/{total_phases}] Programming PL bitstream ({bitfile.name})...", flush=True)
                    elif phase == "DDR_READY":
                        ddr_mode = kv.get("mode", "")
                        mstr_hex = kv.get("mstr", "")
                        pg_hex = kv.get("pgsr0", "")
                        if ddr_mode == "warm_reuse":
                            extra = f" (MSTR={mstr_hex}, PGSR0={pg_hex})" if mstr_hex else ""
                            print(
                                f"[Stage 1/{total_phases}] On-board 64-bit 4GB DDR4 ready [warm calibration reused]{extra}",
                                flush=True,
                            )
                        else:
                            extra = f" (MSTR={mstr_hex}, PGSR0={pg_hex}, 0 errors)" if mstr_hex else ""
                            print(
                                f"[Stage 1/{total_phases}] On-board 64-bit 4GB DDR4 SPD calibration & 29-bit address test PASS{extra}",
                                flush=True,
                            )
                    elif phase == "PL_VERIFIED":
                        live_build_hex = kv.get("build", live_build_hex)
                        live_ver_hex = kv.get("version", live_ver_hex)
                        live_pl0_hex = kv.get("pl0", live_pl0_hex)
                        print(
                            f"[Stage 1/{total_phases}] PL verified: BUILD={live_build_hex} | "
                            f"VER={live_ver_hex} | CLK={pl_clock_mhz:.3f} MHz ({live_pl0_hex})",
                            flush=True,
                        )
                    elif phase == "ELF_RUNNING":
                        print(
                            f"[Stage 2/{total_phases}] A53 SD firmware booted; mounting FAT32 SD card and building O(1) chunk index...",
                            flush=True,
                        )
                    elif phase == "SWEEP_STARTED":
                        lbls = int(kv.get("labels_loaded", "0"))
                        print(
                            f"[Stage 2/{total_phases}] SD card ready ({lbls:,} labels loaded, FAT32 O(1) index built); starting inference:",
                            flush=True,
                        )
                        ensure_table_header(print_zero_row=True)
                    elif phase == "POWER_PREP":
                        if tbl_state["printed"]:
                            print(SUBSEP)
                        print(
                            f"[Stage 3/{total_phases}] Predictions read back; preparing TI INA226 7-rail PL steady-state power test...",
                            flush=True,
                        )
                    elif phase == "POWER_RUNNING":
                        print(
                            f"[Stage 3/{total_phases}] Running 3-round steady-state workload (576 windows) & TI INA226 PMBus PL7 sampling...",
                            flush=True,
                        )

                elif line.startswith("SPK_STAGE "):
                    kv = parse_kv(line)
                    st = int(kv.get("stage", "0"))
                    if st == 8 and args.skip_power:
                        if tbl_state["printed"]:
                            print(SUBSEP)
                        print(
                            f"[Stage 3/{total_phases}] Inference complete; flushing SD /RESULTS.TXT and reading back DDR result table...",
                            flush=True,
                        )
                    elif st == 0xEE:
                        print("[ERROR] On-board SD firmware reported fatal status (stage=0xEE)!", file=sys.stderr, flush=True)

                elif line.startswith("SPK_PROGRESS "):
                    kv = parse_kv(line)
                    imgs = int(kv["imgs"])
                    target = int(kv["target"])
                    hits = int(kv["hits"])
                    lbls = int(kv.get("labels", "0"))
                    tot_cyc = int(kv["total_cycles"])
                    fw_ms = int(kv["fw_ms"])
                    fault = int(kv["fault"], 0)

                    if fault != 0:
                        print(
                            f"[WARN] PL hardware fault flag detected: fault=0x{fault:08x} @ imgs={imgs}",
                            file=sys.stderr,
                            flush=True,
                        )

                    ensure_table_header(print_zero_row=True)

                    pct = (imgs * 100.0 / float(target)) if target > 0 else 0.0
                    if lbls > 0 and imgs > 0:
                        cum_acc_str = f"{hits:>5d}/{imgs:<5d} ({hits * 100.0 / imgs:6.2f}%)"
                    else:
                        cum_acc_str = "pending host verify"

                    if tot_cyc > 0 and imgs > 0:
                        avg_cyc = tot_cyc / float(imgs)
                        pl_fps = pl_clock_hz / avg_cyc
                        pl_gops = pl_fps * DENSE_GOP_PER_IMG
                        perf_str = f"{pl_fps:6.2f} FPS / {pl_gops:6.2f} GOPS"
                    else:
                        perf_str = "    -- FPS /     -- GOPS"

                    elapsed_s = fw_ms / 1000.0
                    prog_col = f"{pct:5.1f}% [{imgs:>5d} / {target:>5d}]"

                    print(
                        format_prog_row(
                            prog_col,
                            cum_acc_str,
                            perf_str,
                            fmt_mmss(elapsed_s),
                        ),
                        flush=True,
                    )

                elif line.startswith("SPK_POWER_STAGE "):
                    kv = parse_kv(line)
                    pst = int(kv.get("stage", "0"))
                    if pst in (21, 22, 23):
                        r_idx = pst - 20
                        el_s = int(kv.get("elapsed_ms", "0")) / 1000.0
                        print(
                            f"  -> Steady-state & PL7 power round {r_idx}/3 in progress (elapsed {fmt_mmss(el_s)})...",
                            flush=True,
                        )

                elif line.startswith("SPK_DONE "):
                    done_meta = parse_kv(line)

                elif line.startswith("SPK_DUMPED "):
                    dumped_ok = True

                elif line.startswith("SPK_POWER_DONE "):
                    power_done_meta = parse_kv(line)
                    power_ok = True

                elif line.startswith("SPK_ERROR "):
                    spk_error_msg = line[len("SPK_ERROR "):].strip()

        rc = proc.wait()
    except KeyboardInterrupt:
        print("\n[INTERRUPTED] Ctrl+C received; terminating XSCT JTAG session...", file=sys.stderr, flush=True)
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
        return 130

    exp_end_dt = datetime.now()
    total_wall_s = time.perf_counter() - t_launch

    if rc != 0 or not dumped_ok or not power_ok or spk_error_msg:
        err_title = (
            translate_spk_error(spk_error_msg)
            if spk_error_msg
            else f"XSCT JTAG session terminated before completion (rc={rc})"
        )
        print(f"\n[FAILED] {err_title}.", file=sys.stderr)
        if spk_error_msg != "DAP_NOT_READY_NEEDS_POR":
            print("Recent low-level JTAG log lines:", file=sys.stderr)
            for l in recent_lines[-20:]:
                print(f"  {l}", file=sys.stderr)
        print(f"Raw JTAG log saved to: {raw_log_path}", file=sys.stderr)
        return rc if rc != 0 else 1

    res_bin = out_dir / "full50k_results.bin"
    cyc_bin = out_dir / "full50k_cycles.bin"
    if not res_bin.is_file() or not cyc_bin.is_file():
        print(f"[ERROR] Missing readback output files: {res_bin} or {cyc_bin}", file=sys.stderr)
        return 2

    res_bytes = res_bin.read_bytes()
    cyc_bytes = cyc_bin.read_bytes()
    res_sha256 = hashlib.sha256(res_bytes).hexdigest()

    n_chunks = len(cyc_bytes) // 4
    if n_chunks != args.chunks:
        raise RuntimeError(f"Chunk cycle table length mismatch: got {n_chunks}, expected {args.chunks}")
    chunks = list(struct.unpack(f"<{n_chunks}I", cyc_bytes))
    chunked_mean_cyc = sum(chunks) / float(total_images)

    host_labels = load_host_labels(LABELS_TXT)
    rec_check = verify_results_records(res_bytes, host_labels, total_images)
    board_hits = int(done_meta.get("hits", "0"))
    final_hits = rec_check["host_verified_hits"] if rec_check["host_verified_hits"] is not None else board_hits
    final_acc_pct = final_hits * 100.0 / float(total_images)

    is_full_50k = (total_images == 50000 and args.per_chunk == 10)
    golden_match = (res_sha256 == GOLDEN_RESULTS_SHA256) if is_full_50k else None

    steady_power: dict | None = None
    v4_bin = out_dir / "steady_v4.bin"
    if not args.skip_power and v4_bin.is_file():
        steady_power = parse_steady_and_pl_power(v4_bin.read_bytes(), pl_clock_hz)

    actual_build = done_meta.get("build", live_build_hex)
    actual_version_reg = done_meta.get("version", live_ver_hex)
    ver_ascii = decode_ascii_u32(actual_version_reg)
    ver_reg_disp = f'{actual_version_reg} ("{ver_ascii}")' if ver_ascii else actual_version_reg
    actual_pl0 = done_meta.get("pl0", live_pl0_hex)
    actual_fault = done_meta.get("fault", "0x00000000")
    sweep_s = int(done_meta.get("fw_ms", "0")) / 1000.0
    power_s = int(power_done_meta.get("wall_ms", "0")) / 1000.0 if power_done_meta else 0.0

    print(f"[Stage {total_phases}/{total_phases}] Evaluation complete; generating circuit performance report:", flush=True)

    exp_span = fmt_exp_span(
        exp_start_dt,
        exp_end_dt,
        total_wall_s,
        "run",
        sweep_s,
        None if args.skip_power else power_s,
    )
    report_lines: list[str] = [
        SEP,
        "  E-SpikeFormer ZCU102 On-Board Inference & Circuit Performance Report [SD Storage]",
        SUBSEP,
        kv_line("Experiment Time", exp_span),
        kv_line("Circuit Version", f"{ver_name} ({ver_desc})"),
        kv_line(
            "Hardware Registers",
            f"BUILD_ID={actual_build} | VER={ver_reg_disp} | CLK={pl_clock_mhz:.3f} MHz",
        ),
        kv_line("Bitstream File", f"{bitfile.name} (SHA256: {bit_sha256[:8]}..{bit_sha256[-8:]})"),
        kv_line("Transport Mode", f"FAT32 SD Card (J100) | {args.chunks} chunks x {args.per_chunk} imgs/chunk"),
        SUBSEP,
        kv_line(
            "Top-1 Accuracy",
            f"{final_hits:,} / {total_images:,} ({final_acc_pct:.2f}%) | Seq Exact = {rec_check['index_sequence_exact']} | FAULT = {actual_fault}",
        ),
    ]

    if is_full_50k:
        sha_verdict = (
            f"PASS (100% byte-exact match: {GOLDEN_RESULTS_SHA256[:16]}...{GOLDEN_RESULTS_SHA256[-8:]})"
            if golden_match
            else f"DIFF (got {res_sha256[:16]}...; expected for Pillow-packed inputs, MATLAB gives exact match)"
        )
        report_lines.append(kv_line("Golden SHA-256", sha_verdict))
    else:
        report_lines.append(kv_line("Subset SHA-256", f"{res_sha256} ({total_images:,} images)"))

    report_lines.append(SUBSEP)
    chunk_fps = pl_clock_hz / chunked_mean_cyc
    chunk_gops = chunk_fps * DENSE_GOP_PER_IMG
    report_lines.append(
        kv_line(
            "10-Img Batch Cycles",
            f"{chunked_mean_cyc:,.1f} cycles/img ({chunk_fps:.3f} FPS / {chunk_gops:.2f} GOPS, {args.chunks}x{args.per_chunk} chunks)",
        )
    )
    if steady_power is not None:
        cyc_m = steady_power["steady_cycles_per_img_mean"]
        cyc_sd = steady_power["steady_cycles_per_img_std"]
        fps_m = steady_power["steady_fps_mean"]
        gops_m = steady_power["steady_gops_mean"]
        pl7_m = steady_power["P_PL7_W_mean"]
        pl7_sd = steady_power["P_PL7_W_std"]
        eff_pl7_m = steady_power["GOPS_W_PL7_mean"]
        eff_pl7_sd = steady_power["GOPS_W_PL7_std"]
        mj_pl7 = steady_power["mJ_per_img_PL7_mean"]
        vcc_m = steady_power["P_VCCINT_W_mean"]
        vcc_sd = steady_power["P_VCCINT_W_std"]
        eff_vcc_m = steady_power["GOPS_W_VCCINT_mean"]
        mj_vcc = steady_power["mJ_per_img_VCCINT_mean"]

        cyc_sd_str = f" +/- {cyc_sd:,.1f}" if cyc_sd is not None else ""
        pl7_sd_str = f" +/- {pl7_sd:.3f}" if pl7_sd is not None else ""
        eff_sd_str = f" +/- {eff_pl7_sd:.2f}" if eff_pl7_sd is not None else ""
        vcc_sd_str = f" +/- {vcc_sd:.3f}" if vcc_sd is not None else ""

        report_lines.extend([
            kv_line("Steady-State Cycles", f"{cyc_m:,.1f}{cyc_sd_str} cycles/img ({fps_m:.3f} FPS / {gops_m:.2f} GOPS, 3-round steady)"),
            kv_line("Measured PL7 Power", f"{pl7_m:.3f}{pl7_sd_str} W (TI INA226 7-rail PL) | {mj_pl7:.2f} mJ/img"),
            kv_line("Measured PL7 Eff.", f"{eff_pl7_m:.2f}{eff_sd_str} GOPS/W (all 7 PL rails)"),
        ])

    report_json_path = out_dir / "circuit_performance_report.json"
    report_txt_path = out_dir / "circuit_performance_report.txt"

    report_lines.extend([
        SUBSEP,
        kv_line("Report JSON", disp_rel_path(report_json_path)),
        kv_line("Report Text", disp_rel_path(report_txt_path)),
        SEP,
    ])

    report_block = "\n".join(report_lines)
    print(report_block, flush=True)
    report_txt_path.write_text(report_block + "\n", encoding="utf-8")

    summary_payload = {
        "experiment_start_time": exp_start_dt.strftime("%Y-%m-%d %H:%M:%S"),
        "experiment_end_time": exp_end_dt.strftime("%Y-%m-%d %H:%M:%S"),
        "total_wall_seconds": round(total_wall_s, 2),
        "circuit_version": {
            "version_name": ver_name,
            "description": ver_desc,
            "build_id": actual_build,
            "reg_version": actual_version_reg,
            "reg_version_ascii": ver_ascii,
            "pl_clock_mhz": pl_clock_mhz,
            "pl0_ref_ctrl": actual_pl0,
            "f23_active_mask": done_meta.get("f23_mask", "0x0000001f"),
            "bitstream": str(bitfile),
            "bitstream_sha256": bit_sha256,
        },
        "dataset_accuracy": {
            "images": total_images,
            "chunks": n_chunks,
            "images_per_chunk": args.per_chunk,
            "top1_hits": final_hits,
            "top1_accuracy_pct": round(final_acc_pct, 4),
            "index_sequence_exact": rec_check["index_sequence_exact"],
            "fault_code": actual_fault,
            "results_bin_sha256": res_sha256,
            "golden_results_sha256": GOLDEN_RESULTS_SHA256 if is_full_50k else None,
            "golden_sha256_exact_match": golden_match,
            "sweep_wall_seconds": sweep_s,
            "chunked_10img_mean_cycles_per_img": round(chunked_mean_cyc, 2),
        },
        "steady_state_performance_and_pl_power": {
            "steady_cycles_per_img": round(steady_power["steady_cycles_per_img_mean"], 2),
            "steady_cycles_per_img_std": round(steady_power["steady_cycles_per_img_std"], 2)
            if steady_power["steady_cycles_per_img_std"] is not None
            else None,
            "steady_fps": round(steady_power["steady_fps_mean"], 4),
            "steady_gops": round(steady_power["steady_gops_mean"], 4),
            "pl_power_PL7_W": round(steady_power["P_PL7_W_mean"], 4),
            "pl_power_PL7_W_std": round(steady_power["P_PL7_W_std"], 4)
            if steady_power["P_PL7_W_std"] is not None
            else None,
            "GOPS_per_W_PL7": round(steady_power["GOPS_W_PL7_mean"], 4),
            "GOPS_per_W_PL7_std": round(steady_power["GOPS_W_PL7_std"], 4)
            if steady_power["GOPS_W_PL7_std"] is not None
            else None,
            "mJ_per_image_PL7": round(steady_power["mJ_per_img_PL7_mean"], 4),
            "pl_core_power_VCCINT_W": round(steady_power["P_VCCINT_W_mean"], 4),
            "GOPS_per_W_VCCINT": round(steady_power["GOPS_W_VCCINT_mean"], 4),
            "mJ_per_image_VCCINT": round(steady_power["mJ_per_img_VCCINT_mean"], 4),
            "pl7_rail_mean_W": steady_power["pl7_rail_mean_W"],
            "measured_rounds": steady_power["measured_rounds"],
            "protocol_status": steady_power["protocol_status"],
            "power_measurement_wall_seconds": power_s,
        }
        if steady_power is not None
        else None,
        "artifacts": {
            "report_json": str(report_json_path),
            "report_txt": str(report_txt_path),
            "results_bin": str(res_bin),
            "cycles_bin": str(cyc_bin),
            "steady_v4_bin": str(v4_bin) if v4_bin.is_file() else None,
            "raw_jtag_log": str(raw_log_path),
        },
    }
    report_json_path.write_text(json.dumps(summary_payload, indent=2, ensure_ascii=False), encoding="utf-8")

    if is_full_50k and not golden_match and args.strict_golden and not args.allow_non_golden:
        return 3
    return 0


if __name__ == "__main__":
    configure_console()
    try:
        sys.exit(main())
    except Exception as exc:
        print(f"\n[ERROR] {exc}", file=sys.stderr)
        sys.exit(1)
