#!/usr/bin/env python3
"""ZCU102 Gigabit Ethernet (PS GEM3 RJ45) Zero-Bubble Ring-Buffer Dataset Streamer.

Implements the PC-side reliable sliding-window UDP client matching
`fw_eth_stream/spikformer_eth_stream.c` (UDP port 9999, magic 0x53504B45 "SPKE").
"""

from __future__ import annotations

import ipaddress
import json
import os
import queue
import random
import shutil
import socket
import struct
import subprocess
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

SPK_UDP_MAGIC = 0x53504B45  # "SPKE"

CMD_HELLO = 0x0001
CMD_MEM_WRITE = 0x0002
CMD_MEM_READ = 0x0003
CMD_IMG_CHUNK = 0x0004
CMD_QUERY_STATUS = 0x0005

CMD_STATUS_ACK = 0x0081
CMD_MEM_WRITE_ACK = 0x0082
CMD_MEM_READ_ACK = 0x0083

HELLO_FLAG_RESET = 0x0001

IMAGE_BYTES = 0x31000  # 200,704 B
IMG_CHUNK_STRIDE = 1408  # 22 * 64 B
IMG_CHUNKS_PER_IMAGE = 143  # 142 * 1408 + 1 * 768 = 200,704 B
IMG_LAST_CHUNK_BYTES = 768
RING_SLOTS = 1024

SPK_SUMMARY_DDR_ADDR = 0x0F000000
SPK_RESULTS_DDR_ADDR = 0x0F010000
SPK_CUMHITS_DDR_ADDR = 0x0F0C0000
SPK_LABELS_DDR_ADDR = 0x0F110000
SPK_IMGCYC64_DDR_ADDR = 0x0F140000
SPK_PWR_TELEM_DDR_ADDR = 0x0F1B0000

SPK_PWR_MAGIC = 0x50575231  # "PWR1"
SPK_PWR_HDR_FMT = "<12I2i2I"
SPK_PWR_HDR_SIZE = struct.calcsize(SPK_PWR_HDR_FMT)  # 64 bytes
SPK_PWR_REC_FMT = "<4IQ6I18h18H2I"
SPK_PWR_REC_SIZE = struct.calcsize(SPK_PWR_REC_FMT)  # 128 bytes

INA226_RAILS: list[tuple[str, str, int]] = [
    ("VCCPSINTFP", "PS", 5000),
    ("VCCPSINTLP", "PS", 5000),
    ("VCCPSAUX", "PS", 5000),
    ("VCCPSPLL", "PS", 5000),
    ("MGTRAVCC", "PS", 5000),
    ("MGTRAVTT", "PS", 5000),
    ("VCCO_PSDDR_504", "PS", 5000),
    ("VCCOPS", "PS", 5000),
    ("VCCOPS3", "PS", 5000),
    ("VCCPSDDRPLL", "PS", 5000),
    ("VCCINT", "PL", 2000),
    ("VCCBRAM", "PL", 5000),
    ("VCCAUX", "PL", 5000),
    ("VCC1V2", "PL", 5000),
    ("VCC3V3", "BOARD", 5000),
    ("VADJ_FMC", "PL", 5000),
    ("MGTAVCC", "PL", 5000),
    ("MGTAVTT", "PL", 5000),
]

STATUS_ACK_FMT = "<IHHIIIIII5IIIIIIQII"
STATUS_ACK_SIZE = struct.calcsize(STATUS_ACK_FMT)  # 88 bytes

MODEL_PAYLOADS: list[tuple[str, int, int]] = [
    ("stem_weight.bin", 0x1F040000, 3136),
    ("stem_bias.bin", 0x1F041000, 128),
    ("conv_weight.bin", 0x20000000, 2074240),
    ("conv_bias.bin", 0x201FC000, 7424),
    ("tf_weight.bin", 0x20200000, 6168960),
    ("tf_bias.bin", 0x20800000, 83616),
    ("bpc.bin", 0x24000000, 0),
    ("tf_stream.bin", 0x25000000, 0),
]

DEFAULT_DATASET_ROOTS: list[Path] = []


class EthernetCableDisconnectedError(RuntimeError):
    """Raised when no physical wired Ethernet NIC has an active RJ45 link."""


@dataclass
class EthLinkConfig:
    nic_name: str
    nic_desc: str
    link_speed: str
    pc_ip: str
    prefix_len: int
    board_ip: str
    board_ip_u32: int
    udp_port: int = 9999


@dataclass
class BoardStatusAck:
    mode: int
    session_id: int
    state: int
    write_seq: int
    popped_images: int
    top1_hits: int
    total_images: int
    bmap0: tuple[int, int, int, int, int]
    pl_build_id: int
    pl_status: int
    pl_fault: int
    starve_cycles: int
    result_bp_cycles: int
    latest_pl_cycles: int
    fw_elapsed_ms: int
    link_speed_mbps: int


@dataclass
class PowerTelemHeader:
    magic: int
    version: int
    max_records: int
    count: int
    i2c_ok_reads: int
    i2c_err_reads: int
    ina_cfg_ok_mask: int
    sample_period_ms: int
    latest_pl7_mw: int
    latest_vccint_mw: int
    latest_ps10_mw: int
    latest_all18_mw: int
    latest_pl_temp_mc: int
    latest_ps_temp_mc: int
    latest_elapsed_ms: int
    total_sweeps: int


def sysmon_raw_to_celsius(raw16: int) -> float:
    """Official Xilinx ZynqMP XSysMonPsu_RawToTemperature_OnChip formula (UG580 / xsysmonpsu.h)."""
    return (((raw16 & 0xFFFF) / 65536.0) / 0.00196342531) - 280.2309


def parse_pwr_hdr(data: bytes) -> PowerTelemHeader | None:
    if len(data) < SPK_PWR_HDR_SIZE:
        return None
    f = struct.unpack(SPK_PWR_HDR_FMT, data[:SPK_PWR_HDR_SIZE])
    if f[0] != SPK_PWR_MAGIC:
        return None
    return PowerTelemHeader(
        magic=f[0],
        version=f[1],
        max_records=f[2],
        count=f[3],
        i2c_ok_reads=f[4],
        i2c_err_reads=f[5],
        ina_cfg_ok_mask=f[6],
        sample_period_ms=f[7],
        latest_pl7_mw=f[8],
        latest_vccint_mw=f[9],
        latest_ps10_mw=f[10],
        latest_all18_mw=f[11],
        latest_pl_temp_mc=f[12],
        latest_ps_temp_mc=f[13],
        latest_elapsed_ms=f[14],
        total_sweeps=f[15],
    )


def parse_pwr_records(rec_bytes: bytes) -> list[dict]:
    """Decode packed 128-byte firmware INA226 + SYSMON records with full IEEE-754 float precision."""
    n = len(rec_bytes) // SPK_PWR_REC_SIZE
    out: list[dict] = []
    for idx in range(n):
        chunk = rec_bytes[idx * SPK_PWR_REC_SIZE : (idx + 1) * SPK_PWR_REC_SIZE]
        f = struct.unpack(SPK_PWR_REC_FMT, chunk)
        elapsed_ms = f[0]
        popped_images = f[1]
        write_seq = f[2]
        pl_state = f[3]
        pl_cycles = f[4]
        starve_cycles = f[5]
        result_bp_cycles = f[6]
        pl_temp_raw = f[7]
        ps_temp_raw = f[8]
        i2c_err_mask = f[9]
        sweep_start_ms = f[10]
        shunt_raw = f[11:29]
        bus_raw = f[29:47]
        fw_pl7_mw = f[47]
        fw_ps10_mw = f[48]

        rails_w: dict[str, float] = {}
        rails_v: dict[str, float] = {}
        rails_a: dict[str, float] = {}
        pl7_w = 0.0
        ps10_w = 0.0
        board_w = 0.0
        all18_w = 0.0
        vccint_w = 0.0

        for r_i, (r_name, r_dom, r_shunt_uohm) in enumerate(INA226_RAILS):
            if (i2c_err_mask >> r_i) & 1:
                v_bus = 0.0
                curr_a = 0.0
                w = 0.0
            else:
                v_sh_uv = float(shunt_raw[r_i]) * 2.5
                v_bus = float(bus_raw[r_i]) * 0.00125
                curr_a = max(0.0, v_sh_uv / float(r_shunt_uohm))
                w = v_bus * curr_a
            rails_v[r_name] = v_bus
            rails_a[r_name] = curr_a
            rails_w[r_name] = w
            all18_w += w
            if r_dom == "PL":
                pl7_w += w
            elif r_dom == "PS":
                ps10_w += w
            else:
                board_w += w
            if r_name == "VCCINT":
                vccint_w = w

        out.append({
            "idx": idx,
            "sweep_start_ms": sweep_start_ms,
            "elapsed_ms": elapsed_ms,
            "popped_images": popped_images,
            "write_seq": write_seq,
            "pl_state": pl_state,
            "pl_cycles": pl_cycles,
            "starve_cycles": starve_cycles,
            "result_bp_cycles": result_bp_cycles,
            "pl_temp_raw": pl_temp_raw,
            "ps_temp_raw": ps_temp_raw,
            "pl_temp_c": sysmon_raw_to_celsius(pl_temp_raw),
            "ps_temp_c": sysmon_raw_to_celsius(ps_temp_raw),
            "i2c_err_mask": i2c_err_mask,
            "pl7_w": pl7_w,
            "vccint_w": vccint_w,
            "ps10_w": ps10_w,
            "pspl17_w": ps10_w + pl7_w,
            "board_3v3_w": board_w,
            "all18_w": all18_w,
            "fw_pl7_mw": fw_pl7_mw,
            "fw_ps10_mw": fw_ps10_mw,
            "rails_w": rails_w,
            "rails_v": rails_v,
            "rails_a": rails_a,
        })
    return out


class CyclingDatasetView:
    """Modulo-wrapping dataset view for continuous multi-pass thermal preheat."""

    def __init__(self, base: PackedDatasetReader) -> None:
        self._base = base
        self.total_images = base.total_images
        self.root_desc = base.root_desc

    def get_image_view(self, img_idx: int) -> memoryview:
        return self._base.get_image_view(img_idx % self._base.total_images)


def parse_status_ack(data: bytes) -> BoardStatusAck | None:
    if len(data) < STATUS_ACK_SIZE:
        return None
    fields = struct.unpack(STATUS_ACK_FMT, data[:STATUS_ACK_SIZE])
    if fields[0] != SPK_UDP_MAGIC or fields[1] != CMD_STATUS_ACK:
        return None
    return BoardStatusAck(
        mode=fields[2],
        session_id=fields[3],
        state=fields[4],
        write_seq=fields[5],
        popped_images=fields[6],
        top1_hits=fields[7],
        total_images=fields[8],
        bmap0=(fields[9], fields[10], fields[11], fields[12], fields[13]),
        pl_build_id=fields[14],
        pl_status=fields[15],
        pl_fault=fields[16],
        starve_cycles=fields[17],
        result_bp_cycles=fields[18],
        latest_pl_cycles=fields[19],
        fw_elapsed_ms=fields[20],
        link_speed_mbps=fields[21],
    )


def _query_windows_nics() -> list[dict]:
    ps_cmd = (
        "Get-NetAdapter | ForEach-Object { "
        "$ips = @(Get-NetIPAddress -InterfaceIndex $_.ifIndex -AddressFamily IPv4 -ErrorAction SilentlyContinue | "
        "Select-Object IPAddress, PrefixLength); "
        "[PSCustomObject]@{ Name=$_.Name; Desc=$_.InterfaceDescription; Status=$_.Status; "
        "Speed=$_.LinkSpeed; Virtual=$_.Virtual; IPs=$ips } } | ConvertTo-Json -Depth 4"
    )
    proc = subprocess.run(
        ["powershell.exe", "-NoProfile", "-NonInteractive", "-Command", ps_cmd],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
    )
    if proc.returncode != 0 or not proc.stdout.strip():
        return []
    parsed = json.loads(proc.stdout)
    return parsed if isinstance(parsed, list) else [parsed]


def _query_linux_nics() -> list[dict]:
    if shutil.which("ip") is None:
        return []
    proc = subprocess.run(
        ["ip", "-j", "-4", "addr"],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
    )
    if proc.returncode != 0 or not proc.stdout.strip():
        return []
    try:
        items = json.loads(proc.stdout)
    except Exception:
        return []
    out: list[dict] = []
    for it in items:
        ifname = str(it.get("ifname", ""))
        if ifname == "lo" or ifname.startswith(("wl", "docker", "br-", "veth", "virbr", "tun", "tap")):
            continue
        oper = str(it.get("operstate", "")).upper()
        ips = [
            {"IPAddress": a["local"], "PrefixLength": int(a.get("prefixlen", 24))}
            for a in it.get("addr_info", [])
            if a.get("family") == "inet" and a.get("local")
        ]
        out.append({
            "Name": ifname,
            "Desc": ifname,
            "Status": "Up" if oper in ("UP", "UNKNOWN") and ips else "Disconnected",
            "Speed": "1 Gbps",
            "Virtual": False,
            "IPs": ips,
        })
    return out


def _query_host_nics() -> list[dict]:
    return _query_windows_nics() if os.name == "nt" else _query_linux_nics()


def _is_physical_wired_nic(nic: dict) -> bool:
    if nic.get("Virtual") is True:
        return False
    name = str(nic.get("Name", "")).lower()
    desc = str(nic.get("Desc", "")).lower()
    bad_tokens = (
        "vmware",
        "vmnet",
        "vethernet",
        "virtualbox",
        "vbox",
        "hyper-v",
        "virtual",
        "wsl",
        "wi-fi",
        "wifi",
        "wireless",
        "wlan",
        "bluetooth",
        "\u84dd\u7259",
        "meta",
        "tunnel",
        "wintun",
        "tap-",
        "tun",
        "tailscale",
        "zerotier",
        "wireguard",
        "nordlynx",
        "openvpn",
        "clash",
        "mihomo",
        "sing-box",
        "npcap",
        "radmin",
        "hamachi",
        "docker",
        "veth",
        "virbr",
        "loopback",
    )
    if any(tok in name or tok in desc for tok in bad_tokens):
        return False
    return True


def _nic_ip_list(nic: dict) -> list[dict]:
    ips = nic.get("IPs") or []
    return [ips] if isinstance(ips, dict) else list(ips)


def _nic_priority_key(nic: dict, explicit_pc_ip: str | None) -> tuple[int, int]:
    """Rank active wired NICs: explicit IP match > 169.254.x.y direct link-local > other IPv4 > no IP."""
    ips = _nic_ip_list(nic)
    ip_strs = [str(x.get("IPAddress", "")) for x in ips]
    if explicit_pc_ip and explicit_pc_ip in ip_strs:
        return (0, 0)
    if any(ip.startswith("169.254.") for ip in ip_strs):
        return (1, 0)
    if ip_strs:
        return (2, 0)
    return (3, 0)


def choose_neighbor_board_ip(pc_ip_str: str, prefix_len: int) -> str:
    pc_ip = ipaddress.IPv4Address(pc_ip_str)
    net = ipaddress.IPv4Network(f"{pc_ip_str}/{prefix_len}", strict=False)
    if net.network_address == ipaddress.IPv4Address("169.254.0.0"):
        cand = ipaddress.IPv4Address("169.254.102.10")
        if cand != pc_ip and cand in net:
            return str(cand)
        return "169.254.102.11"
    # Standard /24 or LAN subnet: pick .250 (or .249 if PC is .250)
    hosts = int(net.broadcast_address) - int(net.network_address) - 1
    if hosts >= 16:
        cand1 = ipaddress.IPv4Address(int(net.network_address) + min(250, hosts))
        if cand1 != pc_ip:
            return str(cand1)
        cand2 = ipaddress.IPv4Address(int(net.network_address) + min(249, hosts))
        return str(cand2)
    for h in net.hosts():
        if h != pc_ip:
            return str(h)
    raise RuntimeError(f"Unable to allocate a neighbor IPv4 address for ZCU102 in subnet {net}")


def detect_wired_nic_and_ips(
    explicit_pc_ip: str | None = None,
    explicit_board_ip: str | None = None,
    udp_port: int = 9999,
) -> EthLinkConfig:
    if explicit_pc_ip and explicit_board_ip:
        bip = ipaddress.IPv4Address(explicit_board_ip)
        return EthLinkConfig(
            nic_name="Explicit-NIC",
            nic_desc="Explicit IP Mode",
            link_speed="1 Gbps",
            pc_ip=explicit_pc_ip,
            prefix_len=24,
            board_ip=explicit_board_ip,
            board_ip_u32=int(bip),
            udp_port=udp_port,
        )

    nics = _query_host_nics()
    wired = [n for n in nics if _is_physical_wired_nic(n)]
    up_wired = [n for n in wired if str(n.get("Status", "")).lower() == "up"]

    if not up_wired:
        nic_hint = (
            ", ".join(f"'{n.get('Desc') or n.get('Name')}' [{n.get('Status')}]" for n in wired)
            or "no wired Ethernet adapter detected"
        )
        linux_tip = (
            " On Linux, assign an IPv4 address to the ZCU102 Ethernet interface first "
            "(e.g. `sudo ip addr add 192.168.102.1/24 dev <iface> && sudo ip link set <iface> up`) "
            "or pass `--pc-ip <host_ip> --board-ip <board_ip>`."
            if os.name != "nt"
            else ""
        )
        raise EthernetCableDisconnectedError(
            f"No active wired Gigabit Ethernet link detected ({nic_hint}); "
            f"please connect a Gigabit RJ45 cable between the host PC and ZCU102 RJ45 (J73).{linux_tip}"
        )

    up_wired.sort(key=lambda n: _nic_priority_key(n, explicit_pc_ip))
    chosen = up_wired[0]
    if len(up_wired) > 1 and not explicit_pc_ip:
        others = ", ".join(
            f"{n.get('Name')} ({','.join(str(x.get('IPAddress', '')) for x in _nic_ip_list(n)) or 'no-IP'})"
            for n in up_wired[1:]
        )
        print(
            f"[INFO] Multiple wired NICs are Up; selected '{chosen.get('Name')}' (others: {others}). "
            "Pass `--pc-ip <ip> --board-ip <ip>` to select a different interface.",
            flush=True,
        )

    # Wait up to 6s if link just came Up and IPv4 / APIPA is still settling
    ips = _nic_ip_list(chosen)
    t_wait = time.perf_counter()
    while not ips and not explicit_pc_ip and (time.perf_counter() - t_wait) < 6.0:
        time.sleep(0.5)
        for n in _query_host_nics():
            if n.get("Name") == chosen.get("Name"):
                chosen = n
                ips = _nic_ip_list(chosen)
                break

    if not ips and not explicit_pc_ip:
        ifname = chosen.get("Desc") or chosen.get("Name")
        hint = (
            f" On Linux, run `sudo ip addr add 192.168.102.1/24 dev {chosen.get('Name')}` or pass `--pc-ip` / `--board-ip`."
            if os.name != "nt"
            else " Wait 3s for APIPA (169.254.x.y) or assign a static IPv4 address and retry."
        )
        raise RuntimeError(f"Wired adapter '{ifname}' is Up but has no IPv4 address yet.{hint}")

    pc_ip = explicit_pc_ip or str(ips[0]["IPAddress"])
    prefix_len = int(ips[0].get("PrefixLength", 16)) if ips else 24
    board_ip = explicit_board_ip or choose_neighbor_board_ip(pc_ip, prefix_len)
    bip_u32 = int(ipaddress.IPv4Address(board_ip))

    raw_name = str(chosen.get("Name", "Ethernet"))
    raw_desc = str(chosen.get("Desc", "GbE"))
    ascii_name = raw_name if raw_name.isascii() else (raw_desc if raw_desc.isascii() else "Ethernet")

    return EthLinkConfig(
        nic_name=ascii_name,
        nic_desc=raw_desc,
        link_speed=str(chosen.get("Speed", "1 Gbps")),
        pc_ip=pc_ip,
        prefix_len=prefix_len,
        board_ip=board_ip,
        board_ip_u32=bip_u32,
        udp_port=udp_port,
    )


class PackedDatasetReader:
    """Zero-overhead sequential & random-access reader with background async chunk prefetch."""

    def __init__(self, files: list[tuple[Path, int]], total_images: int, root_desc: str) -> None:
        self.files = files  # list of (file_path, num_images_in_file)
        self.total_images = total_images
        self.root_desc = root_desc
        self._cur_file_idx = -1
        self._cur_data: bytes = b""
        self._cur_mv: memoryview = memoryview(b"")
        self._pref_idx = -1
        self._pref_data: bytes | None = None
        self._pref_thread: threading.Thread | None = None
        self._prefix_starts: list[int] = []
        acc = 0
        for _p, cnt in files:
            self._prefix_starts.append(acc)
            acc += cnt
        if self.files:
            self._load_file_sync(0)

    def _start_prefetch(self, next_fi: int) -> None:
        if next_fi < 0 or next_fi >= len(self.files) or next_fi == self._pref_idx:
            return
        if self._pref_thread is not None and self._pref_thread.is_alive():
            return
        self._pref_idx = next_fi
        self._pref_data = None
        fpath = self.files[next_fi][0]

        def _worker() -> None:
            try:
                self._pref_data = fpath.read_bytes()
            except Exception:
                self._pref_data = None

        th = threading.Thread(target=_worker, daemon=True)
        self._pref_thread = th
        th.start()

    def _load_file_sync(self, fi: int) -> None:
        if fi == self._pref_idx and self._pref_thread is not None:
            self._pref_thread.join()
            if self._pref_data is not None:
                self._cur_file_idx = fi
                self._cur_data = self._pref_data
                self._cur_mv = memoryview(self._cur_data)
                self._pref_data = None
                self._start_prefetch(fi + 1)
                return
        self._cur_file_idx = fi
        self._cur_data = self.files[fi][0].read_bytes()
        self._cur_mv = memoryview(self._cur_data)
        self._start_prefetch(fi + 1)

    def get_image_view(self, img_idx: int) -> memoryview:
        if img_idx < 0 or img_idx >= self.total_images:
            raise IndexError(f"img_idx out of range: {img_idx}/{self.total_images}")
        # Fast check in currently loaded chunk file
        if self._cur_file_idx >= 0:
            s0 = self._prefix_starts[self._cur_file_idx]
            cnt0 = self.files[self._cur_file_idx][1]
            if s0 <= img_idx < s0 + cnt0:
                off = (img_idx - s0) * IMAGE_BYTES
                return self._cur_mv[off : off + IMAGE_BYTES]

        # Locate target file (uses already-prefetched RAM buffer with 0ms stall on sequential traversal!)
        for fi, (_fpath, cnt) in enumerate(self.files):
            s = self._prefix_starts[fi]
            if s <= img_idx < s + cnt:
                self._load_file_sync(fi)
                off = (img_idx - s) * IMAGE_BYTES
                return self._cur_mv[off : off + IMAGE_BYTES]
        raise IndexError(f"Failed locating image {img_idx}")


def _looks_like_raw_jpeg_dir(root: Path) -> bool:
    """Return True if `root` looks like a raw ImageNet JPEG directory instead of packed Q6 `.bin` chunks."""
    if not root.is_dir():
        return False
    img_exts = {".jpg", ".jpeg", ".png", ".bmp"}
    for entry in root.iterdir():
        if entry.is_file() and entry.suffix.lower() in img_exts:
            return True
        if entry.is_dir() and (entry.name in ("val", "ILSVRC2012_img_val") or entry.name.startswith("n0")):
            return True
    return False


def locate_packed_dataset(total_images: int, explicit_dir: Path | None = None, repo_root: Path | None = None) -> PackedDatasetReader:
    candidates: list[Path] = []
    if explicit_dir is not None:
        candidates.append(explicit_dir.resolve())
    env_dir = os.environ.get("SPIKFORMER_DATASET_DIR", "").strip()
    if env_dir:
        candidates.append(Path(env_dir).resolve())
    if repo_root is not None:
        candidates.append((repo_root / "local_datasets/imagenet50k_chunks").resolve())
        local_ds = repo_root / "local_datasets"
        if local_ds.is_dir():
            for payload_chunks in sorted(local_ds.glob("imagenet50k_payload_*/chunks")):
                candidates.append(payload_chunks.resolve())
        candidates.append((repo_root / "dataset/chunks").resolve())
    candidates.extend(DEFAULT_DATASET_ROOTS)

    for root in candidates:
        if root.is_file() and root.stat().st_size >= IMAGE_BYTES and root.stat().st_size % IMAGE_BYTES == 0:
            cnt = root.stat().st_size // IMAGE_BYTES
            if cnt >= total_images:
                return PackedDatasetReader([(root, cnt)], total_images, str(root))
            continue
        if not root.is_dir():
            continue
        bins = sorted(
            p
            for p in root.rglob("*")
            if p.is_file()
            and p.suffix.lower() == ".bin"
            and p.stat().st_size >= IMAGE_BYTES
            and p.stat().st_size % IMAGE_BYTES == 0
        )
        file_entries = [(p, p.stat().st_size // IMAGE_BYTES) for p in bins]
        avail = sum(cnt for _p, cnt in file_entries)
        if avail >= total_images:
            return PackedDatasetReader(file_entries, total_images, str(root))

    if explicit_dir is None and repo_root is not None and total_images <= 10:
        c10 = (repo_root / "weights/campaign10.bin").resolve()
        if c10.is_file() and c10.stat().st_size >= total_images * IMAGE_BYTES:
            return PackedDatasetReader([(c10, c10.stat().st_size // IMAGE_BYTES)], total_images, str(c10))

    if explicit_dir is not None and _looks_like_raw_jpeg_dir(explicit_dir.resolve()):
        raw_p = explicit_dir.resolve()
        raise FileNotFoundError(
            f"Directory '{raw_p}' contains raw ImageNet JPEG images rather than pre-packed 200,704-byte Q6 binary chunks.\n"
            f'Pack them first via:\n  python scripts/dataset/pack_imagenet_val.py --imagenet-val "{raw_p}" --mode eth'
        )

    raise FileNotFoundError(
        f"Packed ImageNet-1K validation dataset ({total_images:,} images x 200,704 B) not found locally.\n"
        "Options:\n"
        "  1. Quick 10-image zero-dataset hardware smoke test: `python run_eth.py --images 10 --skip-power`\n"
        "  2. Pack raw ImageNet-1K JPEGs: `python scripts/dataset/pack_imagenet_val.py --imagenet-val <ImageNet_val_dir> --mode eth`\n"
        "  3. Point to an existing packed chunks folder: `python run_eth.py --dataset-dir <packed_chunks_dir>` "
        "(or set `SPIKFORMER_DATASET_DIR`)"
    )


class SpikformerEthClient:
    """High-throughput reliable sliding-window UDP client for ZCU102 PS GEM3."""

    def __init__(self, link: EthLinkConfig) -> None:
        self.link = link
        self.target = (link.board_ip, link.udp_port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 16 * 1024 * 1024)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 16 * 1024 * 1024)
        # Bind explicitly to the wired Ethernet NIC's IPv4 so VPN / Wi-Fi never hijack traffic!
        self.sock.bind((link.pc_ip, 0))
        self.sock.settimeout(0.25)
        self._seq = 1
        self._tx_buf = bytearray(16 + IMG_CHUNK_STRIDE)
        self._tx_mv = memoryview(self._tx_buf)
        self._tls = threading.local()
        self._tx_pool = ThreadPoolExecutor(max_workers=4, thread_name_prefix="spk_udp_tx")

    def close(self) -> None:
        try:
            self._tx_pool.shutdown(wait=True, cancel_futures=True)
        except Exception:
            pass
        try:
            self.sock.close()
        except Exception:
            pass

    def _drain_pending_status(self) -> BoardStatusAck | None:
        latest: BoardStatusAck | None = None
        self.sock.setblocking(False)
        try:
            while True:
                data, _ = self.sock.recvfrom(2048)
                ack = parse_status_ack(data)
                if ack is not None:
                    latest = ack
        except (BlockingIOError, socket.error):
            pass
        finally:
            self.sock.settimeout(0.25)
        return latest

    def hello_reset(self, total_images: int, prefill_images: int, nonce: int = 0x26120901) -> BoardStatusAck:
        session_id = random.randint(1, 0x7FFFFFFF)
        pkt = struct.pack(
            "<IHHIIIIII",
            SPK_UDP_MAGIC,
            CMD_HELLO,
            HELLO_FLAG_RESET,
            session_id,
            total_images,
            prefill_images,
            nonce & 0xFFFFFFFF,
            0,
            0,
        )
        self.sock.settimeout(0.35)
        for _attempt in range(25):
            self.sock.sendto(pkt, self.target)
            try:
                while True:
                    data, _ = self.sock.recvfrom(2048)
                    ack = parse_status_ack(data)
                    if ack is not None and ack.session_id == session_id:
                        return ack
            except socket.timeout:
                continue
        raise TimeoutError(
            f"Gigabit Ethernet UDP handshake timed out ({self.link.nic_name}: {self.link.pc_ip} -> "
            f"ZCU102 {self.link.board_ip}:{self.link.udp_port}); verify RJ45 cable and firewall rules"
        )

    def query_status(self, retries: int = 12, timeout_s: float = 0.15) -> BoardStatusAck:
        pkt = struct.pack("<IHHI", SPK_UDP_MAGIC, CMD_QUERY_STATUS, 0, 0)
        self.sock.settimeout(timeout_s)
        for _ in range(retries):
            self.sock.sendto(pkt, self.target)
            try:
                while True:
                    data, _ = self.sock.recvfrom(2048)
                    ack = parse_status_ack(data)
                    if ack is not None:
                        return ack
            except socket.timeout:
                continue
        raise TimeoutError("Gigabit Ethernet status query (CMD_QUERY_STATUS) timed out repeatedly")

    def read_ddr_bytes(self, base_addr: int, total_bytes: int) -> bytes:
        """Pipelined high-speed DDR readback over Gigabit Ethernet (1,408 B/pkt)."""
        out = bytearray(total_bytes)
        n_chunks = (total_bytes + IMG_CHUNK_STRIDE - 1) // IMG_CHUNK_STRIDE
        done_mask = [False] * n_chunks
        remaining = n_chunks
        base_seq = (self._seq << 16) & 0x7FFF0000
        self._seq = (self._seq + 1) & 0x7FFF

        self.sock.settimeout(0.05)
        cursor = 0
        win = 24
        rounds = 0
        while remaining > 0:
            rounds += 1
            if rounds > 4000:
                raise TimeoutError(f"Gigabit Ethernet DDR readback timed out at 0x{base_addr:08x} ({total_bytes} B)")
            in_flight = 0
            scan = 0
            while in_flight < win and scan < n_chunks:
                idx = (cursor + scan) % n_chunks
                scan += 1
                if done_mask[idx]:
                    continue
                off = idx * IMG_CHUNK_STRIDE
                rlen = min(IMG_CHUNK_STRIDE, total_bytes - off)
                pkt = struct.pack("<IHHIII", SPK_UDP_MAGIC, CMD_MEM_READ, rlen, base_seq | idx, base_addr + off, 0)
                self.sock.sendto(pkt, self.target)
                in_flight += 1

            t_deadline = time.perf_counter() + 0.04
            got_in_batch = 0
            while got_in_batch < in_flight and time.perf_counter() < t_deadline:
                try:
                    data, _ = self.sock.recvfrom(2048)
                except socket.timeout:
                    break
                if len(data) < 16:
                    continue
                mg, cmd, rlen, seq, _addr = struct.unpack("<IHHII", data[:16])
                if mg == SPK_UDP_MAGIC and cmd == CMD_MEM_READ_ACK and (seq & 0x7FFF0000) == base_seq:
                    idx = seq & 0xFFFF
                    if idx < n_chunks and not done_mask[idx] and len(data) >= 16 + rlen:
                        off = idx * IMG_CHUNK_STRIDE
                        out[off : off + rlen] = data[16 : 16 + rlen]
                        done_mask[idx] = True
                        remaining -= 1
                        got_in_batch += 1
            while cursor < n_chunks and done_mask[cursor]:
                cursor += 1

        return bytes(out)

    def write_ddr_bytes(self, base_addr: int, blob: bytes) -> None:
        """Pipelined reliable DDR write over Gigabit Ethernet (1,408 B/pkt -> >100 MB/s)."""
        total_bytes = len(blob)
        if total_bytes == 0:
            return
        mv = memoryview(blob)
        n_chunks = (total_bytes + IMG_CHUNK_STRIDE - 1) // IMG_CHUNK_STRIDE
        done_mask = [False] * n_chunks
        remaining = n_chunks
        base_seq = (self._seq << 16) & 0x7FFF0000
        self._seq = (self._seq + 1) & 0x7FFF

        self.sock.settimeout(0.05)
        cursor = 0
        win = 32
        rounds = 0
        while remaining > 0:
            rounds += 1
            if rounds > 20000:
                raise TimeoutError(f"Gigabit Ethernet DDR write timed out at 0x{base_addr:08x} ({total_bytes} B)")
            in_flight = 0
            scan = cursor
            last_sent_idx = cursor
            while in_flight < win and scan < n_chunks:
                if not done_mask[scan]:
                    off = scan * IMG_CHUNK_STRIDE
                    plen = min(IMG_CHUNK_STRIDE, total_bytes - off)
                    hdr = struct.pack(
                        "<IHHIIII",
                        SPK_UDP_MAGIC,
                        CMD_MEM_WRITE,
                        plen,
                        base_seq | (scan & 0xFFFF),
                        base_addr + off,
                        total_bytes,
                        off,
                    )
                    self.sock.sendto(hdr + mv[off : off + plen].tobytes(), self.target)
                    in_flight += 1
                    last_sent_idx = scan
                scan += 1
                # Keep 16-bit sequence index unambiguous inside window
                if (scan - cursor) >= 4096:
                    break

            t_deadline = time.perf_counter() + 0.04
            got = 0
            while got < in_flight and time.perf_counter() < t_deadline:
                try:
                    data, _ = self.sock.recvfrom(2048)
                except socket.timeout:
                    break
                if len(data) < 16:
                    continue
                mg, cmd, _plen, seq, addr = struct.unpack("<IHHII", data[:16])
                if mg == SPK_UDP_MAGIC and cmd == CMD_MEM_WRITE_ACK and (seq & 0x7FFF0000) == base_seq:
                    idx = (addr - base_addr) // IMG_CHUNK_STRIDE
                    if 0 <= idx < n_chunks and not done_mask[idx]:
                        done_mask[idx] = True
                        remaining -= 1
                        got += 1
            while cursor < n_chunks and done_mask[cursor]:
                cursor += 1
            _ = last_sent_idx

    def ensure_payloads_and_labels(self, payloads_dir: Path, host_labels: list[int], total_images: int) -> tuple[int, float]:
        """Spot-check 8 model payloads in DDR and stream any cold payloads + ground-truth labels over 1GbE."""
        t0 = time.perf_counter()
        staged_count = 0
        for fname, ddr_addr, exp_size in MODEL_PAYLOADS:
            fpath = payloads_dir / fname
            if not fpath.is_file():
                raise FileNotFoundError(f"Missing model payload file: {fpath}")
            raw = fpath.read_bytes()
            sz = len(raw)
            if exp_size > 0 and sz != exp_size:
                raise RuntimeError(f"Model payload size mismatch for {fpath}: {sz} != {exp_size}")
            if sz < 16 or (sz % 8) != 0:
                raise RuntimeError(f"Invalid model payload size for {fpath}: {sz}")

            # 3-point 16-byte probe over Ethernet (< 0.5 ms) to reuse warm DDR instantly
            mid = ((sz // 2) // 64) * 64
            tail = sz - 16
            warm = (
                self.read_ddr_bytes(ddr_addr, 16) == raw[:16]
                and self.read_ddr_bytes(ddr_addr + mid, 16) == raw[mid : mid + 16]
                and self.read_ddr_bytes(ddr_addr + tail, 16) == raw[tail : tail + 16]
            )
            if not warm:
                self.write_ddr_bytes(ddr_addr, raw)
                staged_count += 1

        if host_labels:
            lbl_cnt = min(len(host_labels), max(total_images, 50000))
            lbl_blob = struct.pack(f"<{lbl_cnt}H", *host_labels[:lbl_cnt])
            self.write_ddr_bytes(SPK_LABELS_DDR_ADDR, lbl_blob)

        return staged_count, (time.perf_counter() - t0)

    def _get_thread_tx_buf(self) -> tuple[bytearray, memoryview]:
        pair = getattr(self._tls, "pair", None)
        if pair is None:
            b = bytearray(16 + IMG_CHUNK_STRIDE)
            pair = (b, memoryview(b))
            self._tls.pair = pair
        return pair

    def _send_image_chunks(self, img_idx: int, img_mv: memoryview, missing_mask: tuple[int, int, int, int, int] | None = None) -> None:
        sendto = self.sock.sendto
        target = self.target
        pack_into = struct.pack_into
        tx_buf, tx_mv = self._get_thread_tx_buf()
        last_cid = IMG_CHUNKS_PER_IMAGE - 1
        if missing_mask is None:
            for cid in range(last_cid):
                off = cid * IMG_CHUNK_STRIDE
                pack_into("<IHHIHH", tx_buf, 0, SPK_UDP_MAGIC, CMD_IMG_CHUNK, IMG_CHUNK_STRIDE, img_idx, cid, 0)
                tx_mv[16 : 16 + IMG_CHUNK_STRIDE] = img_mv[off : off + IMG_CHUNK_STRIDE]
                sendto(tx_mv, target)
            off = last_cid * IMG_CHUNK_STRIDE
            pack_into("<IHHIHH", tx_buf, 0, SPK_UDP_MAGIC, CMD_IMG_CHUNK, IMG_LAST_CHUNK_BYTES, img_idx, last_cid, 1)
            tx_mv[16 : 16 + IMG_LAST_CHUNK_BYTES] = img_mv[off : off + IMG_LAST_CHUNK_BYTES]
            sendto(tx_mv[: 16 + IMG_LAST_CHUNK_BYTES], target)
        else:
            missing_cids: list[int] = []
            for cid in range(IMG_CHUNKS_PER_IMAGE):
                if ((missing_mask[cid >> 5] >> (cid & 31)) & 1) == 0:
                    missing_cids.append(cid)
            if not missing_cids:
                missing_cids = [last_cid]
            last_m = missing_cids[-1]
            for cid in missing_cids:
                off = cid * IMG_CHUNK_STRIDE
                plen = IMG_LAST_CHUNK_BYTES if cid == last_cid else IMG_CHUNK_STRIDE
                ack_req = 1 if cid == last_m else 0
                pack_into("<IHHIHH", tx_buf, 0, SPK_UDP_MAGIC, CMD_IMG_CHUNK, plen, img_idx, cid, ack_req)
                tx_mv[16 : 16 + plen] = img_mv[off : off + plen]
                sendto(tx_mv[: 16 + plen], target)

    def read_milestone_snapshot(self, count: int) -> tuple[int, int]:
        """Return exact (cum_hits, retire_cycles_u64) at image `count - 1` (`1 <= count <= MAX_RECORDED`)."""
        if count <= 0:
            return 0, 0
        idx = count - 1
        hits_b = self.read_ddr_bytes(SPK_CUMHITS_DDR_ADDR + idx * 4, 4)
        cyc_b = self.read_ddr_bytes(SPK_IMGCYC64_DDR_ADDR + idx * 8, 8)
        (hits,) = struct.unpack("<I", hits_b)
        (cyc64,) = struct.unpack("<Q", cyc_b)
        return hits, cyc64

    def read_pwr_header(self) -> PowerTelemHeader | None:
        """Read the live 64-byte INA226 + SYSMON telemetry header at 0x0F1B0000 (< 0.3 ms over 1GbE)."""
        raw = self.read_ddr_bytes(SPK_PWR_TELEM_DDR_ADDR, SPK_PWR_HDR_SIZE)
        return parse_pwr_hdr(raw)

    def read_pwr_telemetry_blob(self) -> tuple[PowerTelemHeader | None, bytes, list[dict]]:
        """Read back header + all committed 128-byte INA226 + SYSMON records over 1GbE."""
        hdr_bytes = self.read_ddr_bytes(SPK_PWR_TELEM_DDR_ADDR, SPK_PWR_HDR_SIZE)
        hdr = parse_pwr_hdr(hdr_bytes)
        if hdr is None:
            return None, hdr_bytes, []
        n_recs = min(hdr.count, hdr.max_records)
        if n_recs <= 0:
            return hdr, hdr_bytes, []
        rec_bytes = self.read_ddr_bytes(SPK_PWR_TELEM_DDR_ADDR + SPK_PWR_HDR_SIZE, n_recs * SPK_PWR_REC_SIZE)
        return hdr, hdr_bytes + rec_bytes, parse_pwr_records(rec_bytes)

    def stream_dataset_continuous(
        self,
        dataset: PackedDatasetReader,
        total_images: int,
        prefill_images: int,
        step_images: int,
        on_sweep_started: Callable[[BoardStatusAck], None],
        on_milestone: Callable[[int, int, int, BoardStatusAck], None],
    ) -> BoardStatusAck:
        """Stream all `total_images` continuously into the 1024-slot DDR ring buffer with zero starvation.

        Uses an async background packet-packer + 4 pure-sendto TX workers + dedicated Condition-driven RX thread
        so Python GIL / Winsock sendto() overhead never throttles 1GbE (sustains ~588 img/s = ~945 Mbps payload).
        """
        ack = self.hello_reset(total_images=total_images, prefill_images=prefill_images)
        session_id = ack.session_id

        sweep_announced = False
        next_milestone = min(step_images, total_images)
        last_reported = 0

        # Keep up to 896 images buffered ahead in the 1024-slot DDR ring (~2.2s cushion at 408 FPS!)
        max_ring_occupancy = RING_SLOTS - 128
        # Continuous sliding window: 14 images (2,002 pkts < 2,048 RX BDs & < 32-image assembly window) in flight
        max_in_flight_images = 14
        n_tx_workers = 6

        cond = threading.Condition()
        latest = [ack]
        stop_evt = threading.Event()
        packed_q: queue.Queue = queue.Queue(maxsize=96)
        tx_q: queue.Queue = queue.Queue()
        acked_cache: dict[int, list[bytes]] = {}
        packer_err: list[BaseException] = []

        def check_progress(cur_ack: BoardStatusAck) -> None:
            nonlocal sweep_announced, next_milestone, last_reported
            if not sweep_announced and (cur_ack.state >= 2 or cur_ack.write_seq >= min(prefill_images, total_images)):
                on_sweep_started(cur_ack)
                sweep_announced = True
            if cur_ack.pl_fault != 0 or cur_ack.state == 0xEE:
                raise RuntimeError(f"PL_RUNTIME_FAULT:0x{cur_ack.pl_fault:08x}@popped={cur_ack.popped_images}")
            while cur_ack.popped_images >= next_milestone and last_reported < total_images:
                rep_n = min(next_milestone, total_images)
                if cur_ack.popped_images == rep_n:
                    m_hits = cur_ack.top1_hits
                    m_cyc64 = cur_ack.latest_pl_cycles
                else:
                    m_hits, m_cyc64 = self.read_milestone_snapshot(rep_n)
                on_milestone(rep_n, m_hits, m_cyc64, cur_ack)
                last_reported = rep_n
                next_milestone += step_images
                if rep_n == total_images:
                    break

        def packer_loop() -> None:
            pack = struct.pack
            last_cid = IMG_CHUNKS_PER_IMAGE - 1
            try:
                for idx in range(total_images):
                    if stop_evt.is_set():
                        return
                    mv = dataset.get_image_view(idx)
                    pkts = [
                        pack("<IHHIHH", SPK_UDP_MAGIC, CMD_IMG_CHUNK, IMG_CHUNK_STRIDE, idx, cid, 0)
                        + bytes(mv[cid * IMG_CHUNK_STRIDE : (cid + 1) * IMG_CHUNK_STRIDE])
                        for cid in range(last_cid)
                    ]
                    off = last_cid * IMG_CHUNK_STRIDE
                    pkts.append(
                        pack("<IHHIHH", SPK_UDP_MAGIC, CMD_IMG_CHUNK, IMG_LAST_CHUNK_BYTES, idx, last_cid, 1)
                        + bytes(mv[off : off + IMG_LAST_CHUNK_BYTES])
                    )
                    while not stop_evt.is_set():
                        try:
                            packed_q.put((idx, pkts), timeout=0.05)
                            break
                        except queue.Full:
                            continue
            except BaseException as exc:
                packer_err.append(exc)
                stop_evt.set()
                with cond:
                    cond.notify_all()

        def rx_loop() -> None:
            self.sock.settimeout(0.005)
            while not stop_evt.is_set():
                try:
                    data, _ = self.sock.recvfrom(2048)
                    parsed = parse_status_ack(data)
                    if parsed is not None and parsed.session_id == session_id:
                        with cond:
                            c = latest[0]
                            if (
                                (parsed.write_seq > c.write_seq)
                                or (parsed.popped_images > c.popped_images)
                                or (parsed.state > c.state)
                                or (parsed.write_seq == c.write_seq and parsed.bmap0 != c.bmap0)
                            ):
                                latest[0] = parsed
                                cond.notify_all()
                except socket.timeout:
                    pass
                except OSError:
                    break

        def tx_worker() -> None:
            sendto = self.sock.sendto
            target = self.target
            last_cid = IMG_CHUNKS_PER_IMAGE - 1
            while not stop_evt.is_set():
                try:
                    item = tx_q.get(timeout=0.05)
                except queue.Empty:
                    continue
                if item is None:
                    break
                pkts, mmask = item
                if mmask is None:
                    for p in pkts:
                        sendto(p, target)
                else:
                    missing = [
                        cid for cid in range(IMG_CHUNKS_PER_IMAGE) if ((mmask[cid >> 5] >> (cid & 31)) & 1) == 0
                    ]
                    if not missing:
                        missing = [last_cid]
                    for i_m, cid in enumerate(missing):
                        if i_m == len(missing) - 1 and cid != last_cid:
                            b = bytearray(pkts[cid])
                            struct.pack_into("<H", b, 14, 1)
                            sendto(b, target)
                        else:
                            sendto(pkts[cid], target)

        pack_t = threading.Thread(target=packer_loop, daemon=True, name="spk_udp_pack")
        rx_t = threading.Thread(target=rx_loop, daemon=True, name="spk_udp_rx")
        tx_threads = [
            threading.Thread(target=tx_worker, daemon=True, name=f"spk_udp_tx_{i}") for i in range(n_tx_workers)
        ]
        pack_t.start()
        rx_t.start()
        for wt in tx_threads:
            wt.start()

        send_ahead_cursor = 0
        now0 = time.perf_counter()
        last_adv_t = now0
        last_wr_seq = ack.write_seq
        last_pop_seq = ack.popped_images
        last_wr_adv_t = now0
        last_query_t = now0
        query_pkt = struct.pack("<IHHI", SPK_UDP_MAGIC, CMD_QUERY_STATUS, 0, 0)

        try:
            while True:
                if packer_err:
                    raise packer_err[0]
                with cond:
                    ack = latest[0]

                if ack.write_seq > last_wr_seq:
                    for old_i in range(last_wr_seq, ack.write_seq):
                        acked_cache.pop(old_i, None)
                    last_wr_seq = ack.write_seq
                    last_wr_adv_t = time.perf_counter()
                    last_adv_t = last_wr_adv_t
                if ack.popped_images > last_pop_seq:
                    last_pop_seq = ack.popped_images
                    last_adv_t = time.perf_counter()

                check_progress(ack)
                if ack.state == 9:
                    break

                window_cap = min(
                    total_images,
                    ack.write_seq + max_in_flight_images,
                    ack.popped_images + max_ring_occupancy,
                )
                pushed = 0
                while send_ahead_cursor < window_cap:
                    if packer_err:
                        raise packer_err[0]
                    try:
                        idx, pkts = packed_q.get(timeout=0.05)
                    except queue.Empty:
                        continue
                    if idx != send_ahead_cursor:
                        raise RuntimeError(f"Packer index mismatch: got {idx}, expected {send_ahead_cursor}")
                    acked_cache[idx] = pkts
                    tx_q.put((pkts, None))
                    send_ahead_cursor += 1
                    pushed += 1

                if pushed == 0:
                    with cond:
                        c = latest[0]
                        if (
                            c.write_seq == ack.write_seq
                            and c.popped_images == ack.popped_images
                            and c.state == ack.state
                            and not packer_err
                        ):
                            cond.wait(timeout=0.010)
                        ack = latest[0]
                    now_t = time.perf_counter()
                    if (
                        ack.write_seq == last_wr_seq
                        and send_ahead_cursor > ack.write_seq
                        and (now_t - last_wr_adv_t) >= 0.018
                        and tx_q.empty()
                    ):
                        pkts = acked_cache.get(ack.write_seq)
                        if pkts is not None:
                            tx_q.put((pkts, ack.bmap0))
                            last_wr_adv_t = now_t
                    elif (
                        ack.write_seq >= total_images or (ack.write_seq - ack.popped_images) >= max_ring_occupancy
                    ) and (now_t - last_query_t) >= 0.015:
                        self.sock.sendto(query_pkt, self.target)
                        last_query_t = now_t

                    if (now_t - last_adv_t) > 30.0:
                        raise TimeoutError(
                            f"Gigabit Ethernet stream stalled for >30s: write_seq={ack.write_seq}, popped={ack.popped_images}, status=0x{ack.pl_status:08x}"
                        )
        finally:
            stop_evt.set()
            for _ in tx_threads:
                tx_q.put(None)
            for wt in tx_threads:
                wt.join(timeout=1.5)
            rx_t.join(timeout=1.5)
            pack_t.join(timeout=1.5)
            self.sock.settimeout(0.25)
            self._drain_pending_status()

        check_progress(ack)
        return ack
