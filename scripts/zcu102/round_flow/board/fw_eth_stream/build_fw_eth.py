#!/usr/bin/env python3
"""Compile ZCU102 A53 bare-metal Gigabit Ethernet (GEM3) ring-buffer streaming firmware."""

from __future__ import annotations

import os
import pathlib
import shutil
import subprocess
import sys

REPO = pathlib.Path(__file__).resolve().parents[5]
FW_ETH_DIR = pathlib.Path(__file__).resolve().parent
FW_R6_DIR = FW_ETH_DIR.parent / "fw_r6"
BSP_ROOT = REPO / "local_builds/vws"


def locate_vitis_root() -> pathlib.Path:
    env_v = os.environ.get("XILINX_VITIS", "")
    which_v = shutil.which("vitis.bat") or shutil.which("vitis") or shutil.which("xsct.bat") or shutil.which("xsct")
    candidates = [
        pathlib.Path(env_v) if env_v else None,
        pathlib.Path(which_v).resolve().parent.parent if which_v else None,
        pathlib.Path(r"C:\Xilinx\2025.1\Vitis"),
        pathlib.Path(r"D:\Xilinx\2025.1\Vitis"),
        pathlib.Path(r"D:\App\Xilinx\Vitis_2025.1\2025.1\Vitis"),
        pathlib.Path("/tools/Xilinx/2025.1/Vitis"),
        pathlib.Path("/opt/Xilinx/2025.1/Vitis"),
    ]
    for c in candidates:
        if c and (c / "data/embeddedsw/XilinxProcessorIPLib/drivers").is_dir():
            return c
    raise FileNotFoundError("Could not locate Xilinx Vitis 2025.1 root; set XILINX_VITIS.")


def locate_aarch64_toolchain(vitis_root: pathlib.Path) -> tuple[pathlib.Path, pathlib.Path]:
    exe = "aarch64-none-elf-gcc.exe" if os.name == "nt" else "aarch64-none-elf-gcc"
    plat = "nt" if os.name == "nt" else "lin"
    gnu_base = vitis_root.parent / f"gnu/aarch64/{plat}/aarch64-none"
    gcc = gnu_base / "bin" / exe
    if not gcc.is_file():
        w = shutil.which(exe)
        if not w:
            raise FileNotFoundError(f"Could not locate {exe}; add Vitis GNU aarch64 toolchain to PATH.")
        gcc = pathlib.Path(w).resolve()
        gnu_base = gcc.parent.parent
    sysroot = gnu_base / "aarch64-xilinx-elf"
    return gcc, sysroot


def find_driver_src(vitis_root: pathlib.Path, prefix: str) -> pathlib.Path:
    drv_root = vitis_root / "data/embeddedsw/XilinxProcessorIPLib/drivers"
    matches = sorted(drv_root.glob(f"{prefix}_v*/src"))
    if not matches:
        raise FileNotFoundError(f"Driver '{prefix}' not found under {drv_root}")
    return matches[-1]


def find_bsp() -> tuple[pathlib.Path, pathlib.Path, pathlib.Path]:
    ws_dir = BSP_ROOT / "w"
    existing_lib = list(ws_dir.rglob("libxilstandalone.a"))
    if not existing_lib:
        sys.path.insert(0, str(FW_R6_DIR))
        import build_fw_r6  # type: ignore
        return build_fw_r6.ensure_a53_bsp()
    ld_script = FW_R6_DIR / "lscript_a53.ld"
    for cand in existing_lib:
        if (cand.parent.parent / "libsrc/build_configs/gen_bsp/include").is_dir():
            return cand.parent.parent / "include", cand.parent, ld_script
    lib_dir = existing_lib[0].parent
    return lib_dir.parent / "include", lib_dir, ld_script


def main() -> int:
    vitis_root = locate_vitis_root()
    gcc, sysroot = locate_aarch64_toolchain(vitis_root)
    emacps_src = find_driver_src(vitis_root, "emacps")
    iicps_src = find_driver_src(vitis_root, "iicps")

    inc_dir, lib_dir, ld_script = find_bsp()
    bsp_dir = lib_dir.parent
    spec_file = bsp_dir / "Xilinx.spec"
    gen_inc = bsp_dir / "libsrc/build_configs/gen_bsp/include"

    emac_c = [
        str(emacps_src / "xemacps.c"),
        str(emacps_src / "xemacps_bdring.c"),
        str(emacps_src / "xemacps_control.c"),
        str(emacps_src / "xemacps_hw.c"),
        str(emacps_src / "xemacps_intr.c"),
        str(emacps_src / "xemacps_pcs.c"),
    ]
    iic_c = [
        str(iicps_src / "xiicps.c"),
        str(iicps_src / "xiicps_options.c"),
        str(iicps_src / "xiicps_hw.c"),
        str(iicps_src / "xiicps_master.c"),
        str(iicps_src / "xiicps_intr.c"),
        str(iicps_src / "xiicps_xfer.c"),
    ]
    c_src = FW_ETH_DIR / "spikformer_eth_stream.c"
    out_elf = FW_ETH_DIR / "spikformer_eth_stream.elf"

    cmd = [
        str(gcc),
        f"--sysroot={sysroot}",
        "-DSDT",
        f"-specs={spec_file}",
        "-O2",
        "-Wall",
        f"-I{FW_ETH_DIR}",
        f"-I{FW_R6_DIR}",
        f"-I{emacps_src}",
        f"-I{iicps_src}",
        f"-I{gen_inc}",
        f"-I{inc_dir}",
        str(c_src),
        *emac_c,
        *iic_c,
        f"-Wl,-T,{ld_script}",
        f"-L{lib_dir}",
        "-Wl,--start-group,-lxilstandalone,-lxil,-lxiltimer,-lgcc,-lc,-lm,--end-group",
        "-o",
        str(out_elf),
    ]
    print("Compiling spikformer_eth_stream.elf ...", flush=True)
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.stdout:
        print(proc.stdout, flush=True)
    if proc.stderr:
        print(proc.stderr, flush=True)
    if proc.returncode != 0:
        raise RuntimeError(f"GCC failed rc={proc.returncode}")
    print(f"BUILT_OK {out_elf} ({out_elf.stat().st_size} bytes)", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
