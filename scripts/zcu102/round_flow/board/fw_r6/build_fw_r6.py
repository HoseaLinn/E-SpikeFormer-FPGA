#!/usr/bin/env python3
"""Compile ZCU102 A53 bare-metal TI INA226 PL7 steady-state power & quick-screen firmware."""

from __future__ import annotations

import os
import pathlib
import shutil
import subprocess
import sys

REPO = pathlib.Path(__file__).resolve().parents[5]
FW_DIR = pathlib.Path(__file__).resolve().parent
XSA_PATH = REPO / "sw/prebuilt/zcu102_system_300mhz.xsa"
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


def ensure_a53_bsp() -> tuple[pathlib.Path, pathlib.Path, pathlib.Path]:
    vitis_root = locate_vitis_root()
    vitis_bin = vitis_root / "bin" / ("vitis.bat" if os.name == "nt" else "vitis")
    BSP_ROOT.mkdir(parents=True, exist_ok=True)
    ws_dir = BSP_ROOT / "w"

    existing_lib = list(ws_dir.rglob("libxilstandalone.a"))
    existing_ld = list(FW_DIR.glob("lscript_a53.ld"))
    if existing_lib and existing_ld:
        for cand in existing_lib:
            if (cand.parent.parent / "libsrc/build_configs/gen_bsp/include").is_dir():
                return cand.parent.parent / "include", cand.parent, existing_ld[0]
        lib_dir = existing_lib[0].parent
        inc_dir = lib_dir.parent / "include"
        if inc_dir.is_dir():
            return inc_dir, lib_dir, existing_ld[0]

    if not XSA_PATH.is_file():
        raise FileNotFoundError(f"Missing hardware XSA: {XSA_PATH}")

    if ws_dir.exists():
        shutil.rmtree(ws_dir, ignore_errors=True)
    ws_dir.mkdir(parents=True, exist_ok=True)

    vpy = BSP_ROOT / "gen_vitis_bsp.py"
    vpy.write_text(
        f"""import vitis
client = vitis.create_client()
client.set_workspace(path=r"{ws_dir}")
plat = client.create_platform_component(
    name="p",
    hw_design=r"{XSA_PATH}",
    os="standalone",
    cpu="psu_cortexa53_0",
    domain_name="standalone_psu_cortexa53_0",
)
plat.build()
app = client.create_app_component(
    name="a",
    platform=r"{ws_dir / 'p/export/p/p.xpfm'}",
    domain="standalone_psu_cortexa53_0",
    template="hello_world",
)
vitis.dispose()
""",
        encoding="utf-8",
    )
    print("Generating standalone A53 BSP via Vitis 2025.1 ...", flush=True)
    proc = subprocess.run([str(vitis_bin), "-s", str(vpy)], capture_output=True, text=True)
    if proc.returncode != 0:
        print(proc.stdout, proc.stderr, flush=True)
        raise RuntimeError(f"Vitis BSP generation failed rc={proc.returncode}")

    libs = list(ws_dir.rglob("libxil.a"))
    lds = list(ws_dir.rglob("lscript.ld"))
    if not libs or not lds:
        raise RuntimeError(f"Missing libxil.a ({libs}) or lscript.ld ({lds}) under {ws_dir}")
    lib_dir = libs[0].parent
    inc_dir = lib_dir.parent / "include"
    ld_dst = FW_DIR / "lscript_a53.ld"
    shutil.copy2(lds[0], ld_dst)
    return inc_dir, lib_dir, ld_dst


def compile_elf(c_src: pathlib.Path, out_elf: pathlib.Path, inc_dir: pathlib.Path, lib_dir: pathlib.Path, ld_script: pathlib.Path) -> None:
    vitis_root = locate_vitis_root()
    gcc, sysroot = locate_aarch64_toolchain(vitis_root)
    iicps_src_dir = find_driver_src(vitis_root, "iicps")
    iicps_c_files = [
        str(iicps_src_dir / "xiicps.c"),
        str(iicps_src_dir / "xiicps_options.c"),
        str(iicps_src_dir / "xiicps_hw.c"),
        str(iicps_src_dir / "xiicps_master.c"),
        str(iicps_src_dir / "xiicps_intr.c"),
        str(iicps_src_dir / "xiicps_xfer.c"),
    ]
    bsp_dir = lib_dir.parent
    spec_file = bsp_dir / "Xilinx.spec"
    gen_inc = bsp_dir / "libsrc/build_configs/gen_bsp/include"
    cmd = [
        str(gcc),
        f"--sysroot={sysroot}",
        "-DSDT",
        f"-specs={spec_file}",
        "-O2",
        "-Wall",
        f"-I{FW_DIR}",
        f"-I{iicps_src_dir}",
        f"-I{gen_inc}",
        f"-I{inc_dir}",
        str(c_src),
        *iicps_c_files,
        f"-Wl,-T,{ld_script}",
        f"-L{lib_dir}",
        "-Wl,--start-group,-lxilstandalone,-lxil,-lxiltimer,-lgcc,-lc,-lm,--end-group",
        "-o",
        str(out_elf),
    ]
    print(f"Compiling {out_elf.name} ...", flush=True)
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode != 0:
        print(proc.stdout, proc.stderr, flush=True)
        raise RuntimeError(f"GCC failed for {c_src.name}")
    print(f"BUILT_OK {out_elf} ({out_elf.stat().st_size} bytes)", flush=True)


def main() -> int:
    inc_dir, lib_dir, ld_script = ensure_a53_bsp()
    compile_elf(FW_DIR / "quick_screen_r6.c", FW_DIR / "quick_screen_r6.elf", inc_dir, lib_dir, ld_script)
    compile_elf(FW_DIR / "steady_diag_v4_r6.c", FW_DIR / "steady_diag_v4_r6.elf", inc_dir, lib_dir, ld_script)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
