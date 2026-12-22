<div align="center">

# e-spikeformer-fpga

**A `300.000 MHz` decoupled dual-engine FPGA accelerator for E-SpikeFormer (`W10A3`, `5.106M` parameters) on Xilinx ZCU102 — achieving `74.04%` ImageNet-1K Top-1 accuracy at `265.14 FPS` (`1,013.64 GOPS`), `119.53 GOPS/W` (`31.98 mJ/img`, `T_PL = 53.11 °C`) thermally-settled PL efficiency, and `0.753 GOPS/DSP` (`1,346 DSP48E2`).**

The **E-SpikeFormer** model originates from [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3), using `{0, 1, 2, 3, 4}` **`multi-spike`** activations trained via **Spike Firing Approximation (SFA)**.

English · [中文](README.zh.md)

[Hardware](#hardware-requirements) · [Structure](#repository-structure) · [Dataset Preparation](#dataset-preparation) · [Running on ZCU102](#running-on-xilinx-zcu102) · [Simulation & Build](#rtl-simulation--bitstream-rebuild) · [Performance](#performance) · [Architecture](#hardware-architecture)

</div>

<br>

| Quick facts | |
|---|---|
| Target Board & Clock | **Xilinx ZCU102** (`xczu9eg-ffvb1156-2-e`), **`300.000 MHz`** (`WNS = +0.007 ns`, `WHS = +0.010 ns`, `WPWS = +0.167 ns`, `0` failing endpoints, `0` severe DRCs) |
| Model & Precision | **E-SpikeFormer** ([Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3), `5.106M` params, `3.823 GOP/image`), **`W10A3`** (`10-bit` weight, `3-bit` SFA `multi-spike` activation `{0, 1, 2, 3, 4}`) |
| ImageNet-1K (50k) | **`37,020 / 50,000 = 74.04%` Top-1** (`100%` byte-exact match to golden SHA-256, `03:09` live 1GbE run, `0` starvation cycles) |
| PL Resource Utilization | **`181,815` LUTs** (`66.34%`) · **`255,475` FFs** (`46.61%`) · **`719` BRAM36** (`78.84%`) · **`1,346` DSP48E2** (`53.41%`) |
| Throughput & DSP Eff. | **`265.14 FPS` (`1,013.64 GOPS`, `3.77 ms/image`)** · **`0.753 GOPS/DSP`** (thermally-settled 12 rounds `R07–R18`, `2,304` windows, `T_PL = 53.11 °C`) |
| PL Power & Energy Eff. | **`8.480 W` (`119.53 GOPS/W`, `31.98 mJ/img`)** on-board `TI INA226` 7-rail PL at `53.11 °C` (`VCCINT`: `7.991 W`, `126.85 GOPS/W`; `PS+PL` 17-rail: `10.494 W`, `96.60 GOPS/W`); **`5.260 W` (`192.71 GOPS/W`)** Vivado simulated PL |
| Inference Modes | **Gigabit Ethernet streaming** (`python run_eth.py`) & **FAT32 SD card storage** (`python run_sd.py` / standalone `BOOT.BIN`) |

---

## Hardware Requirements

* **FPGA Board**: **Xilinx ZCU102** (`xczu9eg-ffvb1156-2-e`, Rev 1.0 or Rev 1.1) with on-board **4 GB 64-bit DDR4 SODIMM** (FSBL auto-detects x8/x16 SPD over I2C).
* **Boot Mode Switches (`SW6`)**: Set **`SW6[4:1] = 0000`** (JTAG mode, recommended) for `run_eth.py` / `run_sd.py`, or **`SW6[4:1] = 0101`** (SD mode) for standalone `BOOT.BIN` power-on boot.
* **Host PC & Toolchain (Windows or Linux)**:
  * **Pre-built bitstream board runs (`run_eth.py` / `run_sd.py`)**: Micro-USB cable to ZCU102 **`J83` (USB-JTAG)**, **Python ≥ 3.9** (standard library only), and **Xilinx Vitis `2025.1`** (or compatible Vitis providing `xsct`). If `xsct` is not in `PATH`, set `XSCT_BIN=/path/to/xsct` (or `XILINX_VITIS=/path/to/Vitis`).
  * **RTL simulation**: **Verilator ≥ 5.026** (native Linux or Windows + WSL, with `XILINX_VIVADO` pointing to Vivado's AXI simulation IP) **or** **Xilinx Vivado `2025.1` XSim** (native Windows or Linux).
  * **Bitstream & firmware rebuild**: **Xilinx Vivado `2025.1`** and **Vitis `2025.1`** (`VIVADO_BIN` / `XILINX_VIVADO` / `XILINX_VITIS` if not in `PATH`).
* **Gigabit Ethernet Mode (`run_eth.py`)**: CAT5e/CAT6 RJ45 cable connecting a wired host NIC directly to ZCU102 **RJ45 (`J73`)**.
* **SD Card Mode (`run_sd.py` / `BOOT.BIN`)**: **FAT32** SD card (≥ 16 GB) inserted into ZCU102 **`J100`**.

---

## Repository Structure

```text
E-SpikeFormer-FPGA/
├── bitstream/           # Pre-built 300.000 MHz bitstream (.bit), .hwh, standalone SD BOOT.BIN & manifest
├── rtl/                 # Synthesizable SystemVerilog / Verilog RTL (75 modules + filelist + LF SHA-256 sums)
├── weights/             # Pre-packed W10A3 weights, 50k ImageNet labels, canonical val ID map & golden stimuli
├── images/              # 10 raw sample ImageNet-1K validation JPEGs + 10-image packer & manifest
├── sw/                  # Bare-metal Cortex-A53 host source, pre-built FSBL / ELFs & ZCU102 XSA platform
├── sim/                 # Cycle-accurate 300 MHz fullchain testbench (Verilator / XSim) & Winograd unit test
├── scripts/             # Vivado 300 MHz build flow, 1GbE/SD board runners, firmware builders & dataset packer
├── run_eth.py           # Mode 1: Gigabit Ethernet 50,000-image inference & INA226 PL7 power launcher
├── run_sd.py            # Mode 2: SD-card 50,000-image inference & INA226 PL7 power launcher
├── requirements.txt     # Optional Python dependencies (numpy, Pillow) for packing raw ImageNet-1K JPEGs
├── LICENSE              # MIT License
├── README.md            # English documentation
└── README.zh.md         # Chinese documentation
```

---

## Project Contents

* **SystemVerilog RTL & Vivado `300.000 MHz` Sign-Off Flow ([`rtl/`](rtl/), [`scripts/zcu102/round_flow/`](scripts/zcu102/round_flow/))**: Complete decoupled dual-engine Zynq UltraScale+ MPSoC accelerator (`1,346 DSP48E2`) and timing-closure scripts with strict sign-off checks (`WNS ≥ 0`, `WHS ≥ 0`, `WPWS ≥ 0`, `0` routing errors, `0` severe DRCs).
* **Pre-Built Bitstream & Boot Image ([`bitstream/`](bitstream/))**: Ready-to-run `spikformer_zcu102_300mhz.bit` (`25.28 MiB`, `BUILD_ID=0x26122201`, supporting both 1GbE and SD modes), hardware handoff `spikformer_zcu102_300mhz.hwh`, and standalone `BOOT.BIN` (`25.61 MiB`).
* **Bare-Metal Cortex-A53 Firmware ([`sw/`](sw/), [`scripts/zcu102/round_flow/board/`](scripts/zcu102/round_flow/board/))**: Zero-OS-jitter A53 executables and rebuild scripts for `1000 Mbps` UDP ring streaming (`spikformer_eth_stream.elf`), FAT32 SD double-buffered inference (`spikformer_sd.elf`), and `TI INA226` 7-rail PL power measurement (`steady_diag_v4_r6.elf`).
* **Built-In Weights & Verification Stimuli ([`weights/`](weights/), [`images/`](images/))**: Pre-packed `W10A3` **E-SpikeFormer** weights (from [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3)), `50,000` validation labels (`labels.txt`), canonical validation ID order (`val_canonical_ids.txt`), 10-image golden stimuli (`campaign10.bin` / `golden_logits_q6.bin`), and 80-image steady-state power stimulus (`campaign64_plus16.bin`).

---

## Dataset Preparation

All model weights and ground-truth labels are already included in [`weights/`](weights/). Due to ImageNet-1K licensing, raw validation JPEGs are not bundled in Git; clone the repository and choose one of the workflows below:

```bash
git clone https://github.com/HoseaLinn/E-SpikeFormer-FPGA.git
cd E-SpikeFormer-FPGA
```

### 0. Zero-Dataset 10-Image Smoke Test (No ImageNet Download Required)

Before preparing all 50,000 images, you can verify JTAG, DDR4, 1GbE link, and bit-exact hardware inference immediately using the built-in `weights/campaign10.bin`:

```bash
python run_eth.py --images 10 --skip-power
```

### 1. Pack Raw ImageNet-1K Validation JPEGs (Any Path or Directory Layout)

Install the lightweight packing dependencies (`numpy`, `Pillow`):

```bash
pip install -r requirements.txt
```

[`scripts/dataset/pack_imagenet_val.py`](scripts/dataset/pack_imagenet_val.py) automatically recognizes **all standard ImageNet-1K validation directory layouts** and aligns images to the exact canonical sequence of [`weights/labels.txt`](weights/labels.txt) (using [`weights/imagenet_class_index.json`](weights/imagenet_class_index.json) and [`weights/val_canonical_ids.txt`](weights/val_canonical_ids.txt)):
* Standard PyTorch `ImageFolder` layout: `<ImageNet_dir>/val/<wnid>/ILSVRC2012_val_*.JPEG` (pass either `<ImageNet_dir>` or `<ImageNet_dir>/val`).
* Official raw `ILSVRC2012_img_val.tar` flat extraction: `<dir>/ILSVRC2012_val_00000001.JPEG .. ILSVRC2012_val_00050000.JPEG` (automatically reordered to match `weights/labels.txt` without running `valprep.sh`).

> **Disk space & resume**: Each packed 50,000-image layout occupies **`~9.35 GiB`** (`50,000 × 200,704 B`; `--mode both` requires `~18.7 GiB`). Packing automatically resumes if interrupted; pass `--overwrite` to rebuild.

* **Pack to the default repository paths** (`local_datasets/imagenet50k_chunks/` and/or `local_datasets/sd_card_fat32/`):
  ```bash
  # Ethernet streaming chunks only (~9.35 GiB)
  python scripts/dataset/pack_imagenet_val.py --imagenet-val "/path/to/ImageNet/val" --mode eth

  # Both Ethernet chunks and FAT32 SD card tree (~18.7 GiB)
  python scripts/dataset/pack_imagenet_val.py --imagenet-val "/path/to/ImageNet/val" --mode both
  ```
* **Store packed datasets at any custom external path** (e.g., another drive or directly onto your mounted FAT32 SD card):
  ```bash
  python scripts/dataset/pack_imagenet_val.py \
    --imagenet-val "/data/ImageNet_2012/val" \
    --mode both \
    --out-dir "/mnt/ssd/espikformer_chunks" \
    --sd-out "/media/user/ZCU102_SD"
  ```
* **Re-stage an SD card from already-packed chunks** (no JPEG re-decoding):
  ```bash
  python scripts/dataset/pack_imagenet_val.py --from-chunks "/mnt/ssd/espikformer_chunks" --sd-out "/media/user/ZCU102_SD"
  ```
* **Python vs. MATLAB preprocessing backend**:
  * `--backend python` (**default**, multi-process Pillow+NumPy): finishes 50,000 images in a few minutes with no MATLAB needed, achieving **`~74.0%` Top-1** (Pillow bicubic differs from MATLAB `imresize` on ~0.03% of pixels by 1 LSB, so `Golden SHA-256` reports `DIFF` while the run succeeds cleanly with exit code `0`).
  * `--backend matlab` (**optional**, requires MATLAB + Image Processing Toolbox): runs a single batched MATLAB session (auto-handling the CMYK JPEG `ILSVRC2012_val_00019877.JPEG` via Pillow) to reproduce the **`100%` byte-exact Golden SHA-256** (`37,020 / 50,000 = 74.04%`).

### 2. Using a Packed Dataset Located at Any Custom Path

`run_eth.py` resolves packed `.bin` chunks (pass the **packed `.bin` directory**, not raw JPEGs) in the following priority order:

1. **CLI flag**:
   ```bash
   python run_eth.py --dataset-dir "/mnt/ssd/espikformer_chunks"
   ```
2. **Environment variable** (avoids repeating `--dataset-dir` on every run):
   ```powershell
   # Windows PowerShell
   $env:SPIKFORMER_DATASET_DIR = "E:\espikformer_chunks"
   python run_eth.py
   ```
   ```bash
   # Linux / macOS
   export SPIKFORMER_DATASET_DIR="/mnt/ssd/espikformer_chunks"
   python3 run_eth.py
   ```
3. **Default repository path**: `local_datasets/imagenet50k_chunks/` (auto-detected when packed with default `--out-dir`).
4. **≤ 10-image fallback**: `weights/campaign10.bin` when `--images <= 10` (and no explicit `--dataset-dir` is given).

For **SD Card Mode**, format a ≥ 16 GB SD card as **FAT32** (on Windows, cards > 32 GB require a third-party FAT32 formatter such as Rufus/GUIFormat), copy all files inside `local_datasets/sd_card_fat32/` (`BOOT.BIN`, `PAYLOAD/`, `IMAGES/`, `TOOLS/`) to the SD card root, and insert it into ZCU102 `J100`.

---

## Running on Xilinx ZCU102

### **Mode 1: Gigabit Ethernet Image Streaming (`run_eth.py`)**

Streams all `50,000` images from the host PC over Gigabit Ethernet (`J73`) into a `1,024`-slot DDR4 ring buffer in a single uninterrupted pipeline (**`03:09`**, **`0`** starvation cycles).

1. Connect **USB-JTAG (`J83`)** and **RJ45 Ethernet (`J73`)**, set `SW6[4:1] = 0000`, power on **ZCU102** (`SW1`), and run:
   ```bash
   python run_eth.py
   ```
2. Quick subset check (e.g., `5,000` images without power measurement):
   ```bash
   python run_eth.py --images 5000 --skip-power
   ```
3. **Thermally-settled 12-round INA226 power benchmark (`2,304` validated steady-state windows)**:
   ```bash
   python -B scripts/zcu102/round_flow/board/run_12rounds_power.py \
     --bit bitstream/spikformer_zcu102_300mhz.bit \
     --build-id 0x26122201 \
     --out-dir results/power_12r
   ```
4. **Cross-platform network tips (Windows / Linux / Multi-NIC / Firewall)**:
   * **Windows**: Direct PC↔ZCU102 Ethernet automatically negotiates link-local APIPA (`169.254.x.y`); `run_eth.py` prioritizes link-local wired adapters automatically.
   * **Linux**: Direct-attached Ethernet normally does not auto-assign APIPA — configure a static IP on the ZCU102 NIC first, then run:
     ```bash
     sudo ip addr add 192.168.102.1/24 dev <eth_iface>
     sudo ip link set <eth_iface> up
     python3 run_eth.py --pc-ip 192.168.102.1 --board-ip 192.168.102.10
     ```
   * **Multi-NIC hosts**: Pass `--pc-ip <host_ip> --board-ip <board_ip>` to pin the exact NIC connected to ZCU102 `J73`.
   * **Firewall**: Allow UDP port `9999` (or pass `--udp-port <port>`) if Windows Defender Firewall / `ufw` drops board reply packets.
   * **Custom bitstream / version inspection**: Run `python run_eth.py --list-versions` to inspect registered bitstreams, or `python run_eth.py --bit /path/to/custom.bit` to test a locally rebuilt bitstream (`--build-id auto`).

### **Mode 2: SD Card Image Storage (`run_sd.py` & `BOOT.BIN`)**

Uses the exact same `spikformer_zcu102_300mhz.bit` bitstream to read pre-packed validation chunks (`/IMAGES/C0000.BIN..C4999.BIN`) directly from the on-board FAT32 SD card (`J100`):

* **JTAG Run with Live Progress & PL Power Report**: Insert the prepared FAT32 SD card into `J100`, connect **USB-JTAG (`J83`)**, power on ZCU102, and run:
  ```bash
  python run_sd.py
  ```
* **Standalone SD Boot (No Host PC Required)**: Ensure `/BOOT.BIN` (from [`bitstream/BOOT.BIN`](bitstream/BOOT.BIN)), `/PAYLOAD/*.BIN`, `/IMAGES/C0000.BIN..C4999.BIN`, and `/TOOLS/LABELS.TXT` are on the FAT32 SD card, set `SW6[4:1] = 0101`, and power on. Predictions are written to `/RESULTS.TXT`.

---

## RTL Simulation & Bitstream Rebuild

All build and simulation scripts resolve Xilinx tools via `PATH` or environment variables (`XILINX_VIVADO`, `VIVADO_BIN`, `XILINX_VITIS`, `XSCT_BIN`) with no machine-specific paths required.

### **1. Cycle-Accurate 300 MHz RTL Simulation (10-Image Golden Q6 Oracle)**

* **Verilator (recommended — fastest on Linux or Windows + WSL, requires Verilator ≥ 5.026)**:
  ```bash
  # Full 10-image cycle-accurate verification with RTL assertions + delayed BUFGCE modeling
  python sim/run_verilator.py --images 10 --asserts --delayed-ce --jobs 8

  # Fast standalone Winograd paired-tile unit test (4,096 outputs vs scalar MAC oracle)
  python sim/run_verilator.py --tile-test --jobs 8
  ```
  Verified 10-image output:
  ```text
  [PASS]    Dual_Engine (300 MHz): 1,123,915.1 cyc/img | 266.92 FPS | 1,020.48 GOPS | ovlp=92.9% | logits=10000/10000 EXACT
  ```
* **Vivado XSim (native Windows or Linux, no Verilator required)**:
  ```bash
  python -B scripts/zcu102/round_flow/run_vivado_fullchain_xsim.py --images 10 --asserts
  ```

### **2. Full `300.000 MHz` Bitstream & Firmware Rebuild (`Vivado / Vitis 2025.1`)**

```bash
# Re-synthesize, place, route, close timing & generate signed-off 300.000 MHz .bit from RTL
python -B scripts/zcu102/round_flow/run_round_fast_e2e.py --round-tag zcu102_300mhz --build-id 0x26122201 --build-only

# Optional: rebuild bare-metal Cortex-A53 power & Ethernet streaming ELF firmware (requires Vitis 2025.1)
python -B scripts/zcu102/round_flow/board/fw_r6/build_fw_r6.py
python -B scripts/zcu102/round_flow/board/fw_eth_stream/build_fw_eth.py
```

---

## Performance

> **Unified On-Board Benchmark Basis**: All headline throughput, power, energy-efficiency, and per-image energy numbers below are determined from the **thermally-settled 12-round measurement (`R07–R18`, `2,304` validated steady-state windows across `61,440` inferences, mean on-chip PL junction temperature `53.11 °C` via `PL SYSMON`, excluding `R01–R06` thermal warm-up)** using the on-board `TI INA226` PMBus power monitors.

| Metric | Signed-Off / Measured Value | Basis |
| ------ | --------------------------- | ----- |
| **Device & Clock** | Xilinx ZCU102 (`xczu9eg-ffvb1156-2-e`), **`300.000 MHz`** | `0.200 ns` root input jitter |
| **Vivado `2025.1` Timing Sign-Off** | **`WNS = +0.007 ns`**, **`TNS = 0.000 ns`** (`0 / 876,454`) · **`WHS = +0.010 ns`**, **`THS = 0.000 ns`** (`0 / 876,454`) · **`WPWS = +0.167 ns`** (`0 / 279,084`) | `0` severe DRCs, `0` routing errors |
| **PL Resource Utilization** | **`181,815` LUTs** (`66.34%`) · **`255,475` FFs** (`46.61%`) · **`719` BRAM36** (`78.84%`) · **`1,346` DSP48E2** (`53.41%`) | Post-route utilization |
| **ImageNet-1K (50,000 Images)** | **`37,020 / 50,000 = 74.04%` Top-1** · **`Golden SHA-256 = PASS`** | Live `1 × 50,000` 1GbE stream (`03:09`, `STARVE = 0`, `FAULT = 0x0`) |
| **Steady-State Throughput** | **`1,131,496.8 cycles/img`** → **`265.14 FPS`** (**`1,013.64 GOPS`**, `3.77 ms/img`) | Thermally-settled 12 rounds (`R07–R18`, `3.823 GOP/img`) |
| **DSP Compute Efficiency** | **`0.753 GOPS/DSP`** | `1,013.64 GOPS / 1,346 DSP48E2` |
| **On-Chip Junction Temp (`SYSMON`)** | **`53.11 °C` (PL)** / **`53.42 °C` (PS)** | Thermally-settled 12 rounds (`R07–R18`) |
| **PL 7-Rail Power (`TI INA226`)** | **`8.480 W`** (`31.98 mJ/img`) | Thermally-settled 12 rounds (`R07–R18`) |
| **PL 7-Rail Energy Efficiency** | **`119.53 GOPS/W`** | Thermally-settled 12 rounds (`R07–R18`) |
| **Core Rail `VCCINT` Power / Eff.** | **`7.991 W`** → **`126.85 GOPS/W`** (`30.14 mJ/img`) | Thermally-settled 12 rounds (`R07–R18`) |
| **Full `PS+PL` 17-Rail Power / Eff.** | **`10.494 W`** → **`96.60 GOPS/W`** (18 rails incl. `VCC3V3`: `10.518 W`) | Thermally-settled 12 rounds (`R07–R18`) |
| **Vivado `2025.1` Simulated Power** | **`5.260 W` PL** (`4.604 W` dyn + `0.656 W` stat) → **`192.71 GOPS/W`** (`7.575 W` total chip) | Post-route vectorless estimate |
| **10-Image Cycle-Accurate RTL Sim** | **`1,123,915.1 cycles/img`** → **`266.92 FPS`** (**`1,020.48 GOPS`**), **`92.9%`** overlap | `10,000 / 10,000` Q6 logits bit-exact |

### **PL 7-Rail Breakdown (Thermally-Settled 12 Rounds `R07–R18`, `T_PL = 53.11 °C`)**

| `VCCINT` | `VCCAUX` | `VCCBRAM` | `MGTAVCC` | `MGTAVTT` | `VCC1V2` | `VADJ_FMC` | **Total PL 7-Rail** |
|---:|---:|---:|---:|---:|---:|---:|---:|
| `7.9909 W` | `0.3776 W` | `0.0533 W` | `0.0210 W` | `0.0208 W` | `0.0164 W` | `0.0001 W` | **`8.4800 W`** |

### **Verified 50,000-Image Full-Dataset 1GbE Stream Report (`python run_eth.py --skip-power`)**

```text
========================================================================================
  E-SpikeFormer ZCU102 On-Board Inference & Circuit Performance Report [1GbE Stream]
----------------------------------------------------------------------------------------
  Experiment Time     : 2026-12-22 08:45:22 - 08:48:58 (all 03:37, run 03:09)
  Circuit Version     : zcu102_300mhz (ZCU102 300.000 MHz Decoupled Dual-Engine, 1,346 DSP)
  Hardware Registers  : BUILD_ID=0x26122201 | VER=0x56355032 ("V5P2") | CLK=300.000 MHz
  Bitstream File      : spikformer_zcu102_300mhz.bit (SHA256: 07c62202..c225acf3)
  Transport Mode      : 1000 Mbps RJ45 (GEM3) | 1024-Slot DDR4 Ring (1 x 50,000 stream)
  Stream Diagnostics  : STARVE_CYCLES = 0 | RESULT_BP = 0 | FAULT = 0x00000000
----------------------------------------------------------------------------------------
  Top-1 Accuracy      : 37,020 / 50,000 (74.04%) | Index Sequence Exact = True
  Golden SHA-256      : PASS (100% byte-exact match: 1f8578ca6eb17e41...970c0926)
----------------------------------------------------------------------------------------
  End-to-End Cycles   : 1,131,447.9 cycles/img (265.147 FPS / 1013.68 GOPS, 50,000 imgs)
  Steady-State Cycles : 1,131,428.2 cycles/img (265.152 FPS / 1013.70 GOPS, interior)
========================================================================================
```

*(The live 50,000-image 1GbE steady-state cycle count `1,131,428.2 cycles/img` agrees with the 12-round thermally-settled window `1,131,496.8 cycles/img` within `0.006%`.)*

---

## Hardware Architecture

1. **SFA-Trained `W10A3` `Multi-Spike` Quantization & Threshold Fusion**: Operates directly on `{0, 1, 2, 3, 4}` `multi-spike` integer activations trained via **Spike Firing Approximation (SFA)**, fusing `BatchNorm` and spike thresholds into integer comparators with zero floating-point, `Softmax`, `LayerNorm`, or `GeLU` hardware.
2. **Decoupled Dual-Engine Cross-Image Pipeline (`92.9%` Overlap)**: Statically decouples the Conv array (`STATIC_SHARED_ARRAY = 1`) from the Transformer fabric across dual-context buffers so Image $k$'s Transformer stages and Image $k+1$'s Conv stages execute concurrently with zero dynamic borrowing stalls.
3. **Paired-Tile `Multi-Spike` 2D Winograd $F(2\times2, 3\times3)$ Conv Array (`744 DSP48E2`)**: Allocates `4 clusters × 6 PEs × 31 DSPs` (with the 32nd lane mapped to LUT fabric) to pair Winograd tiles and dual spatial positions per `DSP48E2`, holding weight inputs steady on zero `multi-spike` factors.
4. **Hybrid DSP/LUT Transformer Private Linear Fabric & 8-Lane Attention (`504 DSP48E2`)**: Splits two spatial Transformer lanes (`2 × 252 DSP48E2`) between dual-packed `DSP48E2` lanes and `LUT6_2`/`CARRY8` shift-add arithmetic tailored to `{0..4}` `multi-spike` operands, coupled with 8-lane parallel spike-driven self-attention and resident on-chip weight banks.
5. **Packed RGB Stem (`84 DSP48E2`) & 7-Branch `BUFGCE` Clock Gating**: Combines a tap-4 row-streaming phase-morphing RGB stem (`+14` auxiliary DSPs → **`1,346 DSP48E2`** total) with 7 parallel `MMCM`-sourced `BUFGCE` clock domains (balanced `CLOCK_DELAY_GROUP`) and lossless SDP BRAM write-enable promotion.
6. **Dual-Mode `1,024`-Slot DDR4 Ring & SD Shell**: Supports credit-gated zero-bubble Gigabit Ethernet ring streaming (`N = 50,000`) and `10`-image chunked FAT32 SD-card inference on a single signed-off bitstream.

---

## License & Acknowledgements

Released under the [MIT License](LICENSE).

* **Man Yao et al. (*E-SpikeFormer* / [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3), BICLab)** — open-source origin of our **E-SpikeFormer** model and **Spike Firing Approximation (SFA)** `multi-spike` training method.
* **[llama-fpga](https://github.com/adamgallas/llama-fpga)** & **[text-to-collage](https://github.com/ChefZihengChen/text-to-collage)** — README structure and bilingual switcher inspiration.
* **Xilinx Vivado / Vitis** — RTL simulation, `UltraScale+` implementation, and bare-metal MPSoC toolchains.
