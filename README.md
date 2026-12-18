<div align="center">

# E-SpikeFormer-FPGA

**A `300.000 MHz` FPGA accelerator for E-SpikeFormer (`W10A3`, `5.106M` parameters) on Xilinx ZCU102 — achieving `74.04%` ImageNet-1K Top-1 accuracy at `238.80–239.27 FPS` (`912.95–914.76 GOPS`).**

The **E-SpikeFormer** model originates from [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3), using `{0, 1, 2, 3, 4}` **`multi-spike`** activations trained via **Spike Firing Approximation (SFA)**.

English · [中文](README.zh.md)

[Hardware](#hardware-requirements) · [Structure](#repository-structure) · [Contents](#project-contents) · [Running on ZCU102](#running-on-xilinx-zcu102) · [Performance](#performance) · [Architecture](#hardware-architecture)

</div>

<br>

| Quick facts | |
|---|---|
| Target Board | **Xilinx ZCU102** (`xczu9eg-ffvb1156-2-e`), **`300.000 MHz`** (`WNS = +0.010 ns`, `WHS = +0.010 ns`) |
| Model & Precision | **E-SpikeFormer** ([Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3), `5.106M` params, `3.823 GOP/image`), **`W10A3`** (`10-bit` weight, `3-bit` SFA `multi-spike` activation `{0, 1, 2, 3, 4}`) |
| ImageNet-1K (50k) | **`37,020 / 50,000 = 74.04%` Top-1** (100% byte-exact match to golden reference) |
| Inference Modes | **Gigabit Ethernet streaming** (`python run_eth.py`) & **SD card storage** (`python run_sd.py` / `BOOT.BIN`) |
| Throughput | **`239.27 FPS` (`914.76 GOPS`)** steady-state; **`238.80 FPS` (`912.95 GOPS`)** live `50,000`-image 1GbE run (`03:29`) |
| PL Power & Efficiency | **`8.350 W` (`109.33–109.55 GOPS/W`)** on-board `TI INA226` PL; **`5.476 W` (`167.05 GOPS/W`)** Vivado simulated PL |

---

## Hardware Requirements

* **FPGA Board**: **Xilinx ZCU102** (`xczu9eg-ffvb1156-2-e`) with on-board **4 GB 64-bit DDR4 SODIMM**.
* **JTAG & Toolchain**: Micro-USB cable connected to ZCU102 **`J83` (USB-JTAG)** and **Xilinx Vivado / Vitis `2025.1`** (`xsct`) on the host PC.
* **Gigabit Ethernet Mode (`run_eth.py`)**: CAT5e/CAT6 RJ45 cable connecting the host PC wired NIC to ZCU102 **RJ45 (`J73`)**.
* **SD Card Mode (`run_sd.py` / `BOOT.BIN`)**: FAT32 SD card (≥ 16 GB) inserted into ZCU102 **`J100`**.

---

## Repository Structure

```text
E-SpikeFormer-FPGA/
├── bitstream/           # Pre-built 300.000 MHz bitstream (.bit), standalone SD BOOT.BIN & version registry
├── rtl/                 # Synthesizable SystemVerilog / Verilog RTL modules
├── weights/             # Pre-packed W10A3 weights, 50,000 ImageNet-1K labels & golden verification stimuli
├── sw/                  # Bare-metal Cortex-A53 SD firmware source & pre-built FSBL / ELFs
├── sim/                 # Cycle-accurate 300 MHz fullchain RTL testbench (Vivado XSim)
├── scripts/             # Vivado 300 MHz build flow, 1GbE/SD board runners & ImageNet-1K packer
├── run_eth.py           # Mode 1: Gigabit Ethernet 50,000-image inference & PL power launcher
├── run_sd.py            # Mode 2: SD-card 50,000-image inference & PL power launcher
├── requirements.txt     # Optional Python dependencies for raw ImageNet-1K JPEG packing
├── README.md            # English documentation
└── README.zh.md         # Chinese documentation
```

---

## Project Contents

* **SystemVerilog RTL & Vivado `300.000 MHz` Flow ([`rtl/`](rtl/), [`scripts/zcu102/round_flow/`](scripts/zcu102/round_flow/))**: Complete Zynq UltraScale+ MPSoC accelerator design and timing-closure scripts with strict sign-off checks (`WNS ≥ 0`, `WHS ≥ 0`, `0` severe DRCs).
* **Pre-Built Bitstream & Boot Image ([`bitstream/`](bitstream/))**: Ready-to-run `spikformer_300mhz_r10s_26120901.bit` (`25.28 MiB`, supporting both Ethernet and SD modes) and standalone `BOOT.BIN` (`25.61 MiB`).
* **Bare-Metal Cortex-A53 Firmware ([`sw/`](sw/), [`scripts/zcu102/round_flow/board/`](scripts/zcu102/round_flow/board/))**: Zero-OS-jitter A53 executables for `1000 Mbps` UDP ring streaming, FAT32 SD double-buffered reading, and `TI INA226` PL power measurement.
* **Built-In Weights & Dataset Packer ([`weights/`](weights/), [`scripts/dataset/pack_imagenet_val.py`](scripts/dataset/pack_imagenet_val.py))**: Pre-packed `W10A3` **E-SpikeFormer** weights (from [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3)) and `50,000` validation labels are included directly in [`weights/`](weights/). Pack raw ImageNet-1K validation JPEGs for Ethernet (`local_datasets/imagenet50k_chunks/`) and/or FAT32 SD card (`local_datasets/sd_card_fat32/`) via:
  ```powershell
  python scripts/dataset/pack_imagenet_val.py --imagenet-val <path_to_ImageNet_val> --mode both
  ```

---

## Running on Xilinx ZCU102

### **Mode 1: Gigabit Ethernet Image Streaming (`run_eth.py`)**

Streams all `50,000` images from the host PC over Gigabit Ethernet (`J73`) into a `1,024`-slot DDR4 ring buffer in a single uninterrupted pipeline (`03:29`, `0` starvation cycles).

1. Connect **USB-JTAG (`J83`)** and **RJ45 Ethernet (`J73`)**, power on **ZCU102** (`SW1`), and run:
   ```powershell
   python run_eth.py
   ```
2. Quick subset check (e.g., `5,000` images without power measurement):
   ```powershell
   python run_eth.py --images 5000 --skip-power
   ```

### **Mode 2: SD Card Image Storage (`run_sd.py` & `BOOT.BIN`)**

Reads pre-packed validation chunks (`/IMAGES/C0000.BIN..C4999.BIN`) directly from the on-board FAT32 SD card (`J100`) using the same bitstream:

* **JTAG Run with Live Progress & PL Power Report**: Insert the prepared FAT32 SD card into `J100`, connect **USB-JTAG (`J83`)**, power on ZCU102, and run:
  ```powershell
  python run_sd.py
  ```
* **Standalone SD Boot (No Host PC Required)**: Ensure `/BOOT.BIN` (from [`bitstream/BOOT.BIN`](bitstream/BOOT.BIN)), `/PAYLOAD/*.BIN`, `/IMAGES/C0000.BIN..C4999.BIN`, and `/TOOLS/LABELS.TXT` are on the FAT32 SD card, set `SW6[4:1] = 0101`, and power on. Predictions are written to `/RESULTS.TXT`.

### **RTL Simulation & Bitstream Build (`Vivado 2025.1`)**

```powershell
# 10-image cycle-accurate fullchain RTL simulation (Vivado XSim)
python -B scripts/zcu102/round_flow/run_vivado_fullchain_xsim.py --images 10

# Full 300.000 MHz synthesis, place-and-route & sign-off bitstream generation
python -B scripts/zcu102/round_flow/run_round_fast_e2e.py --round-tag r10s_26120901 --build-id 0x26120901 --build-only
```

---

## Performance

| Metric | Measured / Signed-Off Value |
| ------ | --------------------------- |
| **Device & Clock** | Xilinx ZCU102 (`xczu9eg-ffvb1156-2-e`), **`300.000 MHz`** (`WNS = +0.010 ns`, `WHS = +0.010 ns`) |
| **PL Resource Utilization** | **`160,029` LUTs** (`58.39%`) · **`219,510` FFs** (`40.04%`) · **`700` BRAM36** (`76.75%`) · **`2,114` DSP48E2** (`83.89%`) |
| **ImageNet-1K (50,000 Images)** | **`37,020 / 50,000 = 74.04%` Top-1** (100% byte-exact match to golden SHA-256) |
| **Steady-State Performance** | **`1,253,803.2 cycles/image`** → **`239.27 FPS`** (**`914.76 GOPS`**, `3.823 GOP/image`) |
| **Gigabit Ethernet Mode (`run_eth.py`)** | **`1,256,281.4 cycles/image`** → **`238.80 FPS` (`912.95 GOPS`)**, `50,000` images in **`03:29`** |
| **SD Card Mode (`run_sd.py`)** | **`1,342,728.9 cycles/image`** → **`223.43 FPS` (`854.13 GOPS`)** (`5,000 × 10`-image batches) |
| **PL Power & Energy Efficiency** | **`8.350 ± 0.054 W` → `109.33–109.55 GOPS/W`** (on-board `TI INA226` PL); **`5.476 W` → `167.05 GOPS/W`** (Vivado PL) |

### **Live 50,000-Image Gigabit Ethernet Run (`python run_eth.py`)**

```text
[Stage 1/4] PL verified: BUILD=0x26120901 | VER=0x56355032 | CLK=300.000 MHz | RING=STRM
[Stage 1/4] ZCU102 1GbE ready: 1000 Mbps full-duplex (PHY=12, IP=169.254.102.10:9999)
----------------------------------------------------------------------------------------
  Progress [Done / Total]   Cumulative Top-1 Acc    PL Throughput (300MHz)       Elapsed
----------------------------------------------------------------------------------------
    0.0% [    0 / 50000]        0/0     (   --  )       -- FPS /     -- GOPS       00:00
   10.0% [ 5000 / 50000]     3994/5000  ( 79.88%)   238.76 FPS / 912.80 GOPS       00:21
   20.0% [10000 / 50000]     7984/10000 ( 79.84%)   238.74 FPS / 912.73 GOPS       00:42
   30.0% [15000 / 50000]    11927/15000 ( 79.51%)   238.73 FPS / 912.70 GOPS       01:03
   40.0% [20000 / 50000]    15968/20000 ( 79.84%)   238.75 FPS / 912.77 GOPS       01:24
   50.0% [25000 / 50000]    19356/25000 ( 77.42%)   238.77 FPS / 912.83 GOPS       01:45
   60.0% [30000 / 50000]    22923/30000 ( 76.41%)   238.78 FPS / 912.86 GOPS       02:06
   70.0% [35000 / 50000]    26370/35000 ( 75.34%)   238.78 FPS / 912.90 GOPS       02:27
   80.0% [40000 / 50000]    29838/40000 ( 74.59%)   238.79 FPS / 912.92 GOPS       02:48
   90.0% [45000 / 50000]    33280/45000 ( 73.96%)   238.79 FPS / 912.93 GOPS       03:08
  100.0% [50000 / 50000]    37020/50000 ( 74.04%)   238.80 FPS / 912.95 GOPS       03:29
----------------------------------------------------------------------------------------
[Stage 4/4] Evaluation complete; generating circuit performance report:
========================================================================================
  E-SpikeFormer ZCU102 On-Board Inference & Circuit Performance Report [1GbE Stream]
----------------------------------------------------------------------------------------
  Experiment Time     : 2026-12-13 01:18:04 - 01:23:12 (all 05:08, run 03:29, pwr 01:26)
  Circuit Version     : r10s (R10s 300.000 MHz Dual-Mode, 1GbE Ring & SD, WNS=+0.010ns)
  Hardware Registers  : BUILD_ID=0x26120901 | VER=0x56355032 ("V5P2") | CLK=300.000 MHz
  Bitstream File      : spikformer_300mhz_r10s_26120901.bit (SHA256: 21aa767e..59d7b7b1)
  Transport Mode      : 1000 Mbps RJ45 (GEM3) | 1024-Slot DDR4 Ring (1 x 50,000 stream)
  Stream Diagnostics  : STARVE_CYCLES = 0 | RESULT_BP = 0 | FAULT = 0x00000000
----------------------------------------------------------------------------------------
  Top-1 Accuracy      : 37,020 / 50,000 (74.04%) | Index Sequence Exact = True
  Golden SHA-256      : PASS (100% byte-exact match: 1f8578ca6eb17e41...970c0926)
----------------------------------------------------------------------------------------
  End-to-End Cycles   : 1,256,281.4 cycles/img (238.800 FPS / 912.95 GOPS, 50,000 imgs)
  Steady-State Cycles : 1,253,803.2 cycles/img (239.272 FPS / 914.76 GOPS, interior)
  Measured PL7 Power  : 8.350 +/- 0.054 W (TI INA226 7-rail PL) | 34.90 mJ/img
  Measured PL7 Eff.   : 109.55 +/- 0.71 GOPS/W (all 7 PL rails)
========================================================================================
```

---

## Hardware Architecture

1. **SFA-Trained `W10A3` `Multi-Spike` Quantization & Threshold Fusion**: Operates directly on `{0, 1, 2, 3, 4}` `multi-spike` integer activations trained via **Spike Firing Approximation (SFA)**, fusing `BatchNorm` and spike thresholds into integer comparators with zero floating-point, `Softmax`, `LayerNorm`, or `GeLU` hardware.
2. **Row-Stripe Conv Streaming & Dual-Context Cross-Image Pipeline**: Streams Conv stages by spatial row stripes while overlapping Image $k$'s Transformer stages with Image $k+1$'s Conv stages across dual-context buffers.
3. **Exact `Multi-Spike` 2D Winograd $F(2\times2, 3\times3)$ & Dual-Spatial `DSP48E2` Array**: Packs two spatial positions per `DSP48E2` across `768` shared multipliers, cascades channel pairs via dedicated `PCIN` chains, and holds weight inputs steady on zero `multi-spike` factors.
4. **8-Lane Parallel Attention & Gated BRAM Weights**: Executes 8-lane spike-driven self-attention and stores private linear weights in read-enable-gated `RAMB36` blocks.
5. **Multi-Branch `BUFGCE` Clock Gating & Zero-Group Skipping**: Combines 7 balanced `MMCM`-sourced `BUFGCE` clock domains with hardware skipping of all-zero `multi-spike` activation groups.
6. **Dual-Mode `1,024`-Slot DDR4 Ring & Batch Shell**: Supports credit-gated zero-bubble Gigabit Ethernet ring streaming (`N = 50,000`) and `10`-image chunked SD-card inference on a single bitstream.

---

## Acknowledgements

* **Man Yao et al. (*E-SpikeFormer* / [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3), BICLab)** — open-source origin of our **E-SpikeFormer** model and **Spike Firing Approximation (SFA)** `multi-spike` training method.
* **[llama-fpga](https://github.com/adamgallas/llama-fpga)** & **[text-to-collage](https://github.com/ChefZihengChen/text-to-collage)** — README structure and bilingual switcher inspiration.
* **Xilinx Vivado / Vitis** — RTL simulation, `UltraScale+` implementation, and bare-metal MPSoC toolchains.
