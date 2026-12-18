<div align="center">

# e-spikeformer-fpga

**A `300.000 MHz` FPGA accelerator for E-SpikeFormer (`W10A3`, `5.106M` parameters) on Xilinx ZCU102 — achieving `74.04%` ImageNet-1K Top-1 accuracy at `238.80–239.27 FPS` (`912.95–914.76 GOPS`).**

The **E-SpikeFormer** model originates from [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3), using `{0, 1, 2, 3, 4}` **`multi-spike`** activations trained via **Spike Firing Approximation (SFA)**.

English · [中文](README.zh.md)

[Hardware](#hardware-requirements) · [Structure](#repository-structure) · [Dataset Preparation](#dataset-preparation) · [Running on ZCU102](#running-on-xilinx-zcu102) · [Performance](#performance) · [Architecture](#hardware-architecture)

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

* **FPGA Board**: **Xilinx ZCU102** (`xczu9eg-ffvb1156-2-e`, Rev 1.0 or Rev 1.1) with on-board **4 GB 64-bit DDR4 SODIMM** (FSBL auto-detects x8/x16 SPD).
* **Boot Mode Switches (`SW6`)**: Set **`SW6[4:1] = 0000`** (JTAG mode, recommended) for `run_eth.py` / `run_sd.py`, or **`SW6[4:1] = 0101`** (SD mode) for standalone `BOOT.BIN` power-on boot.
* **Host Toolchain (Windows or Linux)**:
  * **Pre-built bitstream board runs (`run_eth.py` / `run_sd.py`)**: Micro-USB cable to ZCU102 **`J83` (USB-JTAG)**, **Python ≥ 3.9** (standard library only), and **Xilinx Vitis** providing `xsct`. If `xsct` is not in `PATH`, set `XSCT_BIN=/path/to/xsct` (or `XILINX_VITIS=/path/to/Vitis`).
  * **RTL simulation & bitstream rebuild**: **Xilinx Vivado `2025.1`** (`VIVADO_BIN` / `XILINX_VIVADO` if not in `PATH`).
* **Gigabit Ethernet Mode (`run_eth.py`)**: CAT5e/CAT6 RJ45 cable connecting a wired host NIC to ZCU102 **RJ45 (`J73`)**.
* **SD Card Mode (`run_sd.py` / `BOOT.BIN`)**: **FAT32** SD card (≥ 16 GB) inserted into ZCU102 **`J100`**.

---

## Repository Structure

```text
E-SpikeFormer-FPGA/
├── bitstream/           # Pre-built 300.000 MHz bitstream (.bit), standalone SD BOOT.BIN & version registry
├── rtl/                 # Synthesizable SystemVerilog / Verilog RTL modules (75 sources + LF SHA-256 sums)
├── weights/             # Pre-packed W10A3 weights, 50k ImageNet labels, canonical val ID map & golden stimuli
├── sw/                  # Bare-metal Cortex-A53 SD firmware source & pre-built FSBL / ELFs
├── sim/                 # Cycle-accurate 300 MHz fullchain RTL testbench (Vivado XSim)
├── scripts/             # Vivado 300 MHz build flow, 1GbE/SD board runners & ImageNet-1K packer
├── run_eth.py           # Mode 1: Gigabit Ethernet 50,000-image inference & PL power launcher
├── run_sd.py            # Mode 2: SD-card 50,000-image inference & PL power launcher
├── requirements.txt     # Optional Python dependencies (numpy, Pillow) for raw ImageNet-1K JPEG packing
├── LICENSE              # MIT License
├── README.md            # English documentation
└── README.zh.md         # Chinese documentation
```

---

## Project Contents

* **SystemVerilog RTL & Vivado `300.000 MHz` Flow ([`rtl/`](rtl/), [`scripts/zcu102/round_flow/`](scripts/zcu102/round_flow/))**: Complete Zynq UltraScale+ MPSoC accelerator design and timing-closure scripts with strict sign-off checks (`WNS ≥ 0`, `WHS ≥ 0`, `0` severe DRCs).
* **Pre-Built Bitstream & Boot Image ([`bitstream/`](bitstream/))**: Ready-to-run `spikformer_300mhz_r10s_26120901.bit` (`25.28 MiB`, supporting both Ethernet and SD modes) and standalone `BOOT.BIN` (`25.61 MiB`).
* **Bare-Metal Cortex-A53 Firmware ([`sw/`](sw/), [`scripts/zcu102/round_flow/board/`](scripts/zcu102/round_flow/board/))**: Zero-OS-jitter A53 executables for `1000 Mbps` UDP ring streaming, FAT32 SD double-buffered reading, and `TI INA226` PL power measurement.
* **Built-In Weights & Verification Stimuli ([`weights/`](weights/))**: Pre-packed `W10A3` **E-SpikeFormer** weights (from [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3)), `50,000` validation labels (`labels.txt`), canonical validation ID order (`val_canonical_ids.txt`), and 10-image golden stimuli (`campaign10.bin` / `golden_logits_q6.bin`).

---

## Dataset Preparation

All model weights and ground-truth labels are already included in [`weights/`](weights/). Due to ImageNet-1K licensing, raw validation JPEGs are not bundled in Git; clone the repo and choose one of the workflows below:

```bash
git clone https://github.com/HoseaLinn/E-SpikeFormer-FPGA.git
cd E-SpikeFormer-FPGA
```

### 0. Zero-Dataset 10-Image Smoke Test (No ImageNet Download Required)

Before preparing all 50,000 images, you can verify JTAG, DDR4, 1GbE link, and hardware inference immediately using the built-in `weights/campaign10.bin`:

```bash
python run_eth.py --images 10 --skip-power
```

### 1. Pack Raw ImageNet-1K Validation JPEGs (Any Path or Directory Layout)

Install the lightweight packing dependencies (`numpy`, `Pillow`):

```bash
pip install -r requirements.txt
```

[`scripts/dataset/pack_imagenet_val.py`](scripts/dataset/pack_imagenet_val.py) automatically recognizes **all three common ImageNet-1K validation layouts** and aligns images to the exact canonical sequence of [`weights/labels.txt`](weights/labels.txt) (using [`weights/imagenet_class_index.json`](weights/imagenet_class_index.json) and [`weights/val_canonical_ids.txt`](weights/val_canonical_ids.txt)):
* Standard PyTorch `ImageFolder` layout: `<ImageNet_dir>/val/<wnid>/ILSVRC2012_val_*.JPEG` (pass either `<ImageNet_dir>` or `<ImageNet_dir>/val`).
* Official raw `ILSVRC2012_img_val.tar` flat extraction: `<dir>/ILSVRC2012_val_00000001.JPEG .. ILSVRC2012_val_00050000.JPEG` (automatically reordered to match `weights/labels.txt` without running `valprep.sh`).

> **Disk space**: Each packed 50,000-image layout occupies **`~9.35 GiB`** (`50,000 × 200,704 B`; `--mode both` requires `~18.7 GiB`). Packing supports resume if interrupted; pass `--overwrite` to rebuild.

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
  * `--backend python` (**default**, multi-process Pillow+NumPy): finishes 50,000 images in a few minutes with no MATLAB needed, achieving **`~74.0%` Top-1** (Pillow bicubic differs from MATLAB `imresize` on ~0.03% of pixels by 1 LSB, so `Golden SHA-256` will report `DIFF` while the run succeeds cleanly).
  * `--backend matlab` (**optional**, requires MATLAB + Image Processing Toolbox): runs a single batched MATLAB session (auto-handling the CMYK JPEG `ILSVRC2012_val_00019877.JPEG` via Pillow) to reproduce the exact **`100%` byte-exact Golden SHA-256** (`37,020 / 50,000 = 74.04%`).

### 2. Using a Packed Dataset Located at a Custom Path

`run_eth.py` resolves packed `.bin` chunks (note: pass the **packed `.bin` directory**, not raw JPEGs) in the following priority order:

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
4. **≤ 10-image fallback**: `weights/campaign10.bin` when `--images <= 10`.

For **SD Card Mode**, format a ≥ 16 GB SD card as **FAT32** (on Windows, cards > 32 GB require a third-party FAT32 formatter such as Rufus/GUIFormat), copy all files inside `local_datasets/sd_card_fat32/` (`BOOT.BIN`, `PAYLOAD/`, `IMAGES/`, `TOOLS/`) to the SD card root, and insert it into ZCU102 `J100`.

---

## Running on Xilinx ZCU102

### **Mode 1: Gigabit Ethernet Image Streaming (`run_eth.py`)**

Streams all `50,000` images from the host PC over Gigabit Ethernet (`J73`) into a `1,024`-slot DDR4 ring buffer in a single uninterrupted pipeline (`03:29`, `0` starvation cycles).

1. Connect **USB-JTAG (`J83`)** and **RJ45 Ethernet (`J73`)**, set `SW6[4:1] = 0000`, power on **ZCU102** (`SW1`), and run:
   ```bash
   python run_eth.py
   ```
2. Quick subset check (e.g., `5,000` images without power measurement):
   ```bash
   python run_eth.py --images 5000 --skip-power
   ```
3. **Network tips (Linux / Multi-NIC / Firewall)**:
   * **Windows**: Direct PC↔ZCU102 Ethernet automatically negotiates link-local APIPA (`169.254.x.y`); `run_eth.py` prioritizes link-local wired adapters automatically.
   * **Linux**: Direct-attached Ethernet normally does not auto-assign APIPA — configure a static IP on the ZCU102 NIC first, then run:
     ```bash
     sudo ip addr add 192.168.102.1/24 dev <eth_iface>
     sudo ip link set <eth_iface> up
     python3 run_eth.py --pc-ip 192.168.102.1 --board-ip 192.168.102.10
     ```
   * **Multi-NIC hosts**: Pass `--pc-ip <host_ip> --board-ip <board_ip>` to pin the exact NIC connected to ZCU102 `J73`.
   * **Firewall**: Allow UDP port `9999` (or pass `--udp-port <port>`) if Windows Defender Firewall / `ufw` drops board reply packets.

### **Mode 2: SD Card Image Storage (`run_sd.py` & `BOOT.BIN`)**

Reads pre-packed validation chunks (`/IMAGES/C0000.BIN..C4999.BIN`) directly from the on-board FAT32 SD card (`J100`) using the same bitstream:

* **JTAG Run with Live Progress & PL Power Report**: Insert the prepared FAT32 SD card into `J100`, connect **USB-JTAG (`J83`)**, power on ZCU102, and run:
  ```bash
  python run_sd.py
  ```
* **Standalone SD Boot (No Host PC Required)**: Ensure `/BOOT.BIN` (from [`bitstream/BOOT.BIN`](bitstream/BOOT.BIN)), `/PAYLOAD/*.BIN`, `/IMAGES/C0000.BIN..C4999.BIN`, and `/TOOLS/LABELS.TXT` are on the FAT32 SD card, set `SW6[4:1] = 0101`, and power on. Predictions are written to `/RESULTS.TXT`.

### **RTL Simulation & Bitstream Build (`Vivado 2025.1`)**

```bash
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

## License & Acknowledgements

Released under the [MIT License](LICENSE).

* **Man Yao et al. (*E-SpikeFormer* / [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3), BICLab)** — open-source origin of our **E-SpikeFormer** model and **Spike Firing Approximation (SFA)** `multi-spike` training method.
* **[llama-fpga](https://github.com/adamgallas/llama-fpga)** & **[text-to-collage](https://github.com/ChefZihengChen/text-to-collage)** — README structure and bilingual switcher inspiration.
* **Xilinx Vivado / Vitis** — RTL simulation, `UltraScale+` implementation, and bare-metal MPSoC toolchains.
