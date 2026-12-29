<div align="center">

# e-spikeformer-fpga

**A `300.000 MHz` E-SpikeFormer FPGA accelerator (`W10A3`, `5.08M (5.078M)` params) on Xilinx ZCU102 — `74.04%` ImageNet-1K Top-1 at `450.66 FPS` (`1,722.93 GOPS`), `151.94 GOPS/W`, and `1.20 GOPS/DSP`.**

English · [中文](README.zh.md)

[Performance](#performance) · [Requirements](#requirements) · [Dataset Setup](#dataset-setup) · [Run on ZCU102](#run-on-zcu102) · [Simulation & Build](#rtl-simulation--bitstream-rebuild)

</div>

<br>

## Performance

| Metric | Value |
|---|---|
| **Board & Clock** | Xilinx ZCU102 (`xczu9eg-ffvb1156-2-e`), **`300.000 MHz`** (`WNS = +0.010 ns`, `WHS = +0.010 ns`, `WPWS = +0.167 ns`, `severe_drc = 0`) |
| **Resources** | **`1,441` DSP** · **`172,924` LUT** · **`237,062` FF** · **`709` BRAM** (`543 RAMB36 + 332 RAMB18`) · **`33,568` CLB** |
| **ImageNet-1K (50k)** | **`74.04%` Top-1** (`37,020 / 50,000`, 12 passes Golden SHA-256 all PASS) |
| **Throughput & Latency** | **`450.66 FPS`** · **`1,722.93 GOPS`** · **`1.20 GOPS/DSP`** · First-image **`4.89 ms`** |
| **Thermal-Equilibrium Power** | **PL `11.34 W`** (`64.3 °C` PL junction) · **PS `2.18 W`** |
| **Energy Efficiency** | **`151.94 GOPS/W`** · **`25.16 mJ/img`** |

---

## Requirements

* **Board**: **Xilinx ZCU102** (Rev 1.0 / 1.1, 4 GB DDR4), boot switches **`SW6[4:1] = 0000`** (JTAG mode), Micro-USB to **`J83` (USB-JTAG)**.
* **Board Runs (`run_eth.py` / `run_sd.py`)**: **Python ≥ 3.9** + **Xilinx Vitis `2025.1`** (`xsct` on `PATH`, or set `XSCT_BIN=/path/to/xsct` / `XILINX_VITIS`).
  * **1GbE mode**: CAT5e/CAT6 cable directly connecting host wired NIC to ZCU102 **`J73` (RJ45)**.
  * **SD mode**: **FAT32** SD card (≥ 16 GB) in ZCU102 **`J100`**.
* **Simulation / Rebuild / DCP Inspection**: **Xilinx Vivado `2025.1`** (`XILINX_VIVADO` / `VIVADO_BIN`), **Verilator ≥ 5.028** (Linux or Windows WSL) for fast RTL simulation, and **Git LFS** (`git lfs pull`) if downloading the signed post-route checkpoint (`bitstream/spikformer_zcu102_300mhz_post_route.dcp`).

---

## Dataset Setup

All runtime-loadable weights (`weights/`, including `bpc.bin`, `tf_stream.bin`, and `conv_table.bin`), 50,000 labels, and pre-built hardware deliverables (`bitstream/spikformer_zcu102_300mhz.bit`, `.xsa`, `.hwh`, `BOOT.BIN`, and LFS-tracked `_post_route.dcp`) are included in the repository.

```bash
git clone https://github.com/HoseaLinn/E-SpikeFormer-FPGA.git
cd E-SpikeFormer-FPGA
# Optional: download the 181 MiB signed Vivado post-route checkpoint (.dcp)
git lfs pull
```

### 1. Zero-Dataset Smoke Test (10 Built-In Images)

Verify JTAG, DDR4, runtime weight loading, 1GbE, and hardware inference immediately without downloading ImageNet:

```bash
python run_eth.py --images 10 --skip-power
```

### 2. Pack ImageNet-1K Validation Set (Any Path or Layout)

Install packing dependencies and pack raw JPEGs (~9.35 GiB per layout; supports resume and auto-detects both PyTorch `val/<wnid>/*.JPEG` and flat `ILSVRC2012_img_val.tar` folders):

```bash
pip install -r requirements.txt

# Pack 1GbE chunks to default path (local_datasets/imagenet50k_chunks/)
python scripts/dataset/pack_imagenet_val.py --imagenet-val "/path/to/ImageNet/val" --mode eth

# Or pack both 1GbE chunks and FAT32 SD card tree to custom paths
python scripts/dataset/pack_imagenet_val.py \
  --imagenet-val "/path/to/ImageNet/val" \
  --mode both \
  --out-dir "/path/to/packed_chunks" \
  --sd-out "/path/to/mounted_fat32_sd"
```

* Default `--backend python` runs in minutes with no MATLAB (`~74.0%` Top-1, minor bicubic rounding diff vs. MATLAB). Pass `--backend matlab` (requires MATLAB + Image Processing Toolbox) to match the `100%` byte-exact Golden SHA-256 (`74.04%`).
* To use packed chunks stored outside the repo, pass `--dataset-dir "/path/to/packed_chunks"` or set `SPIKFORMER_DATASET_DIR`:
  ```bash
  export SPIKFORMER_DATASET_DIR="/path/to/packed_chunks"   # Windows PS: $env:SPIKFORMER_DATASET_DIR = "E:\packed_chunks"
  ```

---

## Run on ZCU102

### Mode 1: Gigabit Ethernet Streaming (`run_eth.py`)

Connect **USB-JTAG (`J83`)** and **RJ45 (`J73`)**, set `SW6[4:1] = 0000`, power on ZCU102, and run:

```bash
python run_eth.py                              # Full 50,000-image stream + INA226 power report
python run_eth.py --images 5000 --skip-power   # Quick subset check
```

* **Linux / Multi-NIC**: Assign a static IP on the host NIC connected to `J73` and pass `--pc-ip` / `--board-ip` (allow UDP port `9999` through firewall):
  ```bash
  sudo ip addr add 192.168.102.1/24 dev <eth_iface> && sudo ip link set <eth_iface> up
  python3 run_eth.py --pc-ip 192.168.102.1 --board-ip 192.168.102.10
  ```
* **Runtime Weight Hot-Swap (No Resynthesis)**: Pack any W10A3 checkpoint via `python scripts/dataset/pack_weights.py <raw_w10_dir> <out_dir>` and load while idle via `xsct scripts/zcu102/round_flow/board/load_weights.tcl <out_dir> --clear-completed`.
* **Single-Bitstream 8-Mode Ablation**: Run all 8 scheduling × convolution modes (`P_WD`, `P_WS`, `P_DD`, `P_DS`, `S_WD`, `S_WS`, `S_DD`, `S_DS`) on the same signed bitstream via `python scripts/zcu102/round_flow/board/run_8mode_ablation_board.py --exp full8 --program` (or `--exp smoke8 --program`).

### Mode 2: SD Card (`run_sd.py`)

Copy the generated FAT32 SD tree (`BOOT.BIN`, `PAYLOAD/`, `IMAGES/`, `TOOLS/`) to a **FAT32** SD card, insert into **`J100`**, connect **USB-JTAG (`J83`)** with `SW6[4:1] = 0000`, and run:

```bash
python run_sd.py                               # Full 50,000-image SD evaluation + INA226 power report
python run_sd.py --images 5000 --skip-power    # Quick subset check
```

---

## RTL Simulation & Bitstream Rebuild

```bash
# Verilator 300 MHz fullchain simulation (Linux or Windows WSL, Verilator >= 5.028)
python sim/run_verilator.py --mode P_WD --images 5 --asserts --jobs 8

# Vivado XSim fullchain simulation (native Windows or Linux)
python -B scripts/zcu102/round_flow/run_vivado_fullchain_xsim.py --images 10 --asserts

# Full Vivado 2025.1 synthesis, place-and-route & 300 MHz bitstream rebuild
python -B scripts/zcu102/round_flow/run_round_fast_e2e.py --round-tag zcu102_300mhz --build-id 0x26122811 --build-only
```

---

## License & Acknowledgements

Released under the [MIT License](LICENSE). The **E-SpikeFormer** model and **SFA** `multi-spike` quantization originate from [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3) (BICLab).
