<div align="center">

# e-spikeformer-fpga

**A `300.000 MHz` E-SpikeFormer FPGA accelerator (`W10A3`, `5.106M` params) on Xilinx ZCU102 — `74.04%` ImageNet-1K Top-1 at `352.97 FPS` (`1,349.44 GOPS`), `144.01 GOPS/W`, and `0.94 GOPS/DSP`.**

English · [中文](README.zh.md)

[Performance](#performance) · [Requirements](#requirements) · [Dataset Setup](#dataset-setup) · [Run on ZCU102](#run-on-zcu102) · [Simulation & Build](#rtl-simulation--bitstream-rebuild)

</div>

<br>

## Performance

| Metric | Value |
|---|---|
| **Board & Clock** | Xilinx ZCU102 (`xczu9eg-ffvb1156-2-e`), **`300.000 MHz`** (`WNS = +0.062 ns`) |
| **Resources** | **`1,442` DSP** · **`172,807` LUT** · **`235,501` FF** · **`689` BRAM** |
| **ImageNet-1K (50k)** | **`74.04%` Top-1** (`37,020 / 50,000`, byte-exact Golden SHA-256) |
| **Throughput** | **`352.97 FPS`** · **`1,349.44 GOPS`** · **`0.94 GOPS/DSP`** |
| **Thermal-Equilibrium Power** | **PL `9.37 W`** (`60.7 °C` PL junction) · **PS `2.16 W`** |
| **Energy Efficiency** | **`144.01 GOPS/W`** · **`26.55 mJ/img`** |

---

## Requirements

* **Board**: **Xilinx ZCU102** (Rev 1.0 / 1.1, 4 GB DDR4), boot switches **`SW6[4:1] = 0000`** (JTAG mode; set `0101` for standalone SD boot), Micro-USB to **`J83` (USB-JTAG)**.
* **Board Runs (`run_eth.py` / `run_sd.py`)**: **Python ≥ 3.9** + **Xilinx Vitis `2025.1`** (`xsct` on `PATH`, or set `XSCT_BIN=/path/to/xsct` / `XILINX_VITIS`).
  * **1GbE mode**: CAT5e/CAT6 cable directly connecting host wired NIC to ZCU102 **`J73` (RJ45)**.
  * **SD mode**: **FAT32** SD card (≥ 16 GB) in ZCU102 **`J100`**.
* **Simulation / Rebuild**: **Xilinx Vivado `2025.1`** (`XILINX_VIVADO` / `VIVADO_BIN`), plus **Verilator ≥ 5.028** (Linux or Windows WSL) for fast Verilator simulation.

---

## Dataset Setup

All weights (`weights/`), 50,000 labels, and pre-built binaries (`bitstream/spikformer_zcu102_300mhz.bit`, `bitstream/BOOT.BIN`) are included in the repository.

```bash
git clone https://github.com/HoseaLinn/E-SpikeFormer-FPGA.git
cd E-SpikeFormer-FPGA
```

### 1. Zero-Dataset Smoke Test (10 Built-In Images)

Verify JTAG, DDR4, 1GbE, and hardware inference immediately without downloading ImageNet:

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
python run_eth.py                        # Full 50,000-image stream + INA226 power report
python run_eth.py --images 5000 --skip-power   # Quick subset check
```

* **Linux / Multi-NIC**: Assign a static IP on the host NIC connected to `J73` and pass `--pc-ip` / `--board-ip` (allow UDP port `9999` through firewall):
  ```bash
  sudo ip addr add 192.168.102.1/24 dev <eth_iface> && sudo ip link set <eth_iface> up
  python3 run_eth.py --pc-ip 192.168.102.1 --board-ip 192.168.102.10
  ```

### Mode 2: SD Card (`run_sd.py` / `BOOT.BIN`)

Copy the generated FAT32 SD tree (`BOOT.BIN`, `PAYLOAD/`, `IMAGES/`, `TOOLS/`) to a **FAT32** SD card and insert into **`J100`**:

* **Via JTAG (live progress + power)**: `SW6[4:1] = 0000`, connect `J83`, run `python run_sd.py`.
* **Standalone boot (no PC)**: Set `SW6[4:1] = 0101` and power on; predictions are written to `/RESULTS.TXT`.

---

## RTL Simulation & Bitstream Rebuild

```bash
# Verilator 300 MHz fullchain simulation (Linux or Windows WSL, Verilator >= 5.028)
python sim/run_verilator.py --mode P_WD --images 5 --asserts --jobs 8

# Vivado XSim fullchain simulation (native Windows or Linux)
python -B scripts/zcu102/round_flow/run_vivado_fullchain_xsim.py --images 10 --asserts

# Full Vivado 2025.1 synthesis, place-and-route & 300 MHz bitstream rebuild
python -B scripts/zcu102/round_flow/run_round_fast_e2e.py --round-tag zcu102_300mhz --build-id 0x26122611 --build-only
```

---

## License & Acknowledgements

Released under the [MIT License](LICENSE). The **E-SpikeFormer** model and **SFA** `multi-spike` quantization originate from [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3) (BICLab).
