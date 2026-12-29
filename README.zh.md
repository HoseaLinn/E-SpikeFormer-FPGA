<div align="center">

# e-spikeformer-fpga

**面向 Xilinx ZCU102 的 `300.000 MHz` E-SpikeFormer FPGA 硬件加速器（`W10A3`，`5.08M`（`5.078M`）参数）—— ImageNet-1K Top-1 `74.04%`，实测 `450.66 FPS`（`1,722.93 GOPS`），能效 `151.94 GOPS/W`，算效 `1.20 GOPS/DSP`。**

[English](README.md) · 中文

[实测性能](#实测性能) · [环境要求](#环境要求) · [数据集准备](#数据集准备) · [上板运行](#上板运行) · [仿真与重编](#rtl-仿真与比特流重编)

</div>

<br>

## 实测性能

| 指标 | 数值 |
|---|---|
| **目标板卡与主频** | Xilinx ZCU102（`xczu9eg-ffvb1156-2-e`），**`300.000 MHz`**（`WNS = +0.010 ns`，`WHS = +0.010 ns`，`WPWS = +0.167 ns`，`severe_drc = 0`） |
| **布线后资源** | **`1,441` DSP** · **`172,924` LUT** · **`237,062` FF** · **`709` BRAM**（`543 RAMB36 + 332 RAMB18`） · **`33,568` CLB** |
| **ImageNet-1K (50k)** | **`74.04%` Top-1**（`37,020 / 50,000`，12 轮全集 Golden SHA-256 全部 PASS） |
| **吞吐与延迟** | **`450.66 FPS`** · **`1,722.93 GOPS`** · **`1.20 GOPS/DSP`** · 首图延迟 **`4.89 ms`** |
| **热平衡实测功耗** | **PL `11.34 W`**（PL 结温 `64.3 °C`） · **PS `2.18 W`** |
| **能效与能耗** | **`151.94 GOPS/W`** · **`25.16 mJ/img`** |

---

## 环境要求

* **开发板**：**Xilinx ZCU102**（Rev 1.0 / 1.1，4 GB DDR4），启动拨码 **`SW6[4:1] = 0000`**（JTAG 模式），Micro-USB 连接 **`J83`（USB-JTAG）**。
* **上板运行（`run_eth.py` / `run_sd.py`）**：**Python ≥ 3.9** + **Xilinx Vitis `2025.1`**（需提供 `xsct`，不在 `PATH` 时设置 `XSCT_BIN` 或 `XILINX_VITIS`）。
  * **千兆网口模式**：CAT5e/CAT6 网线直连主机有线网卡与 ZCU102 **`J73`（RJ45）**。
  * **SD 卡模式**：**FAT32** 格式 SD 卡（≥ 16 GB），插入 ZCU102 **`J100`**。
* **RTL 仿真、重编与 DCP 核验**：**Xilinx Vivado `2025.1`**（可设 `XILINX_VIVADO` / `VIVADO_BIN`）；快速仿真另需 **Verilator ≥ 5.028**（Linux 或 Windows WSL）；如需在 Vivado 中直接打开布线后签核检查点（`bitstream/spikformer_zcu102_300mhz_post_route.dcp`），需安装 **Git LFS** 并执行 `git lfs pull`。

---

## 数据集准备

运行时可加载权重（`weights/`，含 `bpc.bin`、`tf_stream.bin`、`conv_table.bin`）、50,000 条标签与预编译硬件交付物（`bitstream/spikformer_zcu102_300mhz.bit`、`.xsa`、`.hwh`、`BOOT.BIN` 及 Git LFS 托管的 `_post_route.dcp`）均已内置仓库。

```bash
git clone https://github.com/HoseaLinn/E-SpikeFormer-FPGA.git
cd E-SpikeFormer-FPGA
# 可选：拉取 181 MiB 的 Vivado 布线后签核检查点 (.dcp)
git lfs pull
```

### 1. 免数据集快速冒烟测试（10 张内置图）

无需下载 ImageNet，直接验证 JTAG、DDR4、运行时权重表加载、千兆网口与硬件精度：

```bash
python run_eth.py --images 10 --skip-power
```

### 2. 打包 ImageNet-1K 验证集（支持任意路径与目录格式）

安装打包依赖并打包原始 JPEG（单份约 9.35 GiB，支持断点续传，自动识别 PyTorch `val/<wnid>/*.JPEG` 与官方扁平目录 `ILSVRC2012_img_val.tar`）：

```bash
pip install -r requirements.txt

# 打包千兆网口分块到默认目录（local_datasets/imagenet50k_chunks/）
python scripts/dataset/pack_imagenet_val.py --imagenet-val "/path/to/ImageNet/val" --mode eth

# 或同时输出网口分块与 FAT32 SD 卡目录到自定义路径
python scripts/dataset/pack_imagenet_val.py \
  --imagenet-val "/path/to/ImageNet/val" \
  --mode both \
  --out-dir "/path/to/packed_chunks" \
  --sd-out "/path/to/mounted_fat32_sd"
```

* 默认 `--backend python` 无需 MATLAB，数分钟完成（Top-1 `~74.0%`，因 bicubic 舍入存在细微差异）；传 `--backend matlab`（需 MATLAB + Image Processing Toolbox）可 `100%` 逐字节复现金标准 SHA-256（`74.04%`）。
* 数据集存放在仓库外部时，传 `--dataset-dir "/path/to/packed_chunks"` 或设置环境变量 `SPIKFORMER_DATASET_DIR`：
  ```bash
  export SPIKFORMER_DATASET_DIR="/path/to/packed_chunks"   # Windows PS: $env:SPIKFORMER_DATASET_DIR = "E:\packed_chunks"
  ```

---

## 上板运行

### 方式一：千兆网口推流（`run_eth.py`）

连接 **USB-JTAG（`J83`）** 与 **RJ45（`J73`）**，拨码 `SW6[4:1] = 0000`，上电后运行：

```bash
python run_eth.py                              # 50,000 张全集推理 + INA226 测功报告
python run_eth.py --images 5000 --skip-power   # 前 5,000 张快速子集验证
```

* **Linux / 多网卡提示**：给直连 `J73` 的网卡配置静态 IP 后传 `--pc-ip` / `--board-ip`（防火墙需放行 UDP `9999`）：
  ```bash
  sudo ip addr add 192.168.102.1/24 dev <网卡名> && sudo ip link set <网卡名> up
  python3 run_eth.py --pc-ip 192.168.102.1 --board-ip 192.168.102.10
  ```
* **运行时热替换权重（免重综合）**：执行 `python scripts/dataset/pack_weights.py <原始W10目录> <输出目录>` 打包任意 W10A3 权重，空闲时执行 `xsct scripts/zcu102/round_flow/board/load_weights.tcl <输出目录> --clear-completed` 即可热加载。
* **单比特流 8 模式消融实测**：在同一签核比特流上连续测完 8 组调度 × 卷积模式（`P_WD`、`P_WS`、`P_DD`、`P_DS`、`S_WD`、`S_WS`、`S_DD`、`S_DS`），执行 `python scripts/zcu102/round_flow/board/run_8mode_ablation_board.py --exp full8 --program`（快速冒烟可换 `--exp smoke8 --program`）。

### 方式二：SD 卡运行（`run_sd.py`）

将打包生成的 `BOOT.BIN`、`PAYLOAD/`、`IMAGES/`、`TOOLS/` 复制到 **FAT32** SD 卡根目录并插入 **`J100`**，接好 **USB-JTAG（`J83`）**、拨码 `SW6[4:1] = 0000` 后运行：

```bash
python run_sd.py                               # 50,000 张 SD 卡全集评估 + INA226 测功报告
python run_sd.py --images 5000 --skip-power    # 前 5,000 张快速子集验证
```

---

## RTL 仿真与比特流重编

```bash
# Verilator 300 MHz 全链周期精确仿真（Linux 或 Windows WSL，需 Verilator >= 5.028）
python sim/run_verilator.py --mode P_WD --images 5 --asserts --jobs 8

# Vivado XSim 全链仿真（原生 Windows / Linux）
python -B scripts/zcu102/round_flow/run_vivado_fullchain_xsim.py --images 10 --asserts

# 从源码完整重跑 Vivado 2025.1 300 MHz 综合、布局布线与签核生成比特流
python -B scripts/zcu102/round_flow/run_round_fast_e2e.py --round-tag zcu102_300mhz --build-id 0x26122811 --build-only
```

---

## 许可协议与致谢

本项目采用 [MIT 开源协议](LICENSE)。**E-SpikeFormer** 算法模型与 **SFA** `multi-spike` 量化方法源自 [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3)（BICLab）。
