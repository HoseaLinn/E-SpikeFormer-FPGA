<div align="center">

# e-spikeformer-fpga

**面向 Xilinx ZCU102 的 `300.000 MHz` E-SpikeFormer FPGA 硬件加速器（`W10A3`，`5.106M` 参数）—— ImageNet-1K Top-1 准确率 `74.04%`，实测吞吐 `238.80–239.27 FPS`（`912.95–914.76 GOPS`）。**

本项目的 **E-SpikeFormer** 算法模型来源于开源项目 [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3)，其 `{0, 1, 2, 3, 4}` **`multi-spike`** 激活值由 **Spike Firing Approximation (SFA)** 训练得到。

[English](README.md) · 中文

[硬件环境](#硬件要求) · [目录结构](#目录结构) · [数据集准备](#数据集准备) · [上板运行](#在-xilinx-zcu102-上运行) · [实测性能](#电路性能) · [架构设计](#硬件架构)

</div>

<br>

| 项目速览 | |
|---|---|
| 目标板卡 | **Xilinx ZCU102**（`xczu9eg-ffvb1156-2-e`），**`300.000 MHz`**（`WNS = +0.010 ns`，`WHS = +0.010 ns`） |
| 模型与精度 | **E-SpikeFormer**（源自 [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3)，`5.106M` 参数，`3.823 GOP/图`），**`W10A3`**（`10-bit` 权重、`3-bit` SFA `multi-spike` 激活 `{0, 1, 2, 3, 4}`） |
| ImageNet-1K (50k) | **`37,020 / 50,000 = 74.04%` Top-1**（与金标准参考输出 `100%` 逐字节一致） |
| 推理方式 | **千兆网口传输图片**（`python run_eth.py`）与 **SD 卡存储图片**（`python run_sd.py` / `BOOT.BIN`） |
| 硬件吞吐 | 稳态 **`239.27 FPS`（`914.76 GOPS`）**；千兆网口 `50,000` 张全集实测 **`238.80 FPS`（`912.95 GOPS`）**（耗时 `03:29`） |
| PL 功耗与能效 | 板载 `TI INA226` 实测 **`8.350 W`（`109.33–109.55 GOPS/W`）**；Vivado 仿真 **`5.476 W`（`167.05 GOPS/W`）** |

---

## 硬件要求

* **开发板**：**Xilinx ZCU102**（`xczu9eg-ffvb1156-2-e`，兼容 Rev 1.0 与 Rev 1.1），配备板载 **4 GB 64-bit DDR4 SODIMM**（FSBL 自动通过 I2C SPD 识别 x8/x16 内存条）。
* **启动拨码开关（`SW6`）**：使用 `run_eth.py` / `run_sd.py` 时建议设为 **`SW6[4:1] = 0000`**（JTAG 模式）；独立 SD 卡上电启动 `BOOT.BIN` 时设为 **`SW6[4:1] = 0101`**（SD 模式）。
* **主机工具链（支持 Windows 与 Linux）**：
  * **直接运行预编译比特流（`run_eth.py` / `run_sd.py`）**：Micro-USB 连接 ZCU102 **`J83`（USB-JTAG）**，主机具备 **Python ≥ 3.9**（仅需标准库）与 **Xilinx Vitis**（提供 `xsct`）。若 `xsct` 不在 `PATH` 中，可设置环境变量 `XSCT_BIN=/path/to/xsct`（或 `XILINX_VITIS=/path/to/Vitis`）。
  * **RTL 仿真与重编比特流**：需要 **Xilinx Vivado `2025.1`**（非默认路径可设置 `VIVADO_BIN` 或 `XILINX_VIVADO`）。
* **网口模式（`run_eth.py`）**：CAT5e/CAT6 千兆网线直连主机有线网卡与 ZCU102 **RJ45 网口（`J73`）**。
* **SD 卡模式（`run_sd.py` / `BOOT.BIN`）**：**FAT32** 格式 SD 卡（≥ 16 GB），插入 ZCU102 **`J100`** 卡槽。

---

## 目录结构

```text
E-SpikeFormer-FPGA/
├── bitstream/           # 预生成 300.000 MHz 签核比特流 (.bit)、SD 启动镜像 BOOT.BIN 与版本表
├── rtl/                 # 可综合 SystemVerilog / Verilog RTL 源码（75 个模块 + LF SHA-256 校验表）
├── weights/             # 预打包 W10A3 权重、50,000 条标签、标准验证集顺序映射表与金标准激励
├── sw/                  # Cortex-A53 裸机 SD 固件源码及预编译 FSBL / ELF
├── sim/                 # 300 MHz 周期精确全链 RTL 仿真测试台 (Vivado XSim)
├── scripts/             # Vivado 300 MHz 综合签核流、网口/SD 板测驱动与数据集打包脚本
├── run_eth.py           # 方式一：千兆网口 50,000 张全集推理与 PL 测功脚本
├── run_sd.py            # 方式二：SD 卡存储 50,000 张全集推理与 PL 测功脚本
├── requirements.txt     # 原始 ImageNet-1K JPEG 打包可选 Python 依赖（numpy、Pillow）
├── LICENSE              # MIT 开源许可证
├── README.md            # 英文文档
└── README.zh.md         # 中文文档
```

---

## 项目内容

* **SystemVerilog RTL 与 Vivado `300.000 MHz` 签核流（[`rtl/`](rtl/)、[`scripts/zcu102/round_flow/`](scripts/zcu102/round_flow/)）**：完整的 Zynq UltraScale+ MPSoC 加速器硬件设计与物理收敛签核脚本（`WNS ≥ 0`、`WHS ≥ 0`、`0` 严重 DRC）。
* **免重编比特流与独立启动镜像（[`bitstream/`](bitstream/)）**：提供同时支持网口与 SD 双模式的 `spikformer_300mhz_r10s_26120901.bit`（`25.28 MiB`）与独立启动镜像 `BOOT.BIN`（`25.61 MiB`）。
* **Cortex-A53 裸机固件（[`sw/`](sw/)、[`scripts/zcu102/round_flow/board/`](scripts/zcu102/round_flow/board/)）**：包含千兆 UDP 环形推流接收、FAT32 SD 双缓冲读取及 `TI INA226` PL 稳态测功固件。
* **内置权重与校验激励（[`weights/`](weights/)）**：源自 [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3) 的预打包 `W10A3` **E-SpikeFormer** 权重、`50,000` 条验证集标签（`labels.txt`）、标准图像序号映射表（`val_canonical_ids.txt`）以及 10 图金标准激励（`campaign10.bin` / `golden_logits_q6.bin`）。

---

## 数据集准备

模型权重与 50,000 条真值标签均已内置于 [`weights/`](weights/)。由于 ImageNet-1K 许可限制，原始验证集 JPEG 图片不包含在 Git 仓库中；克隆仓库后按以下步骤准备即可：

```bash
git clone https://github.com/HoseaLinn/E-SpikeFormer-FPGA.git
cd E-SpikeFormer-FPGA
```

### 0. 免数据集 10 图快速冒烟测试（无需下载 ImageNet）

在准备 50,000 张全集前，可直接利用仓库内置的 `weights/campaign10.bin` 验证 JTAG、DDR4、千兆网口与硬件精度：

```bash
python run_eth.py --images 10 --skip-power
```

### 1. 打包原始 ImageNet-1K 验证集（支持任意路径与目录格式）

先安装打包所需的轻量级 Python 依赖（`numpy`、`Pillow`）：

```bash
pip install -r requirements.txt
```

[`scripts/dataset/pack_imagenet_val.py`](scripts/dataset/pack_imagenet_val.py) 会结合 [`weights/imagenet_class_index.json`](weights/imagenet_class_index.json) 和 [`weights/val_canonical_ids.txt`](weights/val_canonical_ids.txt)，**自动识别以下常见 ImageNet-1K 验证集目录结构**并严格按 [`weights/labels.txt`](weights/labels.txt) 的标准顺序打包：
* 标准 PyTorch `ImageFolder` 结构：`<ImageNet目录>/val/<wnid>/ILSVRC2012_val_*.JPEG`（传 `<ImageNet目录>` 或 `<ImageNet目录>/val` 均可自动识别）。
* 官方 `ILSVRC2012_img_val.tar` 直接解压的扁平目录：`<目录>/ILSVRC2012_val_00000001.JPEG .. ILSVRC2012_val_00050000.JPEG`（无需手动运行 `valprep.sh`，脚本自动按标准顺序重排对齐）。

> **磁盘空间与断点续传**：打包 50,000 张图片单份约占 **`9.35 GiB`**（`50,000 × 200,704 B`，`--mode both` 约 `18.7 GiB`）。若中途中断，重新执行同一命令会自动跳过已打包分块（加 `--overwrite` 强制重打）。

* **打包到仓库默认路径**（`local_datasets/imagenet50k_chunks/` 与 `local_datasets/sd_card_fat32/`）：
  ```bash
  # 仅打包千兆网口分块（约 9.35 GiB）
  python scripts/dataset/pack_imagenet_val.py --imagenet-val "/path/to/ImageNet/val" --mode eth

  # 同时生成千兆网口分块与 FAT32 SD 卡目录（约 18.7 GiB）
  python scripts/dataset/pack_imagenet_val.py --imagenet-val "/path/to/ImageNet/val" --mode both
  ```
* **输出到任意外部磁盘路径**（如另一块数据盘，或直接写入已挂载的 FAT32 SD 卡）：
  ```bash
  python scripts/dataset/pack_imagenet_val.py \
    --imagenet-val "E:\Datasets\ImageNet_2012\val" \
    --mode both \
    --out-dir "E:\espikformer_chunks" \
    --sd-out "F:\"
  ```
* **已有网口分块时直接生成 SD 卡目录**（免重复解码 JPEG）：
  ```bash
  python scripts/dataset/pack_imagenet_val.py --from-chunks "E:\espikformer_chunks" --sd-out "F:\"
  ```
* **Python 与 MATLAB 预处理后端说明**：
  * `--backend python`（**默认**，多进程 Pillow+NumPy）：无需 MATLAB，数分钟完成 50,000 张打包，实测 Top-1 准确率 **`~74.0%`**（因 Pillow bicubic 与 MATLAB `imresize` 在约 0.03% 像素上存在 1 LSB 舍入差异，全集 `Golden SHA-256` 会显示 `DIFF`，属于正常现象，脚本会正常完成并退出码为 0）。
  * `--backend matlab`（**可选**，需安装 MATLAB 与 Image Processing Toolbox）：单次批处理 MATLAB 会话完成全部打包（自动用 Pillow 预处理 CMYK 图片 `ILSVRC2012_val_00019877.JPEG`），可与论文 **`100%` 逐字节复现 Golden SHA-256**（`37,020 / 50,000 = 74.04%`）。

### 2. 数据集放在自定义路径下如何运行脚本

`run_eth.py` 会按以下优先级自动查找**已打包的 `.bin` 分块目录**（注意：传打包后的 `.bin` 目录，而非原始 JPEG 目录）：

1. **命令行参数 `--dataset-dir`（最高优先级）**：
   ```bash
   python run_eth.py --dataset-dir "E:\espikformer_chunks"
   ```
2. **环境变量 `SPIKFORMER_DATASET_DIR`（适合固定存放路径，免每次传参）**：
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
3. **仓库默认路径**：`local_datasets/imagenet50k_chunks/`（按默认 `--out-dir` 打包后直接运行 `python run_eth.py` 即可自动找到）。
4. **≤ 10 图自动兜底**：传入 `--images 10` 且本地无外部数据集时，自动使用 `weights/campaign10.bin`。

对于 **SD 卡模式**：准备 ≥ 16 GB 的 **FAT32** 格式 SD 卡（Windows 下大于 32 GB 的 SD 卡需使用 Rufus / GUIFormat 等工具格式化为 FAT32），将 `local_datasets/sd_card_fat32/` 下的全部内容（`BOOT.BIN`、`PAYLOAD/`、`IMAGES/`、`TOOLS/`）复制到 SD 卡根目录后插入 ZCU102 `J100`。

---

## 在 Xilinx ZCU102 上运行

### **方式一：千兆网口传输图片（`run_eth.py`）**

主机通过千兆网口（`J73`）向板载 `1,024` 槽 DDR4 环形缓冲实时推流，单次连续流水完成全部 `50,000` 张推理（耗时 `03:29`，`0` 断流周期）。

1. 连接 **USB-JTAG（`J83`）** 与 **RJ45 千兆网线（`J73`）**，将启动拨码设为 `SW6[4:1] = 0000`，打开 ZCU102 电源（`SW1`），执行：
   ```bash
   python run_eth.py
   ```
2. 快速子集验证（如仅测试前 `5,000` 张并跳过测功）：
   ```bash
   python run_eth.py --images 5000 --skip-power
   ```
3. **跨平台网络配置提示（Linux / 多网卡 / 防火墙）**：
   * **Windows**：网线直连后系统会自动分配 `169.254.x.y`（APIPA），脚本会自动优先选择直连物理有线网卡。
   * **Linux**：网线直连通常不会自动分配 APIPA 地址，请先给连接 ZCU102 的网卡配置静态 IP 再运行：
     ```bash
     sudo ip addr add 192.168.102.1/24 dev <网卡名>
     sudo ip link set <网卡名> up
     python3 run_eth.py --pc-ip 192.168.102.1 --board-ip 192.168.102.10
     ```
   * **多有线网卡主机**：若电脑同时连接校园网/办公网与 ZCU102，可通过 `--pc-ip <主机IP> --board-ip <板卡IP>` 显式指定直连网卡。
   * **防火墙**：若握手超时，请放行 UDP `9999` 端口（或通过 `--udp-port` 指定其他端口）。

### **方式二：SD 卡图片存储（`run_sd.py` 与 `BOOT.BIN`）**

使用同一比特流直接从板载 FAT32 SD 卡（`J100`）读取预打包图片分块（`/IMAGES/C0000.BIN..C4999.BIN`）：

* **JTAG 实时进度监控与测功报告**：插入准备好的 FAT32 SD 卡至 `J100`，连接 **USB-JTAG（`J83`）** 并上电，执行：
  ```bash
  python run_sd.py
  ```
* **SD 卡独立上电启动（免主机）**：确认 FAT32 SD 卡包含 `/BOOT.BIN`（取自 [`bitstream/BOOT.BIN`](bitstream/BOOT.BIN)）、`/PAYLOAD/*.BIN`、`/IMAGES/C0000.BIN..C4999.BIN` 与 `/TOOLS/LABELS.TXT`，将启动拨码设为 `SW6[4:1] = 0101` 后上电，预测结果自动写入 `/RESULTS.TXT`。

### **RTL 仿真与比特流重编（`Vivado 2025.1`）**

```bash
# 10 图全链周期精确 RTL 仿真 (Vivado XSim)
python -B scripts/zcu102/round_flow/run_vivado_fullchain_xsim.py --images 10

# 从 RTL 源码完整重跑 300.000 MHz 综合、布局布线与门禁签核生成比特流
python -B scripts/zcu102/round_flow/run_round_fast_e2e.py --round-tag r10s_26120901 --build-id 0x26120901 --build-only
```

---

## 电路性能

| 指标 | 实测 / 签核结果 |
| ---- | --------------- |
| **目标器件与主频** | Xilinx ZCU102（`xczu9eg-ffvb1156-2-e`），**`300.000 MHz`**（`WNS = +0.010 ns`，`WHS = +0.010 ns`） |
| **PL 资源占用** | **`160,029` LUTs**（`58.39%`） · **`219,510` FFs**（`40.04%`） · **`700` BRAM36**（`76.75%`） · **`2,114` DSP48E2**（`83.89%`） |
| **ImageNet-1K 准确率（50,000 张）** | **`37,020 / 50,000 = 74.04%` Top-1**（`100%` 逐字节匹配金标准 SHA-256） |
| **稳态单图周期与吞吐** | **`1,253,803.2 cycles/图`** → **`239.27 FPS`**（**`914.76 GOPS`**，`3.823 GOP/图`） |
| **千兆网口模式（`run_eth.py`）** | **`1,256,281.4 cycles/图`** → **`238.80 FPS`（`912.95 GOPS`）**，`50,000` 张总耗时 **`03:29`** |
| **SD 卡模式（`run_sd.py`）** | **`1,342,728.9 cycles/图`** → **`223.43 FPS`（`854.13 GOPS`）**（`5,000 × 10` 图分块） |
| **PL 功耗与能效比** | **`8.350 ± 0.054 W` → `109.33–109.55 GOPS/W`**（板载 `TI INA226` PL）；**`5.476 W` → `167.05 GOPS/W`**（Vivado 仿真 PL） |

### **千兆网口 `50,000` 张全集实测终端输出（`python run_eth.py`）**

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

## 硬件架构

1. **SFA 训练 `W10A3` `multi-spike` 量化与阈值融合**：直接对经 **Spike Firing Approximation (SFA)** 训练得到的 `{0, 1, 2, 3, 4}` `multi-spike` 整数激活执行单步乘加，并将 `BatchNorm` 与脉冲阈值融合进整数比较器，全片零浮点、零 `Softmax` / `LayerNorm` / `GeLU` 开销。
2. **卷积行条带流式推进与双上下文跨图重叠**：前端卷积按空间行条带推进，并在双上下文缓冲区上将第 $k$ 张图的 Transformer 阶段与第 $k+1$ 张图的卷积阶段并行重叠。
3. **面向 `multi-spike` 的精确二维 Winograd $F(2\times2, 3\times3)$ 与双空间 `DSP48E2` 阵列**：在 `768` 颗共享 `DSP48E2` 上实现单 DSP 双空间位置同拍乘加与 `PCIN` 通道对级联，并在 `multi-spike` 变换因子为 `0` 时保持权重输入零翻转。
4. **8 路并行注意力与按需门控 BRAM 权重**：采用 8 路并行脉冲自注意力，并将私有线性层权重驻留于读使能门控的 `RAMB36`。
5. **多分支 `BUFGCE` 时钟门控与全零组跳过**：结合同源 `MMCM` 扇出的 7 路 `BUFGCE` 时钟域与全零 `multi-spike` 激活组硬件跳过，降低动态翻转功耗。
6. **双模式 `1,024` 槽 DDR4 环形流控与分块外壳**：单比特流同时支持信用门控的千兆网口 `50,000` 张零断流环形推流与 FAT32 SD 卡 `10` 图分块批处理。

---

## 许可协议与致谢

本项目采用 [MIT 开源协议](LICENSE)。

* **Man Yao 等（*E-SpikeFormer* / [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3)，BICLab）** — 本项目的 **E-SpikeFormer** 算法模型与 **Spike Firing Approximation (SFA)** `multi-spike` 训练方法均源自该开源项目。
* **[llama-fpga](https://github.com/adamgallas/llama-fpga)** 与 **[text-to-collage](https://github.com/ChefZihengChen/text-to-collage)** — README 结构与双语切换设计参考。
* **Xilinx Vivado / Vitis** — RTL 仿真、`UltraScale+` 物理实现与 MPSoC 裸机工具链。
