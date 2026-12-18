<div align="center">

# E-SpikeFormer-FPGA

**面向 Xilinx ZCU102 的 `300.000 MHz` E-SpikeFormer FPGA 硬件加速器（`W10A3`，`5.106M` 参数）—— ImageNet-1K Top-1 准确率 `74.04%`，实测吞吐 `238.80–239.27 FPS`（`912.95–914.76 GOPS`）。**

本项目的 **E-SpikeFormer** 算法模型来源于开源项目 [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3)，其 `{0, 1, 2, 3, 4}` **`multi-spike`** 激活值由 **Spike Firing Approximation (SFA)** 训练得到。

[English](README.md) · 中文

[硬件环境](#硬件要求) · [目录结构](#目录结构) · [核心内容](#项目内容) · [上板运行](#在-xilinx-zcu102-上运行) · [实测性能](#电路性能) · [架构设计](#硬件架构)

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

* **开发板**：**Xilinx ZCU102**（`xczu9eg-ffvb1156-2-e`），配备板载 **4 GB 64-bit DDR4 SODIMM**。
* **JTAG 与工具链**：Micro-USB 连接 ZCU102 **`J83`（USB-JTAG）**，主机安装 **Xilinx Vivado / Vitis `2025.1`**（提供 `xsct`）。
* **网口模式（`run_eth.py`）**：CAT5e/CAT6 千兆网线直连电脑有线网卡与 ZCU102 **RJ45 网口（`J73`）**。
* **SD 卡模式（`run_sd.py` / `BOOT.BIN`）**：FAT32 格式 SD 卡（≥ 16 GB），插入 ZCU102 **`J100`** 卡槽。

---

## 目录结构

```text
E-SpikeFormer-FPGA/
├── bitstream/           # 预生成 300.000 MHz 签核比特流 (.bit)、SD 启动镜像 BOOT.BIN 与版本表
├── rtl/                 # 可综合 SystemVerilog / Verilog RTL 源码
├── weights/             # 预打包 W10A3 模型权重、50,000 条 ImageNet-1K 标签与校验激励
├── sw/                  # Cortex-A53 裸机 SD 固件源码及预编译 FSBL / ELF
├── sim/                 # 300 MHz 周期精确全链 RTL 仿真测试台 (Vivado XSim)
├── scripts/             # Vivado 300 MHz 综合签核流、网口/SD 板测驱动与数据集打包脚本
├── run_eth.py           # 方式一：千兆网口 50,000 张全集推理与 PL 测功脚本
├── run_sd.py            # 方式二：SD 卡存储 50,000 张全集推理与 PL 测功脚本
├── requirements.txt     # 原始 ImageNet-1K JPEG 打包可选 Python 依赖
├── README.md            # 英文文档
└── README.zh.md         # 中文文档
```

---

## 项目内容

* **SystemVerilog RTL 与 Vivado `300.000 MHz` 签核流（[`rtl/`](rtl/)、[`scripts/zcu102/round_flow/`](scripts/zcu102/round_flow/)）**：完整的 Zynq UltraScale+ MPSoC 加速器硬件设计与物理收敛签核脚本（`WNS ≥ 0`、`WHS ≥ 0`、`0` 严重 DRC）。
* **免重编比特流与独立启动镜像（[`bitstream/`](bitstream/)）**：提供同时支持网口与 SD 双模式的 `spikformer_300mhz_r10s_26120901.bit`（`25.28 MiB`）与独立启动镜像 `BOOT.BIN`（`25.61 MiB`）。
* **Cortex-A53 裸机固件（[`sw/`](sw/)、[`scripts/zcu102/round_flow/board/`](scripts/zcu102/round_flow/board/)）**：包含千兆 UDP 环形推流接收、FAT32 SD 双缓冲读取及 `TI INA226` PL 稳态测功固件。
* **内置权重与数据集打包工具（[`weights/`](weights/)、[`scripts/dataset/pack_imagenet_val.py`](scripts/dataset/pack_imagenet_val.py)）**：源自 [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3) 的 `W10A3` **E-SpikeFormer** 权重与 `50,000` 条验证集标签已直接内置于 [`weights/`](weights/)。可通过以下命令在任意 PC 上将标准 ImageNet-1K 验证集图片打包为网口分块（`local_datasets/imagenet50k_chunks/`）及 FAT32 SD 卡目录（`local_datasets/sd_card_fat32/`）：
  ```powershell
  python scripts/dataset/pack_imagenet_val.py --imagenet-val <ImageNet_val目录> --mode both
  ```

---

## 在 Xilinx ZCU102 上运行

### **方式一：千兆网口传输图片（`run_eth.py`）**

主机通过千兆网口（`J73`）向板载 `1,024` 槽 DDR4 环形缓冲实时推流，单次连续流水完成全部 `50,000` 张推理（耗时 `03:29`，`0` 断流周期）。

1. 连接 **USB-JTAG（`J83`）** 与 **RJ45 千兆网线（`J73`）**，打开 ZCU102 电源（`SW1`），执行：
   ```powershell
   python run_eth.py
   ```
2. 快速子集验证（如仅测试前 `5,000` 张并跳过测功）：
   ```powershell
   python run_eth.py --images 5000 --skip-power
   ```

### **方式二：SD 卡图片存储（`run_sd.py` 与 `BOOT.BIN`）**

使用同一比特流直接从板载 FAT32 SD 卡（`J100`）读取预打包图片分块（`/IMAGES/C0000.BIN..C4999.BIN`）：

* **JTAG 实时进度监控与测功报告**：插入准备好的 FAT32 SD 卡至 `J100`，连接 **USB-JTAG（`J83`）** 并上电，执行：
  ```powershell
  python run_sd.py
  ```
* **SD 卡独立上电启动（免主机）**：确认 FAT32 SD 卡包含 `/BOOT.BIN`（取自 [`bitstream/BOOT.BIN`](bitstream/BOOT.BIN)）、`/PAYLOAD/*.BIN`、`/IMAGES/C0000.BIN..C4999.BIN` 与 `/TOOLS/LABELS.TXT`，将启动拨码设为 `SW6[4:1] = 0101` 后上电，预测结果自动写入 `/RESULTS.TXT`。

### **RTL 仿真与比特流重编（`Vivado 2025.1`）**

```powershell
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

## 致谢

* **Man Yao 等（*E-SpikeFormer* / [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3)，BICLab）** — 本项目的 **E-SpikeFormer** 算法模型与 **Spike Firing Approximation (SFA)** `multi-spike` 训练方法均源自该开源项目。
* **[llama-fpga](https://github.com/adamgallas/llama-fpga)** 与 **[text-to-collage](https://github.com/ChefZihengChen/text-to-collage)** — README 结构与双语切换设计参考。
* **Xilinx Vivado / Vitis** — RTL 仿真、`UltraScale+` 物理实现与 MPSoC 裸机工具链。
