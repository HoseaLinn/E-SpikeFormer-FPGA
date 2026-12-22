<div align="center">

# e-spikeformer-fpga

**面向 Xilinx ZCU102 的 `300.000 MHz` 解耦双引擎 E-SpikeFormer FPGA 硬件加速器（`W10A3`，`5.106M` 参数）—— ImageNet-1K Top-1 准确率 `74.04%`，热稳定 12 轮（`R07–R18`，PL 结温 `53.11 °C`）实测吞吐 `265.14 FPS`（`1,013.64 GOPS`），PL 7 轨能效 `119.53 GOPS/W`（`31.98 mJ/img`），DSP 算效 `0.753 GOPS/DSP`（仅用 `1,346` 颗 `DSP48E2`）。**

本项目的 **E-SpikeFormer** 算法模型来源于开源项目 [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3)，其 `{0, 1, 2, 3, 4}` **`multi-spike`** 激活值由 **Spike Firing Approximation (SFA)** 训练得到。

[English](README.md) · 中文

[硬件环境](#硬件要求) · [目录结构](#目录结构) · [数据集准备](#数据集准备) · [上板运行](#在-xilinx-zcu102-上运行) · [仿真与重编](#rtl-仿真与比特流重编) · [实测性能](#电路性能) · [架构设计](#硬件架构)

</div>

<br>

| 项目速览 | |
|---|---|
| 目标板卡与主频 | **Xilinx ZCU102**（`xczu9eg-ffvb1156-2-e`），**`300.000 MHz`**（`WNS = +0.007 ns`，`WHS = +0.010 ns`，`WPWS = +0.167 ns`，`0` 违例端点，`0` 严重 DRC） |
| 模型与精度 | **E-SpikeFormer**（源自 [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3)，`5.106M` 参数，`3.823 GOP/图`），**`W10A3`**（`10-bit` 权重、`3-bit` SFA `multi-spike` 激活 `{0, 1, 2, 3, 4}`） |
| ImageNet-1K (50k) | **`37,020 / 50,000 = 74.04%` Top-1**（与金标准 SHA-256 `100%` 逐字节一致，千兆网口全集耗时 `03:09`，`0` 断流） |
| PL 资源占用 | **`181,815` LUTs**（`66.34%`） · **`255,475` FFs**（`46.61%`） · **`719` BRAM36**（`78.84%`） · **`1,346` DSP48E2**（`53.41%`） |
| 吞吐与 DSP 算效 | **`265.14 FPS`（`1,013.64 GOPS`，`3.77 ms/图`）** · **`0.753 GOPS/DSP`**（热稳定 12 轮 `R07–R18`，`2,304` 窗口，PL 结温 `53.11 °C`） |
| PL 功耗与能效比 | 板载 `TI INA226` 热稳定 12 轮（`53.11 °C`）7 路 PL 实测 **`8.480 W`（`119.53 GOPS/W`，`31.98 mJ/img`）**（`VCCINT` 核心：`7.991 W`，`126.85 GOPS/W`；`PS+PL` 17 轨：`10.494 W`，`96.60 GOPS/W`）；Vivado 仿真 PL **`5.260 W`（`192.71 GOPS/W`）** |
| 推理方式 | **千兆网口实时推流**（`python run_eth.py`）与 **FAT32 SD 卡本地存储**（`python run_sd.py` / 独立 `BOOT.BIN`） |

---

## 硬件要求

* **开发板**：**Xilinx ZCU102**（`xczu9eg-ffvb1156-2-e`，兼容 Rev 1.0 与 Rev 1.1），配备板载 **4 GB 64-bit DDR4 SODIMM**（FSBL 自动通过 I2C SPD 识别 x8/x16 内存条）。
* **启动拨码开关（`SW6`）**：使用 `run_eth.py` / `run_sd.py` 时建议设为 **`SW6[4:1] = 0000`**（JTAG 模式）；独立 SD 卡上电启动 `BOOT.BIN` 时设为 **`SW6[4:1] = 0101`**（SD 模式）。
* **主机与工具链（支持 Windows 与 Linux）**：
  * **直接运行预编译比特流（`run_eth.py` / `run_sd.py`）**：Micro-USB 连接 ZCU102 **`J83`（USB-JTAG）**，主机具备 **Python ≥ 3.9**（仅需标准库）与 **Xilinx Vitis `2025.1`**（提供 `xsct`）。若 `xsct` 不在 `PATH` 中，可设置环境变量 `XSCT_BIN=/path/to/xsct`（或 `XILINX_VITIS=/path/to/Vitis`）。
  * **RTL 仿真**：支持 **Verilator ≥ 5.026**（原生 Linux 或 Windows + WSL，需通过 `XILINX_VIVADO` 指向 Vivado AXI 仿真 IP）**或** **Xilinx Vivado `2025.1` XSim**（原生 Windows / Linux）。
  * **从源码重编比特流与固件**：需要 **Xilinx Vivado `2025.1`** 与 **Vitis `2025.1`**（非默认路径可设置 `VIVADO_BIN`、`XILINX_VIVADO`、`XILINX_VITIS`）。
* **千兆网口模式（`run_eth.py`）**：CAT5e/CAT6 千兆网线直连主机有线网卡与 ZCU102 **RJ45 网口（`J73`）**。
* **SD 卡模式（`run_sd.py` / `BOOT.BIN`）**：**FAT32** 格式 SD 卡（≥ 16 GB），插入 ZCU102 **`J100`** 卡槽。

---

## 目录结构

```text
E-SpikeFormer-FPGA/
├── bitstream/           # 预生成 300.000 MHz 签核比特流 (.bit)、.hwh、SD 独立启动 BOOT.BIN 与签核清单
├── rtl/                 # 可综合 SystemVerilog / Verilog RTL 源码（75 个模块 + 文件列表 + LF SHA-256 校验表）
├── weights/             # 预打包 W10A3 权重、50,000 条标签、标准验证集顺序映射表与金标准激励
├── images/              # 10 张原始 ImageNet-1K 验证集样例图片、清单与 10 图打包脚本
├── sw/                  # Cortex-A53 裸机固件源码、预编译 FSBL / ELF 及 ZCU102 XSA 硬件平台
├── sim/                 # 300 MHz 周期精确全链 RTL 仿真测试台 (Verilator / XSim) 与 Winograd 单元测试
├── scripts/             # Vivado 300 MHz 综合签核流、网口/SD 板测驱动、固件编译与数据集打包脚本
├── run_eth.py           # 方式一：千兆网口 50,000 张全集推理与 TI INA226 PL7 测功脚本
├── run_sd.py            # 方式二：SD 卡存储 50,000 张全集推理与 TI INA226 PL7 测功脚本
├── requirements.txt     # 原始 ImageNet-1K JPEG 打包可选 Python 依赖（numpy、Pillow）
├── LICENSE              # MIT 开源许可证
├── README.md            # 英文文档
└── README.zh.md         # 中文文档
```

---

## 项目内容

* **SystemVerilog RTL 与 Vivado `300.000 MHz` 签核流（[`rtl/`](rtl/)、[`scripts/zcu102/round_flow/`](scripts/zcu102/round_flow/)）**：完整的解耦双引擎 Zynq UltraScale+ MPSoC 加速器设计（`1,346` 颗 `DSP48E2`）与全自动物理收敛门禁脚本（`WNS ≥ 0`、`WHS ≥ 0`、`WPWS ≥ 0`、`0` 布线错误、`0` 严重 DRC）。
* **免重编比特流与独立启动镜像（[`bitstream/`](bitstream/)）**：提供同时支持网口与 SD 双模式的 `spikformer_zcu102_300mhz.bit`（`25.28 MiB`，`BUILD_ID=0x26122201`）、硬件移交文件 `spikformer_zcu102_300mhz.hwh` 与独立启动镜像 `BOOT.BIN`（`25.61 MiB`）。
* **Cortex-A53 裸机固件（[`sw/`](sw/)、[`scripts/zcu102/round_flow/board/`](scripts/zcu102/round_flow/board/)）**：包含千兆 UDP 环形推流接收（`spikformer_eth_stream.elf`）、FAT32 SD 双缓冲读取（`spikformer_sd.elf`）、`TI INA226` 7 路 PL 稳态测功固件（`steady_diag_v4_r6.elf`）及完整重编脚本。
* **内置权重与校验激励（[`weights/`](weights/)、[`images/`](images/)）**：源自 [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3) 的预打包 `W10A3` **E-SpikeFormer** 权重、`50,000` 条验证集标签（`labels.txt`）、标准图像序号映射表（`val_canonical_ids.txt`）、10 图金标准激励（`campaign10.bin` / `golden_logits_q6.bin`）以及 80 图稳态测功激励（`campaign64_plus16.bin`）。

---

## 数据集准备

模型权重与 50,000 条真值标签均已内置于 [`weights/`](weights/)。由于 ImageNet-1K 许可限制，原始验证集 JPEG 图片不包含在 Git 仓库中；克隆仓库后按以下步骤准备即可：

```bash
git clone https://github.com/HoseaLinn/E-SpikeFormer-FPGA.git
cd E-SpikeFormer-FPGA
```

### 0. 免数据集 10 图快速冒烟测试（无需下载 ImageNet）

在准备 50,000 张全集前，可直接利用仓库内置的 `weights/campaign10.bin` 验证 JTAG、DDR4、千兆网口与硬件逐字节精度：

```bash
python run_eth.py --images 10 --skip-power
```

### 1. 打包原始 ImageNet-1K 验证集（支持任意路径与目录格式）

先安装打包所需的轻量级 Python 依赖（`numpy`、`Pillow`）：

```bash
pip install -r requirements.txt
```

[`scripts/dataset/pack_imagenet_val.py`](scripts/dataset/pack_imagenet_val.py) 会结合 [`weights/imagenet_class_index.json`](weights/imagenet_class_index.json) 和 [`weights/val_canonical_ids.txt`](weights/val_canonical_ids.txt)，**自动识别常见 ImageNet-1K 验证集目录结构**并严格按 [`weights/labels.txt`](weights/labels.txt) 的标准顺序打包：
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
  * `--backend python`（**默认**，多进程 Pillow+NumPy）：无需 MATLAB，数分钟完成 50,000 张打包，实测 Top-1 准确率 **`~74.0%`**（因 Pillow bicubic 与 MATLAB `imresize` 在约 0.03% 像素上存在 1 LSB 舍入差异，全集 `Golden SHA-256` 会显示 `DIFF`，属于正常现象，脚本会正常完成并退出码为 `0`）。
  * `--backend matlab`（**可选**，需安装 MATLAB 与 Image Processing Toolbox）：单次批处理 MATLAB 会话完成全部打包（自动用 Pillow 预处理 CMYK 图片 `ILSVRC2012_val_00019877.JPEG`），可 **`100%` 逐字节复现 Golden SHA-256**（`37,020 / 50,000 = 74.04%`）。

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
4. **≤ 10 图自动兜底**：传入 `--images 10` 且未显式指定 `--dataset-dir` 时，自动使用 `weights/campaign10.bin`。

对于 **SD 卡模式**：准备 ≥ 16 GB 的 **FAT32** 格式 SD 卡（Windows 下大于 32 GB 的 SD 卡需使用 Rufus / GUIFormat 等工具格式化为 FAT32），将 `local_datasets/sd_card_fat32/` 下的全部内容（`BOOT.BIN`、`PAYLOAD/`、`IMAGES/`、`TOOLS/`）复制到 SD 卡根目录后插入 ZCU102 `J100`。

---

## 在 Xilinx ZCU102 上运行

### **方式一：千兆网口传输图片（`run_eth.py`）**

主机通过千兆网口（`J73`）向板载 `1,024` 槽 DDR4 环形缓冲实时推流，单次连续流水完成全部 `50,000` 张推理（耗时 **`03:09`**，**`0`** 断流周期）。

1. 连接 **USB-JTAG（`J83`）** 与 **RJ45 千兆网线（`J73`）**，将启动拨码设为 `SW6[4:1] = 0000`，打开 ZCU102 电源（`SW1`），执行：
   ```bash
   python run_eth.py
   ```
2. 快速子集验证（如仅测试前 `5,000` 张并跳过测功）：
   ```bash
   python run_eth.py --images 5000 --skip-power
   ```
3. **热稳定 12 轮 INA226 功耗与能效复测（`2,304` 个校验稳态窗口）**：
   ```bash
   python -B scripts/zcu102/round_flow/board/run_12rounds_power.py \
     --bit bitstream/spikformer_zcu102_300mhz.bit \
     --build-id 0x26122201 \
     --out-dir results/power_12r
   ```
4. **跨平台网络配置提示（Windows / Linux / 多网卡 / 防火墙）**：
   * **Windows**：网线直连后系统会自动分配 `169.254.x.y`（APIPA），脚本会自动优先选择直连物理有线网卡。
   * **Linux**：网线直连通常不会自动分配 APIPA 地址，请先给连接 ZCU102 的网卡配置静态 IP 再运行：
     ```bash
     sudo ip addr add 192.168.102.1/24 dev <网卡名>
     sudo ip link set <网卡名> up
     python3 run_eth.py --pc-ip 192.168.102.1 --board-ip 192.168.102.10
     ```
   * **多有线网卡主机**：若电脑同时连接校园网/办公网与 ZCU102，可通过 `--pc-ip <主机IP> --board-ip <板卡IP>` 显式指定直连网卡。
   * **防火墙**：若握手超时，请放行 UDP `9999` 端口（或通过 `--udp-port` 指定其他端口）。
   * **测试自编译比特流**：可执行 `python run_eth.py --list-versions` 查看内置版本，或通过 `python run_eth.py --bit /path/to/custom.bit` 直接部署自编译比特流（自动读取硬件 `BUILD_ID`）。

### **方式二：SD 卡图片存储（`run_sd.py` 与 `BOOT.BIN`）**

使用同一份 `spikformer_zcu102_300mhz.bit` 比特流直接从板载 FAT32 SD 卡（`J100`）读取预打包图片分块（`/IMAGES/C0000.BIN..C4999.BIN`）：

* **JTAG 实时进度监控与测功报告**：插入准备好的 FAT32 SD 卡至 `J100`，连接 **USB-JTAG（`J83`）** 并上电，执行：
  ```bash
  python run_sd.py
  ```
* **SD 卡独立上电启动（免主机）**：确认 FAT32 SD 卡包含 `/BOOT.BIN`（取自 [`bitstream/BOOT.BIN`](bitstream/BOOT.BIN)）、`/PAYLOAD/*.BIN`、`/IMAGES/C0000.BIN..C4999.BIN` 与 `/TOOLS/LABELS.TXT`，将启动拨码设为 `SW6[4:1] = 0101` 后上电，预测结果自动写入 `/RESULTS.TXT`。

---

## RTL 仿真与比特流重编

所有仿真与综合脚本均自动通过 `PATH` 或标准环境变量（`XILINX_VIVADO`、`VIVADO_BIN`、`XILINX_VITIS`、`XSCT_BIN`）查找工具链，无需修改任何路径即可在任意 Windows / Linux 主机复现。

### **1. 300 MHz 全链周期精确 RTL 仿真（10 图 Q6 金标准比对）**

* **Verilator（推荐 — Linux 或 Windows + WSL 下速度最快，需 Verilator ≥ 5.026）**：
  ```bash
  # 10 图全链仿真（开启内部断言与延迟 BUFGCE 门控建模，逐一校验全部 10,000 个 Q6 Logits）
  python sim/run_verilator.py --images 10 --asserts --delayed-ce --jobs 8

  # Winograd 双瓦片独立单元测试（4,096 个输出对照标量参考 MAC）
  python sim/run_verilator.py --tile-test --jobs 8
  ```
  预期实测输出：
  ```text
  [PASS]    Dual_Engine (300 MHz): 1,123,915.1 cyc/img | 266.92 FPS | 1,020.48 GOPS | ovlp=92.9% | logits=10000/10000 EXACT
  ```
* **Vivado XSim（原生 Windows / Linux，无需安装 Verilator）**：
  ```bash
  python -B scripts/zcu102/round_flow/run_vivado_fullchain_xsim.py --images 10 --asserts
  ```

### **2. 从源码重编 `300.000 MHz` 比特流与裸机固件（`Vivado / Vitis 2025.1`）**

```bash
# 从 RTL 源码完整重跑 300.000 MHz 综合、布局布线、时序收敛与门禁签核生成比特流
python -B scripts/zcu102/round_flow/run_round_fast_e2e.py --round-tag zcu102_300mhz --build-id 0x26122201 --build-only

# 可选：重编 Cortex-A53 测功与千兆网口推流裸机固件（需安装 Vitis 2025.1）
python -B scripts/zcu102/round_flow/board/fw_r6/build_fw_r6.py
python -B scripts/zcu102/round_flow/board/fw_eth_stream/build_fw_eth.py
```

---

## 电路性能

> **板测统一口径说明**：下文核心吞吐、功耗、能效与单图能耗均以 **热稳定 12 轮（`R07–R18`，剔除前 6 轮 `R01–R06` 升温预热，共 `2,304` 个校验稳态窗口、`61,440` 次推理，板载 `PL SYSMON` 实测结温均值 `53.11 °C`）** 的 `TI INA226` 实测均值确定。

| 指标 | 实测 / 签核结果 | 统计口径 |
| ---- | --------------- | -------- |
| **目标器件与主频** | Xilinx ZCU102（`xczu9eg-ffvb1156-2-e`），**`300.000 MHz`** | `0.200 ns` 根时钟输入抖动 |
| **Vivado `2025.1` 时序签核** | **`WNS = +0.007 ns`**、**`TNS = 0.000 ns`**（`0 / 876,454`） · **`WHS = +0.010 ns`**、**`THS = 0.000 ns`**（`0 / 876,454`） · **`WPWS = +0.167 ns`**（`0 / 279,084`） | `0` 严重 DRC、`0` 布线错误 |
| **PL 资源占用** | **`181,815` LUTs**（`66.34%`） · **`255,475` FFs**（`46.61%`） · **`719` BRAM36**（`78.84%`） · **`1,346` DSP48E2**（`53.41%`） | 布线后实际占用 |
| **ImageNet-1K 准确率（50,000 张）** | **`37,020 / 50,000 = 74.04%` Top-1** · **`Golden SHA-256 = PASS`** | 1GbE `1 × 50,000` 连续流（`03:09`，`STARVE = 0`，`FAULT = 0x0`） |
| **稳态周期与吞吐** | **`1,131,496.8 cycles/图`** → **`265.14 FPS`**（**`1,013.64 GOPS`**，`3.77 ms/图`） | 热稳定 12 轮（`R07–R18`，`3.823 GOP/图`） |
| **DSP 算力效率** | **`0.753 GOPS/DSP`** | `1,013.64 GOPS / 1,346 DSP48E2` |
| **片上结温（`SYSMON`）** | **`53.11 °C`（PL）** / **`53.42 °C`（PS）** | 热稳定 12 轮（`R07–R18`）均值 |
| **PL 7 轨功耗（`TI INA226`）** | **`8.480 W`**（单图能耗 **`31.98 mJ/img`**） | 热稳定 12 轮（`R07–R18`）均值 |
| **PL 7 轨能效比** | **`119.53 GOPS/W`** | 热稳定 12 轮（`R07–R18`）均值 |
| **核心轨 `VCCINT` 功耗 / 能效** | **`7.991 W`** → **`126.85 GOPS/W`**（`30.14 mJ/img`） | 热稳定 12 轮（`R07–R18`）均值 |
| **`PS+PL` 17 轨功耗 / 能效** | **`10.494 W`** → **`96.60 GOPS/W`**（全 18 轨含 `VCC3V3`：`10.518 W`） | 热稳定 12 轮（`R07–R18`）均值 |
| **Vivado `2025.1` 仿真功耗** | **`5.260 W` PL**（`4.604 W` 动态 + `0.656 W` 静态） → **`192.71 GOPS/W`**（全片 `7.575 W`） | 布线后无向量估算 |
| **10 图周期精确 RTL 仿真** | **`1,123,915.1 cycles/图`** → **`266.92 FPS`**（**`1,020.48 GOPS`**），重叠率 **`92.9%`** | `10,000 / 10,000` Q6 Logits 逐位一致 |

### **PL 7 轨分项功耗（热稳定 12 轮 `R07–R18`，PL 结温 `53.11 °C`）**

| `VCCINT` | `VCCAUX` | `VCCBRAM` | `MGTAVCC` | `MGTAVTT` | `VCC1V2` | `VADJ_FMC` | **PL 7 轨合计** |
|---:|---:|---:|---:|---:|---:|---:|---:|
| `7.9909 W` | `0.3776 W` | `0.0533 W` | `0.0210 W` | `0.0208 W` | `0.0164 W` | `0.0001 W` | **`8.4800 W`** |

### **千兆网口 `50,000` 张全集验证输出（`python run_eth.py --skip-power`）**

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

*（千兆网口 50,000 张全集内部稳态周期 `1,131,428.2 cycles/img` 与热稳定 12 轮稳态窗口 `1,131,496.8 cycles/img` 仅差 `0.006%`，两套实测工作状态高度一致。）*

---

## 硬件架构

1. **SFA 训练 `W10A3` `multi-spike` 量化与阈值融合**：直接对经 **Spike Firing Approximation (SFA)** 训练得到的 `{0, 1, 2, 3, 4}` `multi-spike` 整数激活执行单步乘加，并将 `BatchNorm` 与脉冲阈值融合进整数比较器，全片零浮点、零 `Softmax` / `LayerNorm` / `GeLU` 开销。
2. **解耦双引擎跨图流水（`92.9%` 重叠率）**：将卷积主阵列与 Transformer 算力彻底静态解耦（`STATIC_SHARED_ARRAY = 1`），在双上下文缓冲上使第 $k$ 张图的 Transformer 阶段与第 $k+1$ 张图的卷积阶段并行重叠，消除动态借用停顿。
3. **双瓦片 `multi-spike` 二维 Winograd $F(2\times2, 3\times3)$ 卷积阵列（`744` 颗 `DSP48E2`）**：以 `4 簇 × 6 PE × 31 DSP`（每行第 32 通道映射至 LUT 逻辑）实现 Winograd 双瓦片与双空间位置同拍乘加，并在 `multi-spike` 变换因子为 `0` 时保持权重输入零翻转。
4. **DSP/LUT 混合 Transformer 私有线性阵列与 8 路并行注意力（`504` 颗 `DSP48E2`）**：双空间 Transformer 通道（`2 × 252` 颗 `DSP48E2`）结合双打包 `DSP48E2` 与面向 `{0..4}` `multi-spike` 操作数的 `LUT6_2`/`CARRY8` 移位加法单元，配合 8 路并行脉冲自注意力与片上常驻权重库，在大幅缩减 DSP 用量的同时提升整体吞吐。
5. **紧致 RGB Stem（`84` 颗 `DSP48E2`）与 7 路并行 `BUFGCE` 时钟门控**：采用 4-tap 行流式相位变换 RGB Stem（加 `14` 颗辅助 DSP 共 **`1,346` 颗 `DSP48E2`**），配合同源 `MMCM` 扇出的 7 路等延迟组 `BUFGCE` 时钟门控与无损 SDP BRAM 写使能提升。
6. **双模式 `1,024` 槽 DDR4 环形流控与分块外壳**：单比特流同时支持信用门控的千兆网口 `50,000` 张零断流环形推流与 FAT32 SD 卡 `10` 图分块批处理。

---

## 许可协议与致谢

本项目采用 [MIT 开源协议](LICENSE)。

* **Man Yao 等（*E-SpikeFormer* / [Spike-Driven-Transformer-V3](https://github.com/BICLab/Spike-Driven-Transformer-V3)，BICLab）** — 本项目的 **E-SpikeFormer** 算法模型与 **Spike Firing Approximation (SFA)** `multi-spike` 训练方法均源自该开源项目。
* **[llama-fpga](https://github.com/adamgallas/llama-fpga)** 与 **[text-to-collage](https://github.com/ChefZihengChen/text-to-collage)** — README 结构与双语切换设计参考。
* **Xilinx Vivado / Vitis** — RTL 仿真、`UltraScale+` 物理实现与 MPSoC 裸机工具链。
