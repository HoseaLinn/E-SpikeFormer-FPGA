# ZCU102 Bare-Metal Cortex-A53 SD Host Firmware

| File | Description |
| ---- | ----------- |
| `spikformer_regs.h` | AXI-Lite control/status register ABI matching `rtl/v5_p24_production_axi_lite_top.sv` |
| `host_sd.c` | Non-blocking FAT32 SD-card `50,000`-image double-buffered evaluation firmware (`spikformer_sd.elf`) |
| `host_app.c` | Minimal single-image JTAG DDR bring-up reference host program |

Pre-built ZCU102 boot & runtime executables (`fsbl.elf`, `psu_init.tcl`, `spikformer_sd.elf`, and hardware platform `zcu102_system_300mhz.xsa`) are provided in [`../prebuilt/`](../prebuilt/).
