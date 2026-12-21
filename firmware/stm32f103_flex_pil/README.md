# STM32F103C8 柔性关节 PIL（处理器在环）与 DWT WCET 固件

独立裸机固件子工程（不影响 `firmware/stm32f103/` 的既有 Keil M1/FOC 工程），复用仓库内共享的 `control_core/flex_joint_ctrl.{h,c}` 与 `control_core/flex_pil_protocol.{h,c}`。

## 硬件接线（沿用现有 STM32F103C8 串口接线，无需改动）

- **主频**：HSE 8 MHz 晶振 → PLL ×9 = 72 MHz（Flash 2 等待周期，APB1 = 36 MHz，APB2 = 72 MHz）
- **USART2**：`PA2 (TX)`、`PA3 (RX)`，默认 **230400 bps**（与既有 M1 固件串口一致；编译时可传 `PIL_UART_BAUD=921600` 切高速）
- **零功率风险**：本固件不驱动 TIM1 PWM 与功率桥，仅执行控制器算法、DWT 周期计时与栈水印统计。

## 构建命令（GNU Arm Embedded Toolchain）

```bash
make -C firmware/stm32f103_flex_pil
```

产出位于 `build/stm32f103_flex_pil/`（不入版本控制）：
- `stm32f103_flex_pil.elf / .hex / .bin / .map`
- `*.su` 编译器静态栈深度报告 + 自动 Flash (≤ 64 KiB) / RAM (≤ 18 KiB + 2 KiB 栈) 预算检查

## 上板实测（用户手工烧录后执行）

1. 使用 DAP/ST-Link 烧录 `stm32f103_flex_pil.hex` 并 Reset，串口会输出版本与 1 kHz 自测基线：
   - `FW1,21-22-50,FLEX_JOINT_PIL_STM32F103C8`
   - `PIL_BENCH,F32_AVG=...,F32_WCET=...,Q20_AVG=...,Q20_WCET=...,STACK_PEAK=...`
2. 运行 PC 端 PIL 闭环核验（支持浮点与 Q20 定点双模式对比）：
   ```powershell
   python tools/flex_pil_host.py --port COM9 --baud 230400 --out-dir build/flex-pil-hw
   ```
3. 无板卡时可在主机跑协议与 C 核端到端干跑（CI 云端同样自动执行）：
   ```bash
   python tools/flex_pil_host.py --sim-mcu-lib build/flex-joint-sil/libflex_joint_core_shared.so --out-dir build/flex-pil-sim
   ```
