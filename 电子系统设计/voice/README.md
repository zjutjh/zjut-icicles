# 数字化语音存储与回放

打开 MCU/USER/voice_storage_playback.eww 和 FPGA/voice_storage_playback_fpga.qpf。实际顶层是 VOICE.bdf，不是同目录下的同名 Verilog 工程文件。

## 接口

- PA0 → ADC1_CH0，TIM2 触发 8 kHz 采样，12 位数据取高 8 位存储。回放由 TIM1 驱动，PA4/DAC1 输出。
- 本版本 M25P16 使用 **SPI3**：PC9 片选、PC10 时钟、PC11 MISO、PC12 MOSI。不要套用 SPI2 版接线。
- PC4 向 FPGA PIN_65 提供约 1 kHz 消抖时钟。KAV 接 PB0，下降沿触发；FSMC 读取 0x6006000C 的低两位。

## 首次验证

仅使用允许清空的实验 Flash。K0 会整片擦除，完成后按 K1 录音，数秒后按 K3 停止，按 K2 回放，K3 可停止播放。录音长度保存在 RAM，复位后不能靠本程序自动恢复。

按键无响应时按 PC4 时钟 → KAV 下降沿 → D[1:0] 读数逐项检查；有录音计时却无声时，分别检查 PA0 输入、SPI3 写读和 PA4 输出。模拟前端模型只验证 ADC 之前的电路，不包含存储或回放链路。

## 模拟电路仿真

用 Multisim 14 打开 [电路工程](Multisim/语音存储与回放.ms14)。另有独立的 [Simulink 模型和波形说明](Simulink/)，无需同时运行两个软件。
