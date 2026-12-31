# 电子系统设计｜2026 课程项目

这里收录三个 STM32F407 课程工程。先按下表选择版本，再看各项目的接线、操作和验证范围。目录名使用英文，建议把单个项目复制到短英文路径（如 D:\lab\counter）后编译。

| 项目 | 单片机入口（相对项目目录） | FPGA 与仿真 |
|---|---|---|
| [等精度频率计](counter/) | MCU/USER/freq_counter.eww | FPGA/text.qpf；[Simulink](counter/Simulink/) · [Multisim](counter/Multisim/等精度频率计.ms14) |
| [数字化语音存储与回放](voice/) | MCU/USER/voice_storage_playback.eww | FPGA/voice_storage_playback_fpga.qpf；[Simulink](voice/Simulink/) · [Multisim](voice/Multisim/语音存储与回放.ms14) |
| [双音频信号发生器](tone/) | MCU/USER/dual_tone_generator.eww | 仅 MCU，需已有兼容键盘接口 |

## 如何复现

1. 使用 IAR Embedded Workbench for Arm 9.2 打开 .eww，选择 Debug → Rebuild All。入口为 MCU/USER/main.c。保留原始源码编码，双音频 main.c 用 GBK 打开。
2. 前两项用 Quartus II 13.1 打开对应 .qpf，目标器件 EP4CE6E22C8。顶层均为 BDF 原理图，不能只复制 Verilog 文件。两个项目的 FPGA 功能和引脚用途不同，切换项目须重新核对配置。
3. 模拟前端可独立用 MATLAB R2025a、Simulink、Simscape 和 Simscape Electrical 打开。配图为仿真参考，不是实测。
4. 在本机独立目录全量构建：三个 IAR Debug 工程均为 0 错误、0 警告。Quartus 均生成 .sof，频率计 10 条警告、语音 7 条警告。两者均缺少 .sdc，存在 I/O 约束不完整和 Timing requirements not met 报告。未验证实板时序、引脚电平及整机功能；上板前应对照板卡原理图核对并补齐约束。

保留原工程中第三方库、IP 和驱动的声明，其使用条件以相应文件及原作者许可为准。未附工具安装包或编译缓存。

本次在 R2025a 中两份模型均运行至结束。语音前端首次求解初始条件未收敛，求解器放宽优先级后完成。请区分启动瞬态和稳态，不要把初始波形当作实测结果。
