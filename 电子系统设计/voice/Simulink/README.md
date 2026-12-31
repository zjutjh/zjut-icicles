# 数字化语音存储与回放前端仿真

本目录为语音存储与回放系统的语音前置滤波放大电路仿真。模型采用原生 Simscape Electrical 元件，模拟麦克风偏置、LM358 两级放大和语音带通滤波过程。

## 文件说明

- `voice_frontend_native_simscape.slx`：原生 Simscape 仿真模型。
- `voice_native_simscape_model.png`：模型整体截图。
- `voice_native_simscape_waveforms_1.png`：启动至稳态的完整波形，可观察电容充电和运放退出饱和的过程。
- `voice_native_simscape_waveforms_2.png`：稳态波形，分别显示麦克风输入、第一级放大输出和最终 `AUDin` 输出。

## 运行环境

- MATLAB R2025a（或兼容版本）
- Simulink
- Simscape
- Simscape Electrical

## 运行方法

1. 使用 MATLAB 打开 `voice_frontend_native_simscape.slx`。
2. 点击顶部绿色三角形“运行”。
3. 仿真结束后，双击模型底部的 `Scope_MIC_STAGE1_AUDIN` 查看波形。

示波器中的三路信号分别为：

- `MIC`：带直流偏置的麦克风等效输入。
- `STAGE1`：LM358 第一级放大器输出。
- `AUDIN`：滤波并放大后的最终输出，送往 STM32 ADC。

模型输入为 5 mVpk、1 kHz 的麦克风等效信号，采用 +5 V 单电源。稳态时 `AUDin` 约为 0.83～2.57 V，处于 STM32 ADC 的 0～3.3 V 输入范围内。

> 启动阶段由于电容充电和直流工作点建立，波形会出现缓慢变化或运放短暂饱和；观察最终稳态结果时以仿真末段波形为准。
