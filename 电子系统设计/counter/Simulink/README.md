# 等精度频率计波形变换电路仿真

本目录为等精度频率计前端波形变换电路的 Simulink/Simscape 仿真文件。模型用于将小幅度正弦信号经过 NE5532 调理后，由 LM311 转换为同频方波，供 FPGA 计数。

## 文件说明

- `equal_waveform_transform_native_simscape.slx`：原生 Simscape 仿真模型。
- `equal_native_simscape_model.png`：模型整体截图。
- `equal_native_simscape_waveforms1.png`：分开的输入、调理输出和方波输出结果。

## 运行环境

- MATLAB R2025a（或兼容版本）
- Simulink
- Simscape
- Simscape Electrical

## 运行方法

1. 使用 MATLAB 打开 `equal_waveform_transform_native_simscape.slx`。
2. 点击顶部绿色三角形“运行”。
3. 仿真结束后，双击模型底部的 `Scope_VIN_VOUT_COUT` 查看波形。

示波器中的三路信号分别为：

- `VIN`：输入正弦波。
- `VOUT`：NE5532 调理后的信号。
- `COUT`：LM311 输出方波。

正常情况下，`COUT` 与输入信号频率相同，电平约为 0～5 V，这是模型电平，不能据此直接接入 FPGA；实板需核对输入允许电压及电平转换。

> 模型首次运行时可能出现电容初始条件相关警告；只要仿真能够完成并得到稳定波形，一般不影响结果。

