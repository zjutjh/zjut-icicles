# runs/ 精简产物索引

本目录是 5 个《电路实验》教材实验在 Multisim 14.0 上用 Agent 工作流跑出的**最终产物摘录**（用于展示数据形状与复现对照）。复现时脚本会覆盖/重写对应目录；原始 `.ms14.xml` 中间文件、预览页、日志、教材页面裁剪图与实验报告文档未包含在内。

约定：每个实验目录都保留 `summary.json`（结构化实测结果）、`figures/`（报告插图）、最终 `.ms14` 原理图（可用 Multisim 14.0 直接打开）及其 PNG 预览、关键 CSV 与校验 JSON。

## exp_superposition/ — 3.3 叠加定理

- `run_book_33.py` 生成；`plot_book_33.py` / `plot_superposition.py` 绘图。
- 原理图：`circuit_book.ms14`（教材图 3-3-1 线性电路，A4 带标题/节点/参数文字）、`circuit_book_diode.ms14`（图 3-3-2，R5 换 1N4007 的非线性电路）；预览 `report_linear.png` / `report_nonlinear.png`。
- 数据：`both.csv`、`us1_only.csv`、`us2_only.csv`、`us2_24.csv` 与 `nl_*.csv` 四种工况 DC 结果；`summary.json`；`final_book.net` / `final_book_diode.net` 连接表。
- 结论：线性电路 I1=1.9256 mA、I2=5.9880 mA、I3=7.9136 mA、U3=4.0359 V 与书中读数一致，8 个响应严格叠加（差 <3e-15）；R5→1N4007 后叠加失效（I1 1.595 vs 1.099 mA，U5 −0.646 vs +1.345 V）。
- `EXPERIMENT_REPORT.md` 为实验分析说明。

## exp_thevenin/ — 3.4 戴维南定理

- `run_book_34.py` 生成；`build_book_34_schematics.py` 生成 4 张原理图；`make_book_34_figures.py` 出图。
- 原理图：`schematics/circuit_341.ms14`（图 3-4-1，测 Uoc/Isc）、`circuit_342.ms14`（图 3-4-2，DC 扫描）、`circuit_344.ms14`（图 3-4-4，等效电路）、`circuit_346.ms14`（图 3-4-6，最大功率传输；**注意 Us=20 V**）。
- 数据：`summary.json`、`sweep_port_12.csv` / `sweep_thev.csv`（伏安特性叠合）、`open_*.csv` / `short_12.csv`、`load_*.csv`。
- 结论：Uoc=16.9976 V、Isc=32.695 mA、Req=519.88 Ω；Pmax=298.2337 mW @ R5=520 Ω。

## exp_dynamic/ — 3.5 动态电路

- `run_book_35.py` 生成；`build_book_35_schematics.py`、`relayout_35.py` 建图/重排；`make_book_35_figures.py` 出图。
- 原理图：`schematics/circuit_351.ms14`（图 3-5-1/2，RC 充放电）、`circuit_354.ms14`（图 3-5-4/5，电阻电压响应）。
- 数据：`fig_3_5_2.csv`、`fig_3_5_5.csv`（示波器波形），`fig_3_5_3_C{2,8,14,20}n.csv`（C 扫描），`fig_3_5_6_R{1,5,9,13}k.csv`（R 扫描），`summary.json`。

## exp_36_book/ — 3.6 正弦稳态

- `run_36_book.py` 采集；`build_36_book_schematics.py` / `build_36_lamp_schematic.py` 建图；`fig_36_book.py` 出图。
- 原理图：`schematics/circuit_361.ms14`（等效电阻版）、`circuit_361lamp.ms14`（图 3-6-1，白炽灯符号 + 等效电阻子电路）、`circuit_362.ms14`（图 3-6-2，功率因数提高）。
- 数据：`series_1lamp.csv` / `series_2lamp.csv`、`pf_C0.csv` … `pf_C10.csv`（并联 C 从 0 到 10 μF）、`summary.json`、`figures/fig_3_6_{1..5}.png`。
- 结论：一只灯 Ur=207.66 V、Uc=72.64 V、φ=19.28°；两只灯并联 Ur=180.26 V、Uc=126.12 V、φ=34.98°，均满足 √(Ur²+Uc²)=220 V。图 3-6-2：IL=314.0 mA 不变、IC 线性增至 691.2 mA、C≈4 μF 时 I 最小 139.0 mA、P=30.57 W、cosφ 峰值 0.999 @4 μF。

## exp_resonance/ — 3.7 谐振电路

- `run_book_37.py` 采集；`build_book_37_schematics.py` + `resonance_routing.py` 建图与布线；`make_book_37_figures.py` 出图。
- 原理图：`schematics/circuit_374.ms14`（图 3-7-4，RLC 串联谐振 + 波特仪 XBP1）、`circuit_379.ms14`（图 3-7-9，LC 并联谐振）。
- 数据：`series_bode_R{200,1000}.csv`、`series_sweep_R{200,1000}.csv`、`parallel_bode.csv`、`parallel_sweep_R{200,2000}.csv`、`summary.json`、`figures/fig_3_7_*.png` / `fig_summary.png`。
- 结论：串联 f0=2.904 kHz（理论 2.9058 kHz）、fL=2.423 kHz、fH=3.484 kHz、Q≈2.74，R=1 kΩ 时 BW=5.305 kHz；并联陷波 23.442 kHz（理论 23.215 kHz，Q≈68.5）。

## 说明

- 复现时按 `docs/SETUP.md` 搭好 runtime，然后 `. .\scripts\multisim-env.ps1` 并运行对应 `scripts\run_book_*.py`。
- 本目录中的 `summary.json` 原本记录了作者本机绝对路径，已统一脱敏为 `<项目根>`。
- 教材内容（电路图参数、表号、图号）属于余佩琼等《电路实验》（北京理工大学出版社 2023），仅作课程学习参考。
