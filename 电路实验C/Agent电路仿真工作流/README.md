# Agent 电路仿真工作流（Multisim 14.0）

> 用 Agent（Claude Code 等支持 MCP 的客户端）驱动 NI Multisim 14.0：从 SPICE 网表生成**可编辑的 `.ms14` 原理图**，调用 Multisim 原生仿真引擎跑 OP / AC / TRAN / 参数扫描，输出 CSV、图表与报告。
>
> 配套《电路实验》3.3–3.7 五个教材实验（叠加定理、戴维南定理、动态电路、正弦稳态、谐振电路）的完整脚本与实测产物，按教材原图复现，**不需要手搓原理图**。

本目录是 [zjutjh/zjut-icicles](https://github.com/zjutjh/zjut-icicles) 的一个社区贡献，基于 NI Multisim **14.0（32 位）** 实测整理。

---

## 实测环境

| 项 | 值 |
|----|----|
| 操作系统 | Windows 11 x64 |
| 仿真软件 | NI Multisim 14.0.593.0（32 位，`C:\Program Files (x86)\National Instruments\Circuit Design Suite 14.0\multisim.exe`） |
| 32 位 Python | 3.12.10 embeddable（项目内 `.runtime\python32`，不改 PATH / 注册表） |
| Python 包 | `pywin32` 312、`multisim-mcp==1.3.1`（`mcp 2.3.0`、`cryptography 48.0.1`） |
| Node 解码器 | `electronics-workbench-decoder@0.2.0`（项目内 `.runtime\node`） |
| 原理图模板包 | 从本机 14.0 自带 samples 生成的 schema 2 模板包（162 个模板） |
| Agent 接入 | Claude Code 项目级 `.mcp.json`，`multisim` MCP，`core` profile 共 34 个工具 |
| 上游参考 | [yxy050208/multisim-mcp](https://github.com/yxy050208/multisim-mcp) v1.3.1、[zuoliangyu/multisim-spice](https://github.com/zuoliangyu/multisim-spice)、[llyy-t/multisim-file-tools](https://github.com/llyy-t/multisim-file-tools) 等（见文末） |

> 本包**不包含** `vendor/` 上游仓库克隆、`.runtime/` 二进制运行时、实验报告 docx/pdf 和教材拍照（版权原因）。运行时按 [docs/SETUP.md](docs/SETUP.md) 从本机 Multisim 14.0 安装目录重新生成，全部步骤已实测。

---

## 工作流架构

```
Agent（Claude Code / 任意 MCP 客户端）
  │  MCP stdio（core profile，34 tools）
  ▼
multisim-mcp 1.3.1（项目内 32 位 Python，COM worker 隔离）
  ├─ 原理图层：schematic_builder + 本地模板包 → 可编辑 .ms14 + PNG
  ├─ 仿真层：DoCommandLine + SPICE 网表 → OP / AC / TRAN / DC sweep → raw / CSV / 图表
  └─ 交付层：双语 HTML/PDF 报告 + manifest + 拓扑 diff 证据
  ▲
  本地补丁与扩展
  ├─ patches/transient-fresh-circuit.patch   14.0 瞬态前强制新建空白电路（修复 run_circuit_experiment）
  ├─ patches/ce-textbook-profile.patch       教材图 1.2.1 共射放大器排布（vertical_c 旋转）
  └─ mcp/components-14.0.json                14.0 组件 manifest（R / C / L / V / OPAMP5 逐族原生验证）
```

**14.0 的关键差异**（相对上游只验证过的 14.3）：

- Multisim 的 COM 自动化服务器是 **32 位**，64 位进程创建会报 `REGDB_E_CLASSNOTREG (0x80040154)`，所以用了项目内便携 32 位 Python。
- 14.0 的 `MultisimCircuit` **没有** `RLCValue` / `SetRLCValue` / `CircuitParameterValue` / `SetCircuitParameterValue`；仿真主路径是 `DoCommandLine` + SPICE3 ASCII raw。
- `compatibility/` 只有 `components-14.3.json`，14.0 直接跑自然语言入口会报 `no component manifest is available for Multisim 14.0`；本包补了逐族验证过的 `components-14.0.json`。
- `run_circuit_experiment` 复用了已打开的原理图电路导致瞬态 `Internal simulation error`，本地补丁在每次仿真前无条件新建空白文档后修复。

更多细节、5 个上游仓库的逐项评估与能力矩阵见 [docs/RESEARCH.md](docs/RESEARCH.md)；所有踩过的坑见 [docs/PITFALLS.md](docs/PITFALLS.md)。

---

## 目录结构

```
Agent电路仿真工作流/
├── README.md                  ← 本文件
├── docs/
│   ├── SETUP.md               从零搭建 14.0 Agent runtime 的完整步骤
│   ├── PITFALLS.md            实测踩坑速查
│   └── RESEARCH.md            14.0 兼容性实测与上游仓库评估（原文脱敏）
├── mcp/
│   ├── mcp.json.example       Claude Code 项目级 MCP 配置模板（<项目根> 占位符）
│   └── components-14.0.json   14.0 组件 manifest（复制到 site-packages/multisim_mcp/compatibility/）
├── patches/
│   ├── transient-fresh-circuit.patch
│   └── ce-textbook-profile.patch
├── scripts/                   30 个核心脚本（见下表）
└── runs/                      5 个教材实验的精简产物（summary.json / 图表 / .ms14 / 关键 CSV）
    ├── exp_superposition/     《电路实验》3.3 叠加定理
    ├── exp_thevenin/          3.4 戴维南定理
    ├── exp_dynamic/           3.5 动态电路
    ├── exp_36_book/           3.6 正弦稳态
    └── exp_resonance/         3.7 谐振电路
```

**重要**：脚本用 `Path(__file__).resolve().parents[1]` 作为项目根，并约定运行时在 `<项目根>/.runtime/`、仿真产物在 `<项目根>/runs/`。把本目录拷贝到一个**不含空格**的本地路径（例如 `D:\AgentCircuitSim\`）后，直接把它当项目根即可。

---

## 快速开始

1. **拷贝本目录**到本地无空格路径（如 `D:\AgentCircuitSim`），确认 `scripts\`、`runs\` 位于其下。
2. **搭建 runtime**：按 [docs/SETUP.md](docs/SETUP.md) 依次完成：便携 32 位 Python → `pywin32` / `multisim-mcp==1.3.1` → Node 解码器 → 从本机 14.0 samples 生成模板包 → 复制 `components-14.0.json` → 应用两个 patch。
3. **配置 MCP**：复制 `mcp\mcp.json.example` 为项目根的 `.mcp.json`，把 `<项目根>` 替换为实际绝对路径（JSON 里反斜杠要写成 `\\`）。
4. **自检**：
   ```powershell
   . .\scripts\multisim-env.ps1
   .runtime\python32\python.exe -m multisim_mcp.cli doctor --json --lang zh --connect
   ```
   期望：Python / 32 位 / pywin32 / COM 注册与连接全部 `pass`，模板包与 `.ms14` 编解码器 `pass`（或仅剩 4 个扩展载体 warn，不影响 R/C/L/V/I/D/Q 等核心器件）。
5. **跑一个例子**（3.7 谐振，约 1–2 分钟）：
   ```powershell
   . .\scripts\multisim-env.ps1
   & $env:MULTISIM_MCP_PYTHON scripts\run_book_37.py
   ```
   产物写入 `runs\exp_resonance\`。然后在 Claude Code 中打开该项目目录，即可用自然语言让 Agent 调用 `multisim` 工具生成、检查、仿真电路。

---

## 教材实验清单与实测结果

教材：余佩琼等《电路实验》（北京理工大学出版社 2023-09，ISBN 978-7-5763-2922-3）。

| 实验 | 采集/建图脚本 | 实测要点 | 产物目录 |
|------|----------------|----------|----------|
| 3.3 叠加定理 | `run_book_33.py`、`plot_book_33.py`、`plot_superposition.py` | 图 3-3-1：Us1=6 V、Us2=12 V、R1=R3=R4=510 Ω、R2=1 kΩ、R5=330 Ω（Us2 下端接 B2 不接地）。共同作用 I1=1.9256 mA、I2=5.9880 mA、I3=7.9136 mA、U3=4.0359 V，与书中仪表读数逐项一致（≤0.03%）；8 个响应严格叠加（差 <3e-15），Us2 加倍时精确加倍。R5 换 1N4007 后叠加失效。 | `runs/exp_superposition/` |
| 3.4 戴维南定理 | `run_book_34.py`、`build_book_34_schematics.py`、`make_book_34_figures.py` | Uoc=16.9976 V、Isc=32.695 mA、Req=519.88 Ω（书中 16.998 V / 32.696 mA / 519.88 Ω）；Pmax=298.2337 mW @ R5=520 Ω。注意图 3-4-6 的电源是 Us=20 V（图 3-4-1 为 12 V）。 | `runs/exp_thevenin/` |
| 3.5 动态电路 | `run_book_35.py`、`build_book_35_schematics.py`、`make_book_35_figures.py`、`relayout_35.py` | RC 充放电与电阻电压响应，C 扫描 2/8/14/20 nF，R 扫描 1/5/9/13 kΩ；波形 CSV 与图表齐全。 | `runs/exp_dynamic/` |
| 3.6 正弦稳态 | `run_36_book.py`、`build_36_book_schematics.py`、`build_36_lamp_schematic.py`、`make_lamp_template.py`、`fig_36_book.py` | 图 3-6-1：一只灯 Ur=207.66 V、Uc=72.64 V、φ=19.28°；两只灯并联 Ur=180.26 V、Uc=126.12 V、φ=34.98°，均满足 √(Ur²+Uc²)=220 V。图 3-6-2：IL=314.0 mA 不变，IC 线性增至 691.2 mA，C≈4 μF 时 I 最小 139.0 mA，P=30.57 W，cosφ 峰值 0.999 @4 μF。 | `runs/exp_36_book/` |
| 3.7 谐振电路 | `run_book_37.py`、`build_book_37_schematics.py`、`resonance_routing.py`、`make_book_37_figures.py` | 串联：f0=2.904 kHz（理论 2.9058 kHz）、fL=2.423 kHz、fH=3.484 kHz、Q≈2.74；R=1 kΩ 时 BW=5.305 kHz。并联：陷波 23.442 kHz（理论 23.215 kHz，Q≈68.5），Bode 900+ 点。 | `runs/exp_resonance/` |

另附工具链回归脚本 `run_benchmarks.py`：RC 低通 AC（−3 dB @1584.9 Hz，理论 1591.5 Hz）、RLC 阶跃（过冲 16.305%，理论 16.3%）、二极管半波整流（纹波 1.509 V）、BJT 共射（IC=1.372 mA、1 kHz 增益 158.694 / 44.01 dB），全部与理论/参考一致。

### 脚本索引

| 类别 | 脚本 |
|------|------|
| 环境与自检 | `multisim-env.ps1`（设置 `MULTISIM_MCP_*` 环境变量）、`apply_transient_fix.py`（补丁应用，幂等）、`run_overlay.py`（扩展载体 overlay 工具 wrapper）、`verify_manifest_14.py`（验证 14.0 manifest 的 RL/OPAMP5 模板）、`run_benchmarks.py` |
| 3.3 叠加 | `run_book_33.py`、`plot_book_33.py`、`plot_superposition.py`、`fix_d1_model.py`（1N4007 模型回写） |
| 3.4 戴维南 | `run_book_34.py`、`build_book_34_schematics.py`、`make_book_34_figures.py`、`straighten_wires.py`、`fix_i_source_symbol.py`、`add_schematic_text.py` |
| 3.5 动态 | `run_book_35.py`、`build_book_35_schematics.py`、`make_book_35_figures.py`、`relayout_35.py` |
| 3.6 正弦稳态 | `run_book_36.py`、`run_36_book.py`、`build_36_book_schematics.py`、`build_36_lamp_schematic.py`、`make_lamp_template.py`、`fig_36_book.py` |
| 3.7 谐振 | `run_book_37.py`、`build_book_37_schematics.py`、`resonance_routing.py`、`make_book_37_figures.py` |
| 模电补充 | `plot_ce_results.py`（共射 Q 点 / THD 绘图）、`fix_q1_model.py`（修 Q 模板内联 `.model` + 模型名对齐，解决 SPICE netlist check 报错） |

说明：

- 报告填写脚本 `fill_*_report.py` 与 `export_report_pdf.py` 依赖课程实验报告模板且含个人署名，未包含在本包中；仿真数据、原理图、图表与 `summary.json` 已足够自行成文。
- `fix_i_source_symbol.py`、`make_lamp_template.py`、`fix_q1_model.py` 等是"模板后处理"脚本，修改的是 `.runtime\component-pack-14.0\` 下的共享模板或生成的 `.ms14`；重新生成模板包后按需重跑。**不要**把修改后的模板包提交回仓库（源自 NI 安装目录的许可材料）。
- `make_lamp_template.py` 已把硬编码路径改为相对项目根。

---

## 上游仓库与致谢

| 仓库 | 用途 | 本包中的角色 |
|------|------|--------------|
| [yxy050208/multisim-mcp](https://github.com/yxy050208/multisim-mcp) v1.3.1 | 大型 MCP（core 34 tools）+ 原理图 builder + 实验闭环 | 核心运行时；本包提供 14.0 manifest 与两个本地补丁 |
| [zuoliangyu/multisim-spice](https://github.com/zuoliangyu/multisim-spice) | SPICE 网表规范、ngspice 自检、`.ms14` 回写 | 网表与方法论参考 |
| [llyy-t/multisim-file-tools](https://github.com/llyy-t/multisim-file-tools) | `.ms14` 离线解码 + COM 命令引擎 CLI | 轻量 CLI 参考（32 位 Python） |
| [fenxin-fx/codex-multisim-mcp](https://github.com/fenxin-fx/codex-multisim-mcp) | Win32 GUI 自动化（放置/连线/截图） | 可选 GUI 补充层 |
| [wzyn20051216/multisim-skills](https://github.com/wzyn20051216/multisim-skills) | 14.3 派生 skill | 仅作审图规范参考，未采用 |

- `electronics-workbench-decoder`（npm，`0.2.0`）提供 `.ms14` 的 `ewd`/`ewe` 编解码器。
- 本包**不包含**上述上游仓库的源码或二进制；请按 [docs/SETUP.md](docs/SETUP.md) 从官方仓库安装，并遵守各自的许可证。
- 本仓库（zjut-icicles）贡献部分按仓库 README 的 CC-BY-NC-SA 许可发布；教材内容（含电路图参数与提问）版权归原书作者所有，本包不含教材扫描件。资料仅供参考，请自行判断适用性。

## 已知限制

- 仅实测 **Multisim 14.0**；14.3 的 COM 能力更强（可读写 `RLCValue` 等），补丁针对 14.0 的缺失设计，升级 `multisim-mcp` 后需重跑 `scripts\apply_transient_fix.py` 并重新 `git apply` `ce-textbook-profile.patch`。
- `MULTISIM_MCP_TOOL_PROFILE=core` 只暴露 34 个工具；需要实验闭环时可在 `.mcp.json` 里改为 `experiment`（92 个工具）或直接用 Python 调 `multisim_mcp.server`。
- 扩展载体（SWB / DFF8 / CD4017 / TIMER8）需要从本机 GUI 放置后提取模板才能让 `doctor` 达到 `full_workflow_ready=true`，操作方法见 `docs/RESEARCH.md` 4.10；不影响本包实验。
- 虚拟白炽灯等交互式元件不能靠模板移植，3.6 采用额定等效电阻（220 V / 25 W → 1936 Ω）建模，与教材读数差约 0.2%。
