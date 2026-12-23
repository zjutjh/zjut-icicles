# AgentwithMultisim — 上游仓库研究与 14.0 兼容性实测

> **说明**：本文是 2026-11-10 的实测记录原文（本机绝对路径已脱敏为 `<项目根>`）。文中引用的 `runs/doctor/`、`vendor/` 等证据目录未随精简包上传；从零搭建步骤见 [SETUP.md](SETUP.md)，踩坑速查见 [PITFALLS.md](PITFALLS.md)。

日期：2026-11-10  
环境：Windows 11 Pro for Workstations / NI Multisim **14.0.593.0**（32 位）/ Python 3.13.14（64 位）/ 32 位 PowerShell 可用

---

## 0. 结论先行

1. **Multisim 14.0 的 COM 可用，但宿主必须是 32 位。** 64 位 PowerShell 创建 `MultisimInterface.MultisimApp` 直接 `REGDB_E_CLASSNOTREG`；32 位 PowerShell 连接成功，`VersionInfo = "Multisim 14.0"`。
2. **14.0 的 COM 比 14.3 少关键成员**：没有 `RLCValue` / `SetRLCValue` / `CircuitParameterValue` / `SetCircuitParameterValue`。所以「通过 COM 读写元件值」在 14.0 上不可行。
3. **14.0 的 `DoCommandLine` 完全可用**：`op` / `tran` / `ac` 都跑通并写出 SPICE3 raw。RC 低通 AC 在 158.49 Hz 得 −2.992 dB / −44.88°，与理论 −3 dB / −45° 吻合。**这是 14.0 上最可靠的仿真后端。**
4. **`.ms14` 离线解析与回写都可用**：PKWare DCL 解码成功（14.0 文件 `Schema="67"`）；`patch-ms14.ps1` 在 `03` / `05` 两个 14.0 fixture 上 `PATCH: OK`；回写后的 `.ms14` 能被 Multisim 14.0 打开并正确枚举/导出连接表。
5. **`multisim-mcp` 功能最强，但 14.0 被硬门禁挡住**：只提供 `components-14.3.json`，`load_manifest_for_version` 在 14.0 直接抛错；`direct_output_requests` / `circuit_parameter_readback` 也只对 ≥14.3 开放。
6. **`multisim-spice` 是 14.0 首选**；`multisim-file-tools` 是轻量 CLI 首选（需补 32 位 Python）；`codex-multisim-mcp` 是 GUI 补充层；`multisim-skills` 是 `multisim-spice` 的 14.3 派生版，本机不采用。

---

## 1. 环境事实（实测）

| 项 | 值 |
|----|----|
| Multisim 可执行文件 | `C:\Program Files (x86)\National Instruments\Circuit Design Suite 14.0\multisim.exe` |
| 文件/产品版本 | `14.0.593.0` / `14.0.0.0`，NI Multisim 14.0.0 |
| 注册表 | `HKLM\SOFTWARE\WOW6432Node\National Instruments\Circuit Design Suite\14.0` |
| 系统 Python | 3.13.14 / 3.12.10 / 3.11.9 / 3.10.11，**全部 64 位** |
| 32 位 PowerShell | `C:\Windows\SysWOW64\WindowsPowerShell\v1.0\powershell.exe` 存在 |
| 项目内 32 位 Python | **已装**：`.runtime\python32\python.exe`（3.12.10 32-bit + pywin32 312；便携 embeddable，未改 PATH/注册表） |
| 项目内 `multisim-mcp` | **已装 1.3.1**（同一 32 位环境；`mcp 2.3.0`、`cryptography 48.0.1`） |

### COM 位数实测

```
64-bit PowerShell:
  {"Arch":"x64","Result":"FAIL","Error":"... 0x80040154 (REGDB_E_CLASSNOTREG)"}
32-bit PowerShell:
  {"Arch":"x86","Result":"CREATE_OK"}
  Connect() -> IsConnected=true, VersionInfo="Multisim 14.0"
```

`MultisimApp` 成员（14.0）：

```
Connect, Disconnect, IsConnected, LastErrorMessage, LogFile, NewFile,
OpenFile, Path, VersionInfo
```

`MultisimCircuit` 成员（14.0）：

```
ActiveVariant, CircuitName, ClearInputData, ClearOutputRequest, CreateSnippet,
DoACSingleFrequency, DoACSweep, DoCommandLine, DoDCOperatingPoint,
EnumCircuitParameters, EnumComponents, EnumInputs, EnumOutputs, EnumSections,
EnumVariants, FileName, GetCircuitImage, GetOutputData, LastErrorMessage,
PauseSimulation, ReplaceComponent, ReportBOM, ReportNetlist, ReserveInput,
ResumeSimulation, RunSimulation, RunSimulationUntilNextOutput, Save, SaveAs,
SaveDesignAsSnippet, SetInputDataRaw, SetInputDataSampled, SetOutputRequest,
SimulationState, StopSimulation, WaitForNextOutput
```

**缺失（相对 14.3 文档）**：`RLCValue`、`SetRLCValue`、`CircuitParameterValue`、`SetCircuitParameterValue`。

---

## 2. 实测 A：14.0 命令引擎仿真（P0）

工作目录：`runs/p0_rc/`（无空格路径，`DoCommandLine` 要求）。

`circuit.cir`：

```
* p0 rc lowpass
V1 in 0 DC 1 AC 1
R1 in out 1k
C1 out 0 1u
.end
```

`run.cmd`：

```
source <项目根>\runs\p0_rc\circuit.cir
op
write ...\plot0.raw
tran 10u 5m
write ...\plot1.raw
ac dec 10 10 100k
write ...\plot2.raw
```

结果：`SimulationState` 回到 0，耗时 0.54 s，生成 3 个 raw（297 B / 53,975 B / 8,439 B）。

用 `multisim-file-tools/worker/msim_spice.py` 纯 Python 解析：

| 分析 | 列 | 点数 | 关键值 |
|------|----|------|--------|
| DC Operating Point | `V(in), V(out), I(v1)` | 1 | `V(out)=1.0`（电容开路，正确） |
| Transient | `time, V(in), V(out), I(v1)` | 508 | 源为 DC 1，故 `V(out)` 恒 1.0 |
| AC | `frequency, V(in) dB/相位, V(out) dB/相位, I(v1) dB/相位` | 41 | 158.49 Hz：`V(out)=-2.992 dB`、`-44.88°` |

RC 理论：`fc = 1/(2πRC) = 159.15 Hz`，`-3 dB`，`-45°`。**误差来自 10 点/dec 的频点网格，不是引擎问题。**

> 结论：14.0 上「跑仿真 + 拿数值」不需要 COM 输出请求，也不需要探针。`DoCommandLine` 是主路径。

### 2.1 用 `multisim-file-tools` 官方 CLI 复验（32 位 Python）

项目内便携 Python：`.runtime\python32\python.exe`（3.12.10 32-bit，pywin32 312，**只在项目文件夹内**，未改 PATH/注册表）。

`worker/msim_com.py` 自检：

```text
connect      -> {"connected": true, "version": "Multisim 14.0"}
new_circuit  -> Design1
enum_variants-> ["Default1"]
get_image    -> com_test.png 1440x1080
shutdown     -> disconnected
== OK ==
```

`cli.py spice` 跑 `references/02_rc_lowpass.cir`（fc=1 kHz）：

```json
{"ok": true, "missing": [], "n_points": 41, "elapsed_seconds": 0.609}
```

CSV 在 1 kHz 处：`V(out) = -3.006 dB`、相位 `-44.97°`；100 kHz 处 `-39.99 dB`（两个十倍频 −40 dB）。与 1 kHz RC 低通理论一致。

---

## 3. 实测 B：`.ms14` 离线读取

```
python cli.py design references\fixtures\01_divider_import.ms14
```

输出要点：

- `compressed_bytes=55,305`，`decoded_bytes=427,989`，`blocks=1`，`declared_length_ok=true`
- `root=MSMElectronicsWorkbench`，`schema=67`
- 器件：`R1=4.7k`、`R3=10k`、`V1=12V`
- `creator={}`（14.0 文件没有 `creator/versionMajor` 元数据）

`examples/03_rc_step.ms14` 同样 `schema=67`。所以 **14.0 的版本指纹是 Schema 67**，不是 `creator.versionMinor`。

另注意：`03` 里 `C1` 的显示值是 `1F`，参数数组是 `["0","1u",...]`。**以参数数组为准**，symbol 文本会过期。

---

## 4. 实测 C：`.ms14` 模型回写 + 重新打开

### 4.1 回写

```
patch-ms14.ps1 references\03_rc_step.cir references\fixtures\03_rc_step_import.ms14 runs\patch\03_rc_step_patched.ms14
-> ANALYSIS Transient 0 s to 0.006 s; outputs V(out), V(in)
-> ACTIVE transient
-> PATCH: OK
```

```
patch-ms14.ps1 references\05_bjt_ce_amp.cir references\fixtures\05_bjt_ce_amp_import.ms14 runs\patch\05_bjt_ce_amp_patched.ms14
-> MAPPED netlist Q1 (c,b,e) -> Multisim Q1
-> PATCHED Q1 <- Q2N2222 NPN(IS=14.34f ... )
-> ANALYSIS AC dec 20 points, 10 Hz to 10000000 Hz; outputs V(out)
-> ACTIVE ac
-> PATCH: OK
```

### 4.2 Multisim 14.0 打开回写工程

```
OpenFile(05_bjt_ce_amp_patched.ms14)
CircuitName = "05_bjt_ce_amp_patched"
EnumComponents = [CE, CIN, COUT, Q1, R1, R2, RC, RE, RL, VCC, VS]
LastErrorMessage = ""
```

`ReportNetlist` 输出的连接表逐针正确（Q1 的 B/C/E 分别接 b/c/e；R1/R2 分压；CIN 接 sig/b；COUT 接 c/out；RC 接 vcc/c；RE/CE 接 e/0；RL 接 out/0）。

**14.0 差异**：`ReportNetlist(path, probes, fmt)` 传了路径却没有生成文件，报告直接打印到 stdout。14.3 的 `multisim-file-tools` 记录是写文件。调用方要兼容这种差异。

---

## 4.5 实测 D：`multisim-mcp 1.3.1` 的 `doctor --connect`

安装到项目内 32 位 Python：

```powershell
.runtime\python32\python.exe -m pip install "multisim-mcp==1.3.1"
```

`doctor --json --lang zh --connect`（完整输出：`runs/doctor/doctor-14.0.json`）：

| 检查 | 结果 |
|------|------|
| Python 版本 / 32 位 / pywin32 | pass |
| COM 注册 | pass |
| COM 激活与连接 | pass，`version = "Multisim 14.0"` |
| 原理图模板包 | **fail**：`minimal.ms14.xml`、`wire.xml`、`r_element.xml` 等缺失；需要 schema 2 本地包 |
| `.ms14` 编解码器 | **fail**：`ewd` / `ewe` 不在 PATH；需要 `electronics-workbench-decoder@0.2.0` |

`full_workflow_ready=false` 的原因只有这两项，**不是 14.0 兼容性**。COM 层已经在 14.0 上通过；worker 隔离（`worker_isolated=true`）也正常。

`capabilities --profile` 实测（完整 JSON 在 `runs/doctor/`）：

| profile | tool_count |
|---------|-----------|
| core | 34 |
| experiment | 92 |
| optimization | 71 |
| full | 123 |

---

## 4.6 实测 E：完整实验闭环（14.0，2026-11-10）

### 4.6.1 修复两项前置

1. **Node 解码器（项目内）**：

```powershell
npm install --prefix .runtime\node electronics-workbench-decoder@0.2.0
$env:MULTISIM_MCP_EWD = '...\.runtime\node\node_modules\electronics-workbench-decoder\dist\ewd.js'
$env:MULTISIM_MCP_EWE = '...\.runtime\node\node_modules\electronics-workbench-decoder\dist\ewe.js'
```

2. **14.0 模板包（schema 2）**。用 v1.3.1 源码的 `tools/bootstrap_local_component_pack.py`：

```powershell
python tools\bootstrap_local_component_pack.py `
  --samples-root "C:\Users\Public\Documents\National Instruments\Circuit Design Suite 14.0\samples" `
  --output .runtime\component-pack-14.0
```

结果：**162 个模板 + `local-pack-manifest.json`**，`schema_version=2`，`structural_source.multisim_version = "Multisim 14.0"`。

### 4.6.2 修复后的 doctor

| 检查 | 结果 |
|------|------|
| Python / 32 位 / pywin32 / COM 注册 / 激活 | pass，`Multisim 14.0` |
| `.ms14` 编解码器 | **pass** |
| 原理图模板包 | **warn**：仅缺 4 个扩展载体 `CD4017`、`DFF8`、`SWB`、`TIMER8`；核心器件 `core_missing=[]` |

`full_workflow_ready` 仍为 false，但原因只剩 4 个扩展载体，**核心 R/C/L/V/I/D/Q/M/OPAMP 流程不受影响**。

### 4.6.3 端到端 `run_circuit_experiment`（OP / AC）

```python
from multisim_mcp import server
server._run_circuit_experiment_impl(netlist, "op", output_dir, title="RC lowpass OP")
```

- **OP**：`V(in)=1.0`、`V(out)=1.0`、`I(v1)=0.0`（电容开路，正确）。
- **产物**：`circuit.ms14`（63,191 B，可编辑）、`circuit.ms14.xml`、`schematic.png`（17,058 B）、`result.raw`、`data.csv`、`plot.svg`、中英双语 HTML/PDF、`manifest.json`、拓扑差异与逐针连接证据。
- **AC**：161 点；最近 −3 dB 点 **1584.893 Hz / V(out)=0.708587**（理论 `1/(2π·1k·100n)=1591.549 Hz`）；100 kHz 处 `0.015913`（≈ −36 dB）。

> 这说明 14.0 上「网表 → 模板生成可编辑 `.ms14` → Multisim 原生仿真 → 报告导出」的通用管线已经可用。

### 4.6.4 当时的自然语言门禁（已在 4.8 解决）

`natural-engineering --execute` 会先产出 `proposal.json` / `report.html`，随后在组件解析阶段失败：

```json
{"type": "ValueError", "message": "no component manifest is available for Multisim 14.0"}
```

原因不是模板或解码器，而是 `compatibility/` 只有 `components-14.3.json`；`require_verified_mappings()` 要求每个逻辑族在 14.0 上都是 `native-verified`。**不能把 14.3 manifest 的 `verified: true` 直接改版本号**。后续已在 4.8 中逐族验证并补齐 `components-14.0.json`。

### 4.6.5 工作目录

实验的临时工作目录默认是 `C:\msre_exp`。可用 `MULTISIM_MCP_WORKDIR` 收到项目内：

```powershell
$env:MULTISIM_MCP_WORKDIR = '<项目根>\.runtime\work'
```

项目内已提供 `scripts\multisim-env.ps1`，`. .\scripts\multisim-env.ps1` 可一次设置全部变量（全部在仓库内，不写 PATH/注册表）。

---

## 4.7 四组电路评测（2026-11-10）

| 实验 | 分析 | 关键结果 | 理论 / 参考 | 判定 |
|------|------|----------|-------------|------|
| RC 低通（1 kΩ / 100 nF） | OP | `V(out)=1.0` | 电容开路 | ✅ |
| RC 低通 | AC | 161 点；−3 dB 最近点 **1584.893 Hz / 0.708587**；100 kHz `0.015913` | fc=1591.549 Hz；−36 dB | ✅ |
| RLC 二阶（R=100Ω, L=10mH, C=1µF，阶跃） | TRAN | 峰值 **1.163051 V** @ **0.363222 ms**；过冲 **16.305%** | ζ=0.5 → 过冲 16.3%，tp=0.363 ms | ✅ |
| 二极管半波整流（10 Vpk/50 Hz, 1N4148, 100µF, 1kΩ） | TRAN | 峰值 **9.2739 V**；稳态 Vmax 9.2739 / Vmin 7.76465；纹波 **1.5092 V** | 参考峰值 ~9.3 V，纹波 1.51 V | ✅ |
| BJT 共射（47k/10k, RC=4.7k, RE=1k, 2N2222） | OP | VB 2.034 V，VE 1.381 V，VC 5.550 V，IC **1.372 mA**，VCE 4.169 V，VBE 0.653 V | 参考 VB~2.1、VE~1.4、IC~1.4 mA、VC~5.5 | ✅ |
| BJT 共射 | AC | 1 kHz 增益 **158.694（44.01 dB）** | 参考 ~158（44 dB） | ✅ |

### 已知问题：14.0 上 `run_circuit_experiment` 的瞬态

`run_circuit_experiment` 会先生成并打开 `.ms14` 原理图；随后 `_run_spice_netlist_impl` **复用这个已打开的电路**，再把同一网表 `source` 进去，导致元素重复，瞬态报：

```
Error: Internal simulation error.
```

- `run_spice_netlist`（不生成原理图、使用空白电路）**正常**；
- `multisim-file-tools cli.py spice`（同样新建空白电路）**正常**；
- OP / AC 在这条 pipeline 上正常（RLC/整流因此改用 `run_spice_netlist`）。

这是 14.0 上的一个明确限制/上游 bug 候选。**已于 2026-11-10 修复（本地 patch，见 4.11）**：`_run_spice_netlist_impl` 现在在仿真前总是新建空白文档；RLC/整流的完整 pipeline 瞬态已通过。

---

## 4.8 实测 F：14.0 组件 manifest + 自然语言入口

### 4.8.1 逐族原生验证

只把真正在 14.0 上验证过的 5 个族写进 `multisim_mcp/compatibility/components-14.0.json`：

| 逻辑族 | 原生名 | 模板 | 14.0 证据 |
|--------|--------|------|-----------|
| resistor | R | `r_element.xml` | RC/RL 生成的 `.ms14`，`EnumComponents` 返回 R1；RC OP/AC 通过 |
| capacitor | C | `c_element.xml` | RC 生成的 `.ms14`，`EnumComponents` 返回 C1；RC OP/AC 通过 |
| inductor | L | `l_element.xml` | RL 生成的 `.ms14`，`EnumComponents` 返回 **L1** |
| voltage-source | V | `v_element.xml` | RC/RL 生成的 `.ms14`，`EnumComponents` 返回 V1 |
| ideal-opamp5 | OPAMP5 | `opamp5_element.xml` | 非反相 OPAMP5 生成的 `.ms14`，`EnumComponents` 返回 **XU1**，输出 `V(OutProbe)`/`I(OutProbe)` |

验证产物：`runs/manifest-verify/rl.ms14`、`opamp.ms14`；manifest 检查三项全部 `native-verified`。

### 4.8.2 三条自然语言入口全部通过

| 入口 | 结果 |
|------|------|
| RC 低通 | `success=true`，`passed-supported-rc-contract`，3 候选，选中 candidate-002，目标误差 **0.542%** |
| RLC 二阶低通 | `success=true`，`passed-supported-rlc-contract`，5 候选，选中 candidate-001，峰值 **998.338 Hz** vs 1000（误差 **0.166%**），AC 1601 点，拓扑 `ok=true` |
| 非反相 OPAMP | `success=true`，`passed-supported-opamp-contract`，实测增益 **1.999960** vs 2.0（相对误差 **2e-5**），OP/AC 输出均 ready |

自然语言入口此前唯一的硬门禁就是 14.0 manifest；补齐后三条都跑通。

## 4.9 实测 G：Claude Code MCP 接入（core profile）

项目级 `.mcp.json`：

```json
{
  "mcpServers": {
    "multisim": {
      "command": "...\\.runtime\\python32\\python.exe",
      "args": ["-m", "multisim_mcp.server"],
      "env": {
        "MULTISIM_MCP_TOOL_PROFILE": "core",
        "MULTISIM_MCP_TEMPLATE_DIR": "...\\.runtime\\component-pack-14.0",
        "MULTISIM_MCP_EWD": "...\\dist\\ewd.js",
        "MULTISIM_MCP_EWE": "...\\dist\\ewe.js",
        "MULTISIM_MCP_WORKDIR": "...\\.runtime\\work"
      }
    }
  }
}
```

验证：
- stdio 握手 `initialize` → `{"name":"multisim","version":"1.3.1"}`；
- `tools/list` → **34 个工具**（core profile）；
- `claude mcp list` → `multisim: ... - ✔ Connected`。

当前已运行的 Claude Code 会话需要重启（或重新连接 MCP）后才会加载这 34 个工具。

---

## 4.10 四个扩展载体的补齐（2026-11-10）

| 载体 | 来源 | refdes | identity token | 结果 |
|------|------|--------|----------------|------|
| SWB | 14.0 sample `Mixed-signal/SwitchDebounce.ms14` | S1 | `SWBOUNCE_` | `swb_element.xml` + 4 ports |
| DFF8 | 14.0 sample `QuizShowProject/QuizShowVariants.ms14` | U1 | `7474N` | 10 个模板文件 |
| CD4017 | GUI 放置 `4017BD_5V` → `runs/database-carriers/carriers.ms14` | U2 | `4017BD_5V` | 18 个模板文件 |
| TIMER8 | 同工程 GUI 放置 `LM555CN` | U1 | `LM555CN` | 10 个模板文件 |

流程：

1. 从本机已授权 `.ms14`（samples）或 GUI 放置得到含目标器件的工程；
2. 用 `scripts\run_overlay.py` 调 v1.3.1 的 `overlay_local_component_pack.py`：
   ```powershell
   .runtime\python32\python.exe scripts\run_overlay.py `
     --pack .runtime\component-pack-14.0 `
     --source <工程>.ms14 --refdes U1 --kind DFF8 --identity-token 7474N --force
   ```
3. `doctor` 验证缺失列表。

关键坑：

- **14.0 数据库名不是 `CD4017`**，而是 `4017BD_5V`；`CD4017` / `CD4017BD_5V` 都会“返回 ok 但没放上”。
- `codex-multisim-mcp` 的 `place` 只汇报动作，**不验证器件是否真的放下**；必须保存后用 `design` 核对。
- 它的 `save --path` 会先激活主窗口，导致 Save As 对话框失焦；改用 Win32 `FindWindow('#32770','Save As')` + `SetForegroundWindow` + 剪贴板路径 + `{ENTER}`。已保存过的工程再按 `Ctrl+S` 即可原位保存。
- embeddable Python 的 `._pth` **忽略 `PYTHONPATH`**；用 `scripts/run_overlay.py` 在 `runpy` 前注入 `tools` 路径。

最终 `doctor`：

```
full_workflow_ready = true
schematic.template_pack = pass
schematic.codec = pass
unavailable_component_kinds = []
```

---

## 4.11 修复 14.0 瞬态 pipeline bug

根因：`_run_spice_netlist_impl` 在 `client.circuit` 已存在时**复用该电路**；而 `run_circuit_experiment` 先生成并打开了 `.ms14` 原理图，随后命令文件里的 `source circuit.cir` 把同一网表再加载一遍 → 元素重复，瞬态报 `Internal simulation error`。OP/AC 不触发该错误。

修复：把 `client.new_circuit()` 从 `except` 分支移到**无条件执行**，即每次仿真前都新建空白文档；生成的原理图仍在独立标签页和磁盘上。

- 补丁：`patches/transient-fresh-circuit.patch`
- 幂等应用脚本：`scripts/apply_transient_fix.py`
- 原始文件备份：`.runtime/backups/server.py.1.3.1.bak`

回归（全部走完整 `run_circuit_experiment`，不是 `run_spice_netlist`）：

| 实验 | 结果 |
|------|------|
| RLC 阶跃 | `success=true`；峰值 1.163051 V @ 0.363222 ms；过冲 16.305%；`.ms14`/PNG/raw/CSV/双语报告齐全 |
| 二极管半波整流 | `success=true`；峰值 9.273869 V；稳态纹波 1.509206 V |
| RC OP | `success=true`；`V(in)/V(out)/I(v1)` 正常 |

### 审查补记（2026-11-10）

- **活动文档副作用**：仿真后当前活动文档是 `source` 出来的网表 `Design1`，不是原先打开的 `.ms14` 原理图。`run_circuit_experiment` 的产物在仿真前已写出（`experiment_pipeline.py:453-493`），不受影响；但后续 `save_circuit` / `get_circuit_image` / `run_transient` 等作用于活动文档的工具会指向网表文档。需要原理图时显式 `open_circuit(<output_dir>/circuit.ms14)`。
- **补丁文件**：已重写为 LF、相对路径 `a/multisim_mcp/server.py`；从 `site-packages` 对原始备份执行 `git apply --check` 通过，应用结果与安装文件仅差行尾（`core.autocrlf` 会把 LF 转 CRLF）。
- **applier**：改为按脚本位置定位 `.runtime/python32/.../server.py`，不依赖调用解释器 import 的是哪一份；备份用 `read_bytes/write_bytes` 保持字节一致；写入用 `newline="\n"` 防止整文件转 CRLF。
- **版本作用域**：无条件新建空白文档是版本无关的正确做法；14.0 只是把“元素重复”变成瞬态致命错误，不应只对 14.0 启用。

注意：这是**本地 site-packages 补丁**；升级 `multisim-mcp` 后需重新运行 `scripts/apply_transient_fix.py`。运行中的 MCP server 需重启才能加载。

---

## 5. 五个仓库逐项评估

### 5.1 `zuoliangyu/multisim-spice` — 14.0 首选

- 定位：Claude Code skill；自然语言 → SPICE 网表 → 内置 ngspice 46 自检 → Multisim 导入 → `patch-ms14.ps1` 回写模型与分析设置。
- 14.0 证据：`references/fixtures/` 明确是「在 Multisim **14.0** 里导入后直接另存」的原始工程；`find-multisim.ps1` 实测返回本机 14.0 路径；`patch-ms14.ps1` 在 03/05 上实测 `PATCH: OK`。
- 复用价值最高：SPICE 规范、9 个参考网表、`.ms14` 容器与 SimState 的字段知识、模型回写算法。
- 局限：不自动按 F5（有意为之）；不提供完整 GUI 放置/连线；导入后自动排版较乱。

### 5.2 `llyy-t/multisim-file-tools` — 轻量 CLI 首选

- 定位：`.ms14` 离线读取 + 通过 COM `DoCommandLine` 跑 SPICE。
- `design`：纯 Python + `blast_harness.exe`，64 位 Python 就能跑；14.0 样本实测成功。
- `spice`：需要 **32 位 Python 3.11–3.13 + pywin32**；`check` 只硬编码 14.3 路径，所以本机会误报 `installed:false`，但 `spice` 走 ProgID，实际 14.0 也能连。
- 代码里记录了多条 14.3 实测坑：`Save()` 对未命名电路会堆损坏、`OpenFile` 对 `.cir` 会崩、`ReplaceComponent` 会崩、无探针时分析成员报「输出未找到」。
- 局限：`spice` 的 32 位依赖；`check` 的版本探测要补 14.0。

### 5.3 `fenxin-fx/codex-multisim-mcp` — GUI 补充层

- 定位：Node stdio MCP + 自带 `bin/multisim-cli.exe`（C# WinForms/Win32）。
- 9 个工具：status / launch / new / place / wire / auto_route / save / screenshot / inspect_controls。
- 14.0 证据：主窗口类名写死 `Multisim14.0`；`FindMultisimFromRegistry` 枚举 `ms14file` 等关联；`status` 实测返回本机 14.0 exe。
- 方式：`SendKeys` + `SetCursorPos`/`mouse_event` + 剪贴板 + 窗口截图。坐标相对 Multisim 主窗口左上角。
- 局限：纯坐标驱动，复杂电路无系统性回归；`place` 依赖「Select a Component」对话框的固定结构；不适合作为唯一生成路径。
- 价值：补 COM 缺失的「从零摆放/连线/截图」。

### 5.4 `yxy050208/multisim-mcp` — 能力最强，14.0 的 COM 能连但完整流程未就绪

- 规模：501 文件 / 5.2 MB；`mcp_server/multisim_mcp/server.py` 195 KB；123 个工具。
- `doctor --connect` 实测：COM 注册、激活、连接 14.0 全部 pass，worker 隔离正常；`full_workflow_ready=false` 只因**本地模板包**与 **Node 编解码器**缺失（见 4.5），不是 COM 位数或版本拒绝。
- 工具 profile 精确计数（从 `tool_profiles.py` AST 计算）：
  - `core`: **34**
  - `experiment`: **92**
  - `optimization`: **71**
  - `full`: **123**
- 14.0 相关门禁：
  - `compatibility/` 只有 `components-14.3.json`；`load_manifest_for_version()` 找不到精确版本就 `raise ValueError("no component manifest is available for Multisim 14.0")`。
  - `natural_rlc_run.py`、`natural_opamp_run.py`、`natural_engineering_run.py` 都调用它 → **14.0 上自然语言 RLC/OPAMP/工程入口直接失败**。
  - `multisim_compat.capability_profile()`：
    - `circuit_parameter_readback`、`direct_output_requests`：`>= (14,3,0)` 才为 true；
    - `native_sweep`：`>= (14,0,0)`；
    - 其他 `known_version` 基于主版本号 >0。
  - 即 14.0 会退回 `command-engine`，这恰好是我们实测可用的路径；但自然工程工作流仍被 manifest 挡住。
- 值得复用：`com_worker`（隔离 32 位 COM）、`spice_raw`（SPICE3 raw 解析）、`tool_profiles`（按任务暴露工具）、`agent_workflow_contract`、`manifest/审批/回滚` 设计。
- 结论：长期值得研究，但不能直接把 1.3.1 装上就假设 14.0 可用；需要补 14.0 模板与 manifest，并做真机回归。

### 5.5 `wzyn20051216/multisim-skills` — 14.3 派生版，不采用

- 与 `multisim-spice` 的 `01-edit.png` / `02-selfcheck.png` / `03-deliver.png` **SHA-256 完全相同**。
- `project.yaml`：作者 `wzyn20051216`，日期 2026-05-29，标签 `Multisim14.3`；`multisim-spice` 作者 `左岚`，日期 2026-05-21。
- `SKILL.md` 明确写「14.3 优先」「不要再优先照顾 14.0」「若用户机器只有 14.0，只有在同一套官方 Automation API 自检通过时才顺手兼容」。
- 结论：它是 `multisim-spice` 的 14.3 重写/扩展（多了审图规范、Pillow 波形、COM 位数探测），但对本机 14.0 不是首选；审图规范可以借鉴。

### 5.6 上游对「14.0 COM 缺成员」的现有说法

- **没有一份文档直接说 14.0 缺 `RLCValue`。** 五个仓库的验证环境都是 14.3：`multisim-mcp/docs/REAL_RUNTIME_VALIDATION.md` 写的是 14.3 + Python 3.12.10 32-bit；`multisim-file-tools` 的 `check` 只硬编码 14.3 路径；`multisim-skills` 明确「14.3 优先，不要再优先照顾 14.0」。
- **有版本作用域与 fail-closed 的设计说法。** `multisim_compat.capability_profile()` 把 `circuit_parameter_readback` / `direct_output_requests` 限定到 ≥14.3，并给出 `"direct_output_requests": "command-engine"` 的回退；`load_manifest_for_version()` 找不到精确版本就抛错，理由写在 `COMPATIBILITY.md`：不把邻近版本的能力借给目标版本。
- **有运行时自省的说法。** `multisim_client.native_capability_flags()` 用 `has("CircuitParameterValue")` 探测；14.0 上该标志会是 `false`。`multisim-skills` 的规则更直接：「`Get-Member` 没列出的方法就视为不可用，不要继续调用」。
- **`multisim-file-tools` 的 `msim_com.py` 有 14.3 专属写法**：`get_rlc()` 直接调 `circuit.RLCValue`，没有 `hasattr` 保护；`set_rlc()` 才用 `getattr` 检查 `SetRLCValue`。所以 14.0 上调用 `get_rlc` 会得到 `COM_ERROR`，而 `spice` 子命令不碰这些方法，仍然可用。
- **结论**：上游把「版本差异」当成门禁问题，而不是兼容层问题；14.0 不在它们的已验证矩阵里。本次实测补上了这块：14.0 的 `DoCommandLine`、文件解码、回写、打开都可用，缺的是 COM 参数读写与 14.3 专用模板。

---

## 6. 14.0 能力矩阵（实测 + 代码证据）

| 能力 | 14.0 状态 | 证据 |
|------|-----------|------|
| COM 连接 / 版本 / 路径 | ✅ | 32 位 PowerShell 实测 |
| 新建 / 打开 `.ms14` | ✅ | `NewFile` / `OpenFile` 实测 |
| 枚举器件 | ✅ | `EnumComponents` 返回 11 个 |
| 导出连接表 | ✅（stdout，不落盘） | `ReportNetlist` 实测 |
| 导出 BOM / 图片 | 未测，成员存在 | `ReportBOM` / `GetCircuitImage` |
| 读/写 RLC 值 | ❌ | 成员不存在 |
| 读/写电路参数 | ❌ | 成员不存在 |
| 直接输出请求 / 读输出数据 | ⚠️ 成员存在，但无探针时失败 | `EnumOutputs` 返回空串 |
| `DoCommandLine` OP/TRAN/AC | ✅ | 实测 3 个 raw |
| 修改器件（ReplaceComponent） | ⚠️ 成员存在；14.3 会崩，14.0 未测 | 代码注释 + 未实测 |
| `.ms14` 离线解码 | ✅ | `design` 实测 |
| `.ms14` 模型/分析回写 | ✅ | `patch-ms14.ps1` 实测 |
| GUI 放置/连线/截图 | ✅（结构匹配 14.0） | `status` 实测；窗口类名 `Multisim14.0` |

---

## 7. 建议架构（14.0 可用版）

```
Agent (Claude Code)
  ├─ 网表生成 / 知识检索
  │    └─ multisim-spice: SKILL.md + references/*.cir + check.ps1
  ├─ 文件层（离线、零 COM）
  │    └─ multisim-file-tools: design / netlist
  ├─ 仿真层（32 位 COM）
  │    ├─ DoCommandLine + SPICE3 raw → 数值/CSV/PNG
  │    └─ 或 multisim-file-tools spice（需 32 位 Python）
  ├─ 原理图层
  │    ├─ .cir → Multisim 导入 → Save As → patch-ms14.ps1
  │    └─ codex-multisim-mcp: 放置/连线/截图（可选）
  └─ 验证层
       ├─ ngspice 自检（check.ps1）
       ├─ Multisim 重新打开 + ReportNetlist 逐针对比
       └─ 保存值读回（patch 脚本内置 ReadBack）
```

不要把所有工具接进同一个会话：GUI 控制、COM 会话、`.ms14` 文件改写会争同一工程的不同状态。

---

## 8. 下一步（按优先级）

| 优先级 | 动作 | 验收标准 |
|--------|------|----------|
| ✅ P0 | 项目内安装 32 位 Python 3.12.10 + pywin32 312 | 已完成：`.runtime\python32`，`import win32com.client` 通过 |
| ✅ P0 | 跑通 `multisim-file-tools` 的 COM 自检与 `spice` AC | 已完成：`== OK ==`；41 点，1 kHz 处 −3.006 dB / −44.97° |
| P0 | 补跑 `spice` 的 OP/TRAN，并验证 CSV/PNG 产物 | 与本次 `DoCommandLine` raw 解析一致 |
| ✅ P1 | 从本机 14.0 生成 `multisim-mcp` 本地模板包（schema 2） | 已完成：162 个模板，`structural_source=Multisim 14.0`；doctor 只剩 4 个扩展载体 warn |
| ✅ P1 | 项目内安装 `electronics-workbench-decoder@0.2.0`，设 `MULTISIM_MCP_EWD` / `MULTISIM_MCP_EWE` | 已完成：doctor 的 `schematic.codec` 变 pass |
| ✅ P1 | 跑通 `run_circuit_experiment` OP/AC | 已完成：OP `V(out)=1`；AC −3 dB @ 1584.9 Hz（理论 1591.5 Hz） |
| ✅ P1 | 四组电路评测：RC / RLC / 二极管整流 / BJT 共射 | 已完成：全部与理论/参考一致（见 4.7） |
| ✅ P1 | 给 `multisim-mcp` 补 `components-14.0.json`（逐族原生验证） | 已完成：5 个族 native-verified；RC/RLC/OPAMP 自然语言入口全部通过 |
| ✅ P1 | 接入 Claude Code（core profile，34 工具） | 已完成：`.mcp.json`，`claude mcp list` 显示 Connected |
| ✅ P2 | 补齐 4 个扩展载体（SWB / DFF8 / CD4017 / TIMER8） | 已完成：`full_workflow_ready=true`，`unavailable=[]` |
| ✅ P2 | 修复 14.0 瞬态 pipeline 复用电路的问题 | 已完成：`run_circuit_experiment` 的 TRAN 直接通过（RLC / 整流回归） |
| P1 | 四组电路评测：RC 低通 / RLC 二阶 / 二极管整流 / BJT 共射 | 每组都有：理论值、ngspice、Multisim raw、重新打开验证、失败记录 |
| P2 | 把 `codex-multisim-mcp` 接入 Claude Code（9 工具） | 能放置 555/RC 并截图，导出网表核对 |
| P2 | 自建轻量 MCP/CLI 适配层 | 只暴露 8–12 个工具；每次调用返回计算指标 + 输入参数 + 验证证据 |

---

## 9. 证据文件

```
vendor/                        5 个浅克隆仓库
  multisim-mcp/                HEAD 68df741
  multisim-spice/              HEAD 1d8e757
  codex-multisim-mcp/          HEAD 3229a99
  multisim-file-tools/         HEAD 741eec7
  multisim-skills/             HEAD 2b5d16d
.runtime/python32/             项目内 32 位 Python 3.12.10 + pywin32 312（便携）
runs/p0_rc/
  circuit.cir  run.cmd
  plot0.raw    plot1.raw    plot2.raw    run.log
  com_test.png
runs/cli_ac/
  circuit.cir  run.cmd  run.log
  plot0.raw    plot0.csv   plot0.png
runs/doctor/
  doctor-14.0.json  doctor-14.0-after.json
  capabilities-core.json  capabilities-experiment.json
  capabilities-optimization.json  capabilities-full.json
runs/exp_rc1/                  OP 完整实验（ms14/png/raw/csv/svg/报告/PDF）
runs/exp_rc_ac/               AC 完整实验（161 点）
runs/benchmarks-summary.json  四组电路评测汇总
runs/bench_*_3/               最终基准产物（瞬态 CSV 位于 .runtime/work/msre_*）
runs/natural_rc4/             自然语言入口（补 manifest 前的失败记录）
runs/natural_rc5/             自然语言 RC（成功，3 候选）
runs/natural_rlc/             自然语言 RLC（成功，5 候选）
runs/natural_opamp/           自然语言 OPAMP（成功，增益 1.99996）
runs/manifest-verify/         L / OPAMP5 的 14.0 原生验证 `.ms14`
runs/database-carriers/       GUI 放置的 CD4017 + LM555CN 载体工程
runs/doctor-final.json        四载体补齐后的最终 doctor（full_workflow_ready=true）
runs/fix_rlc/                 patch 后完整 pipeline 的 RLC 瞬态回归
runs/fix_rect/                patch 后完整 pipeline 的整流瞬态回归
runs/fix_rc_op/               patch 后完整 pipeline 的 RC OP 回归
patches/transient-fresh-circuit.patch  本地补丁
scripts/apply_transient_fix.py          幂等应用脚本
.mcp.json                     Claude Code 项目级 MCP 配置（core，34 工具）
.runtime/component-pack-14.0/ 162 个模板 + schema 2 manifest
.runtime/node/                electronics-workbench-decoder@0.2.0
runs/patch/
  03_rc_step_patched.ms14
  05_bjt_ce_amp_patched.ms14
  05_report.net（14.0 ReportNetlist 未生成；连接表见 stdout）
```

> 所有仓库均为浅克隆，仅用于研究；未修改上游源码。唯一的安装动作是项目内便携 32 位 Python，未写 PATH/注册表。
