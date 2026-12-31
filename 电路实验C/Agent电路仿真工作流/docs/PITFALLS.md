# 踩坑速查（Multisim 14.0 实测）

全部来自 Multisim **14.0.593.0** + `multisim-mcp 1.3.1` + 便携 32 位 Python 3.12.10 的实测。按主题分组，每条给出"现象 → 原因 → 处理"。

## 1. COM 与位数

- **64 位进程创建 `MultisimInterface.MultisimApp` 报 `REGDB_E_CLASSNOTREG (0x80040154)`** → Multisim 自动化服务器是 32 位本地服务器 → 用 32 位 Python（本项目 `.runtime\python32`）或 `C:\Windows\SysWOW64\WindowsPowerShell\v1.0\powershell.exe`。
- **14.0 的 COM 比 14.3 少成员**：`MultisimCircuit` 没有 `RLCValue` / `SetRLCValue` / `CircuitParameterValue` / `SetCircuitParameterValue`；`EnumCircuitParameters` 只能列名字、读不到值；无探针时 `EnumOutputs` 返回空串 → 不要靠 COM 读写 RLC 参数，改用命令引擎（`DoCommandLine`）或 `.ms14` 回写。
- **`ReportNetlist` 在 14.0 的参数顺序是 `(probes_flag, fmt, path)`** → 按 `(path, ...)` 调用只把连接表打印到 stdout、不落盘（曾被误判为"14.0 不支持"）→ 用 `(False, 0, path)` 调用可正常写文件。
- **`Connect()` 启动隐藏 `multisim.exe`，生命周期跟随客户端进程**；`Disconnect()` 只在确认没有未保存工作时调用。对未命名电路调 `Save()` 会导致堆损坏（`0xC0000374`），先 `SaveAs`。
- **`get_circuit_image` 曾一度导致 COM worker 崩溃**（`Multisim worker exited during client.get_circuit_image`，随后报 `No circuit is open`）→ 需要原理图图片时优先用 `_create_schematic_impl(image_path=...)` 或 GUI 截图；补文字后用 `open_circuit()` + `get_circuit_image()` 重出图也已实测可用。

## 2. 命令引擎（DoCommandLine）与 SPICE

- **`source` / `write` 路径含空格会报错** → 工作目录和所有文件路径放在**无空格**路径下（如 `D:\AgentCircuitSim\runs\...`）。
- **SPICE 网表第一行是标题不是元件** → 标题写成 `RC low-pass` 会凭空生成一个叫 `low-pass` 的悬空节点，所有分析报 `Matrix is singular` → 首行必须以 `*` 开头。
- **AC 分析里 `v(out)` 取的是实部** → 用 `vdb(out)` 或 `mag(v(out))`；`vp(out)` 单位是弧度。
- **同一电压源同时写 `AC 1` 和 `SIN(...)` 做瞬态报 `Internal simulation error`** → OP/AC 网表可保留 `AC 1`；瞬态网表去掉 `AC 1`，只写 `DC 0 SIN(...)`（实测 5008 点正常）。
- **裸写 `1N4007` 在 14.0 命令引擎里落到通用二极管模型**（6.5 mA 时 Vf≈1.24 V，与教材 0.636 V 不符）→ 网表里带显式模型：`.model D1N4007 D(Is=7.027e-9 N=1.808 Rs=0.0366 Cjo=2.5e-11 M=0.3966 Vj=0.4643 tt=5.7e-6)`。
- **14.0 上 `run_circuit_experiment` 的瞬态报 `Internal simulation error`** → 它先打开生成的 `.ms14`，随后 `_run_spice_netlist_impl` 复用该电路再 `source` 同一网表，元素重复 → 已由 `patches/transient-fresh-circuit.patch` 修复（`scripts/apply_transient_fix.py`，每次仿真前无条件 `client.new_circuit()`）。`run_spice_netlist` 或 `multisim-file-tools cli.py spice` 本来就用空白电路，不受影响。
- **修复补丁的副作用**：仿真后活动文档是 `source` 出来的网表 `Design1`，不是 `.ms14` 原理图；需要操作原理图时显式 `open_circuit(<output_dir>/circuit.ms14)`。

## 3. `.ms14` 文件、模板与导入

- **Multisim 导入器会丢 `.model`、实例参数（W/L/AREA）、`.op/.ac/.tran/.dc` 分析设置，PNP/PMOS/P-JFET 还会变 N 型** → 必须用 `multisim-spice` 的 `patch-ms14.ps1` 回写；末行 `PATCH: OK` 才算成功。
- **14.0 文件指纹是 `Schema="67"`**，没有 `creator` / `versionMajor` 元数据；`.ms14` 是 PKWare DCL "implode" 压缩块（或未压缩纯 XML，`<?xml` 开头）。
- **显示值可能是过期的**：`C1` 显示 `1F`、参数数组却是 `1u` → 以 `parameters`（`CiaParamList.parameters`）为准。
- **builder 的 `min_sheet_size` 单位是英寸** → 传 `(1122, 794)` 会得到 1122×794 英寸巨幅图纸；A4 横向应传 `(11.69, 8.27)`，或构建后用 `component_placement.set_sheet_size(..., 11.69, 8.27, ...)` 收边。
- **`validate_layout_positions` 第一个参数是网表字符串**，不是 `.ms14` 路径（传路径得到 0 器件的空结果）。
- **builder 的 `vertical` 集合表示"转 90°"而不是"竖直"**：V 源默认竖放（加进去变横放），R 默认横放（加进去变竖放）。自定义排布可 monkey-patch `schematic_builder._ce_amp_1_2_1_profile = 你的函数`（`build_schematic` 在调用时按模块全局名查找），并配合 `patches/ce-textbook-profile.patch` 的 `vertical_c` 分支。
- **QNPN 载体默认模型是 2N3904，参数带 `+` 续行，且 `CiaSpiceTmpltExprt` 把 `.model` 内联在 Q 行** → Multisim 的 Check SPICE Netlist 报 `Expected ')' in function npn` → 用 `scripts/fix_q1_model.py` 同时修三处：① Q 模板改为 `q%p %tC %tB %tE %m %S0`；② `.MODEL` 名称必须等于 `CiModel LocalName`（如 `2N3904__BJT_NPN__1`）；③ 参数单行化、去掉 `+`。可选 `--strip-labels` 去文字。
- **虚拟白炽灯（交互式动画元件）不能靠模板移植**：`extract_templates` 能画出灯泡符号，但网表不收录它（`EnumComponents` 有 `LAMP1`、`ReportNetlist` 没有），交流分析里等于断开；把符号类改回 Animation 会让 Multisim 崩溃，`ReplaceComponent` 传错库名也会崩溃 → 3.6 用额定等效电阻 `R = U²/P`（220 V/25 W → 1936 Ω）建模，与教材读数差约 0.2%。
- **component-pack-14.0 的 `sym_i.xml` 电流源图形画在非零局部坐标**（`Transformer-M20/M21 = 288/387`，引脚在 0/0）→ 圆圈与走线错位 → `scripts/fix_i_source_symbol.py` 把绘图偏移清零、标签同步平移。
- **builder 的路由会绕过元件包围盒画折线**（即使首尾共线）→ `scripts/straighten_wires.py` 把同 x/同 y 的多点 `CIITLinkComp` 折成两点直线（同网同端点，纯视觉）。
- **14.0 数据库里 CD4017 叫 `4017BD_5V`**（不是 `CD4017` / `CD4017BD_5V`）；GUI `place` 对不存在的名字也返回 ok，保存后必须用 `multisim-file-tools design` 核对器件数。
- **GUI CLI 的 `save --path` 会激活主窗口导致 Save As 失焦** → 用 Win32 `FindWindow('#32770','Save As')` + `SetForegroundWindow` + 剪贴板路径 + `Enter`，或已保存工程 `Ctrl+S` 原位保存。

## 4. `multisim-mcp` 使用坑

- **14.0 上自然语言入口报 `no component manifest is available for Multisim 14.0`** → `compatibility/` 只有 14.3 manifest → 用逐族原生验证过的 `mcp/components-14.0.json`（本包第 5 步复制）；**不能**把 14.3 的 `verified` 直接改版本号。
- **`doctor` 的 `full_workflow_ready=false` 但 COM 全 pass** → 只缺本地模板包（schema 2）和 Node 编解码器 `electronics-workbench-decoder@0.2.0`（设 `MULTISIM_MCP_EWD/EWE`）；补齐后只剩 4 个扩展载体 warn。
- **`MULTISIM_MCP_WORKDIR` 不设时实验目录默认是 `C:\msre_exp`** → 用 `scripts/multisim-env.ps1` 收到项目内 `.runtime\work`。
- **embeddable Python 的 `._pth` 忽略 `PYTHONPATH`** → 跑 v1.3.1 `tools/` 脚本用 `scripts\run_overlay.py` 注入 `tools` 路径。
- **工具 profile 规模**：`core=34`、`experiment=92`、`optimization=71`、`full=123`；默认用 `core`，不要一上来全开。
- **不要把所有上游工具塞进同一会话**：GUI 控制、COM 会话、`.ms14` 文件改写会争同一工程的不同状态。

## 5. 教材实验特定坑（《电路实验》）

- **图 3-3-1 的 Us2 下端不接地**：只有 Us1 负端接 0 V，Us2 负端是 B2，经 R5 接到 D；把两个电源下端都当 0 V 算出的 C/D 电压与书中读数对不上。
- **图 3-4-6 的电源是 Us=20 V，不是图 3-4-1 的 12 V**：按 12 V 算 Pmax 只有 138.9 mW，与书中 298.2337 mW 对不上；换 20 V 后 Uoc=24.904 V、Pmax=298.2337 mW @520 Ω 逐位吻合。重建截图时别沿用上一张图的电源值。
- **3.6 的正弦稳态用 AC 单频分析**（50 Hz）而不是瞬态：Multisim raw 保留复数相量，幅值与相位都可直接取。

## 6. 布局、文字与模板修复

- **A4 教科书式排版**：`_create_schematic_impl(..., min_sheet_size=(11.69, 8.27))` → `scripts/add_schematic_text.py` 注入设计级 `CODTextComp`（Layer 26，标题字号 9/700、网名字号 7/400）→ `component_placement.set_sheet_size(labelled.ms14, 11.69, 8.27, final.ms14)`。注意这些是**可见自由文字**，不是电气 Net Label；builder 不生成标题栏，也不支持器件旋转 API。
- **顶层的 Q 模板修补会改 `.ms14` XML**，需用 `Ms14Codec.encode` 重新压缩；带文字版与无文字版行为一致。

## 7. 环境与文件系统

- **Multisim 数据库目录残留 `.ldb` 锁文件会导致启动时 `Master Database cannot be accessed` 警告** → 确认没有 `multisim.exe` 后删除 `MSCOMP_S.ldb` / `CPCOMP_S.ldb`（64 字节锁文件；`MSCOMP_S.PRD` 不受影响）。
- **`git clone` 收尾的 `remote set-head` 可能卡住**（无代理环境）→ 设置 `HTTP_PROXY/HTTPS_PROXY` 后重拉；中断的残留目录先清进程。
- **Word COM 导出 PDF 时目标 PDF 被占用报 `发生意外 (-2147352567)`** 且残留 WINWORD 进程锁文件 → 先导出到临时路径再 `Copy-Item` 覆盖；出错后 `Get-Process WINWORD | Stop-Process -Force` 重试；`word.Quit()` 抛 `远程过程调用失败` 属正常收尾异常。

## 8. 上游 14.0 支持现状（为什么需要这些补丁）

- 5 个上游仓库的验证环境都是 14.3，**没有文档直接说 14.0 缺 `RLCValue`**；`multisim-file-tools` 的 `get_rlc()` 无 `hasattr` 保护，14.0 直接 `COM_ERROR`（`spice` 子命令不碰它，仍可用）。
- `multisim-mcp` 采用「版本作用域 + fail-closed」：`capability_profile()` 把参数读写/直接输出限定 ≥14.3，14.0 自动回退 `command-engine`（恰好是实测可用路径），但 `load_manifest_for_version()` 找不到精确版本就抛错。
- 因此 14.0 的可用路线是：**命令引擎 + 本地模板包 + 14.0 manifest + 本地补丁**，即本包所做的事情。

更多细节与实测数据见 [RESEARCH.md](RESEARCH.md)。
