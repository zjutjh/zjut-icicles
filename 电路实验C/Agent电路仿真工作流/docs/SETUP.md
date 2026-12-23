# 从零搭建 Multisim 14.0 Agent Runtime

目标：在一台装有 NI Multisim 14.0 的 Windows 机器上，把本目录变成可运行的 Agent 仿真工作台。所有文件都装在项目内 `.runtime\` 下，**不写 PATH、不改注册表**，删掉 `.runtime\` 即可还原。

> 项目根（下文用 `<项目根>` 表示）应放在**不含空格**的路径，例如 `D:\AgentCircuitSim`。若把本目录放进 `zjut-icicles` 仓库的 `电路实验C\Agent电路仿真工作流\`，建议单独复制出来使用——`.ms14` 命令引擎拒绝含空格的路径，且 `.runtime` 很大，不应提交进仓库。

## 前置条件

- Windows 10/11 x64
- NI Multisim **14.0**（32 位）已安装，且本机存在 samples 目录：
  `C:\Users\Public\Documents\National Instruments\Circuit Design Suite 14.0\samples`
- 已安装 [Node.js](https://nodejs.org/)（用到 `npm`）与 `git`
- 可选：Claude Code（或其他支持 stdio MCP 的客户端）

先在项目根打开 **PowerShell**（不要用管理员权限，也不需要）：

```powershell
cd <项目根>
New-Item -ItemType Directory -Force .runtime\work, .runtime\node, .runtime\src | Out-Null
```

---

## 1. 便携 32 位 Python 3.12.10

Multisim 的 COM 自动化服务器是 32 位；64 位进程 `New-Object -ComObject "MultisimInterface.MultisimApp"` 会直接报 `REGDB_E_CLASSNOTREG (0x80040154)`。

1. 下载 [python-3.12.10-embed-win32.zip](https://www.python.org/ftp/python/3.12.10/python-3.12.10-embed-win32.zip)，解压到 `.runtime\python32`。
2. 编辑 `.runtime\python32\python312._pth`，改为：

   ```text
   python312.zip
   .
   Lib\site-packages
   import site
   ```

3. 安装 pip 与依赖：

   ```powershell
   New-Item -ItemType Directory -Force .runtime\python32\Lib\site-packages | Out-Null
   Invoke-WebRequest https://bootstrap.pypa.io/get-pip.py -OutFile .runtime\python32\get-pip.py
   .runtime\python32\python.exe .runtime\python32\get-pip.py
   .runtime\python32\python.exe -m pip install pywin32 "multisim-mcp==1.3.1"
   ```

4. 自检：

   ```powershell
   .runtime\python32\python.exe -c "import sys,struct; print(sys.version, struct.calcsize('P')*8)"
   # 期望：3.12.10 ... 32
   .runtime\python32\python.exe -c "import win32com.client; print('pywin32 ok')"
   ```

> embeddable 版没有 tkinter / venv，但跑 COM worker、MCP server 与 CLI 足够。`._pth` 会忽略 `PYTHONPATH`，所以要用 `scripts\run_overlay.py` 这样在进程内注入 `sys.path` 的 wrapper。

## 2. Node 版 `.ms14` 编解码器

```powershell
npm install --prefix .runtime\node electronics-workbench-decoder@0.2.0
# 确认存在：
#   .runtime\node\node_modules\electronics-workbench-decoder\dist\ewd.js
#   .runtime\node\node_modules\electronics-workbench-decoder\dist\ewe.js
```

## 3. 取得 multisim-mcp v1.3.1 源码（tools 用）

模板包 bootstrap 与扩展载体 overlay 工具在源码 `tools/` 目录里，需要单独拉一份（只用于工具脚本，运行时仍用 pip 安装的包）：

```powershell
git clone --depth 1 --branch v1.3.1 https://github.com/yxy050208/multisim-mcp.git .runtime\src\multisim-mcp-1.3.1-git
```

## 4. 从本机 14.0 samples 生成本地原理图模板包（schema 2）

> 模板包是从你自己机器上已授权的 Multisim 安装目录提取的，**不要**把它上传或分享给他人。

```powershell
.runtime\python32\python.exe .runtime\src\multisim-mcp-1.3.1-git\tools\bootstrap_local_component_pack.py `
  --samples-root "C:\Users\Public\Documents\National Instruments\Circuit Design Suite 14.0\samples" `
  --output .runtime\component-pack-14.0
```

期望：生成约 162 个模板文件 + `local-pack-manifest.json`（`schema_version=2`）。

## 5. 复制 14.0 组件 manifest

上游 `multisim_mcp\compatibility\` 只有 `components-14.3.json`，14.0 上自然语言入口会直接抛 `no component manifest is available for Multisim 14.0`。把本包中**逐族在 14.0 上原生验证过**的 manifest 复制过去（不要直接把 14.3 的 `verified: true` 改个版本号）：

```powershell
Copy-Item mcp\components-14.0.json .runtime\python32\Lib\site-packages\multisim_mcp\compatibility\components-14.0.json
```

它只把 `R / C / L / V / OPAMP5` 五个族标为 `verified`，依据见 `docs/RESEARCH.md` 4.8。

## 6. 应用两个本地补丁

### 6.1 瞬态前强制新建空白文档（必需，用于 `run_circuit_experiment` 的 TRAN）

```powershell
.runtime\python32\python.exe scripts\apply_transient_fix.py
# 输出 "already applied" 或 "patched" 都表示幂等成功
```

等价于在 `.runtime\python32\Lib\site-packages` 下执行 `git apply <项目根>\patches\transient-fresh-circuit.patch`。**升级 `multisim-mcp` 后需要重跑。**

### 6.2 教材图 1.2.1 共射排布 profile（3.4 / 3.5 / 模电共射脚本需要）

```powershell
cd .runtime\python32\Lib\site-packages
git apply <项目根>\patches\ce-textbook-profile.patch
cd <项目根>
```

该补丁给 `schematic_builder.py` 增加 `_ce_amp_1_2_1_profile` 钩子与 `vertical_c` 旋转分支；`build_book_34_schematics.py`、`build_book_35_schematics.py` 用 monkey-patch 方式把自定义 `_profile_dispatch` 挂到 `sb._ce_amp_1_2_1_profile`。升级 `multisim-mcp` 后同样需要重新 `git apply`。

## 7. 环境变量与 doctor 自检

```powershell
. .\scripts\multisim-env.ps1
.runtime\python32\python.exe -m multisim_mcp.cli doctor --json --lang zh --connect
```

`multisim-env.ps1` 会设置：

| 变量 | 值 |
|------|----|
| `MULTISIM_MCP_PYTHON` | `<项目根>\.runtime\python32\python.exe` |
| `MULTISIM_MCP_TEMPLATE_DIR` | `<项目根>\.runtime\component-pack-14.0` |
| `MULTISIM_MCP_EWD` / `MULTISIM_MCP_EWE` | `...\electronics-workbench-decoder\dist\ewd.js` / `ewe.js` |
| `MULTISIM_MCP_WORKDIR` | `<项目根>\.runtime\work` |
| `PYTHONIOENCODING` / `PYTHONUTF8` | `utf-8` / `1` |

期望 `doctor` 结果：

- `python_bits = 32`、`pywin32_available = true`、COM 注册/激活/连接全 `pass`（`version = "Multisim 14.0"`）
- `.ms14` 编解码器 `pass`
- 原理图模板包 `pass`，或仅缺 `CD4017 / DFF8 / SWB / TIMER8` 四个扩展载体（`core_missing = []`）——核心 R/C/L/V/I/D/Q 等不受影响
- 补齐 4 个扩展载体后可达 `full_workflow_ready = true`（可选，见第 9 节）

## 8. 接入 Claude Code（MCP）

```powershell
Copy-Item mcp\mcp.json.example .mcp.json
# 编辑 .mcp.json：把 5 处 <项目根> 替换为你的实际绝对路径，反斜杠写成 \\
claude mcp list
```

期望：`multisim: ... - ✔ Connected`。`.mcp.json` 里 `MULTISIM_MCP_TOOL_PROFILE=core` 暴露 34 个工具；需要完整实验闭环可以改成 `experiment`（92 个工具）。**已在运行的 Claude Code 会话需要重启或重连 MCP** 才会加载新工具。

另一种不需要 MCP 客户端的用法：直接用项目内 Python 调 `multisim_mcp`，例如：

```powershell
. .\scripts\multisim-env.ps1
& $env:MULTISIM_MCP_PYTHON scripts\run_book_37.py
```

## 9. 可选：补齐 4 个扩展载体

`doctor` 的模板包检查还会列 `SWB / DFF8 / CD4017 / TIMER8`。补齐方法是：先在 Multisim GUI 中新建工程并放置对应器件（或使用本机 sample 工程），保存为 `.ms14`，然后用 v1.3.1 的 overlay 工具提取模板到本地包：

```powershell
.runtime\python32\python.exe scripts\run_overlay.py `
  --pack .runtime\component-pack-14.0 `
  --source <含目标器件的工程>.ms14 `
  --refdes U1 --kind DFF8 --identity-token 7474N --force
```

来源参考（详见 `docs/RESEARCH.md` 4.10）：

| 载体 | 来源 | refdes | identity token |
|------|------|--------|----------------|
| SWB | 14.0 sample `Mixed-signal/SwitchDebounce.ms14` | S1 | `SWBOUNCE_` |
| DFF8 | 14.0 sample `QuizShowProject/QuizShowVariants.ms14` | U1 | `7474N` |
| CD4017 | GUI 放置 `4017BD_5V`（不是 `CD4017`！） | U2 | `4017BD_5V` |
| TIMER8 | GUI 放置 `LM555CN` | U1 | `LM555CN` |

## 10. 可选：克隆上游仓库作参考

本包不含上游源码；如需阅读/使用其他上游工具，可自行克隆到 `vendor\`：

```powershell
git clone --depth 1 https://github.com/yxy050208/multisim-mcp.git vendor\multisim-mcp
git clone --depth 1 https://github.com/zuoliangyu/multisim-spice.git vendor\multisim-spice
git clone --depth 1 https://github.com/llyy-t/multisim-file-tools.git vendor\multisim-file-tools
git clone --depth 1 https://github.com/fenxin-fx/codex-multisim-mcp.git vendor\codex-multisim-mcp
git clone --depth 1 https://github.com/wzyn20051216/multisim-skills.git vendor\multisim-skills
```

## 常见搭建问题

- **`doctor --connect` 卡住或连不上**：确认没有残留的隐藏 `multisim.exe` 进程；如 Multisim 启动时弹 "Master Database cannot be accessed"，检查安装目录数据库旁是否有残留 `.ldb` 锁文件（确认无 `multisim.exe` 后删除 `MSCOMP_S.ldb` / `CPCOMP_S.ldb`）。
- **`pip install` 报 SSL/证书错误**：先确认 `python312._pth` 里保留了 `import site` 且新增了 `Lib\site-packages`。
- **模板包 bootstrap 报找不到 samples**：把 `--samples-root` 指向你机器上实际的 Circuit Design Suite 14.0 `samples` 目录（另见 `docs/PITFALLS.md`）。
- **升级了 `multisim-mcp`**：重新运行 `scripts\apply_transient_fix.py`、重新 `git apply` `patches\ce-textbook-profile.patch`、重新复制 `mcp\components-14.0.json`，并重启 MCP server。
