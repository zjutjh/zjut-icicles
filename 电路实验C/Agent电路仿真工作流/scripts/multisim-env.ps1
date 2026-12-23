# Load the project-local Multisim MCP environment.
# Usage:  . .\scripts\multisim-env.ps1
# All paths stay inside this repository; nothing is written to PATH or the registry.

$root = Split-Path -Parent $PSScriptRoot

$env:MULTISIM_MCP_PYTHON = Join-Path $root '.runtime\python32\python.exe'
$env:MULTISIM_MCP_TEMPLATE_DIR = Join-Path $root '.runtime\component-pack-14.0'
$env:MULTISIM_MCP_EWD = Join-Path $root '.runtime\node\node_modules\electronics-workbench-decoder\dist\ewd.js'
$env:MULTISIM_MCP_EWE = Join-Path $root '.runtime\node\node_modules\electronics-workbench-decoder\dist\ewe.js'
$env:MULTISIM_MCP_WORKDIR = Join-Path $root '.runtime\work'
$env:PYTHONIOENCODING = 'utf-8'
$env:PYTHONUTF8 = '1'

New-Item -ItemType Directory -Force -Path $env:MULTISIM_MCP_WORKDIR | Out-Null

Write-Host "MULTISIM_MCP_PYTHON      = $env:MULTISIM_MCP_PYTHON"
Write-Host "MULTISIM_MCP_TEMPLATE_DIR= $env:MULTISIM_MCP_TEMPLATE_DIR"
Write-Host "MULTISIM_MCP_EWD         = $env:MULTISIM_MCP_EWD"
Write-Host "MULTISIM_MCP_EWE         = $env:MULTISIM_MCP_EWE"
Write-Host "MULTISIM_MCP_WORKDIR     = $env:MULTISIM_MCP_WORKDIR"
