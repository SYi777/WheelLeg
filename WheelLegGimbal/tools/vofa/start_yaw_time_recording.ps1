param([string]$Elf)
$ErrorActionPreference = 'Stop'
# Windows PowerShell默认可能用GBK输出；RTK要求收到UTF-8字节。
# 同时统一PowerShell与Python，防止中文日志让输出管道提前断开。
$utf8 = New-Object System.Text.UTF8Encoding($false)
[Console]::OutputEncoding = $utf8
$OutputEncoding = $utf8
$env:PYTHONIOENCODING = 'utf-8'
$env:PYTHONUTF8 = '1'
$root = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
if (-not $Elf) { $Elf = Join-Path $root 'build\Debug\standard_robot.elf' }
# 只复用用户已经启动的OpenOCD，不再启动一套调试服务。
$servers = @(Get-CimInstance Win32_Process | Where-Object Name -EQ 'openocd.exe')
if ($servers.Count -ne 1) { throw '请先保留一套正在运行的DAP/OpenOCD调试会话。' }
$portMatch = [regex]::Match($servers[0].CommandLine, 'tcl_port\s+(\d+)')
if (-not $portMatch.Success) { throw '未找到现有OpenOCD的Tcl端口，请核对调试配置。' }
$folder = Join-Path $root ('artifacts\experiments\yaw-time-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff'))
Write-Output "数据保存到：$folder"
Write-Output '保持此窗口运行，再到VOFA点击开始一组。它不占用串口，不暂停CPU。'
& python -X utf8 -u (Join-Path $root 'tools\yaw_time_dump.py') --elf $Elf --port $portMatch.Groups[1].Value --out $folder
if ($LASTEXITCODE -ne 0) { throw '板端导出器停止，请看上方错误；未保存的记录不会被覆盖。' }
