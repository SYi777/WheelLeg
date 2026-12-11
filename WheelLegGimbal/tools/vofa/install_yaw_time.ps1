param([string]$VofaDirectory = 'D:\STM32 Related\VOFA+\x64')
$ErrorActionPreference = 'Stop'
$widgets = Join-Path $VofaDirectory 'plugins\widgets'
if (-not (Test-Path -LiteralPath $widgets -PathType Container)) { throw '找不到VOFA控件目录。' }
$target = Join-Path $widgets 'yaw_time'
New-Item -ItemType Directory -Path $target -Force | Out-Null
$file = Join-Path $target 'yaw_time.qml'
if (Test-Path -LiteralPath $file) {
    Copy-Item -LiteralPath $file -Destination ($file + '.' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff') + '.bak')
}
Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'yaw_time\yaw_time.qml') -Destination $file -Force
Write-Output "已安装：$file"
Write-Output '请自行重启VOFA加载yaw_time。未操作串口或硬件，也未覆盖旧回放控件。'
