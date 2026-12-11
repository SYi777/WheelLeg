param(
    [string]$KeilRoot = 'D:\Applications\Keil',
    [string]$Python = 'python'
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$out = Join-Path $root 'tmp/refactor_test'
New-Item -ItemType Directory -Force -Path $out | Out-Null
[xml]$project = Get-Content (Join-Path $root 'MDK-ARM/WheelLeg.uvprojx')
$controls = $project.SelectSingleNode('//TargetArmAds/Cads/VariousControls')
$includes = @($controls.IncludePath.Split(';') | Where-Object { $_ } | ForEach-Object {
    '-I' + [IO.Path]::GetFullPath((Join-Path "$root/MDK-ARM" $_))
})
$defines = @($controls.Define.Split(',') | Where-Object { $_ } | ForEach-Object { '-D' + $_.Trim() })
$bin = Join-Path $KeilRoot 'ARM/ARMCC/Bin'
$objects = @()
foreach ($source in @('Algorithm/balance.c', 'DynamicDesign/tests/balance_refactor_reference.c',
                       'DynamicDesign/tests/balance_refactor_test.c')) {
    $object = Join-Path $out ([IO.Path]::GetFileNameWithoutExtension($source) + '.o')
    & "$bin/armcc.exe" --cpu=Cortex-M7.fp.dp --c99 --gnu --diag_suppress=1041 @includes @defines `
        -c (Join-Path $root $source) -o $object
    if ($LASTEXITCODE -ne 0) { throw "Compile failed: $source" }
    $objects += $object
}
$startup = Join-Path $out 'control_test_startup.o'
& "$bin/armasm.exe" --cpu=Cortex-M7.fp.dp (Join-Path $PSScriptRoot 'control_test_startup.s') -o $startup
if ($LASTEXITCODE -ne 0) { throw 'Assembly failed' }
$image = Join-Path $out 'balance_refactor_test.axf'
& "$bin/armlink.exe" --cpu=Cortex-M7.fp.dp --entry=Reset_Handler `
    --scatter (Join-Path $PSScriptRoot 'control_test.sct') --output $image $startup @objects
if ($LASTEXITCODE -ne 0) { throw 'Link failed' }
& $Python (Join-Path $PSScriptRoot 'run_arm_control_test.py') $image
if ($LASTEXITCODE -ne 0) { throw 'Numerical regression failed' }
