# Offline only. Use an external directory per precision.
[CmdletBinding()]
param(
    [ValidateSet('double','float32')][string]$Precision = 'double',
    [string]$OutputRoot = (Join-Path $env:TEMP 'pvess_pil_board'),
    [string]$CcsPath = 'C:/ti/ccs2002/ccs',
    [switch]$MultiCore,
    [string]$SysConfig = 'C:/ti/sysconfig_1.21.2',
    [string]$SdkPath = 'C:/ti/mcu_plus_sdk_am243x_10_01_00_32'
)
$ErrorActionPreference = 'Stop'
if ($MultiCore) { $OutputRoot = Join-Path $OutputRoot 'multi' }
$build = [IO.Path]::GetFullPath((Join-Path $OutputRoot $Precision))
$makefile = (Join-Path $PSScriptRoot 'makefile').Replace('\','/')
$CcsPath = $CcsPath.Replace('\','/')
$SdkPath = $SdkPath.Replace('\','/')
if ("$build$makefile$CcsPath$SdkPath" -match '\s') {
    throw 'TI make requires absolute paths without spaces.'
}
[IO.Directory]::CreateDirectory($build) | Out-Null
$settings = (Join-Path $build 'sdpe_mgr').Replace('\','/')
& python -B "$PSScriptRoot/../../sdpe_general/generate.py" am243x $settings
if ($LASTEXITCODE) { throw 'AM243x SDPE generation failed' }
if ($MultiCore) {
    Push-Location $build
    try {
        & python "$PSScriptRoot/multi_syscfg.py" $SdkPath $SysConfig
        if ($LASTEXITCODE) { throw 'Three-core SysConfig failed' }
    } finally {
        Pop-Location
    }
    foreach ($role in 'coordinator','pv','ess') {
        & "$CcsPath/utils/bin/gmake.exe" -C "$build/$role" -j4 -f $makefile "SDPE_DIR=$settings" "PRECISION=$Precision" "CCS_PATH=$CcsPath" "MCU_PLUS_SDK_PATH=$SdkPath" "ROLE=$role"
        if ($LASTEXITCODE) { throw "PVESS $role build failed" }
    }
    & "$CcsPath/tools/node/node.exe" "$PSScriptRoot/load_multi.cjs" --check $build
    if ($LASTEXITCODE) { throw 'Multicore RAM check failed' }
    Get-FileHash -Algorithm SHA256 "$build/*/pvess_$Precision.out"
    return
}
& "$CcsPath/utils/bin/gmake.exe" -C $build -j4 -f $makefile "SDPE_DIR=$settings" "PRECISION=$Precision" "CCS_PATH=$CcsPath" "MCU_PLUS_SDK_PATH=$SdkPath" "SYSCFG_PATH=$SysConfig"
if ($LASTEXITCODE) { throw 'PVESS firmware build failed' }
$image = Join-Path $build "pvess_$Precision.out"
& "$CcsPath/tools/node/node.exe" "$PSScriptRoot/load_ram.cjs" --check $image
if ($LASTEXITCODE) { throw 'RAM image check failed' }
Get-FileHash -Algorithm SHA256 $image
