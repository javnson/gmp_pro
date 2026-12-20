# LP-AM243 connection test. Build and Verify do not open the debugger.
[CmdletBinding()]
param(
    [ValidateSet('Build','Run','Verify')][string]$Action = 'Build',
    [ValidateSet('uart','udp')][string]$Test = 'udp',
    [string]$ComPort,
    [int]$InterfaceIndex,
    [switch]$SystemReset,
    [ValidateRange(1,1000000)][int]$Count = 100,
    [ValidateRange(16,1472)][int]$Size = 128,
    [string]$OutputRoot = (Join-Path $env:TEMP 'gmp_lp_am243'),
    [string]$CcsPath = 'C:/ti/ccs2002/ccs',
    [string]$SdkPath = 'C:/ti/mcu_plus_sdk_am243x_10_01_00_32'
)
$ErrorActionPreference = 'Stop'
$build = [IO.Path]::GetFullPath((Join-Path $OutputRoot $Test))
$image = Join-Path $build "gmp_am243x_$Test.release.out"
$makefile = (Join-Path $PSScriptRoot 'makefile').Replace('\','/')
$CcsPath = $CcsPath.Replace('\','/')
$SdkPath = $SdkPath.Replace('\','/')
if ($Action -ne 'Build') {
    if ($Test -eq 'uart' -and !$ComPort) { throw 'Select the XDS110 application UART with -ComPort.' }
    if ($Test -eq 'udp') {
        if (!$InterfaceIndex) { throw 'Select the direct Ethernet adapter with -InterfaceIndex.' }
        $adapter = Get-NetAdapter -InterfaceIndex $InterfaceIndex
        Write-Host "Direct adapter $($adapter.Name), interface $InterfaceIndex"
    }
}
[IO.Directory]::CreateDirectory($build) | Out-Null
if ($Action -ne 'Verify') {
    if ("$build$makefile$CcsPath$SdkPath" -match '\s') {
        throw 'TI make rules require paths without spaces. Use -OutputRoot to select a build folder.'
    }
    & "$CcsPath/utils/bin/gmake.exe" -C $build -f $makefile -j4 "TEST=$Test" 'PROFILE=release' "CCS_PATH=$CcsPath" "MCU_PLUS_SDK_PATH=$SdkPath"
    if ($LASTEXITCODE -ne 0 -or !(Test-Path -LiteralPath $image)) { throw 'Build failed.' }
    & "$CcsPath/tools/node/node.exe" "$PSScriptRoot/load_ram.cjs" --check $image
    if ($LASTEXITCODE -ne 0) { throw 'RAM image check failed.' }
    if ($Action -eq 'Build') { return }
    $resetArgs = @()
    if ($SystemReset) { $resetArgs += '--system-reset' }
    & "$CcsPath/scripting/run.bat" "$PSScriptRoot/load_ram.cjs" $image @resetArgs
    if ($LASTEXITCODE -ne 0) { throw 'CCS load failed.' }
    if ($Test -eq 'udp') { Start-Sleep -Seconds 5 }
}
$csv = Join-Path $build ("{0}-{1:yyyyMMdd-HHmmss-fff}.csv" -f $Test,(Get-Date))
if ($Test -eq 'udp') {
    $deadline = (Get-Date).AddSeconds(30)
    do {
        $addr = @(Get-NetIPAddress -InterfaceIndex $InterfaceIndex -AddressFamily IPv4 -AddressState Preferred -ErrorAction SilentlyContinue |
            Where-Object { $_.IPAddress -like '169.254.*' -and $_.PrefixLength -eq 16 })
        if ($addr.Count -eq 1 -and (Get-NetAdapter -InterfaceIndex $InterfaceIndex).Status -eq 'Up') { break }
        if ((Get-Date) -ge $deadline -or $Action -eq 'Verify') {
            throw 'Expected one preferred 169.254.x.x/16 address on the active direct adapter. No settings were changed.'
        }
        Start-Sleep -Seconds 1
    } while ($true)
    & python "$PSScriptRoot/check.py" udp --bind $addr[0].IPAddress --size $Size --count $Count --csv $csv
} else {
    & python "$PSScriptRoot/check.py" uart --port $ComPort --count $Count --csv $csv
}
if ($LASTEXITCODE -ne 0) { throw "Verification failed. See $csv for preceding successful responses." }
Write-Host "Verified. Raw timings in $csv"
