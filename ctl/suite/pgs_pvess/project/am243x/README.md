# AM2434 non-real-time PIL target

[中文](README_CN.md)

The LP-AM243 exchanges ADC, PWM and diagnostic frames with the [host](../cctl/README.md) on P19. Each accepted step advances simulated time by 50 µs. The firmware does not drive a physical power stage. Run the following offline builds here with the AM243x MCU+ SDK 10.01.00.32, CCS 20.0.2, TI Arm Clang 4.0.1.LTS, SysConfig 1.21.2 and Python 3.13. Use a path without spaces.

```powershell
$out = Join-Path $env:TEMP 'gmp-pvess-am243x'
foreach ($mode in 'double','float32') {
    .\build.ps1 -Precision $mode -OutputRoot $out
    .\build.ps1 -MultiCore -Precision $mode -OutputRoot $out
}
```

The single-core target runs both controllers. The multicore variant runs the coordinator and two independent R5F workers. For CCS, import `GMP_PVESS_AM243X` in place. The `RAM_Debug` and `MULTI_RAM_Debug` profiles produce debug binaries. The `FLASH_Release` and `MULTI_FLASH_Release` profiles build signed images. Programming OSPI is a separate operation. See the [suite](../../README.md) for operating limits.
