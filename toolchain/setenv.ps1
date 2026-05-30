$ROOT = Split-Path -Parent $MyInvocation.MyCommand.Path
$env:Path = "$ROOT\bin;$ROOT\gcc\bin;$env:Path"
Write-Host "[OK] N32G430 toolchain environment set."
Write-Host "  arm-none-eabi-gcc:  $ROOT\gcc\bin"
Write-Host "  make:               $ROOT\bin"
