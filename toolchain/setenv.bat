@echo off
set "ROOT=%~dp0"
set "ROOT=%ROOT:~0,-1%"
set "PATH=%ROOT%\bin;%ROOT%\gcc\bin;%PATH%"
echo [OK] N32G430 toolchain environment set.
echo   arm-none-eabi-gcc:  %ROOT%\gcc\bin
echo   make:               %ROOT%\bin
