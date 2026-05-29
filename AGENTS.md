# GD32F30x Firmware Library V3.0.3

Bare-metal C firmware library for GigaDevice GD32F30x series ARM Cortex-M4F MCUs.

## Repo structure

- `Firmware/` — official library (read-only):
  - `CMSIS/GD/GD32F30x/` — device headers (`gd32f30x.h`), system init, startup files
  - `GD32F30x_standard_peripheral/` — 24 peripheral drivers (ADC..WWDGT)
  - `GD32F30x_usbd_library/` — USB device stack
  - `GD32F30x_usbfs_library/` — USB full-speed (host + device)
- `Template/` — reference project skeleton + `Keil5_project/`
- `Utilities/` — BSP for eval boards (gd32f307c_eval, gd32f303e_eval), LCD, FAT FS
- `Examples/` — per-peripheral example directories
- `IMU/` — **active project** (derived from Template, adds CMSIS-DSP FIR filter demo)
- `cmsis-dsp/` — precompiled `arm_cortexM4lf_math.lib` + CMSIS-DSP headers
- `esp01s/` — ESP8266 AT utilities (Python scripts)

## Toolchains

Only **Keil MDK** is used (`uvprojx`, ARM Compiler **V6.22**). Neither IAR nor GCC are in use.  
Startup files by directory under `Firmware/CMSIS/GD/GD32F30x/Source/`:
- `ARM/` — `startup_gd32f30x_{cl,hd,xd}.s`
- `IAR/` — same filenames
- `GCC/` — `.S` files + `Ld/` with 13 linker scripts per density variant (e.g. `gd32f303xB_flash.ld`)

No root Makefile or CI — this is a library, not an application.

## Density variants (startup/ld choice)

Suffix indicates flash size class — pick the right one:
- `cl` — Connectivity Line
- `hd` — High Density
- `xd` — Extra Density

GCC linker scripts under `GCC/Ld/` are named `gd32f{303,305,307}x{size}_flash.ld`.

## Starting a new project

Model after `Template/` — the required per-project files are:
- `gd32f30x_libopt.h` — include guards; comment/uncomment peripheral headers
- `gd32f30x_it.c` / `gd32f30x_it.h` — interrupt handler stubs
- `systick.c` / `systick.h` — SysTick delay utility
- `main.c` — entrypoint, calls `systick_config()` then app logic

The `gd32f30x_libopt.h` at `Template/` includes all 24 peripheral drivers by default.

## Build defines (VSCode reference)

From `.vscode/c_cpp_properties.json`:
- `USE_STDPERIPH_DRIVER`
- `GD32F30X_HD` (adjust per target variant)
- `__TARGET_FPU_VFP`, `ARM_MATH_CM4`

## IMU project specifics (active project)

- Target MCU: **GD32F303CBT6** (ARM Cortex-M4F, 128KB Flash, 32KB SRAM, LQFP48)
- Density variant: **HD** (High Density) — uses `startup_gd32f30x_hd.s` and define `GD32F30X_HD`
- GCC linker script reference: `gd32f303xB_flash.ld`
- **Custom board** — uses `gd32f303CB_eval.h` (Utilities/) instead of `gd32f307c_eval.h`; LED on PC13 (active high)
- Build via Keil MDK (`IMU/Keil5_project/Project.uvprojx`); build artifacts in `build/`, `list/`, `output/`
- Defines: `USE_STDPERIPH_DRIVER`, `GD32F30X_HD`, `ARM_MATH_CM4`, `__TARGET_FPU_VFP`
- Links `cmsis-dsp/arm_cortexM4lf_math.lib` for CMSIS-DSP functions (`arm_math.h`)
- Project files (same as Template): `main.c`, `systick.c/h`, `gd32f30x_it.c/h`, `gd32f30x_libopt.h`

## Other user directories

- `esp01s/` — ESP8266 AT utilities (Python scripts, requires `pip install pdfplumber PyMuPDF pdfminer.six`)

## Keil MDK CLI (UV4.exe)

Toolchain path: `D:\SoftWare\MDK\UV4\UV4.exe`
Project: `IMU/Keil5_project/Project.uvprojx`
Active target: `GD32F30X_HD`

| Operation | Command |
|-----------|---------|
| **Build** | `D:\SoftWare\MDK\UV4\UV4.exe -b d:\Desktop\GD32f303\GD32F30x_Firmware_Library_V3.0.3\IMU\Keil5_project\Project.uvprojx -j0 -t GD32F30X_HD -o d:\Desktop\GD32f303\GD32F30x_Firmware_Library_V3.0.3\IMU\Keil5_project\.vscode\uv4.log` |
| **Rebuild** | `D:\SoftWare\MDK\UV4\UV4.exe -r d:\Desktop\GD32f303\GD32F30x_Firmware_Library_V3.0.3\IMU\Keil5_project\Project.uvprojx -j0 -t GD32F30X_HD -o d:\Desktop\GD32f303\GD32F30x_Firmware_Library_V3.0.3\IMU\Keil5_project\.vscode\uv4.log` |
| **Download (flash)** | `D:\SoftWare\MDK\UV4\UV4.exe -f d:\Desktop\GD32f303\GD32F30x_Firmware_Library_V3.0.3\IMU\Keil5_project\Project.uvprojx -j0 -t GD32F30X_HD -o d:\Desktop\GD32f303\GD32F30x_Firmware_Library_V3.0.3\IMU\Keil5_project\.vscode\uv4.log` |

Other UV4 flags: `-c` (compile single file), `-d` (debug mode), `-e` (erase flash), `-g` (debug + go).

Build artifacts: `build/`, `list/`, `output/` under `IMU/Keil5_project/`.

## pyOCD (debugging)

Installed: pyocd 0.44.1 at `C:\SoftWare\anaconda\Scripts\pyocd.exe`
Probe detected: **Arm Air32 CMSIS-DAP**

Common pyOCD commands for active project (GD32F303CBT6, target `gd32f303cb`):

```powershell
# Flash hex file
pyocd flash -t gd32f303cb "IMU/Keil5_project/output/Project.hex"

# Enter interactive debug shell
pyocd gdbserver -t gd32f303cb
# or
pyocd commander -t gd32f303cb

# In commander, inspect registers:
#   read32 0x40011000       # read GPIO registers
#   read16 0x40011008       # 16-bit read
#   write32 0x4001100C 0x200 # write register
#   reg r0                  # read CPU register
#   step                    # single step
#   reset                   # reset target
```

GD32F303CBT6 flash address range: `0x08000000` (128KB). SRAM: `0x20000000` (32KB, 芯片实测 `0x1FFFF7E0`=0x00200080).
Core: Cortex-M4F, FPU enabled (`__TARGET_FPU_VFP`).
Debug UART: COM8 @ 115200 8N1 (`gd_eval_com_init(EVAL_COM0)` → USART0, TX=PA9, RX=PA10).
