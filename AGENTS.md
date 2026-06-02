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

## ChibiOS/RT integration

ChibiOS/RT v7.0.4 kernel ported to GD32F303CBT6:

- **Source location:** `chibios/` — partial extraction (RT kernel + ARMv7-M port only)
- **Port layer:**
  - `chibios/os/common/ports/ARMv7-M/chcore.c`, `chcore.h`, `chcoreasm.S` — context switching, thread primitives
  - `chibios/os/common/startup/ARMCMx/devices/GD32F30x/cmparams.h` — Cortex-M4 params (FPU, priority bits)
- **Configuration:** `IMU/Config/chconf.h` — minimal kernel config (threads, mutexes, 1ms tick)
- **License:** `chibios/os/rt/include/chlicense.h` — GPLv3, full feature set

### Project files (Keil uVision)

ChibiOS kernel source files added to `Application` group in `Project.uvprojx`:
- `chsys.c, chthreads.c, chschd.c, chmtx.c` — RT kernel (scheduler, threads, mutexes)
- `chcore.c, chcoreasm.S` — ARMv7-M port
- `chvt.c` — virtual timers
- `chinstances.c, chdebug.c, chregistry.c` — instance/debug/registry support

### Handlers reserved by ChibiOS

The following handlers in `gd32f30x_it.c` are **removed** (ChibiOS provides them):
- `SVC_Handler` — context switch supervisor call
- `PendSV_Handler` — pendable service call

`SysTick_Handler` in `gd32f30x_it.c` calls `chSysTimerHandlerI()` for the ChibiOS system tick.

### Preemption model

Thread-safe I2C/SPI access via `mutex_t` (`spi_mtx`, `i2c_mtx`). All user interrupts run at thread priority and can use `chSysLockFromISR()`/`chSysUnlockFromISR()` when needed.

### Other user directories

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

---

## context-mode routing rules

context-mode MCP tools available. Rules protect context window from flooding. One unrouted command dumps 56 KB into context.

### Think in Code — MANDATORY

Analyze/count/filter/compare/search/parse/transform data: **write code** via `context-mode_ctx_execute(language, code)`, `console.log()` only the answer. Do NOT read raw data into context. PROGRAM the analysis, not COMPUTE it. Pure JavaScript — Node.js built-ins only (`fs`, `path`, `child_process`). `try/catch`, handle `null`/`undefined`. One script replaces ten tool calls.

### BLOCKED — do NOT attempt

- **curl / wget** — intercepted and blocked. Use: `context-mode_ctx_fetch_and_index(url, source)` or `context-mode_ctx_execute(language: "javascript", code: "const r = await fetch(...)")`
- **Inline HTTP** (`fetch('http`, `requests.get(`, etc.) — intercepted. Use: `context-mode_ctx_execute(language, code)` — only stdout enters context
- **Direct web fetching** — Use: `context-mode_ctx_fetch_and_index(url, source)` then `context-mode_ctx_search(queries)`

### REDIRECTED — use sandbox

- **Shell (>20 lines output)**: Shell ONLY for: `git`, `mkdir`, `rm`, `mv`, `cd`, `ls`, `npm install`, `pip install`. Otherwise: `context-mode_ctx_batch_execute(commands, queries)` or `context-mode_ctx_execute(language: "shell", code: "...")`
- **File reading (for analysis)**: Reading to **edit** → ok. Reading to **analyze/explore/summarize** → `context-mode_ctx_execute_file(path, language, code)`
- **grep / search (large results)**: Use `context-mode_ctx_execute(language: "shell", code: "grep ...")` in sandbox

### Tool selection

0. **MEMORY**: `context-mode_ctx_search(sort: "timeline")` — after resume, check prior context before asking user.
1. **GATHER**: `context-mode_ctx_batch_execute(commands, queries)` — runs all commands, auto-indexes, returns search. ONE call replaces 30+. Each command: `{label: "header", command: "..."}`.
2. **FOLLOW-UP**: `context-mode_ctx_search(queries: ["q1", "q2", ...])` — all questions as array, ONE call (default relevance mode).
3. **PROCESSING**: `context-mode_ctx_execute(language, code)` | `context-mode_ctx_execute_file(path, language, code)` — sandbox, only stdout enters context.
4. **WEB**: `context-mode_ctx_fetch_and_index(url, source)` then `context-mode_ctx_search(queries)` — raw HTML never enters context.
5. **INDEX**: `context-mode_ctx_index(content, source)` — store in FTS5 for later search.

### Parallel I/O batches

For multi-URL fetches or multi-API calls, **always** include `concurrency: N` (1-8):

- `context-mode_ctx_batch_execute(commands: [3+ network commands], concurrency: 5)` — gh, curl, dig, docker inspect, multi-region cloud queries
- `context-mode_ctx_fetch_and_index(requests: [{url, source}, ...], concurrency: 5)` — multi-URL batch fetch

**Use concurrency 4-8** for I/O-bound work (network calls, API queries). **Keep concurrency 1** for CPU-bound (npm test, build, lint) or commands sharing state (ports, lock files, same-repo writes).

GitHub API rate-limit: cap at 4 for `gh` calls.

### Output

Write artifacts to FILES — never inline. Return: file path + 1-line description.
Descriptive source labels for `search(source: "label")`.

### Session Continuity

Skills, roles, and decisions persist for the entire session. Do not abandon them as the conversation grows.

### Memory

Session history is persistent and searchable. On resume, search BEFORE asking the user:

| Need | Command |
|------|---------|
| What did we decide? | `context-mode_ctx_search(queries: ["decision"], source: "decision", sort: "timeline")` |
| What constraints exist? | `context-mode_ctx_search(queries: ["constraint"], source: "constraint")` |

DO NOT ask "what were we working on?" — SEARCH FIRST.
If search returns 0 results, proceed as a fresh session.

### ctx commands

| Command | Action |
|---------|--------|
| `ctx stats` | Call `stats` MCP tool, display full output verbatim |
| `ctx doctor` | Call `doctor` MCP tool, run returned shell command, display as checklist |
| `ctx upgrade` | Call `upgrade` MCP tool, run returned shell command, display as checklist |
| `ctx purge` | Call `purge` MCP tool with confirm: true. Warns before wiping knowledge base. |

After /clear or /compact: knowledge base and session stats preserved. Use `ctx purge` to start fresh.
