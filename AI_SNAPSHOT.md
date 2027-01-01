# MultiFX — Project Snapshot (stack=Arduino / PlatformIO, mode=sliced)

## Project Overview & Stack Summary

- **Repository:** `MultiFX`
- **Detected Stack:** `Arduino / PlatformIO` (`arduino`)
- **Tracked/Text Files Scanned:** `60` files (402.6 KB excluding build/cache/binary/secrets)
- **Top File Types:** `.h` (41), `.md` (7), `(no ext)` (5), `.csv` (2), `.cpp` (2), `.txt` (1), `.ini` (1), `.yml` (1)

## Git Status, Recent Commits & Redacted Env
```

-- git log -n 8 --oneline --
8ec8c2f sync
c255539 sync
bfd9e73 syn
c94de7e sync
fa325ec sync
a6d8f1e sync
9b0f1cd sync
ed9f6fe sync
```

## Project File Tree (Filtered)
```
  .cbmignore                                                        350 bytes
  .gitignore                                                        291 bytes
  .snapshotignore                                                   255 bytes
  AGENTS.md                                                        2725 bytes
  AUDIT_RULES.md                                                  17230 bytes
  CHANGELOG.md                                                     3301 bytes
  CLAUDE.md                                                        1198 bytes
  GEMINI.md                                                        5715 bytes
  HARDWARE_REF.md                                                 10490 bytes
  README.md                                                        4923 bytes
  VERSION.txt                                                         7 bytes
  partitions.csv                                                    304 bytes
  partitions_16MB.csv                                               304 bytes
  platformio.ini                                                   3999 bytes
  include/README                                                   1264 bytes
  include/tft_setup.h                                               642 bytes
  lib/README                                                       1054 bytes
  src/idf_component.yml                                              29 bytes
  src/control/AdcDmaSampler.h                                      7732 bytes
  src/control/Config.h                                             3178 bytes
  src/control/InputManager.h                                      18386 bytes
  src/control/MidiHandler.h                                       12518 bytes
  src/control/MidiRouter.h                                         5157 bytes
  src/control/PedalManager.h                                      23212 bytes
  src/core/RoutingConfig.h                                        20282 bytes
  src/core/SpinlockGuard.h                                          904 bytes
  src/core/SystemActions.h                                        21372 bytes
  src/core/SystemBootloader.h                                      7932 bytes
  src/core/SystemState.cpp                                         7429 bytes
  src/core/SystemState.h                                           7973 bytes
  src/core/main.cpp                                                9565 bytes
  src/dsp/AudioBufferManager.h                                     4560 bytes
  src/dsp/AudioPipeline.h                                         31161 bytes
  src/dsp/AudioTask.h                                              6459 bytes
  src/dsp/DSPEngine.h                                             12576 bytes
  src/dsp/LUTManager.h                                             5753 bytes
  src/dsp/LUTTask.h                                                2525 bytes
  src/dsp/MixdownHeadroom.h                                        2961 bytes
  src/dsp/effects/FX_Capo.h                                         305 bytes
  src/dsp/effects/FX_Chorus.h                                       573 bytes
  src/dsp/effects/FX_Feedback.h                                    3252 bytes
  src/dsp/effects/FX_Freeze.h                                      2732 bytes
  src/dsp/effects/FX_Harmony.h                                      228 bytes
  src/dsp/effects/FX_Pad.h                                         1461 bytes
  src/dsp/effects/FX_Swell.h                                        560 bytes
  src/dsp/effects/FX_Synth.h                                       1184 bytes
  src/dsp/effects/FX_Vibrato.h                                      780 bytes
  src/dsp/effects/FX_Whammy.h                                       269 bytes
  src/dsp/effects/MonoPolyTracker.h                               19415 bytes
  src/hardware/BluetoothManager.h                                 27410 bytes
  src/hardware/BoardHAL.h                                          9053 bytes
  src/hardware/I2SManager.h                                        3907 bytes
  src/hardware/PowerManager.h                                      3638 bytes
  src/hardware/USBMscManager.h                                    11760 bytes
  src/system/DisplayManager.h                                     26311 bytes
  src/system/FirmwareManager.h                                    11811 bytes
  src/system/SerialMonitor.h                                       5724 bytes
  src/system/SettingsManager.h                                     3547 bytes
  src/system/StressTester.h                                        8374 bytes
  src/system/TelemetryManager.h                                    4241 bytes
```

## Source & Config Snapshot (15/51 files, mode=sliced)
### `platformio.ini` (3999 bytes, 145 lines)
```ini
    1: [platformio]
    2: default_envs = lilygo-t-display-s3
    3: 
    4: [env:bpi-leaf-s3]
    5: platform = https://github.com/pioarduino/platform-espressif32/releases/download/61.04.00/platform-espressif32.zip
    6: board = esp32-s3-devkitc-1
    7: framework = arduino
    8: lib_ldf_mode = deep+
    9: monitor_speed = 115200
   10: monitor_dtr = 0
   11: monitor_rts = 0
   12: 
   13: board_upload.flash_size = 8MB
   14: board_build.partitions = partitions.csv
   15: board_build.filesystem = fatfs
   16: board_build.f_cpu = 240000000L
   17: board_build.f_flash = 80000000L
   18: board_build.psram_freq = 80m
   19: board_build.psram_type = qspi
   20: board_build.flash_mode = qio
   21: board_build.arduino.memory_type = qio_qspi
   22: 
   23: lib_deps = 
   24:     FS
   25:     https://github.com/tttapa/Control-Surface.git#2.1.2
   26:     h2zero/NimBLE-Arduino
   27: 
   28: build_flags = 
   29:     -D TARGET_BANANA
   30:     -D CS_USE_FREERTOS_THREAD=1
   31:     -D FW_MODE_HYBRID=1
   32:     -DBOARD_HAS_PSRAM
   33:     -D ARDUINO_USB_MODE=0
   34:     -D ARDUINO_USB_CDC_ON_BOOT=1
   35:     -D CORE_DEBUG_LEVEL=0
   36:     -D USB_MANUFACTURER="\"BananaPi\""
   37:     -D USB_PRODUCT="\"MultiFX_Controller\""
   38:     -D CONFIG_BT_NIMBLE_MAX_CONNECTIONS=3
   39:     -ffast-math
   40:     -ftree-vectorize
   41:     -fsingle-precision-constant
   42:     -I"${platformio.packages_dir}/framework-arduinoespressif32/libraries/FS/src"
   43:     -I lib/esp-dsp/modules/fft/include
   44:     -I lib/esp-dsp/modules/common/include
   45:     -I lib/esp-dsp/modules/math/include
   46:     -I lib/esp-dsp/modules/wind/include
   47:     -I lib/esp-dsp/modules/iir/include
   48:     -I src/core
   49:     -I src/dsp
   50:     -I src/dsp/effects
   51:     -I src/hardware
   52:     -I src/control
   53:     -I src/system
   54: 
   55: [env:lilygo-t-display-s3]
   56: platform = https://github.com/pioarduino/platform-espressif32/releases/download/61.04.00/platform-espressif32.zip
   57: board = lilygo-t-display-s3
   58: framework = arduino
   59: lib_ldf_mode = deep+
   60: monitor_speed = 115200
   61: monitor_dtr = 0
   62: monitor_rts = 0
   63: 
   64: board_upload.flash_size = 16MB
   65: board_build.partitions = partitions_16MB.csv
   66: board_build.filesystem = fatfs
   67: board_build.f_cpu = 240000000L
   68: board_build.f_flash = 80000000L
   69: board_build.psram_freq = 80m
   70: board_build.psram_type = opi
   71: board_build.flash_mode = qio
   72: board_build.arduino.memory_type = qio_opi
   73: 
   74: lib_deps = 
   75:     FS
   76:     https://github.com/tttapa/Control-Surface.git#2.1.2
   77:     bodmer/TFT_eSPI@^2.5.43
   78:     h2zero/NimBLE-Arduino
   79: 
   80: build_unflags =
   81: 
   82: build_flags = 
   83:     -D TARGET_LILYGO
   84:     -D FW_MODE_HYBRID=1
   85:     -D ARDUINO_LOOP_STACK_SIZE=16384
   86:     -D CS_USE_FREERTOS_THREAD=1
   87:     -ffast-math
   88:     -fno-finite-math-only
   89:     -ftree-vectorize
   90:     -DBOARD_HAS_PSRAM
   91:     -D ARDUINO_USB_MODE=0 
   92:     -D ARDUINO_USB_CDC_ON_BOOT=1 
   93:     -D CONFIG_SPIRAM_SPEED_80M=1
   94:     -D CONFIG_SPIRAM_MODE_OCT=1
   95:     -D CONFIG_FREERTOS_HZ=1000    
   96:     -D CORE_DEBUG_LEVEL=0    
   97:     -D CONFIG_NIMBLE_CPP_LOG_LEVEL=0
   98:     -D CONFIG_BT_NIMBLE_PINNED_TO_CORE=1
   99:     -D CONFIG_BT_CTRL_PINNED_TO_CORE=1
  100:     -D CONFIG_BT_NIMBLE_TASK_STACK_SIZE=5120
  101:     -D CONFIG_BT_NIMBLE_MAX_CONNECTIONS=3
  102:     -D USB_MANUFACTURER="\"TTGO\""
  103:     -D USB_PRODUCT="\"TTGO\""
  104:     -D CONFIG_ESP32S3_DATA_CACHE_LINE_64B=y
  105:     -D CONFIG_ESP32S3_INSTRUCTION_CACHE_LINE_64B=y
  106:     -D CONFIG_ESP32S3_INSTRUCTION_CACHE_SIZE_32KB=y
  107:     -I"${platformio.packages_dir}/framework-arduinoespressif32/libraries/FS/src"
  108:     -I lib/esp-dsp/modules/fft/include
  109:     -I lib/esp-dsp/modules/common/include
  110:     -I lib/esp-dsp/modules/math/include
  111:     -I lib/esp-dsp/modules/wind/include
  112:     -I lib/esp-dsp/modules/iir/include
  113:     -fsingle-precision-constant
  114:     -D USER_SETUP_LOADED=1
  115:     -include include/tft_setup.h
  116:     -I src/core
  117:     -I src/dsp
  118:     -I src/dsp/effects
  119:     -I src/hardware
  120:     -I src/control
  121:     -I src/system
  122: extra_scripts = pre:scripts/pio_version.py
  123: 
  124: [env:lilygo-stress-test]
  125: extends = env:lilygo-t-display-s3
  126: build_flags =
  127:     ${env:lilygo-t-display-s3.build_flags}
  128:     -D ENABLE_STRESS_TESTER=1
  129:     -D ENABLE_ADVANCED_TELEMETRY=1
  130: 
  131: [env:native]
  132: platform = native
  133: test_framework = custom
  134: test_filter = test_native
  135: build_flags =
  136:     -std=c++17
  137:     -O2
  138:     -Wall
  139:     -Wextra
  140:     -I include
  141:     -I src/core
  142:     -I src/dsp
  143:     -I src/control
  144:     -I src/hardware
  145: extra_scripts = pre:scripts/pio_version.py
```

### `README.md` (4923 bytes, 51 lines)
```markdown
    1: # MultiFX — ESP32-S3 Real-Time Guitar Multi-Effects Processor
    2: 
    3: Low-latency dual-core **ESP32-S3R8** guitar pitch-shifter and multi-effects firmware built on **PlatformIO** (`Arduino-ESP32 v4.0.0` / **ESP-IDF v6.1.1**) for the **LilyGO T-Display-S3** mounted on the 4-layer **`audiofx`** mixed-signal carrier PCB.
    4: 
    5: ---
    6: 
    7: ## Hardware & Real-Time Architecture (`[env:lilygo-t-display-s3]`)
    8: - **MCU & Memory:** `ESP32-S3R8` @ 240 MHz (dual-core Xtensa LX7, 16 MB QIO Flash `partitions_16MB.csv`, 8 MB Octal PSRAM @ 80 MHz, 64-byte data/instruction cache lines).
    9: - **Audio I/O (`Mode 0 I2S`, 32-bit Stereo Slots @ 48 kHz / 96 kHz):**
   10:   - **Input:** Guitar TRS (`J12`) -> self-biased `J201` JFET buffer -> **TI `PCM1808`** 24-bit I2S ADC (`MCLK=GPIO 43` 384x, `BCLK=GPIO 44`, `WS=GPIO 18`, `DIN=GPIO 17`).
   11:   - **Output:** **TI `PCM5102A`** (`GY-PCM5102`, `DOUT=GPIO 21`, internal BCK PLL) -> `SP3T` routing switch -> TRS output (`J11`).
   12: - **Dual-Core FreeRTOS Partitioning:**
   13:   - **Core 0 (`AudioDSPTask` Priority 20 `IRAM_ATTR`, plus NimBLE Host & Controller via `sdkconfig.h`):** Dedicated lock-free real-time I2S DMA + DSP engine (`Whammy`, `MonoPolyTracker`, `Freeze`, `Feedback`, `Harmony`, `Capo`, `Synth`, `Pad`, `Chorus`, `Swell`, `Vibrato`), alongside dual-role BLE MIDI (`M-VAVE` / `NUX` / Host; precompiled `sdkconfig.h` overrides `platformio.ini` to pin NimBLE to Core 0).
   14:   - **Core 1 (`loopTask`, `LUTUpdateTask`, `USB_MSC_Task`, TinyUSB):** 8-bit parallel `ST7789` 320x170 TFT UI (`TFT_eSPI`), expression pedal/knob ADC polling (`PB1..PB3`, `PAR1`), async 16384-point PSRAM pitch LUT generation, BLE state machine/UI handling, USB MIDI, and TinyUSB FATFS Mass Storage (`ffat`) + OTA updates.
   15: 
   16: ---
   17: 
   18: ## Build & Flash (PlatformIO)
   19: 
   20: ```bash
   21: # Build active LilyGO T-Display-S3 target
   22: pio run -e lilygo-t-display-s3
   23: 
   24: # Upload firmware over USB-C
   25: pio run -e lilygo-t-display-s3 -t upload
   26: ```
   27: 
   28: **Target Note:** `[env:lilygo-t-display-s3]` (`-D TARGET_LILYGO`) is the active production target. `[env:bpi-leaf-s3]` (`TARGET_BANANA` / `src/hardware/BananaHardware.h`) is a legacy board configuration and is excluded from live-rig firmware audits.
   29: 
   30: ---
   31: 
   32: ## Repository Documentation & AI Audit Guides
   33: 
   34: | File | Purpose |
   35: | :--- | :--- |
   36: | **`GEMINI.md`** | Primary entrypoint for **Gemini** and online chat AI audits: mandatory reading order, hard exclusions, 40-file Stage 1–4 manifest, and citation rules. |
   37: | **`AUDIT_RULES.md`** | Canonical live-rig QA rules, `P0-Crash` / `P1-Freeze` / `P2-Risk` definitions, False-Positive Registry (`FP-01` through `FP-08`), §6 Task/Priority/Lock Matrix, and §8 Mode A -> Mode B handoff contract. |
   38: | **`HARDWARE_REF.md`** | Verified `LilyGO T-Display-S3` schematic reference (`GPIO 15` `PWR_EN` vs. `GPIO 38` `TFT_BL`, pin map, 16 MB flash partitions, 64B/16B/8B alignment tiers). |
   39: | **`notes/HW setup multiFX.md`** | Passive KiCad hardware specification for the 4-layer `olekopyto/audiofx` carrier PCB (`PSU`, `J201` + `PCM1808`, `PCM5102A`, `PB1..PB3`, `PK1..PK5`). |
   40: | **`AGENTS.md`** | Universal root entrypoint for CLI/IDE coding and local LLM audit agents (links all tools to `AUDIT_RULES.md` and `HARDWARE_REF.md`). |
   41: | **`CLAUDE.md`** | Project entrypoint for Claude Code CLI (`@`-imports `AGENTS.md`, `GEMINI.md`, `AUDIT_RULES.md`, `HARDWARE_REF.md`, and `notes/HW setup multiFX.md`). |
   42: 
   43: ---
   44: 
   45: ## Firmware Version & Automation Layers
   46: - **Firmware Release Stamp (`VERSION.txt`):** Canonical SemVer string (`1.0.12`, injected as `-D FW_VERSION` at build time via `scripts/pio_version.py` and auto-bumped on commit via `.githooks/pre-commit` + `scripts/bump_version.py`).
   47: - **Layer 1 — Build, Logged USB-Serial Upload & USB-MSC OTA Deploy (`scripts/upload_fw.sh`, `scripts/deploy_ota.sh`, `.vscode/tasks.json`):** Uploads via USB-Serial (`logs/upload/latest.log`, optional `--monitor` -> `logs/monitor/latest.log`) or stages `firmware.bin <= 4 MB` onto the `ffat` USB MSC drive (`logs/deploy_ota/latest.log`), preserving `nvs`.
   48: - **Layer 2 — Zero-Hardware Build & Static Gate (`scripts/verify_build.sh`):** Verifies `VERSION.txt` sync, Python/Bash syntax, `pio run -e lilygo-t-display-s3`, `compile_commands.json`, and `cppcheck` on `src/`.
   49: - **Layer 3 — Host-Native DSP & MIDI Unit Tests (`pio test -e native`, `test/test_native/test_main.cpp`):** Runs pitch LUT, battery curve, MIDI CC routing, ring-buffer wrap, and `NaN`/`Inf` safety checks natively on macOS.
   50: - **Layer 4 — HIL USB-MIDI Soak & Core-Dump Decoder (`scripts/hil_soak_test.py`, `scripts/decode_coredump.sh`, `[env:lilygo-stress-test]`):** Drives automated USB-MIDI sweeps while asserting zero `audioUnderflows`/`phaseTears`/`>160k` DSP cycles and decodes `0xFF0000` panic core dumps.
   51: - **Layer 5 — KiCad-to-Firmware Pin Verifier (`scripts/verify_kicad_pinmap.py`):** Cross-checks `olekopyto/audiofx` PCB nets and `HARDWARE_REF.md` against `BoardHAL.h`, `PowerManager.h`, and `include/tft_setup.h`.
```

### `AGENTS.md` (2725 bytes, 22 lines)
```markdown
    1: # AGENTS.md — MultiFX ESP32-S3 Universal AI Agent & Audit Entrypoint
    2: 
    3: Single-source-of-truth project entrypoint for coding and audit agents (**Claude Code**, **Codex**, **Cursor**, **Aider**, **Gemini**, and local LLM runners such as `qwen3.5-9b-mlx`).
    4: 
    5: ## 1. Mandatory Ground-Truth References (Read Before Acting)
    6: Do **not** duplicate or override hardware/concurrency rules elsewhere—always enforce these canonical files directly:
    7: 1. **`AUDIT_RULES.md`** — Read-only QA constraints, `P0-Crash` / `P1-Freeze` / `P2-Risk` severities, False-Positive Registry (`FP-01` through `FP-08`), §6 Core/Task/Priority/Lock Matrix, §7 active vs. excluded file scope, and §8 Mode A -> Mode B disproof-first contract.
    8: 2. **`HARDWARE_REF.md`** — Verified LilyGO T-Display-S3 (`ESP32-S3R8`) pin map, `GPIO 15` (`PWR_EN`) vs. `GPIO 38` (`TFT_BL`) power/backlight circuit, Mode 0 I2S routing, 16 MB flash partitions, and 64B/16B/8B alignment tiers.
    9: 3. **`notes/HW setup multiFX.md`** — 4-layer `olekopyto/audiofx` carrier PCB analog front-end (`+5VA` rail, `J201` buffer, `PCM1808` ADC, `GY-PCM5102` DAC, `ADC1` vs. `ADC2` controls).
   10: 4. **`GEMINI.md`** — 40-file Stage 1–5 audit map and stopping-gate protocol for online multi-stage chat audits.
   11: 
   12: ## 2. Active Target & Hard Boundaries
   13: - **Target Hardware ONLY:** `[env:lilygo-t-display-s3]` (`-D TARGET_LILYGO`, `ESP32-S3R8`, `ENABLE_SERIAL_DEBUG == 0`).
   14: - **Core Pinning Note (`FP-08`):** Precompiled Arduino-ESP32 `sdkconfig.h` pins **NimBLE Host & Controller to Core 0** alongside `AudioDSPTask` (Priority 20, `IRAM_ATTR`), overriding the `CONFIG_BT_*_PINNED_TO_CORE=1` build flags in `platformio.ini`. `loopTask`, `LUTUpdateTask`, `USB_MSC_Task`, and TinyUSB run on **Core 1**.
   15: - **Out-of-Scope Files & States:** Ignore `lib/esp-dsp/**`, `src/hardware/BananaHardware.h`, `partitions.csv`, `TARGET_BANANA`, disabled `src/system/StressTester.h`, Knob/Editor mode (`isKnobEditMode`), Saving screens (`showSavingScreen`, `manualSaveRequested`), `#if 0` / `#if ENABLE_SERIAL_DEBUG` blocks, and non-firmware repo files listed in `AUDIT_RULES.md` §7.
   16: 
   17: ## 3. Build, Test & Citation Rules
   18: - **Verify Changes:** `./scripts/verify_build.sh --quick --no-log` (docs/scripts/pinmap/native tests) or `./scripts/verify_build.sh` (full PlatformIO `lilygo-t-display-s3` build + `cppcheck`).
   19: - **Version Sync:** Never manually break the `VERSION.txt` <-> `README.md` SemVer stamp (`scripts/bump_version.py --verify-sync`).
   20: - **Audit Citations:**
   21:   - Unnumbered repo reads (chat / IDE / CLI): cite exact **relative file path + class/function symbol + verbatim 3–8 line code quote**.
   22:   - Numbered AST slices (`L0001:` local runners): cite exact **`file:Lstart-Lend` + verbatim code quote**.
```

### `AUDIT_RULES.md` (17230 bytes, 89 lines)
```markdown
    1: # MultiFX ESP32-S3 Firmware Audit Rules (Canonical Source of Truth)
    2: 
    3: This file defines the canonical live-rig QA audit rules for the `MultiFX` firmware repository and pairs with **`HARDWARE_REF.md`**, **`GEMINI.md`**, and **`notes/HW setup multiFX.md`** (verified against `T_Display_S3.pdf`, `olekopyto/audiofx`, and `platformio.ini`).
    4: These rules govern both:
    5: 1. **Online Multi-Stage Chat Audits (Gemini / Claude / ChatGPT):** Sequential Stage 1 -> Stage 5 repository reviews over uploaded project archives (see `GEMINI.md` for the 40-file active manifest).
    6: 2. **Automated & CLI Local Audits:** Local AST-sliced `run-chain` / `run_stage.py` and CLI agent workflows.
    7: 
    8: ---
    9: 
   10: ## 1. Hard Scope & Mode Constraints
   11: 1. **READ-ONLY AUDIT:** Do NOT edit, write, create, or delete any repository files during an audit pass. Report findings and minimal fixes in output text only.
   12: 2. **TARGET HARDWARE ONLY:** Audit ONLY code compiled and executed for the **LilyGO T-Display-S3 (`ESP32-S3R8`, `-D TARGET_LILYGO`, `[env:lilygo-t-display-s3]`)**. Explicitly ignore `[env:bpi-leaf-s3]`, `TARGET_BANANA`, `src/hardware/BananaHardware.h`, and third-party `lib/esp-dsp/` internals.
   13: 3. **LIVE-RIG PRIORITY:** Focus strictly on real bugs that can crash, freeze, watchdog-reset, break hardware power/backlight/audio behavior, or corrupt audio/memory while playing live on stage. Do not report code style issues, minor parameter zipper noise, or speculative risks without a concrete trigger path.
   14: 4. **NON-LIVE UI & EDITOR EXCLUSIONS:** Completely ignore **Knob / Editor mode** (`isKnobEditMode`, `showKnobModeScreen`, `ESP.restart()` toggle), **Saving screens** (`showSavingScreen`, `manualSaveRequested` NVS save UI flow), cosmetic UI quirks, compile-time disabled `src/system/StressTester.h`, and inactive `#if 0` / `#if ENABLE_SERIAL_DEBUG` blocks (`ENABLE_SERIAL_DEBUG == 0` in `BoardHAL.h`).
   15: 
   16: ---
   17: 
   18: ## 2. Zero-Hallucination & Proof Standard
   19: 1. **Direct Verification Only:** Never cite a file path, symbol name, line number, FreeRTOS handle, or GPIO pin from memory. Every claim must come directly from source files inspected in the active session and `HARDWARE_REF.md`.
   20: 2. **Symbol + Verbatim Quote Citations (Online Chat) vs. Numbered Slices:**
   21:    - **Unnumbered repository files (Gemini / online chat uploads / CLI reads):** Cite the exact **relative file path + class/function symbol name + verbatim 3–8 line code quote** instead of guessing line numbers.
   22:    - **`L0001:`-prefixed source slices (automated local runners):** Cite exact `file:Lstart-Lend` ranges plus a verbatim code quote.
   23: 3. **Full Context Proof:** Before reporting a bug, verify the execution context (core pinning, task priority, ISR/critical-section/cache state, locks held, caller/callee) and schematic behavior in `HARDWARE_REF.md` to confirm the path is reachable in `TARGET_LILYGO`.
   24: 4. **No Guessing:** If a cross-file caller/callee is not visible in the current stage and cannot be verified, mark it `UNVERIFIED — NEEDS CROSS-FILE CHECK` rather than claiming a confirmed crash.
   25: 
   26: ---
   27: 
   28: ## 3. Target ESP32-S3 Live-Rig Failure Modes
   29: - **Memory & Cache Panics:** `LoadProhibited`, `StoreProhibited`, `LoadStoreAlignment` (e.g., unaligned `esp-dsp` SIMD buffers), stack/heap out-of-bounds reads/writes, unchecked `ps_malloc`/`malloc`/`heap_caps_malloc` `nullptr`, live-loop heap fragmentation, or `Cache disabled but cached memory region accessed` (flash/NVS/FATFS writes while ISRs or Core 0 DSP touch flash).
   30: - **Concurrency & Watchdogs:** Cross-core TOCTOU / UAF / non-atomic pointer or multi-field struct swaps, spinlocks held across blocking/SPI/I2S/flash calls, `Interrupt wdt`, `Task wdt` (`IDLE0`/`IDLE1` starvation), or unbounded DSP park/wait deadlocks.
   31: - **Hardware, Power Rails & Peripherals (Cross-Check `HARDWARE_REF.md`):** Reserved ESP32-S3R8 Flash/Octal-PSRAM `GPIO 26–37` collisions; power-rail / backlight control mismatches between `GPIO 15` (`PWR_EN`, diode-ORed with USB `VBUS` into `Q1` -> `Q2`/`Q3`) and `GPIO 38` (`ESP_LCD_BLK` -> `AW9364DNR` `EN`); reading `BAT_ADC` (`GPIO 4`) while `GPIO 15` is `LOW` on battery; runtime `Serial0` UART0 re-activation colliding with active I2S `MCLK`/`BCLK` (`GPIO 43`/`44`); I2S DMA error/resume deadlocks; and NimBLE / TinyUSB / `TFT_eSPI` bus or callback races.
   32: 
   33: ---
   34: 
   35: ## 4. Severity Classification
   36: Sort all confirmed findings strictly by severity:
   37: - **`P0-Crash`** — Deterministic or triggerable panic/abort (`Guru Meditation Error`, OOB write, `nullptr` dereference, alignment fault, cache-disabled flash access, heap corruption).
   38: - **`P1-Freeze`** — Deadlock, infinite spin, `Task wdt` / `Interrupt wdt` reset, permanent DSP mute/park hang, or failed wake/I2S/display resume.
   39: - **`P2-Risk`** — Real race condition, schematic/power-rail control bug (e.g., broken USB backlight blanking or uninitialized panel after `V3V` rail cut), audio/state corruption, or edge-case resource leak with a concrete live-rig trigger path.
   40: 
   41: ---
   42: 
   43: ## 5. Known Safe-Behavior & False-Positive Registry (FP-01 through FP-08)
   44: 
   45: Do **NOT** flag any intentional behavior below as a bug unless you prove the specific failure mode in the right-hand column:
   46: 
   47: | ID | Subsystem | Intended Safe Behavior (DO NOT FLAG) | ONLY Flag If You Prove This Specific Failure Mode |
   48: | :--- | :--- | :--- | :--- |
   49: | **FP-01** | Power / Standby / Screen-Off | **2-Minute Inactivity Standby Timer:** Triggering `goToLightSleep()` / `turnScreenOff()` (blanking display, parking DSP/LUT tasks, tearing down I2S, pausing ADC) after `LIGHT_SLEEP_TIMEOUT` (`120000 ms` / 120 s) of inactivity is **intentional**. | Calling sleep/standby from an ISR or while holding a shared SPI/I2C mutex; toggling `GPIO 15` (`PWR_EN`) instead of `GPIO 38` (`ESP_LCD_BLK`) so the backlight stays ON under USB `VBUS` or `V3V` cuts LCD power on battery without proper ST7789/`GPIO 38` wake restore (see `HARDWARE_REF.md` §2); failing to re-enable I2S DMA on wake; or timer overflow/wrap while playing. |
   50: | **FP-02** | Dual-Board Macros & Non-Touch Pin Map | **Banana Pi Conditionals & Mode 0 Non-Touch I2S Pin Map:** Unused `#ifdef TARGET_BANANA` / `BananaHardware.h` code, AND Mode 0 I2S routing on non-touch T-Display-S3 (`GPIO 43=MCLK`, `44=BCLK` after `Serial0.end()`, `18=WS`, `17=DIN`, `21=DOUT`; see `HARDWARE_REF.md` §3) are **intentional**. | A leaked Banana Pi GPIO compiled into `TARGET_LILYGO`; any use of reserved Flash/Octal-PSRAM `GPIO 26–37`; runtime code re-enabling `Serial0` UART0 on `GPIO 43/44` while Mode 0 I2S is active; or enabling a touch driver on `GPIO 16/17/18/21` alongside I2S. |
   51: | **FP-03** | Real-Time Audio Loop & Core Pinning | **Core 0 Priority-20 Blocking Audio Task + Intentional DSP Parking:** `AudioDSPTask` is intentionally pinned to **Core 0 at Priority 20** (`SystemBootloader.h` `run()`) blocking on `i2s_channel_read`/`i2s_channel_write` (`50 ms` timeouts) and yielding (`vTaskDelay`) on error/idle branches, while `LUTUpdateTask`, `USB_MSC_Task`, and Arduino `loop()` run on **Core 1** (note: `sdkconfig.h` redefines `CONFIG_BT_*_PINNED_TO_CORE` to `0` on Core 0). Intentional DSP parking via `tryParkAudioTasks(500)` / `unparkAudioTasks(500)` (`dsp_is_paused`/`dsp_ack_parked`) during flash writes, sample-rate swaps, or `recoverDeadI2S()` is safe. | An error, mute, or startup branch inside `AudioDSPTask` skips blocking/delay calls and spins at 100% CPU starving `IDLE0` (`TWDT`, since TWDT watches both Core 0 and Core 1); parking fails to abort cleanly on timeout; or resume skips required I2S/state reset. |
   52: | **FP-04** | Lockless Scalar Parameters | **Single-Writer / Single-Reader Aligned 32-bit Scalars:** Independent `volatile` or `std::atomic` 32-bit scalars written on Core 1 and read per block on Core 0 on 32-bit Xtensa LX7 are acceptable lock-free audio practice (minor zipper noise is not a crash). | Non-atomic multi-field struct updates, unsynchronized pointer/buffer swaps across cores without acquire/release or park synchronization, or array indices modified by UI/ISR/MIDI and used unvalidated as buffer offsets on Core 0 (`LoadProhibited` / OOB write). |
   53: | **FP-05** | Boot PSRAM, Knob/Editor Mode, Saving Screens & `#if 0` | **Boot Allocations & Non-Live Editor/Save Flows:** Dynamic `malloc`/`ps_malloc`/`heap_caps_malloc` once during boot (`setup()`/`init()`), **Knob/Editor Mode** (`isKnobEditMode`, `showKnobModeScreen`, `ESP.restart()` in `InputManager.h`), **Saving Screens** (`showSavingScreen` and the parked `manualSaveRequested` NVS save sequence in `main.cpp` / `InputManager.h` / `DisplayManager.h`), disabled `StressTester.h`, and `#if 0` inside `processPedals()` are **intentional / out of live scope**. | Unchecked `nullptr` return from `ps_malloc`/`malloc`/`heap_caps_malloc` dereferenced later in live paths; or repeated heap allocation/deallocation (`new`, `delete`, `String` growth, `std::vector::push_back`) inside live audio loops, ISRs, or rapid MIDI CC handlers. |
   54: | **FP-06** | Vendored `lib/esp-dsp` & Alignment Tiers | **Espressif `lib/esp-dsp` Internals & Tiered Alignment:** Assembly (`aes3`/`ae32`), pointer casts, and loop unrolling inside `lib/esp-dsp/` are out of scope. Firmware intentionally uses **64-byte** alignment (`heap_caps_aligned_alloc(64, ...)`) for PSRAM/DMA/DSP buffers, **16-byte** alignment for static FreeRTOS task stacks/TCBs (`SystemBootloader.h`), and **>=8-byte** alignment for `aes3` SIMD inputs. | Firmware in `src/` passing `nullptr`, under-aligned buffers (`<16B` for task stacks/TCBs, `<8B` for `dsps_fft2r_fc32_aes3_`, `<4B` for `dsps_biquad_f32_aes3`, or unaligned DMA/PSRAM buffers), or mismatched element counts into `dsps_*` / `dspi_*` (`LoadStoreAlignment` / OOB panic). |
   55: | **FP-07** | Fast-Math & NaN Guards | **`-ffast-math` Paired With `-fno-finite-math-only`:** `[env:lilygo-t-display-s3]` intentionally passes `-ffast-math` together with `-fno-finite-math-only` (and `-fsingle-precision-constant`), preserving `std::isfinite()` / `isnan()` checks in DSP code. | Removing `-fno-finite-math-only`, or introducing an unguarded division by zero / `NaN` / `Inf` feedback loop in DSP code that bypasses `isfinite()` clamping and latches audio output to silence or full-scale DC. |
   56: | **FP-08** | NimBLE Core-Pinning Override | **`sdkconfig.h` Core 0 Override vs. `platformio.ini` Flags:** `platformio.ini` retains `-D CONFIG_BT_NIMBLE_PINNED_TO_CORE=1` and `-D CONFIG_BT_CTRL_PINNED_TO_CORE=1`, but precompiled Arduino-ESP32 `sdkconfig.h` pins both NimBLE Host and Controller to **Core 0** (see §6). Do **NOT** flag the macro mismatch alone as a bug. | A concrete Core 0 preemption hazard or lock-inversion/race between Core 0 NimBLE callbacks (`BluetoothManager.h`) and Core 0 `AudioDSPTask` (Priority 20) or shared Core 1 `loopTask` state. |
   57: 
   58: ---
   59: 
   60: ## 6. Execution Context, Task Priority & Lock Matrix (`TARGET_LILYGO`)
   61: 
   62: Use this cross-file concurrency map when auditing single-function slices (`TWDT` is reconfigured at `5000 ms` with `trigger_panic = true` watching both `IDLE0` and `IDLE1` in `SystemBootloader.h` `run()`, and `AudioDSPTask` subscribes via `esp_task_wdt_add(NULL)`):
   63: 
   64: | Context / Task | Core | Priority | Stack | Placement / Role | Preemption & Synchronization Contract |
   65: | :--- | :---: | :---: | :---: | :--- | :--- |
   66: | **`AudioDSPTask`** (`src/dsp/AudioTask.h` `AudioDSPTask`, `src/core/SystemBootloader.h` `run()`) | **0** | **20** | `DSP_TASK_STACK_BYTES` (`16384` bytes / `16 KB` static) | `IRAM_ATTR` real-time I2S DMA + DSP block loop | Blocks on `i2s_channel_read`/`write` (`50 ms` timeout); error/idle branches MUST yield (`vTaskDelay`) and feed TWDT (`esp_task_wdt_reset()`). Reads `dspActiveState` & `activePitchLUT` lock-free (`acquire`); parks via `tryParkAudioTasks(500)` / `unparkAudioTasks(500)`. **Never** acquires `MidiRouter::paramMux`. |
   67: | **`USB_MSC_Task`** (`src/hardware/USBMscManager.h` `init()`, `usbMscWorkerTask()`) | **1** | **2** | `4096 B` | Background TinyUSB FATFS (`ffat`) sector flush & resume worker | Entered at boot only after `300 ms` hold with both `BOOT_SENSE_PIN` (`GPIO 0`) and `BLE_TOGGLE_PIN` (`GPIO 14`) `LOW`. Calls `ensureDSPPaused()` (`tryParkAudioTasks(500)` + `I2SManager::disableAndDestroyChannels()`) before `esp_partition_erase_range`/`write`, then resumes via `I2SManager::bringUpWithRetry()` + `unparkAudioTasks(500)`. |
   68: | **NimBLE Host & Controller** (`src/hardware/BluetoothManager.h`, `platformio.ini`) | **0** (`sdkconfig.h` override) | ESP-IDF BT (>1) | `sdkconfig.h` host stack | Dual-role BLE MIDI client/server (`max 3` conns) | `sdkconfig.h` defines `CONFIG_BT_NIMBLE_PINNED_TO_CORE=0` and `CONFIG_BT_CTRL_PINNED_TO_CORE=0`. Callbacks (`onConnect`, `onDisconnect`, `pedalNotifyCallback`, `onResult`, `onWrite`) enqueue MIDI (`xQueueSend(..., 0)`) or guard state with `isConnectingClient` / `connectingIsPedal` and `bleClientCharMutex`. |
   69: | **TinyUSB & `Control_Surface`** (`src/hardware/USBMscManager.h`, `platformio.ini`) | **1 / USB** | Driver (>1) | ESP-IDF TinyUSB | Native USB CDC/MIDI/MSC callbacks & `CS_USE_FREERTOS_THREAD` | `MSC` `read_cb`/`write_cb`/`start_stop_cb` run outside `loopTask` (`write_cb` can trigger `flush_cb()` on 4 KB sector rollover); `dspNeedsCommit` is `std::atomic<bool>` consumed via `exchange(false)` with lock-guarded `commitDSPState()`. |
   70: | **`loopTask`** (`setup()`/`loop()`, `src/core/main.cpp`, `platformio.ini`) | **1** | **1** | `16384 B` | UI (`TFT_eSPI`), ADC polling, BLE state machine, NVS, deferred actions | **Sole owner of 8-bit parallel `TFT_eSPI` / `DisplayManager` (`320x170` sprites).** Runs `BoardHAL::fetchADC()` (`adcLock` `std::atomic_flag`), `commitDSPState()`, `recoverDeadI2S()`, `SettingsManager` NVS saves, `executeModeSwitch()`/`executeSampleRateCycle()`, and `goToLightSleep()`. |
   71: | **`LUTUpdateTask`** (`src/dsp/LUTTask.h` `LUTUpdateTask`, `src/core/SystemBootloader.h` `run()`) | **1** | **1** | `LUT_TASK_STACK_BYTES` (`6144` bytes / `6 KB` static) | `IRAM_ATTR` async `16384`-float PSRAM pitch LUT builder (`15 ms` loop) | Locks `MidiRouter::paramMux` to copy `effectMemory[10]`, writes inactive `pitchLutBufferA`/`B`, issues release fence + atomic `activePitchLUT` swap and `pitchShiftFactor` update under `paramMux`, and parks via `dsp_is_paused` -> `lut_ack_parked`. |
   72: 
   73: ### Lock & Barrier Invariants
   74: - **`MidiRouter::paramMux` (`portMUX_TYPE` via `CriticalSectionGuard`, `src/core/SpinlockGuard.h`, `src/control/MidiRouter.h`):** Protects `effectMemory[10]`, `fxParams[10][5]`, and atomic `pitchShiftFactor` / `activePitchLUT` handoffs. **Forbidden inside `CriticalSectionGuard`:** `vTaskDelay`, `Serial`/`Serial0`, `TFT_eSPI`, `I2S`, `Preferences`/NVS/Flash writes, NimBLE TX, or heap allocation (`malloc`/`free`/`String`).
   75: - **`dspStates[2]` Double-Buffer (`src/core/SystemActions.h` `commitDSPState()`, `src/core/main.cpp` `loop()`):** Core 1 consumes `dspNeedsCommit.exchange(false)`, checks `dspAckCommit` inside `paramMux`, writes `&dspStates[dspWriteIndex]`, and publishes `dspActiveState` (`memory_order_release`); Core 0 reads `dspActiveState` (`memory_order_acquire`) without locking.
   76: - **Flash-Write DSP/LUT Park Barrier (`tryParkAudioTasks(500)` / `unparkAudioTasks(500)`):** Mandatory before raw SPI Flash erase/write (`ffat` MSC, `<Update.h>` OTA) or I2S channel teardown/reconfiguration via `I2SManager::bringUpWithRetry()`, aborting cleanly if parking times out so XIP cache disabling or channel teardown never faults active tasks.
   77: 
   78: ---
   79: 
   80: ## 7. Active `TARGET_LILYGO` File Scope vs. Ignored Archive Paths
   81: - **In-Scope Active Live Firmware (`40` files):** `platformio.ini` (`[env:lilygo-t-display-s3]`), `partitions_16MB.csv`, `include/tft_setup.h` (defines 8-bit parallel ST7789 pins and `TFT_BL 38` for `DisplayManager.h`), and the `37` live `src/**` headers/sources (excluding `src/hardware/BananaHardware.h` and disabled `src/system/StressTester.h`).
   82: - **Out-of-Scope Archive Paths (Ignore Completely):** `lib/esp-dsp/**` (410 vendored Espressif files), `src/hardware/BananaHardware.h`, `partitions.csv` (8 MB Banana Pi table), `src/system/StressTester.h` (`ENABLE_STRESS_TESTER` off), `Whammy_S3_MultiFX_User_Manual.pdf`, `VERSION.txt`, `CHANGELOG.md`, `scripts/**`, `test/**`, `.githooks/**`, `.vscode/**`, `include/README`, and `lib/README`.
   83: 
   84: ---
   85: 
   86: ## 8. Local Mode A -> Mode B Handoff & Disproof-First Contract
   87: - **Mode A (Static Triage) Gate:** Report only concrete live-rig candidates (`P0-Crash`, `P1-Freeze`, `P2-Risk`) with an exact `file:Lstart-Lend` citation and verbatim 3-8 line code quote. Tag every finding as `CONFIRMED` or `UNVERIFIED — NEEDS CROSS-FILE CHECK`, drop style nits or speculative risks, and cap output to the highest-signal candidates per slice.
   88: - **Mode B (Adversarial Audit) Disproof-First Rule:** Treat every Mode A seed as guilty of being a false positive until proven otherwise. First attempt to falsify each seed against `FP-01` through `FP-08`, the §6 Core/Task/Lock Matrix, and `HARDWARE_REF.md`. Promote a finding to the final report ONLY if a concrete `TARGET_LILYGO` live-rig trigger path survives disproof with a verified verbatim quote.
   89: - **Zero-Hallucination Quote Rule:** Any finding whose quoted snippet does not appear verbatim in the cited file is invalid and MUST be dropped before Stage 5 / final reporting.
```

### `CHANGELOG.md` (3301 bytes, 54 lines)
```markdown
    1: # MultiFX Firmware — Changelog
    2: 
    3: ## [1.0.12] — 2027-01-01
    4: ### Changed
    5: - Automated pre-commit firmware bump covering `AI_SNAPSHOT.md`, `src/control/InputManager.h`, `src/control/MidiHandler.h`, `src/control/MidiRouter.h`, `src/dsp/AudioPipeline.h`, `src/dsp/DSPEngine.h` (+7 more).
    6: 
    7: ## [1.0.11] — 2027-01-01
    8: ### Changed
    9: - Automated pre-commit firmware bump covering `.snapshotignore`, `AI_SNAPSHOT.md`, `src/control/InputManager.h`, `src/control/MidiHandler.h`, `src/control/MidiRouter.h`, `src/core/RoutingConfig.h` (+10 more).
   10: 
   11: ## [1.0.10] — 2026-12-27
   12: ### Changed
   13: - Automated pre-commit firmware bump covering `.vscode/settings.json`, `AI_SNAPSHOT.md`, `src/control/Config.h`, `src/control/PedalManager.h`.
   14: 
   15: ## [1.0.9] — 2026-12-26
   16: ### Changed
   17: - Automated pre-commit firmware bump covering `AI_SNAPSHOT.md`, `src/control/AdcDmaSampler.h`, `src/control/Config.h`, `src/control/InputManager.h`, `src/control/PedalManager.h`, `src/core/SystemActions.h` (+2 more).
   18: 
   19: ## [1.0.8] — 2026-12-26
   20: ### Changed
   21: - Automated pre-commit firmware bump covering `AI_SNAPSHOT.md`, `src/control/AdcDmaSampler.h`, `src/control/Config.h`, `src/control/InputManager.h`, `src/control/PedalManager.h`, `src/core/SystemActions.h` (+2 more).
   22: 
   23: ## [1.0.7] — 2026-12-17
   24: ### Changed
   25: - Automated pre-commit firmware bump covering `AGENTS.md`, `AI_SNAPSHOT.md`, `AUDIT_RULES.md`, `CLAUDE.md`, `GEMINI.md`, `HARDWARE_REF.md` (+4 more).
   26: 
   27: ## [1.0.6] — 2026-12-15
   28: ### Changed
   29: - Automated pre-commit firmware bump covering `AI_SNAPSHOT.md`, `scripts/__pycache__/bump_version.cpython-314.pyc`, `scripts/__pycache__/hil_soak_test.cpython-314.pyc`, `scripts/__pycache__/pio_version.cpython-314.pyc`, `scripts/__pycache__/verify_kicad_pinmap.cpython-314.pyc`.
   30: 
   31: ## [1.0.5] — 2026-12-14
   32: ### Changed
   33: - Automated pre-commit firmware bump covering `AI_SNAPSHOT.md`.
   34: 
   35: ## [1.0.4] — 2026-12-14
   36: ### Changed
   37: - Automated pre-commit firmware bump covering `.gitignore`, `build.log`.
   38: 
   39: ## [1.0.3] — 2026-12-13
   40: ### Changed
   41: - Automated pre-commit firmware bump covering `AUDIT_RULES.md`, `HARDWARE_REF.md`, `build.log`, `src/core/SystemActions.h`, `src/core/SystemBootloader.h`, `src/core/SystemState.cpp` (+7 more).
   42: 
   43: ## [1.0.2] — 2026-12-13
   44: ### Changed
   45: - Automated pre-commit firmware bump covering `build.log`, `src/control/MidiHandler.h`, `src/control/MidiRouter.h`, `src/core/SystemActions.h`, `src/core/SystemBootloader.h`, `src/core/SystemState.cpp` (+11 more).
   46: 
   47: ## [1.0.1] — 2026-12-11
   48: ### Changed
   49: - Automated pre-commit firmware bump covering `.gitignore`, `.vscode/tasks.json`, `logs/verify_build/verify_build_20261211_184624.log`, `platformio.ini`, `scripts/__pycache__/bump_version.cpython-314.pyc`, `scripts/__pycache__/hil_soak_test.cpython-314.pyc` (+25 more).
   50: 
   51: ## [1.0.0] — 2026-12-11
   52: ### Added
   53: - Canonical `VERSION.txt` release tracking (`-D FW_VERSION` via `scripts/pio_version.py`) and `.githooks/pre-commit` auto-versioning.
   54: - Five-layer automation suite: USB-MSC OTA deployment (`scripts/deploy_ota.sh`), zero-hardware build/static gate (`scripts/verify_build.sh`), host-native C++ DSP/MIDI unit tests (`test/test_native/test_main.cpp`), HIL USB-MIDI soak & core-dump decoder (`scripts/hil_soak_test.py`, `scripts/decode_coredump.sh`), and KiCad-to-firmware pinout verifier (`scripts/verify_kicad_pinmap.py`).
```

### `CLAUDE.md` (1198 bytes, 16 lines)
```markdown
    1: # MultiFX (ESP32-S3 / PlatformIO) — Claude Code Agent Guide
    2: 
    3: ## Workflow & Verification (Claude Code / CLI)
    4: - **Active Build Target:** LilyGO T-Display-S3 (`[env:lilygo-t-display-s3]`, `-D TARGET_LILYGO`, 16 MB QIO Flash `partitions_16MB.csv`, 8 MB Octal PSRAM, `include/tft_setup.h`) on the 4-layer `olekopyto/audiofx` carrier PCB (`PCM1808` ADC + `GY-PCM5102` DAC).
    5: - **Build & Static Gate:** Run `./scripts/verify_build.sh` (or `./scripts/verify_build.sh --quick --no-log` for doc/script changes) and `pio run -e lilygo-t-display-s3` before committing.
    6: - **Firmware Version Automation:** Canonical version lives in `VERSION.txt` (injected as `-D FW_VERSION` via `scripts/pio_version.py`; auto-bumped on commit via `scripts/bump_version.py` + `.githooks/pre-commit`).
    7: - **Audit Mode:** Strictly read-only during QA audits. Enforce `FP-01` through `FP-08`, §6 Core/Lock Matrix (including Core 0 NimBLE override), §7 exclusions, and §8 disproof-first verification from `AUDIT_RULES.md`.
    8: 
    9: ## Canonical Ground-Truth Imports
   10: Always load and enforce these project references before auditing or modifying firmware:
   11: 
   12: @AGENTS.md
   13: @GEMINI.md
   14: @AUDIT_RULES.md
   15: @HARDWARE_REF.md
   16: @notes/HW setup multiFX.md
```

### `GEMINI.md` (5715 bytes, 51 lines)
```markdown
    1: # GEMINI.md — MultiFX ESP32-S3 Online Audit & Project Guide
    2: 
    3: Primary repository instructions for **Google Gemini** and online chat AI auditors inspecting the `MultiFX` ESP32-S3 guitar multi-effects firmware.
    4: 
    5: ## 1. Mandatory Ground-Truth Files (Read First)
    6: Before answering any audit prompt (Stages 1 through 5) or reviewing firmware behavior, read and enforce:
    7: 1. **`AUDIT_RULES.md`** — Canonical read-only audit constraints, severity definitions (`P0-Crash`, `P1-Freeze`, `P2-Risk`), False-Positive Registry (`FP-01` through `FP-08`), §6 Core/Task/Priority/Lock Matrix, and §8 Mode A -> Mode B handoff contract.
    8: 2. **`HARDWARE_REF.md`** — Verified `LilyGO T-Display-S3` (`ESP32-S3R8`) schematic pin map, `GPIO 15` (`PWR_EN`) vs. `GPIO 38` (`TFT_BL`) power/backlight circuit, Mode 0 I2S routing, 16 MB flash partitions, and 64-byte alignment contract.
    9: 3. **`notes/HW setup multiFX.md`** — Passive 4-layer carrier PCB specification (`olekopyto/audiofx`: `+5VA` `CRE1S0505S3C` rail, self-biased `J201` input buffer, `PCM1808` I2S ADC, `GY-PCM5102` I2S DAC, and `ADC1` vs. `ADC2` control wiring).
   10: 
   11: ---
   12: 
   13: ## 2. Strict Target Scope & Hard Exclusions
   14: - **Active Target Hardware ONLY:** Audit **exclusively** code compiled and executed for **`[env:lilygo-t-display-s3]`** (`-D TARGET_LILYGO`, `ESP32-S3R8`, 16 MB QIO Flash, 8 MB Octal PSRAM, `ENABLE_SERIAL_DEBUG == 0`).
   15: - **Files & Directories to IGNORE Completely (Out of Scope):**
   16:   - `lib/esp-dsp/**` (410 vendored Espressif DSP source/test files — out of scope per `FP-06`; only verify that `src/` callers pass non-null, properly aligned buffers—64-byte PSRAM/DMA/DSP, 16-byte static task stacks/TCBs, >=8-byte `aes3` SIMD inputs—and valid element counts into `dsps_*` / `dspi_*`).
   17:   - `src/hardware/BananaHardware.h`, `partitions.csv`, and all `#ifdef TARGET_BANANA` / `#if !defined(TARGET_LILYGO)` branches (`FP-02`).
   18:   - `src/system/StressTester.h` (compile-time disabled unless `ENABLE_STRESS_TESTER` is set) and inactive `#if 0` or `#if ENABLE_SERIAL_DEBUG` blocks (`ENABLE_SERIAL_DEBUG` is `0` in `src/hardware/BoardHAL.h`).
   19:   - `Whammy_S3_MultiFX_User_Manual.pdf`, `VERSION.txt`, `CHANGELOG.md`, `scripts/**`, `test/**`, `.githooks/**`, `.vscode/**`, `include/README`, and `lib/README`.
   20: - **Non-Live States to IGNORE Completely:**
   21:   - **Knob / Editor Mode:** `isKnobEditMode`, `showKnobModeScreen`, `"knobEditMode"` NVS flag, and the intentional `ESP.restart()` toggle in `src/control/InputManager.h` (`FP-05`).
   22:   - **Saving Screens:** `showSavingScreen`, `"SAVING NVS"` / `"SAVE COMPLETE"` UI banners, and the manual NVS save UI flow (`manualSaveRequested` in `src/core/main.cpp`, `src/control/InputManager.h`, `src/system/DisplayManager.h`).
   23:   - Cosmetic UI rendering details and minor single-scalar parameter zipper noise (`FP-04`).
   24: 
   25: ---
   26: 
   27: ## 3. Active `TARGET_LILYGO` File Manifest (5-Stage Live-Rig Audit Map)
   28: 
   29: Only the **40 active build/source files** below (`3` config files + `37` live `src/` files) belong to the `TARGET_LILYGO` live-performance firmware:
   30: 
   31: - **Build & Partition Configuration (`3` files):** `platformio.ini` (`[env:lilygo-t-display-s3]`), `partitions_16MB.csv`, `include/tft_setup.h`
   32: - **Stage 1 — Architecture, Task Pinning, I2S/DMA & RTOS Priorities (`4` files):**
   33:   - `src/core/SystemBootloader.h`, `src/core/main.cpp`, `src/dsp/AudioTask.h`, `src/hardware/I2SManager.h`
   34: - **Stage 2 — Concurrency, Lock Invariants & Cross-Core Race Conditions (`10` files):**
   35:   - `src/core/SystemState.h`, `src/core/SystemState.cpp`, `src/core/SpinlockGuard.h`, `src/core/SystemActions.h`
   36:   - `src/dsp/LUTTask.h`, `src/dsp/LUTManager.h`
   37:   - `src/control/MidiRouter.h`, `src/control/MidiHandler.h`, `src/control/InputManager.h`, `src/control/PedalManager.h`
   38: - **Stage 3 — Memory Allocation, DSP Pipeline, Alignment & SIMD Safety (`14` files):**
   39:   - `src/dsp/AudioBufferManager.h`, `src/dsp/AudioPipeline.h`, `src/dsp/DSPEngine.h`, `src/dsp/effects/MonoPolyTracker.h`
   40:   - `src/dsp/effects/FX_Whammy.h`, `src/dsp/effects/FX_Freeze.h`, `src/dsp/effects/FX_Feedback.h`, `src/dsp/effects/FX_Harmony.h`, `src/dsp/effects/FX_Capo.h`, `src/dsp/effects/FX_Synth.h`, `src/dsp/effects/FX_Pad.h`, `src/dsp/effects/FX_Chorus.h`, `src/dsp/effects/FX_Swell.h`, `src/dsp/effects/FX_Vibrato.h`
   41: - **Stage 4 — Peripherals, BLE/USB Callbacks, Flash XIP Cache & Power Rails (`9` `src/` files + `include/tft_setup.h`):**
   42:   - `include/tft_setup.h` (8-bit parallel ST7789 pin map & `TFT_BL 38`), `src/hardware/BoardHAL.h`, `src/hardware/PowerManager.h`, `src/hardware/BluetoothManager.h`, `src/hardware/USBMscManager.h`
   43:   - `src/system/DisplayManager.h`, `src/system/FirmwareManager.h`, `src/system/SettingsManager.h`, `src/system/TelemetryManager.h`, `src/system/SerialMonitor.h`
   44: - **Stage 5 — Final Consolidated Live-Rig Audit Report:** Deduplicate Stage 1–4 findings, filter against `FP-01` through `FP-08` and non-live exclusions, sort strictly by `P0-Crash`, `P1-Freeze`, and `P2-Risk`, and issue a `GO` / `NO-GO` Live-Gig Readiness Verdict.
   45: 
   46: ---
   47: 
   48: ## 4. Proof & Multi-Stage Response Protocol for Chat AIs
   49: 1. **Read-Only Mode:** Do not modify files or output full file rewrites; propose minimal drop-in C++ fixes only when requested.
   50: 2. **Exact Symbol + Verbatim Quote Citations:** Because uploaded repository files are unnumbered, cite every finding with **exact relative file path + class/function symbol + a verbatim 3–8 line C++ code quote** (never guess line numbers from memory).
   51: 3. **Respect Multi-Stage Stopping Gates:** In multi-stage audits, analyze only the current stage's scope, do not generate the final consolidated report early, and end each stage response with the exact completion sentence requested by the user's prompt.
```

### `HARDWARE_REF.md` (10490 bytes, 81 lines)
```markdown
    1: # MultiFX Hardware & Library Reference (LilyGO T-Display-S3)
    2: 
    3: Verified against `T_Display_S3.pdf` (`T_Display_S3.SchDoc`, dated `4/29/2024`, `U2 = ESP32_S3R8`) and `platformio.ini` (`[env:lilygo-t-display-s3]`).
    4: Use this file alongside `AUDIT_RULES.md` to catch real hardware, power-rail, pin-sharing, and ESP-IDF v6.1.1 API bugs without false positives.
    5: 
    6: ---
    7: 
    8: ## 1. SoC, Memory & Reserved Pins (`U2 = ESP32_S3R8`, `U3 = W25Q128JV`)
    9: - **MCU:** `ESP32-S3R8` (240 MHz dual-core Xtensa LX7, 40 MHz crystal `U1`, 8 MB integrated Octal PSRAM @ 80 MHz, `qio_opi`).
   10: - **Flash:** `U3` = `W25Q128JV` (16 MB QIO Flash @ 80 MHz) wired to `SPICS0`, `SPICLK`, `SPID`, `SPIQ`, `SPIWP`, `SPIHD` (`GPIO 26–32`) on `VDD_SDIO`.
   11: - **Reserved / Do-Not-Use Pins (`GPIO 26–37`):** `GPIO 26–32` drive QIO Flash (`U3`); `GPIO 33–37` (pins 38–42) are reserved for internal Octal PSRAM (marked NC on `U2`). Never assign `GPIO 26–37` in firmware.
   12: - **Strapping Pins:** `GPIO 0` (Boot mode, `S2` + `R1 10K` pull-up), `GPIO 3` (JTAG signal source; used as `par1` ADC1 input on `P2-9`), `GPIO 45` (`ESP_LCD_D4`), `GPIO 46` (`ESP_LCD_D5`).
   13: 
   14: ---
   15: 
   16: ## 2. Power Entry, Battery Switching & `GPIO 15` (`PWR_EN`) — CRITICAL
   17: - **Always-On Logic Rail (`VDD3V3`):**
   18:   - USB Type-C (`U5` `VBUS`) feeds `+5V` through Schottky diode `D3` (`1N5819`).
   19:   - Battery (`P3` -> `R10` 5V/2A fuse -> `VBAT` 3.7–4.2 V) feeds `+5V` through P-MOSFET `Q4` (`SI2307`, auto-cut off when `VBUS` is present via `R14 100K`).
   20:   - Charger `U6` (`TP4065`, `R13 = 2K`, `IBAT = 580 mA`, `LED1` Red on `CHRG`) charges `VBAT` from `VBUS`.
   21:   - LDO `U7` (`AP2112K-3.3V` / `RT9013`, 600 mA) regulates `+5V` -> **`VDD3V3`** (always powers `ESP32_S3R8` and ST7789 logic on `CN1` pin 2).
   22: - **Switched `V3V` & `BAT` Rail (`GPIO 15` = `PWR_EN`):**
   23:   - Schematic note verbatim: **`Battery power must set IO15 to HIGH`**.
   24:   - `VBUS` (`D1` `1N4148`) OR `PWR_EN` (`GPIO 15` via `D2` `1N4148` -> `R5 10K`) drives NPN `Q1` (`PMBT3904`), which pulls down the gates of two P-MOSFETs:
   25:     - **`Q3` (`SI2301`):** switches `VDD3V3` -> **`V3V`** (powers LCD backlight driver `U4` `AW9364DNR` `VIN`, LCD connector `CN1` pin 20 `V3V`, and green power `LED8`).
   26:     - **`Q2` (`SI2301`):** switches `VBAT` -> **`BAT`** (feeds the battery ADC divider `R2`/`R4`).
   27:   - **Firmware Audit Implications:**
   28:     1. **On USB (`VBUS` present):** `D1` holds `Q1` ON continuously regardless of `GPIO 15`. Calling `digitalWrite(15, LOW)` does **NOT** shut off `V3V` or blank the backlight—only **`GPIO 38` (`ESP_LCD_BLK` -> `U4` `AW9364DNR` `EN` pin 2)** turns off the backlight on both USB and battery.
   29:     2. **On Battery (`VBUS` absent):** Setting `GPIO 15 LOW` cuts both `V3V` (LCD `CN1` pin 20 + `U4` backlight) and `BAT` (`BAT_ADC` on `GPIO 4` drops to 0 V). When `GPIO 15` returns `HIGH`, verify whether the ST7789 panel needs re-initialization or backlight re-enable (`GPIO 38`).
   30: 
   31: ---
   32: 
   33: ## 3. Complete T-Display-S3 Pin Map vs. MultiFX Assignment
   34: 
   35: | GPIO | Schematic Net & On-Board Circuit (`T_Display_S3.pdf`) | Header / Conn | MultiFX Assignment (`TARGET_LILYGO`) | Audit / Conflict Notes |
   36: | :--- | :--- | :--- | :--- | :--- |
   37: | **0** | `GPIO0`, `S2` BOOT button + `R1 10K` pull-up to `VDD3V3` | On-board | `BOOT_SENSE_PIN` (`INPUT_PULLUP`) | Strapping pin; active-LOW button. |
   38: | **1** | `GPIO1` (`ADC1_CH0`) | `P2-11` | `pb1` (`analogRead(1)` / `ADC_CHANNEL_0`) | Safe ADC1 input. |
   39: | **2** | `GPIO2` (`ADC1_CH1`) | `P2-10` | `pb2` (`analogRead(2)` / `ADC_CHANNEL_1`) | Safe ADC1 input. |
   40: | **3** | `GPIO3` (`ADC1_CH2`, strapping pin) | `P2-9` | `par1` (`analogRead(3)` / `ADC_CHANNEL_2`) | Safe ADC1 input (default eFuses). |
   41: | **4** | `BAT_ADC` (`ADC1_CH3`): `BAT` -> `R2 100K 1%` / `R4 100K 1%` + `C13 10nF` -> `GND` | On-board | Battery sense (`analogRead(4)` / `ADC_CHANNEL_3`) | Exact 2:1 divider; reads 0 V on battery if `GPIO 15` is `LOW`. |
   42: | **5–9** | `ESP_LCD_RES` (5), `CS` (6), `D/C` (7), `WR` (8), `RD` (9) | `CN1` 5–9 | `TFT_eSPI` parallel control (`tft_setup.h`) | Matches schematic 100%. |
   43: | **10** | `GPIO10` (`ADC1_CH9`) | `P2-8` | `pb3` (`analogRead(10)` / `ADC_CHANNEL_9`) | Safe ADC1 input. |
   44: | **11–13** | `GPIO11`, `GPIO12`, `GPIO13` (`ADC2_CH0..2`) | `P2-7..5` | Unused in `TARGET_LILYGO` (`PK2..PK4` pots on `audiofx` PCB) | **`ADC2` pins** (cannot be added to `ADC1`-only `adc_continuous` DMA; inactive while Wi-Fi/BT active). |
   45: | **14** | `KEY`, `S3` user button + `R3 100K` pull-up + `C14 100nF` | On-board | `BLE_TOGGLE_PIN` (`INPUT_PULLUP`) | Active-LOW hardware-debounced button. |
   46: | **15** | `PWR_EN` (`XTAL_32K_P`) -> `D2` -> `Q1` -> `Q2`/`Q3` | On-board | `pinMode(15, OUTPUT)` / `HIGH` (`main.cpp`, `DisplayManager.h`) | Held `HIGH` so `V3V` and `BAT_ADC` stay powered; `SystemActions.h` toggles only `GPIO 38` (`TFT_BL`). |
   47: | **16** | `ESP_TP_INT` + **`RINT 100K` pull-up** to `VDD3V3` | `P1-5`, `CN1-29` | Unused in `TARGET_LILYGO` (`PK5` pot on `audiofx` PCB) | **`ADC2_CH5`** + on-board `100 kOhm` `RINT` pull-up & optional touch INT. |
   48: | **17** | `II2C_SCL` + **`RIIC 10K` pull-up** to `VDD3V3` | `P1-7`, `CN1-27` | **I2S `DIN`** (external ADC -> ESP32) | 10 kOhm on-board pull-up present; **collides if Touch LCD variant is fitted**. |
   49: | **18** | `II2C_SDA` + **`RIID 10K` pull-up** to `VDD3V3` | `P1-8`, `CN1-28` | **I2S `WS`** (ESP32 -> ADC/DAC) | 10 kOhm on-board pull-up present; **collides if Touch LCD variant is fitted**. |
   50: | **19–20** | `ESP_USB_DM` (19), `ESP_USB_DP` (20) | `U5` USB-C | Native TinyUSB (`ARDUINO_USB_MODE=0`, CDC/MIDI/MSC) | Dedicated USB D-/D+. |
   51: | **21** | `ESP_TP_RESET` | `P1-6`, `CN1-26` | **I2S `DOUT`** (ESP32 -> PCM5102A DAC) | Free on non-touch LCD; **collides if Touch LCD variant is fitted**. |
   52: | **26–37** | Internal QIO Flash (`U3`) & Octal PSRAM | Internal | Unused | **Reserved — never touch.** |
   53: | **38** | `ESP_LCD_BLK` -> `U4` (`AW9364DNR`) `EN` pin 2 | On-board | `TFT_BL` (`DisplayManager::begin()`, `include/tft_setup.h`) | True backlight enable on both USB and battery. |
   54: | **39–42, 45–48** | `ESP_LCD_D0..D3` (39–42), `D4..D7` (45–48) | `CN1` 11–18 | `TFT_eSPI` 8-bit parallel bus (`tft_setup.h`) | Matches schematic 100%. |
   55: | **43** | `U0TXD` | `P1-10`, `CNC-3` | **I2S `MCLK`** (`BoardHAL.h` `init()`/`getI2SConfig()`, `PowerManager.h` `getI2SConfig()`) | `BoardHAL::init()` calls `Serial0.end()`; any `Serial0` init/write conflicts with `MCLK` (keep `CNC` JST unplugged). |
   56: | **44** | `U0RXD` | `P1-9`, `CNC-4` | **I2S `BCLK`** (`BoardHAL.h` `init()`/`getI2SConfig()`, `PowerManager.h` `getI2SConfig()`) | Same UART0/`CNC` sharing as GPIO 43. |
   57: 
   58: ---
   59: 
   60: ## 4. External Audio Front-End & Pinned Software Stack
   61: - **Carrier PCB & Analog Front-End (`notes/HW setup multiFX.md`, `olekopyto/audiofx` 4-layer PCB):**
   62:   - **Analog Rail (`PSU`):** `PS1` (`CRE1S0505S3C`) + `L1`/`L2` (`4.7 uH`) generates `+5VA` (note: `L1.1` is wired to `+3.3V` instead of `+5V`, and `-VIN`/`-VOUT` tie to `GND`).
   63:   - **Input & ADC (`Input`):** `J12` TRS Tip -> `R8` (`10 kOhm`) -> `R9` (`100 kOhm`) + `C20` (`1 nF`) -> `C1` (`47 nF`) -> self-biased `Q1` (`J201`, `R2 1 MOhm` to `GND`, `R1 10 kOhm` source load) -> `C2` (`100 nF`) -> `M1` (`PCM1808` `LIN`, 24-bit I2S slave; `DIN` on `GPIO 17`, `MCLK` 384x via `33 Ohm` `R12` on `GPIO 43`, `BCLK` via `33 Ohm` `R10` on `GPIO 44`, `WS` on `GPIO 18`).
   64:   - **DAC & Output (`Output`):** `GY-PCM5102` (`J1`, `XSMT` tied to `3V3`, `DOUT` on `GPIO 21`, `BCLK` via `33 Ohm` `R11` on `GPIO 44`, `WS` on `GPIO 18`) -> `J5` post-filter (`470 Ohm + 2.2 nF` on module) -> `SW1` (`SP3T`) -> `J11` TRS jack.
   65: - **Pinned Platform & Libraries (`platformio.ini` `[env:lilygo-t-display-s3]`):**
   66:   - `pioarduino/platform-espressif32` **`61.04.00`** (Arduino-ESP32 v4.0.0 / **ESP-IDF v6.1.1**): uses `driver/i2s_std.h` (`i2s_new_channel`, `i2s_channel_init_std_mode`, `i2s_channel_register_event_callback`, `i2s_channel_enable`/`disable`/`del`), `esp_adc/adc_continuous.h`, and `esp_task_wdt_reconfigure` (`5000 ms`, `idle_core_mask = (1<<0)|(1<<1)`).
   67:   - `Control-Surface` **`#2.1.2`** (`-D CS_USE_FREERTOS_THREAD=1`), `bodmer/TFT_eSPI` **`^2.5.43`** (8-bit parallel ST7789), `h2zero/NimBLE-Arduino` (`sdkconfig.h` sets `CONFIG_BT_NIMBLE_PINNED_TO_CORE=0` and `CONFIG_BT_CTRL_PINNED_TO_CORE=0` on Core 0, max 3 connections), and vendored `lib/esp-dsp` (`aes3` FFT uses 8-byte `ee.ldf.64.ip` loads and biquad uses 4-byte loads; `src/` uses **64-byte alignment**).
   68: 
   69: ---
   70: 
   71: ## 5. Flash Partition Table & Memory Alignment Contract
   72: - **16 MB QIO Flash Partition Map (`partitions_16MB.csv`, `[env:lilygo-t-display-s3]`):**
   73:   - `nvs` (`data/nvs`, `0x9000`, `0x5000` / `20 KB`) — `Preferences` storage (`sampleRate`, `latMode`, `pb2Wiper`, `fbIdx`, `AppSettings` `dspData`).
   74:   - `otadata` (`data/ota`, `0xE000`, `0x2000` / `8 KB`) — active OTA boot slot metadata.
   75:   - `app0` (`app/ota_0`, `0x10000`, `0x400000` / `4 MB`) & `app1` (`app/ota_1`, `0x410000`, `0x400000` / `4 MB`) — dual OTA firmware slots (`<Update.h>` in `FirmwareManager.h`).
   76:   - `ffat` (`data/fat`, `0x810000`, `0x7E0000` / `7.875 MB`, `2016` x `4096 B` sectors) — FATFS volume exposed via TinyUSB MSC (`USBMscManager.h`) and checked at boot for staged `.bin` OTA images.
   77:   - `coredump` (`data/coredump`, `0xFF0000`, `0x10000` / `64 KB`) — panic core-dump partition.
   78: - **Cache-Line, DMA & ESP32-S3 SIMD Alignment (`platformio.ini` `[env:lilygo-t-display-s3]`, `AudioBufferManager.h`, `SystemBootloader.h`, `SystemState.cpp`):**
   79:   - `CONFIG_ESP32S3_DATA_CACHE_LINE_64B=y` and `CONFIG_ESP32S3_INSTRUCTION_CACHE_LINE_64B=y` (`32 KB` I-cache) enforce **64-byte** cache lines on `ESP32-S3R8` Octal PSRAM/QIO Flash.
   80:   - `lib/esp-dsp` `aes3` SIMD functions require aligned non-null pointers (8-byte alignment for `dsps_fft2r_fc32_aes3_`, 4-byte for `dsps_biquad_f32_aes3`; misalignment causes `LoadStoreAlignment` panic). Firmware enforces three intentional alignment tiers: **64-byte** (`heap_caps_aligned_alloc(64, ...)` and `__attribute__((aligned(64)))`) for PSRAM buffers (`sramPitchLow`, `sramPitchHigh`, `delayBuffer`, `pitchLutBufferA/B`), internal DSP buffers, I2S DMA buffers, and static DMA/telemetry globals; **16-byte** (`heap_caps_aligned_alloc(16, ...)`) for static FreeRTOS task stacks/TCBs in `SystemBootloader.h`; and **>=8-byte** minimum for `aes3` SIMD inputs.
   81:   - Raw SPI Flash erase/write (`ffat` MSC sectors, OTA `Update.write`) disables XIP cache across **both** cores; `AudioDSPTask` and `LUTUpdateTask` MUST be parked (`dsp_ack_parked && lut_ack_parked`) beforehand.
```

### `src/control/AdcDmaSampler.h` (7732 bytes, 267 lines)
```cpp
    1: #pragma once
    2: 
    3: #include <Arduino.h>
    4: #include <string.h>
    5: #include "Config.h"
    6: 
    7: #if USE_ESP32S3_ADC_DMA
    8: 
    9: #include <esp_idf_version.h>
   10: 
   11: #if ESP_IDF_VERSION_MAJOR >= 5
   12:   #include "esp_adc/adc_continuous.h"
   13:   #include "hal/adc_types.h"
   14:   #define ADC_DMA_IDF5 1
   15: #else
   16:   #include "driver/adc.h"
   17:   #define ADC_DMA_IDF5 0
   18: #endif
   19: 
   20: class AdcDmaSampler {
   21: public:
   22:   static constexpr size_t MAX_GPIO = 21; // ESP32-S3 ADC1 GPIOs are all <= GPIO 10
   23: 
   24:   bool begin(const uint8_t* gpios, size_t count) {
   25:     if (_started) return true;
   26:     if (!gpios || count == 0) return false;
   27: 
   28:     memset(_sum, 0, sizeof(_sum));
   29:     memset(_cnt, 0, sizeof(_cnt));
   30:     memset(_lastRaw, 0, sizeof(_lastRaw));
   31:     memset(_lastAvg, 0, sizeof(_lastAvg));
   32: 
   33: #if ADC_DMA_IDF5
   34:     adc_continuous_handle_cfg_t handle_cfg = {};
   35:     handle_cfg.max_store_buf_size = ADC_DMA_POOL_BYTES;
   36:     handle_cfg.conv_frame_size    = ADC_DMA_CONV_FRAME_BYTES;
   37: 
   38:     if (adc_continuous_new_handle(&handle_cfg, &_handle) != ESP_OK) {
   39:       return false;
   40:     }
   41: 
   42:     adc_digi_pattern_config_t patterns[10] = {};
   43:     size_t validCount = 0;
   44: 
   45:     for (size_t i = 0; i < count && validCount < 10; ++i) {
   46:       uint8_t pin = gpios[i];
   47:       // Strict ADC1-only guard: on ESP32-S3, ADC1 is strictly GPIO 1..10.
   48:       if (pin < 1 || pin > 10) {
   49:         continue;
   50:       }
   51:       adc_unit_t unit = ADC_UNIT_1;
   52:       adc_channel_t channel = ADC_CHANNEL_0;
   53:       if (adc_continuous_io_to_channel(pin, &unit, &channel) == ESP_OK &&
   54:           unit == ADC_UNIT_1 && static_cast<size_t>(channel) < 10) {
   55: #if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
   56:         patterns[validCount].atten     = ADC_ATTEN_DB_12;
   57: #else
   58:         patterns[validCount].atten     = ADC_ATTEN_DB_11;
   59: #endif
   60:         patterns[validCount].channel   = channel;
   61:         patterns[validCount].unit      = ADC_UNIT_1;
   62:         patterns[validCount].bit_width = SOC_ADC_DIGI_MAX_BITWIDTH; // 12-bit on ESP32-S3
   63:         _chanToGpio[channel]           = pin;
   64:         validCount++;
   65:       }
   66:     }
   67: 
   68:     if (validCount == 0) {
   69:       adc_continuous_deinit(_handle);
   70:       _handle = nullptr;
   71:       return false;
   72:     }
   73: 
   74:     adc_continuous_config_t dig_cfg = {};
   75:     dig_cfg.pattern_num    = static_cast<uint32_t>(validCount);
   76:     dig_cfg.adc_pattern    = patterns;
   77:     dig_cfg.sample_freq_hz = ADC_DMA_SAMPLE_FREQ_HZ;
   78:     dig_cfg.conv_mode      = ADC_CONV_SINGLE_UNIT_1;
   79: #if ESP_IDF_VERSION_MAJOR < 6
   80:     dig_cfg.format         = ADC_DIGI_OUTPUT_FORMAT_TYPE2;
   81: #endif
   82: 
   83:     if (adc_continuous_config(_handle, &dig_cfg) != ESP_OK) {
   84:       adc_continuous_deinit(_handle);
   85:       _handle = nullptr;
   86:       return false;
   87:     }
   88: 
   89:     if (adc_continuous_start(_handle) != ESP_OK) {
   90:       adc_continuous_deinit(_handle);
   91:       _handle = nullptr;
   92:       return false;
   93:     }
   94: 
   95:     _started = true;
   96:     _paused  = false;
   97:     return true;
   98: #else
   99:     // Fallback for older Arduino-ESP32 (IDF 4.4): configure ADC1 12-bit attenuation
  100:     // and perform burst oversampling inside poll() if IDF5 continuous driver is unavailable.
  101:     adc1_config_width(ADC_WIDTH_BIT_12);
  102:     _fallbackCount = 0;
  103:     for (size_t i = 0; i < count && _fallbackCount < 10; ++i) {
  104:       int8_t ch = gpioToAdc1ChannelEsp32S3(gpios[i]);
  105:       if (ch >= 0) {
  106:         adc1_config_channel_atten(static_cast<adc1_channel_t>(ch), ADC_ATTEN_DB_12);
  107:         _fallbackGpios[_fallbackCount] = gpios[i];
  108:         _fallbackChans[_fallbackCount] = static_cast<uint8_t>(ch);
  109:         _fallbackCount++;
  110:       }
  111:     }
  112:     _started = (_fallbackCount > 0);
  113:     _paused  = false;
  114:     return _started;
  115: #endif
  116:   }
  117: 
  ... (87 middle lines omitted in --sliced mode) ...
  205:     if (gpio >= MAX_GPIO || !_started) {
  206:       if (outSampleCount) *outSampleCount = 1;
  207:       return static_cast<float>(analogRead(gpio));
  208:     }
  209: 
  210:     uint32_t sum = _sum[gpio];
  211:     uint32_t cnt = _cnt[gpio];
  212:     _sum[gpio] = 0;
  213:     _cnt[gpio] = 0;
  214: 
  215:     if (outSampleCount) {
  216:       *outSampleCount = cnt;
  217:     }
  218: 
  219:     if (cnt > 0) {
  220:       _lastAvg[gpio] = static_cast<float>(sum) / static_cast<float>(cnt);
  221:     }
  222:     return _lastAvg[gpio];
  223:   }
  224: 
  225:   // Non-destructive read of the current block mean (or last completed mean) for telemetry/battery.
  226:   float peekChannelFloat(uint8_t gpio) const {
  227:     if (gpio >= MAX_GPIO || !_started) {
  228:       return 0.0f;
  229:     }
  230:     if (_cnt[gpio] > 0) {
  231:       return static_cast<float>(_sum[gpio]) / static_cast<float>(_cnt[gpio]);
  232:     }
  233:     if (_lastAvg[gpio] > 0.0f) {
  234:       return _lastAvg[gpio];
  235:     }
  236:     return static_cast<float>(_lastRaw[gpio]);
  237:   }
  238: 
  239: private:
  240: #if !ADC_DMA_IDF5
  241:   static int8_t gpioToAdc1ChannelEsp32S3(uint8_t gpio) {
  242:     // On ESP32-S3, GPIO 1..10 map linearly to ADC1_CH0..ADC1_CH9
  243:     if (gpio >= 1 && gpio <= 10) {
  244:       return static_cast<int8_t>(gpio - 1);
  245:     }
  246:     return -1;
  247:   }
  248: #endif
  249: 
  250:   bool _started = false;
  251:   bool _paused  = false;
  252:   uint32_t _sum[MAX_GPIO] = {};
  253:   uint32_t _cnt[MAX_GPIO] = {};
  254:   uint16_t _lastRaw[MAX_GPIO] = {};
  255:   float    _lastAvg[MAX_GPIO] = {};
  256: 
  257: #if ADC_DMA_IDF5
  258:   adc_continuous_handle_t _handle = nullptr;
  259:   uint8_t _chanToGpio[10] = {255, 255, 255, 255, 255, 255, 255, 255, 255, 255};
  260: #else
  261:   uint8_t _fallbackGpios[10] = {};
  262:   uint8_t _fallbackChans[10] = {};
  263:   size_t  _fallbackCount = 0;
  264: #endif
  265: };
  266: 
  267: #endif // USE_ESP32S3_ADC_DMA
```

### `src/control/Config.h` (3178 bytes, 54 lines)
```cpp
    1: #pragma once
    2: 
    3: #include <stdint.h>
    4: 
    5: // ============================================================================
    6: // ADC1 Continuous DMA + 14-Bit Bipolar Pitch Bend Pipeline Configuration
    7: // ============================================================================
    8: 
    9: #if defined(TARGET_LILYGO) || defined(CONFIG_IDF_TARGET_ESP32S3)
   10:   #define USE_ESP32S3_ADC_DMA          1
   11: #else
   12:   #define USE_ESP32S3_ADC_DMA          0
   13: #endif
   14: 
   15: // Total sample rate across active ADC1 channels.
   16: // Example: 5 channels -> 60,000 Hz total = 12,000 Hz/channel = ~60 samples per 5 ms update.
   17: //          3 channels -> 60,000 Hz total = 20,000 Hz/channel = ~100 samples per 5 ms update.
   18: static constexpr uint32_t ADC_DMA_SAMPLE_FREQ_HZ      = 60000;
   19: static constexpr uint32_t ADC_DMA_CONV_FRAME_BYTES    = 240;
   20: static constexpr uint32_t ADC_DMA_POOL_BYTES          = 4800;
   21: 
   22: // Update interval for PedalManager DSP loop (200 Hz = 5000 us)
   23: static constexpr uint32_t PEDAL_DSP_INTERVAL_US       = 5000;
   24: 
   25: // Raw 12-bit boundary & center deadzone constants (float raw ADC counts, 0.0f..4095.0f)
   26: // Note: TOCOS RVQ28YS already has an 8-degree hardware conductive center flat;
   27: // PEDAL_CENTER_DEADZONE_F = 18.0f adds only ~0.17 deg of electrical noise guard around center.
   28: static constexpr float    PEDAL_OUTER_DEADZONE_F      = 100.0f;
   29: static constexpr float    PEDAL_CENTER_DEADZONE_F     = 18.0f;
   30: 
   31: // Adaptive asymmetric EMA smoothing coefficients (evaluated at 200 Hz / 5 ms tick)
   32: // Stationary alpha = 0.06f -> heavy ripple rejection when parked or moving slowly
   33: // Fast alpha       = 0.45f -> ~8-10 ms feel during fast pitch-bend throws
   34: static constexpr float    PEDAL_EMA_ALPHA_SLOW        = 0.06f;
   35: static constexpr float    PEDAL_EMA_ALPHA_FAST        = 0.45f;
   36: static constexpr float    PEDAL_EMA_MOTION_LO_RAW     = 2.0f;   // raw counts delta below which alpha = SLOW
   37: static constexpr float    PEDAL_EMA_MOTION_HI_RAW     = 28.0f;  // raw counts delta above which alpha = FAST
   38: 
   39: // 14-bit Pitch Bend output hysteresis (in 14-bit MIDI units, 0..16383, center = 8192)
   40: // - Use 6 when +3V3_ADC has the 10R + 47uF RC supply filter (~2,730 clean bipolar steps)
   41: // - Use 8 on unfiltered +3.3V rail with BLE/TFT active      (~2,048 clean bipolar steps)
   42: static constexpr int32_t  MIDI_HYST_14BIT             = 8;
   43: static constexpr int32_t  MIDI_HYST_14BIT_PARKED      = MIDI_HYST_14BIT; // 8: ripple lock when stationary
   44: static constexpr int32_t  MIDI_HYST_14BIT_MOVING      = 3;               // 3: ~12-bit granularity while actively sweeping
   45: static constexpr uint8_t  MIDI_HYST_RELOCK_TICKS      = 40;              // 40 * 5 ms = 200 ms idle -> re-lock to PARKED
   46: static constexpr float    MIDI_HYST_HOLD_MOTION_RAW   = 1.5f;            // raw EMA velocity required to keep MOVING unlocked
   47: 
   48: // 7-bit MIDI CC hysteresis (in 7-bit CC units)
   49: static constexpr int32_t  MIDI_HYST_7BIT_CC           = 1;
   50: 
   51: // Optional hardware unplug pull-up threshold (ONLY enable on jacks with a physical pull-up!)
   52: // Disabled by default on J2/J3/J4 because ESP32.kicad_sch has no pull-up on PB1/PB2/PB3
   53: // and direct 3.3V pots exceed 4050 near full toe-down.
   54: static constexpr float    PEDAL_UNPLUG_RAW_THRESHOLD  = 4050.0f;
```

### `src/control/InputManager.h` (18386 bytes, 358 lines)
```cpp
    1: #pragma once
    2: #include "SystemState.h"
    3: #include "SystemActions.h"
    4: #include "MidiRouter.h"
    5: #include "BluetoothManager.h"
    6: 
    7: class InputManager {
    8: public:
    9:     static void processInputs(bool currentBtState) {
   10:         static unsigned long gpio14PressTime = 0, lastDebounceTime = 0;
   11:         static bool gpio14LastState = HIGH, lastBootState = HIGH;
   12: 
   13:         bool reading = (REG_READ(GPIO_IN_REG) & (1 << BLE_TOGGLE_PIN)) != 0;
   14:         bool bootComboRead = (REG_READ(GPIO_IN_REG) & (1 << BOOT_SENSE_PIN)) != 0;
   15:         static unsigned long comboPressStart = 0;
   16:         static bool comboConsumed = false;
   17:         static bool comboTriggered = false;
   18: 
   19:         #if defined(FW_MODE_HYBRID)
   20:         if (isKnobEditMode) {
   21:             const bool key2Pressed = !reading;
   22:             const bool bootPressed = !bootComboRead;
   23:             if (key2Pressed && bootPressed) {
   24:                 if (comboPressStart == 0) {
   25:                     comboPressStart = millis();
   26:                 } else if (!comboTriggered && (millis() - comboPressStart >= 350)) {
   27:                     comboTriggered = true;
   28:                     comboConsumed = true;
   29:                     lastActivityTime.store((uint32_t)millis(), std::memory_order_relaxed);
   30:                     if (!isChainEditMode) {
   31:                         enterChainEditMode();
   32:                     } else {
   33:                         commitChainEditMode();
   34:                     }
   35:                 }
   36:                 gpio14LastState = reading;
   37:                 lastBootState = bootComboRead;
   38:                 return;
   39:             } else {
   40:                 comboPressStart = 0;
   41:                 comboTriggered = false;
   42:                 if (comboConsumed) {
   43:                     if (!key2Pressed && !bootPressed) {
   44:                         comboConsumed = false;
   45:                     }
   46:                     gpio14LastState = reading;
   47:                     lastBootState = bootComboRead;
   48:                     return;
   49:                 }
   50:             }
   51:         } else {
   52:             comboPressStart = 0;
   53:             comboTriggered = false;
   54:             comboConsumed = false;
   55:         }
   56:         #endif
   57: 
   58:         if (reading != gpio14LastState && (millis() - lastDebounceTime) > 50) {
   59:             lastDebounceTime = millis();
   60:             
   61:             if (!reading) { 
   62:                 gpio14PressTime = millis();
   63:                 lastActivityTime.store((uint32_t)millis(), std::memory_order_relaxed);
   64:             } else {
   65:                 unsigned long pressDuration = millis() - gpio14PressTime;
   66:                 if (pressDuration >= 1000) {
   67:                     #if defined(FW_MODE_HYBRID)
   68:                         DSPCoreState* activeDSP = dspActiveState.load(std::memory_order_acquire);
   69:                         uint32_t watermarkVal = 0;
   70:                         #ifdef ENABLE_ADVANCED_TELEMETRY
   71:                             watermarkVal = lut_stack_watermark.load(std::memory_order_relaxed);
   72:                         #endif
   73:                         if (!isKnobEditMode) {
   74:                             showKnobModeScreen = true;
   75:                             BoardHAL::updateUI(activeDSP, currentPB1, currentPB2, currentPB3, currentCC11,
   76:                                                ui_audio_level.load(std::memory_order_acquire),
   77:                                                ui_output_level.load(std::memory_order_acquire),
   78:                                                core0_dsp_load.load(std::memory_order_relaxed),
   79:                                                core1_ctrl_load.load(std::memory_order_relaxed),
   80:                                                currentSampleRate.load(std::memory_order_acquire),
   81:                                                max_loop_latency_ms.exchange(0, std::memory_order_relaxed),
   82:                                                audio_underflow_count.load(std::memory_order_relaxed),
   83:                                                watermarkVal, currentBtState, latestBat,
   84:                                                isMonoPolyActive.load(std::memory_order_acquire),
   85:                                                uiDebugMessage);
   86:                             vTaskDelay(pdMS_TO_TICKS(150));
   87:                         } else {
   88:                             showSavingScreen = true;
   89:                             BoardHAL::updateUI(activeDSP, currentPB1, currentPB2, currentPB3, currentCC11,
   90:                                                ui_audio_level.load(std::memory_order_acquire),
   91:                                                ui_output_level.load(std::memory_order_acquire),
   92:                                                core0_dsp_load.load(std::memory_order_relaxed),
   93:                                                core1_ctrl_load.load(std::memory_order_relaxed),
   94:                                                currentSampleRate.load(std::memory_order_acquire),
   95:                                                max_loop_latency_ms.exchange(0, std::memory_order_relaxed),
   96:                                                audio_underflow_count.load(std::memory_order_relaxed),
   97:                                                watermarkVal, currentBtState, latestBat,
   98:                                                isMonoPolyActive.load(std::memory_order_acquire),
   99:                                                uiDebugMessage);
  100:                             vTaskDelay(pdMS_TO_TICKS(150));
  101:                             
  102:                             dsp_is_paused.store(true, std::memory_order_release);
  103:                             while(!dsp_ack_parked.load(std::memory_order_acquire) || !lut_ack_parked.load(std::memory_order_acquire)) {
  104:                                  vTaskDelay(pdMS_TO_TICKS(1)); 
  105:                              }
  106:                              
  107:                             // CRITICAL FIX: Pause ADC DMA and destroy I2S channels BEFORE flash write
  108:                             pedals.pauseDma();
  109:                             I2SManager::disableAndDestroyChannels();
  110:                              
  111:                             AppSettings cs; 
  112:                             {
  113:                                 CriticalSectionGuard lock(MidiRouter::paramMux);
  114:                                 for(int i=0; i<10; i++) {
  115:                                     cs.fxMem[i]=activeDSP->fxMem[i];
  116:                                     for(int p=0; p<5; p++) cs.params[i][p]=activeDSP->params[i][p];
  117:                                 }
  ... (178 middle lines omitted in --sliced mode) ...
  296:                 // 14-bit Pitch Bend on Channel 3 (no legacy delta gate)
  297:                 Control_Surface.sendPitchBend(Channel_3, static_cast<uint16_t>(valC));
  298:                 const bool isSnapC = (valC == 0 || valC == 8192 || valC == 16383);
  299:                 if (isSnapC || static_cast<uint32_t>(nowMs - lastBleSendC) >= 10u) {
  300:                     lastBleSendC = nowMs;
  301:                     BluetoothManager::sendMidiToHost(0xE2, static_cast<uint8_t>(valC & 0x7F), msb);
  302:                 }
  303:             }
  304:             pedals.updateLastMidiC();
  305:         }
  306: 
  307:         // PAR knobs: only PAR1 (i < 1) is active on TARGET_LILYGO; PAR1-5 on other targets
  308: #if defined(TARGET_LILYGO)
  309:         static constexpr int kActiveParCount = 1;
  310: #else
  311:         static constexpr int kActiveParCount = 5;
  312: #endif
  313:         for (int i = 0; i < kActiveParCount; i++) {
  314:             int currentParVal = pedals.getCalPar(i);
  315:             int deltaPar = abs(currentParVal - pedals.getLastMidiPar(i));
  316: 
  317:             if (isKnobEditMode && isChainEditMode) {
  318:                 const int targetSlot = (kActiveParCount == 1) ? static_cast<int>(chainEditSlot % kChainEditSlotCount) : (((chainEditSlot >= 5) ? 5 : 0) + i);
  319:                 if (!chainEditPotPickedUp[targetSlot]) {
  320:                     if (abs(currentParVal - chainEditAnchorPar[targetSlot]) >= 6) {
  321:                         chainEditPotPickedUp[targetSlot] = true;
  322:                     } else {
  323:                         continue;
  324:                     }
  325:                 }
  326:                 if (deltaPar >= MIDI_HYST_7BIT_CC) {
  327:                     pedals.updateLastMidiPar(i);
  328:                     lastActivityTime = nowMs;
  329:                     applyChainPotValue(targetSlot, static_cast<uint8_t>(currentParVal & 0x7F));
  330:                 }
  331:                 continue;
  332:             }
  333: 
  334:             // Standard 7-bit CC threshold (96-count 14-bit hysteresis already applied in PedalDspProcessor).
  335:             if (deltaPar >= MIDI_HYST_7BIT_CC) {
  336:                 pedals.updateLastMidiPar(i);
  337:                 lastActivityTime = nowMs;
  338: 
  339:                 uint8_t ccCoarse = static_cast<uint8_t>(24 + i);
  340:                 uint8_t val = static_cast<uint8_t>(currentParVal & 0x7F);
  341: 
  342:                 // Update internal DSP state
  343:                 int currentMode = activeEffectMode.load(std::memory_order_acquire);
  344:                 {
  345:                     CriticalSectionGuard lock(MidiRouter::paramMux);
  346:                     MidiRouter::updateParameter(ccCoarse, val, currentMode, effectMemory, fxParams, lutNeedsUpdate, dspNeedsCommit, feedbackIntervalIdx, isMonoPolyActive.load(std::memory_order_acquire), &monoPolyAlgo);
  347:                     settingsNeedSaving = true;
  348:                     lastParameterChangeTime = nowMs;
  349:                 }
  350: 
  351:                 // Forward 7-bit CC via USB-MIDI
  352:                 Control_Surface.sendControlChange({ccCoarse, Channel_1}, val);
  353:                 // Forward 7-bit CC via BLE-MIDI
  354:                 BluetoothManager::sendMidiToHost(0xB0, ccCoarse, val);
  355:             }
  356:         }
  357:     }
  358: };
```

### `src/control/MidiHandler.h` (12518 bytes, 275 lines)
```cpp
    1: #pragma once
    2: #include "SystemState.h"
    3: #include "SystemActions.h"
    4: #include "MidiRouter.h"
    5: #include "BluetoothManager.h"
    6: 
    7: inline char lastMidiDebug[64] = "MIDI: WAITING FOR PACKET...";
    8: 
    9: inline bool channelMessageCallback(ChannelMessage cm) {
   10:     lastActivityTime.store((uint32_t)millis(), std::memory_order_relaxed);
   11:     
   12:     snprintf(lastMidiDebug, sizeof(lastMidiDebug), "RX -> H:0x%02X D1:%03d D2:%03d", cm.header, cm.data1, cm.data2);
   13:     DBG_PRINTLN(lastMidiDebug);
   14: 
   15:     if (cm.header != 0xB0) return false;
   16: 
   17:     MidiAction action = MidiRouter::parseMessage(cm.data1, cm.data2);
   18:     if (action.event == MidiEvent::NONE) return false;
   19: 
   20:     int currentMode = (activeEffectMode.load(std::memory_order_acquire) % 10 + 10) % 10;
   21:     
   22:     switch (action.event) {
   23:         case MidiEvent::EXPRESSION_UPDATE: {
   24:             uint8_t original7Bit = action.val & 0x7F;
   25:             uint16_t safeRawVal = (action.rawValue < 16384) ? action.rawValue : 16383;
   26:             bool localIsVolMode = false;
   27:             
   28:             {
   29:                 // CRITICAL FIX: Scope the spinlock strictly to variable updates to prevent USB/BLE deadlocks
   30:                 CriticalSectionGuard lock(MidiRouter::paramMux);
   31:                 currentCC11 = safeRawVal;
   32:                 lastActivePedal.store(safeRawVal, std::memory_order_release);
   33:                 activePedalSource = 0; // MIDI Active
   34:                 localIsVolMode = isVolumeMode;
   35:                 
   36:                 if (localIsVolMode) {
   37:                     volumePedalGain = (float)safeRawVal / 16383.0f;
   38:                     dspNeedsCommit.store(true, std::memory_order_release);
   39:                 } else {
   40:                     float* currentLUT = activePitchLUT.load(std::memory_order_acquire);
   41:                     if (currentLUT) pitchShiftFactor.store(currentLUT[safeRawVal], std::memory_order_release);
   42:                 }
   43:             }
   44:             
   45:             // Execute blocking MIDI sends outside the spinlock
   46:             if (localIsVolMode) {
   47:                 // Transmit CC 19 (Volume) over both USB-MIDI and BLE-MIDI (7-bit)
   48:                 Control_Surface.sendControlChange({19, Channel_1}, original7Bit);
   49:                 BluetoothManager::sendMidiToHost(0xB0, 19, original7Bit);
   50:             } else {
   51:                 // Transmit Pitch Bend on Channel 4 (14-bit interpolated)
   52:                 Control_Surface.sendPitchBend(Channel_4, safeRawVal);
   53:                 BluetoothManager::sendMidiToHost(0xE3, safeRawVal & 0x7F, (safeRawVal >> 7) & 0x7F);
   54:             }
   55:             break;
   56:         }
   57:         case MidiEvent::KNOB_UPDATE: {
   58:             // updateParameter already handles its own paramMux internally
   59:             MidiRouter::updateParameter(action.cc, action.val, currentMode, effectMemory, fxParams, lutNeedsUpdate, dspNeedsCommit, feedbackIntervalIdx, isMonoPolyActive.load(std::memory_order_acquire), &monoPolyAlgo);
   60:             settingsNeedSaving = true; 
   61:             lastParameterChangeTime = millis();
   62:             break;
   63:         }
   64:         case MidiEvent::PREV_MODE: {
   65:             static unsigned long lastPrev = 0;
   66:             if (action.val > 0 && millis() - lastPrev > 250) {
   67:                 lastPrev = millis();
   68:                 switchEffectMode(currentMode - 1); 
   69:             }
   70:             break;
   71:         }
   72:         case MidiEvent::NEXT_MODE: {
   73:             static unsigned long lastNext = 0;
   74:             if (action.val > 0 && millis() - lastNext > 250) {
   75:                 lastNext = millis();
   76:                 switchEffectMode(currentMode + 1); 
   77:             }
   78:             break;
   79:         }
   80:         case MidiEvent::LATENCY_CYCLE: {
   81:             static unsigned long lastLat = 0;
   82:             if (action.val > 0 && millis() - lastLat > 500) {
   83:                 lastLat = millis();
   84:                 cycleLatencyMode(); 
   85:             }
   86:             break;
   87:         }
   88:         case MidiEvent::PANIC_RESET: {
   89:             static unsigned long lastPanic = 0;
   90:             if (action.val > 0 && millis() - lastPanic > 500) {
   91:                 lastPanic = millis();
   92:                 triggerPanicReset(); 
   93:             }
   94:             break;
   95:         }
   96:         case MidiEvent::SR_TOGGLE: {
   97:             static unsigned long lastSrToggle = 0;
   98:             if (action.val > 0 && millis() - lastSrToggle > 500) {
   99:                 lastSrToggle = millis();
  100:                 
  101:                 uint32_t currentSr = currentSampleRate.load(std::memory_order_acquire);
  102:                 uint32_t targetSr = (currentSr == 96000) ? 48000 : 96000;
  103:                 
  104:                 // NO CriticalSectionGuard here - setSampleRate uses vTaskDelay internally
  105:                 setSampleRate(targetSr);
  106:             }
  107:             break;
  108:         }
  109:         case MidiEvent::PB2_WIPER_TOGGLE: {
  110:             bool targetState = (action.val >= 64);
  111:             if (isPB2WiperMode != targetState) {
  112:                 CriticalSectionGuard lock(MidiRouter::paramMux);
  113:                 isPB2WiperMode = targetState;
  114:                 dspNeedsCommit = true; 
  115:                 pb2ToggleRequested = true; 
  116:             }
  117:             break;
  ... (95 middle lines omitted in --sliced mode) ...
  213:             float step = (action.val >= 64) ? -1.0f : 1.0f;
  214:             {
  215:                 CriticalSectionGuard lock(MidiRouter::paramMux);
  216:                 if (currentMode == 0 || currentMode == 1 || currentMode == 8) {
  217:                     effectMemory[1] = constrain(effectMemory[1] + step, -24.0f, 24.0f);
  218:                 } else if (currentMode == 4) {
  219:                     effectMemory[4] = constrain(effectMemory[4] + step, -24.0f, 24.0f);
  220:                 } else if (currentMode == 2) {
  221:                     int fbIdx = feedbackIntervalIdx.load(std::memory_order_acquire);
  222:                     feedbackIntervalIdx.store(step > 0 ? (fbIdx + 1) % 5 : (fbIdx + 4) % 5, std::memory_order_release);
  223:                 } else {
  224:                     effectMemory[currentMode] = constrain(effectMemory[currentMode] + step, -24.0f, 24.0f);
  225:                 }
  226:             }
  227:             lutNeedsUpdate = true; 
  228:             asyncLutUpdateRequested.store(true, std::memory_order_release);
  229:             dspNeedsCommit = true; 
  230:             settingsNeedSaving = true; 
  231:             lastParameterChangeTime = millis();
  232:             break;
  233:         }
  234:         case MidiEvent::ROUTING_UPDATE: {
  235:             FxRoutingState nextRouting;
  236:             {
  237:                 CriticalSectionGuard lock(MidiRouter::paramMux);
  238:                 nextRouting = pendingRoutingApply.load(std::memory_order_acquire)
  239:                                   ? pendingFxRouting
  240:                                   : activeFxRouting;
  241:             }
  242:             const uint8_t val7 = action.val & 0x7F;
  243:             switch (action.cc) {
  244:                 case RoutingMidiCC::SWELL_POS:
  245:                     nextRouting.swellPos = static_cast<uint8_t>(decodeSwellPositionCC(val7));
  246:                     break;
  247:                 case RoutingMidiCC::FREEZE_MODE:
  248:                     nextRouting.freezeMode = static_cast<uint8_t>(decodeFreezeRouteCC(val7));
  249:                     break;
  250:                 case RoutingMidiCC::SYNTH_POS:
  251:                     nextRouting.synthPos = static_cast<uint8_t>(decodeSynthPositionCC(val7));
  252:                     break;
  253:                 case RoutingMidiCC::PAD_ROUTE:
  254:                     decodePadRouteCC(val7, nextRouting.padSource, nextRouting.padEnvScope);
  255:                     break;
  256:                 case RoutingMidiCC::VIB_TARGET:
  257:                     nextRouting.vibTarget = static_cast<uint8_t>(decodeVibratoTargetCC(val7));
  258:                     break;
  259:                 case RoutingMidiCC::CHORUS_OUT:
  260:                     nextRouting.chorusOut = static_cast<uint8_t>(decodeChorusOutputCC(val7));
  261:                     break;
  262:                 case RoutingMidiCC::HUB_FLAGS:
  263:                     nextRouting.routingFlags = decodeHubFlagsCC(val7);
  264:                     break;
  265:                 default:
  266:                     break;
  267:             }
  268:             requestFxRoutingUpdate(nextRouting);
  269:             break;
  270:         }
  271:         case MidiEvent::NONE: 
  272:             break;
  273:     }
  274:     return false;
  275: }
```

### `src/control/MidiRouter.h` (5157 bytes, 137 lines)
```cpp
    1: #pragma once
    2: 
    3: #include <Arduino.h>
    4: #include <atomic>
    5: #include "SystemState.h"
    6: #include "freertos/FreeRTOS.h"
    7: #include "SpinlockGuard.h"
    8: 
    9: enum class MidiEvent : uint8_t {
   10:     NONE = 0,
   11:     EXPRESSION_UPDATE,
   12:     KNOB_UPDATE,
   13:     PREV_MODE,
   14:     NEXT_MODE,
   15:     LATENCY_CYCLE,
   16:     PANIC_RESET,
   17:     SR_TOGGLE,
   18:     PB2_WIPER_TOGGLE,
   19:     VOL_MODE_TOGGLE,
   20:     TOGGLE_EFFECT,
   21:     STEP_TOE,   // CC 17
   22:     STEP_HEEL,  // CC 18
   23:     ROUTING_UPDATE  // CC 20..23, 29..30
   24: };
   25: 
   26: struct MidiAction {
   27:     MidiEvent event = MidiEvent::NONE;
   28:     uint8_t cc = 0;
   29:     uint8_t val = 0;
   30:     uint16_t rawValue = 0;
   31:     int targetEffect = 0;
   32: };
   33: 
   34: class MidiRouter {
   35: public:
   36:     inline static portMUX_TYPE paramMux = portMUX_INITIALIZER_UNLOCKED;
   37: 
   38:     static inline MidiAction parseMessage(uint8_t data1, uint8_t data2) {
   39:         MidiAction action;
   40:         action.cc = data1;
   41:         action.val = data2;
   42: 
   43:         switch (data1) {
   44:             case 0: action.event = MidiEvent::PREV_MODE; break;
   45:             case 1: action.event = MidiEvent::NEXT_MODE; break;
   46:             case 2: action.event = MidiEvent::SR_TOGGLE; break;
   47:             case 3: action.event = MidiEvent::LATENCY_CYCLE; break;
   48:             case 4: action.event = MidiEvent::PANIC_RESET; break;
   49:             case 5: action.event = MidiEvent::TOGGLE_EFFECT; action.targetEffect = 99; break;
   50:             case 6: action.event = MidiEvent::VOL_MODE_TOGGLE; break;
   51:             case 11:
   52:                 action.event = MidiEvent::EXPRESSION_UPDATE;
   53:                 action.rawValue = (uint16_t)(data2 & 0x7F) * 128;
   54:                 break;
   55:             case 17: action.event = MidiEvent::STEP_TOE; break;
   56:             case 18: action.event = MidiEvent::STEP_HEEL; break;
   57:             case 7:  action.event = MidiEvent::TOGGLE_EFFECT; action.targetEffect = 9; break;
   58:             case 8:  action.event = MidiEvent::TOGGLE_EFFECT; action.targetEffect = 1; break;
   59:             case 9:  action.event = MidiEvent::TOGGLE_EFFECT; action.targetEffect = 2; break;
   60:             case 10: action.event = MidiEvent::TOGGLE_EFFECT; action.targetEffect = 3; break;
   61:             case 12: action.event = MidiEvent::TOGGLE_EFFECT; action.targetEffect = 4; break;
   62:             case 13: action.event = MidiEvent::TOGGLE_EFFECT; action.targetEffect = 5; break;
   63:             case 14: action.event = MidiEvent::TOGGLE_EFFECT; action.targetEffect = 6; break;
   64:             case 15: action.event = MidiEvent::TOGGLE_EFFECT; action.targetEffect = 7; break;
   65:             case 16: action.event = MidiEvent::TOGGLE_EFFECT; action.targetEffect = 8; break;
   66:             case RoutingMidiCC::SWELL_POS:
   67:             case RoutingMidiCC::FREEZE_MODE:
   68:             case RoutingMidiCC::SYNTH_POS:
   69:             case RoutingMidiCC::PAD_ROUTE:
   70:             case RoutingMidiCC::VIB_TARGET:
   71:             case RoutingMidiCC::CHORUS_OUT:
   72:             case RoutingMidiCC::HUB_FLAGS:
   73:                 action.event = MidiEvent::ROUTING_UPDATE;
   74:                 break;
   75:             case 24: case 25: case 26: case 27: case 28:
   76:                 action.event = MidiEvent::KNOB_UPDATE;
   77:                 break;
   78:             default:
   79:                 action.event = MidiEvent::NONE;
   80:                 break;
   81:         }
   82:         return action;
   83:     }
   84: 
   85:     static inline void updateParameter(
   86:         uint8_t cc, 
   87:         uint8_t val, 
   88:         int currentMode, 
   89:         volatile float* effectMemory, 
   90:         float fxParams[10][5], 
   91:         volatile bool& lutNeedsUpdate, 
   92:         std::atomic<bool>& dspNeedsCommit, 
   93:         std::atomic<int>& feedbackIntervalIdx,
   94:         bool monoPolyMode = false,
   95:         std::atomic<int>* monoAlgoOut = nullptr) 
   96:     {
   97:         int paramIdx = (int)cc - 24;
   98:         if (paramIdx < 0 || paramIdx >= 5) return;
   99:         
  100:         int safeMode = (currentMode % 10 + 10) % 10;
  101:         float normalizedVal = (float)(val & 0x7F) / 127.0f;
  102:         bool lutChanged = false;
  103:         
  104:         {
  105:             CriticalSectionGuard lock(paramMux);
  106:             
  107:             if (safeMode == 0 && !monoPolyMode && paramIdx == 2) {
  108:                 effectMemory[0] = roundf((normalizedVal * 48.0f) - 24.0f);
  109:                 lutChanged = true;
  110:             } 
  111:             else if (safeMode == 0 && !monoPolyMode && paramIdx == 3) {
  112:                 effectMemory[1] = roundf((normalizedVal * 48.0f) - 24.0f);
  113:                 lutChanged = true;
  114:             } 
  115:             else {
  116:                 fxParams[safeMode][paramIdx] = normalizedVal;
  117:             }
  118: 
  119:             if (safeMode == 0 && monoPolyMode && paramIdx == 0 && monoAlgoOut != nullptr) {
  120:                 int algoIdx = constrain((int)(normalizedVal * 4.99f), 0, 4);
  121:                 monoAlgoOut->store(algoIdx, std::memory_order_release);
  122:             }
  123:             
  124:             if (safeMode == 2 && paramIdx == 0) {
  125:                 int fbIdx = constrain((int)(normalizedVal * 4.99f), 0, 4);
  126:                 feedbackIntervalIdx.store(fbIdx, std::memory_order_release);
  127:                 lutChanged = true;
  128:             }
  129:         }
  130:         
  131:         if (lutChanged) {
  132:             lutNeedsUpdate = true;
  133:             asyncLutUpdateRequested.store(true, std::memory_order_release);
  134:         }
  135:         dspNeedsCommit.store(true, std::memory_order_release);
  136:     }
  137: };
```

### `src/control/PedalManager.h` (23212 bytes, 671 lines)
```cpp
    1: #pragma once
    2: 
    3: #include <Arduino.h>
    4: #include <math.h>
    5: #include "Config.h"
    6: #if USE_ESP32S3_ADC_DMA
    7:   #include "AdcDmaSampler.h"
    8: #endif
    9: 
   10: // Legacy constants retained for compatibility with existing headers
   11: const int TRS_UNPLUGGED_VOLTAGE = 4050;
   12: const int TRS_PLUGGED_VOLTAGE   = 3900;
   13: const int TRS_INSERTION_LOCKOUT = 300;
   14: const int PEDAL_OUTER_DEADZONE  = static_cast<int>(PEDAL_OUTER_DEADZONE_F);
   15: 
   16: const int PB1_DEFAULT_MIN       = 0;
   17: const int PB1_DEFAULT_MAX       = 3985;
   18: const int PB2_DEFAULT_MIN       = 0;
   19: const int PB2_DEFAULT_MAX       = 3985;
   20: const int PB3_DEFAULT_MIN       = 0;
   21: const int PB3_DEFAULT_MAX       = 3985;
   22: const int PAR_DEFAULT_MIN       = 50;
   23: const int PAR_DEFAULT_MAX       = 4000;
   24: 
   25: const int CENTER_MIDI_VAL       = 8192;
   26: const int MAX_MIDI_VAL          = 16383;
   27: const int MIN_MIDI_VAL          = 0;
   28: const int DEADZONE_SIZE         = static_cast<int>(PEDAL_CENTER_DEADZONE_F);
   29: 
   30: struct PedalDspState {
   31:   uint8_t  pin                = 0;
   32:   bool     isBipolar          = true;   // true = spring-centered pitch bend (e.g. TOCOS RVQ28YS)
   33:   bool     invertPolarity     = false;
   34:   bool     hasUnplugPullup    = false;  // MUST remain false on J2/J3/J4 unless physical pull-up added
   35: 
   36:   // Calibration points in raw 12-bit float space (0.0f .. 4095.0f)
   37:   // Defaults assume 470R top scaling resistor on 5k TOCOS RVQ28YS; override via NVS or startup auto-zero!
   38:   float    rawMin             = 0.0f;
   39:   float    rawCenter          = 1992.0f;
   40:   float    rawMax             = 3985.0f;
   41:   float    centerDeadzoneRaw  = PEDAL_CENTER_DEADZONE_F;
   42:   float    outerDeadzoneRaw   = PEDAL_OUTER_DEADZONE_F;
   43: 
   44:   // Filter & output state
   45:   bool     emaInitialized     = false;
   46:   float    emaFast            = 1992.0f;
   47:   float    emaOut             = 1992.0f;
   48:   int32_t  stable14Bit        = 8192;   // 0..16383 (8192 = exact pitch-bend center)
   49:   int32_t  stable7Bit         = 0;      // 0..127
   50:   uint8_t  idleTicks          = MIDI_HYST_RELOCK_TICKS; // boots parked/locked
   51: };
   52: 
   53: class PedalDspProcessor {
   54: public:
   55:   // Capture resting spring-return center at boot (average ~20-40 ms of DMA samples)
   56:   // Call ONLY when user is not pressing the bipolar pedal at power-up, or from UI "Calibrate Center".
   57:   static void captureCenter(PedalDspState& ch, float measuredRawCenter) {
   58:     if (measuredRawCenter > 1200.0f && measuredRawCenter < 2900.0f) {
   59:       ch.rawCenter      = measuredRawCenter;
   60:       ch.emaFast        = measuredRawCenter;
   61:       ch.emaOut         = measuredRawCenter;
   62:       ch.emaInitialized = true;
   63:       ch.stable14Bit    = 8192;
   64:       ch.stable7Bit     = 64;
   65:       ch.idleTicks      = MIDI_HYST_RELOCK_TICKS;
   66:     }
   67:   }
   68: 
   69:   // Feed one 5 ms DMA block-averaged float sample (0.0f .. 4095.0f).
   70:   // Returns true if stable14Bit (for bipolar/14-bit) or stable7Bit (for 7-bit CC) changed cleanly.
   71:   static bool updateChannel(PedalDspState& ch, float blockMeanRaw, bool& outChanged14Bit, bool& outChanged7Bit) {
   72:     outChanged14Bit = false;
   73:     outChanged7Bit  = false;
   74: 
   75:     // 1. Optional unplug safety reset (ONLY if jack has an actual pull-up resistor!)
   76:     if (ch.hasUnplugPullup && blockMeanRaw >= PEDAL_UNPLUG_RAW_THRESHOLD) {
   77:       int32_t safe14 = ch.isBipolar ? 8192 : 0;
   78:       if (ch.stable14Bit != safe14) {
   79:         ch.stable14Bit  = safe14;
   80:         ch.stable7Bit   = safe14 >> 7;
   81:         outChanged14Bit = true;
   82:         outChanged7Bit  = true;
   83:       }
   84:       ch.idleTicks = MIDI_HYST_RELOCK_TICKS;
   85:       return outChanged14Bit || outChanged7Bit;
   86:     }
   87: 
   88:     // 2. Initialize dual-stage float EMA on first sample
   89:     if (!ch.emaInitialized) {
   90:       ch.emaFast        = blockMeanRaw;
   91:       ch.emaOut         = blockMeanRaw;
   92:       ch.emaInitialized = true;
   93:     }
   94: 
   95:     // 3. Adaptive asymmetric float EMA:
   96:     //    - Fast pre-filter tracks real foot velocity
   97:     //    - Motion detector smoothly blends alpha between 0.06 (parked) and 0.45 (fast bend)
   98:     ch.emaFast += 0.55f * (blockMeanRaw - ch.emaFast);
   99:     float motion = fabsf(ch.emaFast - ch.emaOut);
  100: 
  101:     float t = (motion - PEDAL_EMA_MOTION_LO_RAW) /
  102:               (PEDAL_EMA_MOTION_HI_RAW - PEDAL_EMA_MOTION_LO_RAW);
  103:     if (t < 0.0f) t = 0.0f;
  104:     if (t > 1.0f) t = 1.0f;
  105: 
  106:     float alpha = PEDAL_EMA_ALPHA_SLOW + t * (PEDAL_EMA_ALPHA_FAST - PEDAL_EMA_ALPHA_SLOW);
  107:     ch.emaOut += alpha * (blockMeanRaw - ch.emaOut);
  108: 
  109:     // 4. Map smoothed float raw value -> continuous 14-bit value (0..16383)
  110:     int32_t target14 = ch.isBipolar ? mapBipolar14Bit(ch, ch.emaOut)
  111:                                     : mapUnipolar14Bit(ch, ch.emaOut);
  112: 
  113:     // 5. Velocity-gated dynamic breakout hysteresis (8 parked / 3 moving)
  114:     //    WITH exact snap-to-endpoints and snap-to-center (8192)
  115:     bool snapPoint = (target14 == 0) || (target14 == 16383) ||
  116:                      (ch.isBipolar && target14 == 8192);
  117: 
  ... (491 middle lines omitted in --sliced mode) ...
  609:         PedalDspProcessor::captureCenter(_pb1, static_cast<float>(cA));
  610:         PedalDspProcessor::captureCenter(_pb2, static_cast<float>(cB));
  611: 
  612:         _unpluggedA = _pb1.hasUnplugPullup && (cA >= static_cast<int>(PEDAL_UNPLUG_RAW_THRESHOLD));
  613:         _unpluggedB = _pb2.hasUnplugPullup && (cB >= static_cast<int>(PEDAL_UNPLUG_RAW_THRESHOLD));
  614:         _unpluggedC = _pb3.hasUnplugPullup && (cC >= static_cast<int>(PEDAL_UNPLUG_RAW_THRESHOLD));
  615:     }
  616: 
  617:     void triggerSystemRecovery() {
  618:         _recoveryFrames = 50;
  619:     }
  620: 
  621:     void resetToCenter() {
  622:         _calA = CENTER_MIDI_VAL;
  623:         _calB = CENTER_MIDI_VAL;
  624:         _calC = CENTER_MIDI_VAL;
  625:         _pb1.stable14Bit = CENTER_MIDI_VAL;
  626:         _pb2.stable14Bit = CENTER_MIDI_VAL;
  627:         _pb3.stable14Bit = CENTER_MIDI_VAL;
  628:         _pb1.idleTicks = MIDI_HYST_RELOCK_TICKS;
  629:         _pb2.idleTicks = MIDI_HYST_RELOCK_TICKS;
  630:         _pb3.idleTicks = MIDI_HYST_RELOCK_TICKS;
  631:         _lastMidiA = CENTER_MIDI_VAL;
  632:         _lastMidiB = CENTER_MIDI_VAL;
  633:         _lastMidiC = CENTER_MIDI_VAL;
  634:     }
  635: 
  636:     // Legacy compatibility wrapper routing integer samples through the float DSP pipeline
  637:     void process(int rawA, int rawB, int rawC, int rPar1, int rPar2, int rPar3, int rPar4, int rPar5, bool isVolumeMode, bool invertPB3) {
  638:         const float rawPars[5] = {
  639:             static_cast<float>(rPar1),
  640:             static_cast<float>(rPar2),
  641:             static_cast<float>(rPar3),
  642:             static_cast<float>(rPar4),
  643:             static_cast<float>(rPar5)
  644:         };
  645:         processFloat(static_cast<float>(rawA), static_cast<float>(rawB), static_cast<float>(rawC), rawPars, isVolumeMode, invertPB3);
  646:     }
  647: 
  648:     int getCalA() const { return _calA; }
  649:     int getCalB() const { return _calB; }
  650:     int getCalC() const { return _calC; }
  651:     int getCalPar(int index) const { return (index >= 0 && index < 5) ? _calPar[index] : 0; }
  652: 
  653:     bool hasChangedA() const { return _changedA; }
  654:     bool hasChangedB() const { return _changedB; }
  655:     bool hasChangedC() const { return _changedC; }
  656:     bool hasChangedPar(int index) const { return (index >= 0 && index < 5) ? _changedPar[index] : false; }
  657: 
  658:     bool isUnpluggedA() const { return _unpluggedA; }
  659:     bool isUnpluggedB() const { return _unpluggedB; }
  660:     bool isUnpluggedC() const { return _unpluggedC; }
  661: 
  662:     void updateLastMidiA() { _lastMidiA = _calA; }
  663:     void updateLastMidiB() { _lastMidiB = _calB; }
  664:     void updateLastMidiC() { _lastMidiC = _calC; }
  665:     void updateLastMidiPar(int index) { if (index >= 0 && index < 5) _lastMidiPar[index] = _calPar[index]; }
  666: 
  667:     int getLastMidiA() const { return _lastMidiA; }
  668:     int getLastMidiB() const { return _lastMidiB; }
  669:     int getLastMidiC() const { return _lastMidiC; }
  670:     int getLastMidiPar(int index) const { return (index >= 0 && index < 5) ? _lastMidiPar[index] : 0; }
  671: };
```

### `src/core/RoutingConfig.h` (20282 bytes, 511 lines)
```cpp
    1: #pragma once
    2: 
    3: #include <stdint.h>
    4: #include <stdio.h>
    5: #include <string.h>
    6: #include <type_traits>
    7: 
    8: // ============================================================================
    9: // Modular FX Routing Contract (Pitch Hub + Movable Blocks + Hub Couplings)
   10: //
   11: // Value 0 for every enum & flag byte represents the baseline boot topology:
   12: // - Swell defaults to PRE_FX_INPUT (Before Pitch Engine).
   13: // - FxRoutingState remains an 8-byte trivially-copyable POD struct so
   14: //   DSPCoreState double-buffer alignment and NVS storage size stay intact.
   15: // ============================================================================
   16: 
   17: enum class SwellPosition : uint8_t {
   18:   PRE_FX_INPUT = 0,  // Default: Before Pitch Engine (inBuf; raw input drives envBuf)
   19:   POST_FREEZE  = 1,  // Pre-Hub after Freeze (delayIn)
   20:   PITCH_VOICES = 2,  // Pitch Hub voices only (gates shifted voices; dryBuf keeps attack)
   21:   POST_MIXDOWN = 3   // Post-Mixdown Master VCA after soft-limiter
   22: };
   23: 
   24: enum class FreezeRouteMode : uint8_t {
   25:   POST_SYNTH_SERIAL = 0,  // Default: Serial after Synth, feeds Pitch Hub (delayIn)
   26:   PRE_SYNTH_SERIAL  = 1,  // Serial before Synth, feeds Pitch Hub
   27:   PARALLEL_DRONE    = 2,  // Pre-Hub unshifted capture; plays direct to SUM/MIX
   28:   POST_HUB_DRONE    = 3   // Post-Hub shifted capture (w1+w2); plays direct to SUM/MIX
   29: };
   30: 
   31: enum class SynthPosition : uint8_t {
   32:   PRE_FREEZE         = 0,  // Default: First pre-hub serial audio FX on inBuf
   33:   POST_FREEZE        = 1,  // Pre-Hub after Freeze on delayIn
   34:   POST_WHAMMY_VOICE  = 2,  // Post-Whammy voice tap (w1Buf)
   35:   POST_HARMONY_VOICE = 3   // Post-Harmony voice tap (w2Buf)
   36: };
   37: 
   38: enum class PadSourceTap : uint8_t {
   39:   WHAMMY_W1    = 0,  // Default: Filters w1Buf (Primary Pitch voice)
   40:   CLEAN_DRY    = 1,  // Filters latency-aligned dryBuf
   41:   HARMONY_W2   = 2,  // Filters w2Buf (Harmony voice)
   42:   FREEZE_DRONE = 3   // Filters fzOutBuf (Freeze / Drone loop)
   43: };
   44: 
   45: enum class PadEnvScope : uint8_t {
   46:   GLOBAL_INBUF    = 0,  // Default: Gates inBuf pre-Freeze
   47:   PAD_BRANCH_ONLY = 1   // Gates Pad branch only without dulling dry/whammy attack
   48: };
   49: 
   50: enum class VibratoTarget : uint8_t {
   51:   WHAMMY_ONLY        = 0,  // Default: Modulates primary Whammy voice (spd1)
   52:   GLOBAL_PITCH_BUS   = 1,  // Modulates WH + HR + CH + FB
   53:   HARMONY_ONLY       = 2,  // Modulates Harmony voice (spd2)
   54:   WHAMMY_AND_HARMONY = 3,  // Modulates WH + HR (leaves CH & FB unmodulated)
   55:   CHORUS_ONLY        = 4   // Modulates Chorus tap (spd3) only
   56: };
   57: 
   58: enum class ChorusOutputMode : uint8_t {
   59:   SHARED_DIFFUSER = 0,  // Default: Shares 1024-smp all-pass diffuser with Pad
   60:   DIRECT_MIXDOWN  = 1   // Routes w3Buf directly to mixdown, bypassing shared diffuser
   61: };
   62: 
   63: enum class FeedbackSourceTap : uint8_t {
   64:   PITCH_HUB    = 0,  // Default: Pitch Hub taps w4/w5 (auto-uses serial Freeze when active)
   65:   CLEAN_DRY    = 1,  // Unshifted latency-aligned clean dry guitar
   66:   FREEZE_DRONE = 2   // Sustained Freeze / Drone loop (fzOutBuf)
   67: };
   68: 
   69: // 7-bit bitfield stored in FxRoutingState::routingFlags and transmitted via CC 31
   70: namespace RoutingFlags {
   71:   static constexpr uint8_t FB_SOURCE_MASK          = 0x03u; // bits 0..1: FeedbackSourceTap (0..2)
   72:   static constexpr uint8_t WH_LOCK_BENDER          = 0x04u; // bit 2: Lock w1Buf at root/Capo (pedal bends HR)
   73:   static constexpr uint8_t HR_DECOUPLE_BEND        = 0x08u; // bit 3: Harmony ignores Whammy expression bends
   74:   static constexpr uint8_t CH_DECOUPLE_BEND        = 0x10u; // bit 4: Chorus ignores Whammy expression bends
   75:   static constexpr uint8_t FB_DECOUPLE_BEND        = 0x20u; // bit 5: Feedback ignores Whammy expression bends
   76:   static constexpr uint8_t CP_PRIMARY_HARMONY_ONLY = 0x40u; // bit 6: Capo shifts WH+HR only (CH+FB untransposed)
   77:   static constexpr uint8_t VALID_7BIT_MASK         = 0x7Fu;
   78: }
   79: 
   80: // BLE-MIDI & USB-MIDI CC numbers reserved for Modular FX Routing
   81: namespace RoutingMidiCC {
   82:   static constexpr uint8_t SWELL_POS   = 20;
   83:   static constexpr uint8_t FREEZE_MODE = 21;
   84:   static constexpr uint8_t SYNTH_POS   = 22;
   85:   static constexpr uint8_t PAD_ROUTE   = 23;
   86:   static constexpr uint8_t VIB_TARGET  = 29;
   87:   static constexpr uint8_t CHORUS_OUT  = 30;
   88:   static constexpr uint8_t HUB_FLAGS   = 31;
   89: }
   90: 
   91: // Fixed 8-byte POD struct embedded inside DSPCoreState
   92: struct FxRoutingState {
   93:   uint8_t swellPos;      // SwellPosition (0..3)
   94:   uint8_t freezeMode;    // FreezeRouteMode (0..3)
   95:   uint8_t synthPos;      // SynthPosition (0..3)
   96:   uint8_t padSource;     // PadSourceTap (0..3)
   97:   uint8_t padEnvScope;   // PadEnvScope (0..1)
   98:   uint8_t vibTarget;     // VibratoTarget (0..4)
   99:   uint8_t chorusOut;     // ChorusOutputMode (0..1)
  100:   uint8_t routingFlags;  // RoutingFlags 7-bit mask (CC 31)
  101: };
  102: 
  103: static_assert(sizeof(FxRoutingState) == 8,
  104:               "FxRoutingState must remain 8 bytes to preserve DSPCoreState alignment");
  105: static_assert(std::is_trivially_copyable<FxRoutingState>::value,
  106:               "FxRoutingState must be trivially copyable for double-buffered DSPCoreState");
  107: 
  108: inline FxRoutingState makeDefaultFxRouting() {
  109:   FxRoutingState r = {0, 0, 0, 0, 0, 0, 0, 0};
  110:   return r;
  111: }
  112: 
  113: inline uint8_t sanitizeRoutingFlags(uint8_t flags) {
  114:   uint8_t clean = static_cast<uint8_t>(flags & RoutingFlags::VALID_7BIT_MASK);
  115:   if ((clean & RoutingFlags::FB_SOURCE_MASK) >
  116:       static_cast<uint8_t>(FeedbackSourceTap::FREEZE_DRONE)) {
  117:     clean = static_cast<uint8_t>(clean & ~RoutingFlags::FB_SOURCE_MASK);
  ... (331 middle lines omitted in --sliced mode) ...
  449:       const bool lck = (r.routingFlags & RoutingFlags::WH_LOCK_BENDER) != 0;
  450:       snprintf(outBuf, 8, "%s", lck ? "LCK" : "BND");
  451:       break;
  452:     }
  453:     case 8: {
  454:       const bool fix = (r.routingFlags & RoutingFlags::HR_DECOUPLE_BEND) != 0;
  455:       snprintf(outBuf, 8, "%s", fix ? "FIX" : "BND");
  456:       break;
  457:     }
  458:     case 9:
  459:     default: {
  460:       const bool sub = (r.routingFlags & RoutingFlags::CP_PRIMARY_HARMONY_ONLY) != 0;
  461:       snprintf(outBuf, 8, "%s", sub ? "W+H" : "ALL");
  462:       break;
  463:     }
  464:   }
  465: }
  466: 
  467: inline float chainSlotNormValue(int slot, const FxRoutingState& raw) {
  468:   FxRoutingState r = raw;
  469:   sanitizeFxRouting(r);
  470:   const int s = (slot % 10 + 10) % 10;
  471:   switch (s) {
  472:     case 0:
  473:       return static_cast<float>(r.swellPos) / 3.0f;
  474:     case 1:
  475:       return static_cast<float>(r.synthPos) / 3.0f;
  476:     case 2: {
  477:       // Pot order: PSY(0.0), SER(0.33), DRN(0.67), PHD(1.0)
  478:       static constexpr float kFzNorm[4] = {1.0f / 3.0f, 0.0f, 2.0f / 3.0f, 1.0f};
  479:       return kFzNorm[r.freezeMode];
  480:     }
  481:     case 3:
  482:       return static_cast<float>((r.padEnvScope << 2) | r.padSource) / 7.0f;
  483:     case 4: {
  484:       const uint8_t tap = static_cast<uint8_t>(getFeedbackSourceTap(r.routingFlags));
  485:       const uint8_t fix = (r.routingFlags & RoutingFlags::FB_DECOUPLE_BEND) ? 3u : 0u;
  486:       return static_cast<float>(fix + tap) / 5.0f;
  487:     }
  488:     case 5:
  489:       return static_cast<float>(r.vibTarget) / 4.0f;
  490:     case 6: {
  491:       const uint8_t dir = (r.chorusOut == 1u) ? 1u : 0u;
  492:       const uint8_t fix = (r.routingFlags & RoutingFlags::CH_DECOUPLE_BEND) ? 2u : 0u;
  493:       return static_cast<float>(fix + dir) / 3.0f;
  494:     }
  495:     case 7:
  496:       return (r.routingFlags & RoutingFlags::WH_LOCK_BENDER) ? 1.0f : 0.0f;
  497:     case 8:
  498:       return (r.routingFlags & RoutingFlags::HR_DECOUPLE_BEND) ? 1.0f : 0.0f;
  499:     case 9:
  500:     default:
  501:       return (r.routingFlags & RoutingFlags::CP_PRIMARY_HARMONY_ONLY) ? 1.0f : 0.0f;
  502:   }
  503: }
  504: 
  505: inline bool isChainSlotModified(int slot, const FxRoutingState& liveRaw, const FxRoutingState& draftRaw) {
  506:   char liveStr[8] = {};
  507:   char draftStr[8] = {};
  508:   formatChainSlotValue(slot, liveRaw, liveStr);
  509:   formatChainSlotValue(slot, draftRaw, draftStr);
  510:   return strcmp(liveStr, draftStr) != 0;
  511: }
```

