# AGENTS.md — MultiFX ESP32-S3 Universal AI Agent & Audit Entrypoint

Single-source-of-truth project entrypoint for coding and audit agents (**Claude Code**, **Codex**, **Cursor**, **Aider**, **Gemini**, and local LLM runners such as `qwen3.5-9b-mlx`).

## 1. Mandatory Ground-Truth References (Read Before Acting)
Do **not** duplicate or override hardware/concurrency rules elsewhere—always enforce these canonical files directly:
1. **`AUDIT_RULES.md`** — Read-only QA constraints, `P0-Crash` / `P1-Freeze` / `P2-Risk` severities, False-Positive Registry (`FP-01` through `FP-08`), §6 Core/Task/Priority/Lock Matrix, §7 active vs. excluded file scope, and §8 Mode A -> Mode B disproof-first contract.
2. **`HARDWARE_REF.md`** — Verified LilyGO T-Display-S3 (`ESP32-S3R8`) pin map, `GPIO 15` (`PWR_EN`) vs. `GPIO 38` (`TFT_BL`) power/backlight circuit, Mode 0 I2S routing, 16 MB flash partitions, and 64B/16B/8B alignment tiers.
3. **`notes/HW setup multiFX.md`** — 4-layer `olekopyto/audiofx` carrier PCB analog front-end (`+5VA` rail, `J201` buffer, `PCM1808` ADC, `GY-PCM5102` DAC, `ADC1` vs. `ADC2` controls).
4. **`GEMINI.md`** — 40-file Stage 1–5 audit map and stopping-gate protocol for online multi-stage chat audits.

## 2. Active Target & Hard Boundaries
- **Target Hardware ONLY:** `[env:lilygo-t-display-s3]` (`-D TARGET_LILYGO`, `ESP32-S3R8`, `ENABLE_SERIAL_DEBUG == 0`).
- **Core Pinning Note (`FP-08`):** Precompiled Arduino-ESP32 `sdkconfig.h` pins **NimBLE Host & Controller to Core 0** alongside `AudioDSPTask` (Priority 20, `IRAM_ATTR`), overriding the `CONFIG_BT_*_PINNED_TO_CORE=1` build flags in `platformio.ini`. `loopTask`, `LUTUpdateTask`, `USB_MSC_Task`, and TinyUSB run on **Core 1**.
- **Out-of-Scope Files & States:** Ignore `lib/esp-dsp/**`, `src/hardware/BananaHardware.h`, `partitions.csv`, `TARGET_BANANA`, disabled `src/system/StressTester.h`, Knob/Editor mode (`isKnobEditMode`), Saving screens (`showSavingScreen`, `manualSaveRequested`), `#if 0` / `#if ENABLE_SERIAL_DEBUG` blocks, and non-firmware repo files listed in `AUDIT_RULES.md` §7.

## 3. Build, Test & Citation Rules
- **Verify Changes:** `./scripts/verify_build.sh --quick --no-log` (docs/scripts/pinmap/native tests) or `./scripts/verify_build.sh` (full PlatformIO `lilygo-t-display-s3` build + `cppcheck`).
- **Version Sync:** Never manually break the `VERSION.txt` <-> `README.md` SemVer stamp (`scripts/bump_version.py --verify-sync`).
- **Audit Citations:**
  - Unnumbered repo reads (chat / IDE / CLI): cite exact **relative file path + class/function symbol + verbatim 3–8 line code quote**.
  - Numbered AST slices (`L0001:` local runners): cite exact **`file:Lstart-Lend` + verbatim code quote**.
