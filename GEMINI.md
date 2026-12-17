# GEMINI.md — MultiFX ESP32-S3 Online Audit & Project Guide

Primary repository instructions for **Google Gemini** and online chat AI auditors inspecting the `MultiFX` ESP32-S3 guitar multi-effects firmware.

## 1. Mandatory Ground-Truth Files (Read First)
Before answering any audit prompt (Stages 1 through 5) or reviewing firmware behavior, read and enforce:
1. **`AUDIT_RULES.md`** — Canonical read-only audit constraints, severity definitions (`P0-Crash`, `P1-Freeze`, `P2-Risk`), False-Positive Registry (`FP-01` through `FP-08`), §6 Core/Task/Priority/Lock Matrix, and §8 Mode A -> Mode B handoff contract.
2. **`HARDWARE_REF.md`** — Verified `LilyGO T-Display-S3` (`ESP32-S3R8`) schematic pin map, `GPIO 15` (`PWR_EN`) vs. `GPIO 38` (`TFT_BL`) power/backlight circuit, Mode 0 I2S routing, 16 MB flash partitions, and 64-byte alignment contract.
3. **`notes/HW setup multiFX.md`** — Passive 4-layer carrier PCB specification (`olekopyto/audiofx`: `+5VA` `CRE1S0505S3C` rail, self-biased `J201` input buffer, `PCM1808` I2S ADC, `GY-PCM5102` I2S DAC, and `ADC1` vs. `ADC2` control wiring).

---

## 2. Strict Target Scope & Hard Exclusions
- **Active Target Hardware ONLY:** Audit **exclusively** code compiled and executed for **`[env:lilygo-t-display-s3]`** (`-D TARGET_LILYGO`, `ESP32-S3R8`, 16 MB QIO Flash, 8 MB Octal PSRAM, `ENABLE_SERIAL_DEBUG == 0`).
- **Files & Directories to IGNORE Completely (Out of Scope):**
  - `lib/esp-dsp/**` (410 vendored Espressif DSP source/test files — out of scope per `FP-06`; only verify that `src/` callers pass non-null, properly aligned buffers—64-byte PSRAM/DMA/DSP, 16-byte static task stacks/TCBs, >=8-byte `aes3` SIMD inputs—and valid element counts into `dsps_*` / `dspi_*`).
  - `src/hardware/BananaHardware.h`, `partitions.csv`, and all `#ifdef TARGET_BANANA` / `#if !defined(TARGET_LILYGO)` branches (`FP-02`).
  - `src/system/StressTester.h` (compile-time disabled unless `ENABLE_STRESS_TESTER` is set) and inactive `#if 0` or `#if ENABLE_SERIAL_DEBUG` blocks (`ENABLE_SERIAL_DEBUG` is `0` in `src/hardware/BoardHAL.h`).
  - `Whammy_S3_MultiFX_User_Manual.pdf`, `VERSION.txt`, `CHANGELOG.md`, `scripts/**`, `test/**`, `.githooks/**`, `.vscode/**`, `include/README`, and `lib/README`.
- **Non-Live States to IGNORE Completely:**
  - **Knob / Editor Mode:** `isKnobEditMode`, `showKnobModeScreen`, `"knobEditMode"` NVS flag, and the intentional `ESP.restart()` toggle in `src/control/InputManager.h` (`FP-05`).
  - **Saving Screens:** `showSavingScreen`, `"SAVING NVS"` / `"SAVE COMPLETE"` UI banners, and the manual NVS save UI flow (`manualSaveRequested` in `src/core/main.cpp`, `src/control/InputManager.h`, `src/system/DisplayManager.h`).
  - Cosmetic UI rendering details and minor single-scalar parameter zipper noise (`FP-04`).

---

## 3. Active `TARGET_LILYGO` File Manifest (5-Stage Live-Rig Audit Map)

Only the **40 active build/source files** below (`3` config files + `37` live `src/` files) belong to the `TARGET_LILYGO` live-performance firmware:

- **Build & Partition Configuration (`3` files):** `platformio.ini` (`[env:lilygo-t-display-s3]`), `partitions_16MB.csv`, `include/tft_setup.h`
- **Stage 1 — Architecture, Task Pinning, I2S/DMA & RTOS Priorities (`4` files):**
  - `src/core/SystemBootloader.h`, `src/core/main.cpp`, `src/dsp/AudioTask.h`, `src/hardware/I2SManager.h`
- **Stage 2 — Concurrency, Lock Invariants & Cross-Core Race Conditions (`10` files):**
  - `src/core/SystemState.h`, `src/core/SystemState.cpp`, `src/core/SpinlockGuard.h`, `src/core/SystemActions.h`
  - `src/dsp/LUTTask.h`, `src/dsp/LUTManager.h`
  - `src/control/MidiRouter.h`, `src/control/MidiHandler.h`, `src/control/InputManager.h`, `src/control/PedalManager.h`
- **Stage 3 — Memory Allocation, DSP Pipeline, Alignment & SIMD Safety (`14` files):**
  - `src/dsp/AudioBufferManager.h`, `src/dsp/AudioPipeline.h`, `src/dsp/DSPEngine.h`, `src/dsp/effects/MonoPolyTracker.h`
  - `src/dsp/effects/FX_Whammy.h`, `src/dsp/effects/FX_Freeze.h`, `src/dsp/effects/FX_Feedback.h`, `src/dsp/effects/FX_Harmony.h`, `src/dsp/effects/FX_Capo.h`, `src/dsp/effects/FX_Synth.h`, `src/dsp/effects/FX_Pad.h`, `src/dsp/effects/FX_Chorus.h`, `src/dsp/effects/FX_Swell.h`, `src/dsp/effects/FX_Vibrato.h`
- **Stage 4 — Peripherals, BLE/USB Callbacks, Flash XIP Cache & Power Rails (`9` `src/` files + `include/tft_setup.h`):**
  - `include/tft_setup.h` (8-bit parallel ST7789 pin map & `TFT_BL 38`), `src/hardware/BoardHAL.h`, `src/hardware/PowerManager.h`, `src/hardware/BluetoothManager.h`, `src/hardware/USBMscManager.h`
  - `src/system/DisplayManager.h`, `src/system/FirmwareManager.h`, `src/system/SettingsManager.h`, `src/system/TelemetryManager.h`, `src/system/SerialMonitor.h`
- **Stage 5 — Final Consolidated Live-Rig Audit Report:** Deduplicate Stage 1–4 findings, filter against `FP-01` through `FP-08` and non-live exclusions, sort strictly by `P0-Crash`, `P1-Freeze`, and `P2-Risk`, and issue a `GO` / `NO-GO` Live-Gig Readiness Verdict.

---

## 4. Proof & Multi-Stage Response Protocol for Chat AIs
1. **Read-Only Mode:** Do not modify files or output full file rewrites; propose minimal drop-in C++ fixes only when requested.
2. **Exact Symbol + Verbatim Quote Citations:** Because uploaded repository files are unnumbered, cite every finding with **exact relative file path + class/function symbol + a verbatim 3–8 line C++ code quote** (never guess line numbers from memory).
3. **Respect Multi-Stage Stopping Gates:** In multi-stage audits, analyze only the current stage's scope, do not generate the final consolidated report early, and end each stage response with the exact completion sentence requested by the user's prompt.
