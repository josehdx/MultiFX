# MultiFX (ESP32-S3 / PlatformIO) — AI Auditor & Coding Agent Guide

## Active Build Target & Scope
- **Primary Hardware:** LilyGO T-Display-S3 (`[env:lilygo-t-display-s3]`, `-D TARGET_LILYGO`, 16 MB QIO Flash `partitions_16MB.csv`, 8 MB Octal PSRAM, `include/tft_setup.h`) on the 4-layer `olekopyto/audiofx` carrier PCB (`PCM1808` ADC + `GY-PCM5102` DAC).
- **Ignored Files:** `[env:bpi-leaf-s3]`, `TARGET_BANANA`, `src/hardware/BananaHardware.h`, `partitions.csv`, disabled `src/system/StressTester.h`, `scripts/**`, `test/**`, and third-party `lib/esp-dsp/**` internals (`FP-06`).
- **Firmware Version & Automation:** Canonical version lives in `VERSION.txt` (injected as `-D FW_VERSION` via `scripts/pio_version.py`; auto-bumped on commit via `scripts/bump_version.py` + `.githooks/pre-commit`; verified via `./scripts/verify_build.sh`).
- **Ignored Non-Live States:** Knob/Editor mode (`isKnobEditMode`, `showKnobModeScreen`, `ESP.restart()`), Saving screens (`showSavingScreen`, `manualSaveRequested`), cosmetic UI, and `#if 0` / `#if ENABLE_SERIAL_DEBUG` (`0`) blocks.
- **Audit Mode:** Strictly read-only during QA audits; cite exact relative file path + symbol + verbatim 3–8 line code quote.

## Canonical Firmware Audit Rules & Hardware Reference
Always load and enforce these project references before auditing or reviewing firmware changes:

@GEMINI.md
@AUDIT_RULES.md
@HARDWARE_REF.md
