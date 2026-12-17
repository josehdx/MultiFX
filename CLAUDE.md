# MultiFX (ESP32-S3 / PlatformIO) — Claude Code Agent Guide

## Workflow & Verification (Claude Code / CLI)
- **Active Build Target:** LilyGO T-Display-S3 (`[env:lilygo-t-display-s3]`, `-D TARGET_LILYGO`, 16 MB QIO Flash `partitions_16MB.csv`, 8 MB Octal PSRAM, `include/tft_setup.h`) on the 4-layer `olekopyto/audiofx` carrier PCB (`PCM1808` ADC + `GY-PCM5102` DAC).
- **Build & Static Gate:** Run `./scripts/verify_build.sh` (or `./scripts/verify_build.sh --quick --no-log` for doc/script changes) and `pio run -e lilygo-t-display-s3` before committing.
- **Firmware Version Automation:** Canonical version lives in `VERSION.txt` (injected as `-D FW_VERSION` via `scripts/pio_version.py`; auto-bumped on commit via `scripts/bump_version.py` + `.githooks/pre-commit`).
- **Audit Mode:** Strictly read-only during QA audits. Enforce `FP-01` through `FP-08`, §6 Core/Lock Matrix (including Core 0 NimBLE override), §7 exclusions, and §8 disproof-first verification from `AUDIT_RULES.md`.

## Canonical Ground-Truth Imports
Always load and enforce these project references before auditing or modifying firmware:

@AGENTS.md
@GEMINI.md
@AUDIT_RULES.md
@HARDWARE_REF.md
@notes/HW setup multiFX.md
