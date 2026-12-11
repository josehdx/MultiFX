# MultiFX (ESP32-S3 / PlatformIO) — Claude Code Project Guide

## Active Build Target
- **Primary Hardware:** LilyGO T-Display-S3 (`[env:lilygo-t-display-s3]`, `-D TARGET_LILYGO`, 16 MB QIO Flash, 8 MB Octal PSRAM)
- **Ignored Scope:** `[env:bpi-leaf-s3]`, `TARGET_BANANA`, `src/hardware/BananaHardware.h`, and third-party `lib/esp-dsp/` internals

## Canonical Firmware Audit Rules & Hardware Reference
Always load and enforce both files before auditing or reviewing any firmware changes:

@AUDIT_RULES.md
@HARDWARE_REF.md
