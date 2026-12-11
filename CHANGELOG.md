# MultiFX Firmware — Changelog

## [1.0.0] — 2026-12-11
### Added
- Canonical `VERSION.txt` release tracking (`-D FW_VERSION` via `scripts/pio_version.py`) and `.githooks/pre-commit` auto-versioning.
- Five-layer automation suite: USB-MSC OTA deployment (`scripts/deploy_ota.sh`), zero-hardware build/static gate (`scripts/verify_build.sh`), host-native C++ DSP/MIDI unit tests (`test/test_native/test_main.cpp`), HIL USB-MIDI soak & core-dump decoder (`scripts/hil_soak_test.py`, `scripts/decode_coredump.sh`), and KiCad-to-firmware pinout verifier (`scripts/verify_kicad_pinmap.py`).
