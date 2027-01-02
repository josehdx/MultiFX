# MultiFX Firmware — Changelog

## [1.0.15] — 2027-01-02
### Changed
- Automated pre-commit firmware bump covering `AI_SNAPSHOT.md`, `src/core/ChainEditorUI.h`, `src/core/SystemActions.h`, `src/dsp/AudioPipeline.h`, `src/dsp/effects/FX_Pad.h`, `src/system/DisplayManager.h` (+1 more).

## [1.0.14] — 2027-01-02
### Changed
- Automated pre-commit firmware bump covering `AI_SNAPSHOT.md`, `src/control/InputManager.h`, `src/control/MidiHandler.h`, `src/control/MidiRouter.h`, `src/core/ChainEditorUI.h`, `src/core/RoutingConfig.h` (+9 more).

## [1.0.13] — 2027-01-01
### Changed
- Automated pre-commit firmware bump covering `AI_SNAPSHOT.md`, `src/control/InputManager.h`, `src/control/MidiHandler.h`, `src/control/MidiRouter.h`, `src/core/RoutingConfig.h`, `src/core/SystemActions.h` (+9 more).

## [1.0.12] — 2027-01-01
### Changed
- Automated pre-commit firmware bump covering `AI_SNAPSHOT.md`, `src/control/InputManager.h`, `src/control/MidiHandler.h`, `src/control/MidiRouter.h`, `src/dsp/AudioPipeline.h`, `src/dsp/DSPEngine.h` (+7 more).

## [1.0.11] — 2027-01-01
### Changed
- Automated pre-commit firmware bump covering `.snapshotignore`, `AI_SNAPSHOT.md`, `src/control/InputManager.h`, `src/control/MidiHandler.h`, `src/control/MidiRouter.h`, `src/core/RoutingConfig.h` (+10 more).

## [1.0.10] — 2026-12-27
### Changed
- Automated pre-commit firmware bump covering `.vscode/settings.json`, `AI_SNAPSHOT.md`, `src/control/Config.h`, `src/control/PedalManager.h`.

## [1.0.9] — 2026-12-26
### Changed
- Automated pre-commit firmware bump covering `AI_SNAPSHOT.md`, `src/control/AdcDmaSampler.h`, `src/control/Config.h`, `src/control/InputManager.h`, `src/control/PedalManager.h`, `src/core/SystemActions.h` (+2 more).

## [1.0.8] — 2026-12-26
### Changed
- Automated pre-commit firmware bump covering `AI_SNAPSHOT.md`, `src/control/AdcDmaSampler.h`, `src/control/Config.h`, `src/control/InputManager.h`, `src/control/PedalManager.h`, `src/core/SystemActions.h` (+2 more).

## [1.0.7] — 2026-12-17
### Changed
- Automated pre-commit firmware bump covering `AGENTS.md`, `AI_SNAPSHOT.md`, `AUDIT_RULES.md`, `CLAUDE.md`, `GEMINI.md`, `HARDWARE_REF.md` (+4 more).

## [1.0.6] — 2026-12-15
### Changed
- Automated pre-commit firmware bump covering `AI_SNAPSHOT.md`, `scripts/__pycache__/bump_version.cpython-314.pyc`, `scripts/__pycache__/hil_soak_test.cpython-314.pyc`, `scripts/__pycache__/pio_version.cpython-314.pyc`, `scripts/__pycache__/verify_kicad_pinmap.cpython-314.pyc`.

## [1.0.5] — 2026-12-14
### Changed
- Automated pre-commit firmware bump covering `AI_SNAPSHOT.md`.

## [1.0.4] — 2026-12-14
### Changed
- Automated pre-commit firmware bump covering `.gitignore`, `build.log`.

## [1.0.3] — 2026-12-13
### Changed
- Automated pre-commit firmware bump covering `AUDIT_RULES.md`, `HARDWARE_REF.md`, `build.log`, `src/core/SystemActions.h`, `src/core/SystemBootloader.h`, `src/core/SystemState.cpp` (+7 more).

## [1.0.2] — 2026-12-13
### Changed
- Automated pre-commit firmware bump covering `build.log`, `src/control/MidiHandler.h`, `src/control/MidiRouter.h`, `src/core/SystemActions.h`, `src/core/SystemBootloader.h`, `src/core/SystemState.cpp` (+11 more).

## [1.0.1] — 2026-12-11
### Changed
- Automated pre-commit firmware bump covering `.gitignore`, `.vscode/tasks.json`, `logs/verify_build/verify_build_20261211_184624.log`, `platformio.ini`, `scripts/__pycache__/bump_version.cpython-314.pyc`, `scripts/__pycache__/hil_soak_test.cpython-314.pyc` (+25 more).

## [1.0.0] — 2026-12-11
### Added
- Canonical `VERSION.txt` release tracking (`-D FW_VERSION` via `scripts/pio_version.py`) and `.githooks/pre-commit` auto-versioning.
- Five-layer automation suite: USB-MSC OTA deployment (`scripts/deploy_ota.sh`), zero-hardware build/static gate (`scripts/verify_build.sh`), host-native C++ DSP/MIDI unit tests (`test/test_native/test_main.cpp`), HIL USB-MIDI soak & core-dump decoder (`scripts/hil_soak_test.py`, `scripts/decode_coredump.sh`), and KiCad-to-firmware pinout verifier (`scripts/verify_kicad_pinmap.py`).
