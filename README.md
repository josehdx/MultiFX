# MultiFX — ESP32-S3 Real-Time Guitar Multi-Effects Processor

Low-latency dual-core **ESP32-S3R8** guitar pitch-shifter and multi-effects firmware built on **PlatformIO** (`Arduino-ESP32 v4.0.0` / **ESP-IDF v6.1.1**) for the **LilyGO T-Display-S3** mounted on the 4-layer **`audiofx`** mixed-signal carrier PCB.

---

## Hardware & Real-Time Architecture (`[env:lilygo-t-display-s3]`)
- **MCU & Memory:** `ESP32-S3R8` @ 240 MHz (dual-core Xtensa LX7, 16 MB QIO Flash `partitions_16MB.csv`, 8 MB Octal PSRAM @ 80 MHz, 64-byte data/instruction cache lines).
- **Audio I/O (`Mode 0 I2S`, 32-bit Stereo Slots @ 48 kHz / 96 kHz):**
  - **Input:** Guitar TRS (`J12`) -> self-biased `J201` JFET buffer -> **TI `PCM1808`** 24-bit I2S ADC (`MCLK=GPIO 43` 384x, `BCLK=GPIO 44`, `WS=GPIO 18`, `DIN=GPIO 17`).
  - **Output:** **TI `PCM5102A`** (`GY-PCM5102`, `DOUT=GPIO 21`, internal BCK PLL) -> `SP3T` routing switch -> TRS output (`J11`).
- **Dual-Core FreeRTOS Partitioning:**
  - **Core 0 (`AudioDSPTask`, Priority 20, `IRAM_ATTR`):** Dedicated lock-free real-time I2S DMA + DSP engine (`Whammy`, `MonoPolyTracker`, `Freeze`, `Feedback`, `Harmony`, `Capo`, `Synth`, `Pad`, `Chorus`, `Swell`, `Vibrato`).
  - **Core 1 (`loopTask`, `LUTUpdateTask`, `USB_MSC_Task`, NimBLE, TinyUSB):** 8-bit parallel `ST7789` 320x170 TFT UI (`TFT_eSPI`), expression pedal/knob ADC polling (`PB1..PB3`, `PAR1`), async 16384-point PSRAM pitch LUT generation, dual-role BLE MIDI (`M-VAVE` / `NUX` / Host), USB MIDI, and TinyUSB FATFS Mass Storage (`ffat`) + OTA updates.

---

## Build & Flash (PlatformIO)

```bash
# Build active LilyGO T-Display-S3 target
pio run -e lilygo-t-display-s3

# Upload firmware over USB-C
pio run -e lilygo-t-display-s3 -t upload
```

**Target Note:** `[env:lilygo-t-display-s3]` (`-D TARGET_LILYGO`) is the active production target. `[env:bpi-leaf-s3]` (`TARGET_BANANA` / `src/hardware/BananaHardware.h`) is a legacy board configuration and is excluded from live-rig firmware audits.

---

## Repository Documentation & AI Audit Guides

| File | Purpose |
| :--- | :--- |
| **`GEMINI.md`** | Primary entrypoint for **Gemini** and online chat AI audits: mandatory reading order, hard exclusions, 40-file Stage 1–4 manifest, and citation rules. |
| **`AUDIT_RULES.md`** | Canonical live-rig QA rules, `P0-Crash` / `P1-Freeze` / `P2-Risk` definitions, False-Positive Registry (`FP-01` through `FP-06`), and §6 Task/Priority/Lock Matrix. |
| **`HARDWARE_REF.md`** | Verified `LilyGO T-Display-S3` schematic reference (`GPIO 15` `PWR_EN` vs. `GPIO 38` `TFT_BL`, pin map, 16 MB flash partitions, 64-byte SIMD alignment). |
| **`notes/HW setup multiFX.md`** | Passive KiCad hardware specification for the 4-layer `olekopyto/audiofx` carrier PCB (`PSU`, `J201` + `PCM1808`, `PCM5102A`, `PB1..PB3`, `PK1..PK5`). |
| **`CLAUDE.md`** | Project entrypoint for Claude Code and local/cloud CLI coding agents. |

---

## Firmware Version & Automation Layers
- **Firmware Release Stamp (`VERSION.txt`):** Canonical SemVer string (`1.0.1`, injected as `-D FW_VERSION` at build time via `scripts/pio_version.py` and auto-bumped on commit via `.githooks/pre-commit` + `scripts/bump_version.py`).
- **Layer 1 — Build, Logged USB-Serial Upload & USB-MSC OTA Deploy (`scripts/upload_fw.sh`, `scripts/deploy_ota.sh`, `.vscode/tasks.json`):** Uploads via USB-Serial (`logs/upload/latest.log`, optional `--monitor` -> `logs/monitor/latest.log`) or stages `firmware.bin <= 4 MB` onto the `ffat` USB MSC drive (`logs/deploy_ota/latest.log`), preserving `nvs`.
- **Layer 2 — Zero-Hardware Build & Static Gate (`scripts/verify_build.sh`):** Verifies `VERSION.txt` sync, Python/Bash syntax, `pio run -e lilygo-t-display-s3`, `compile_commands.json`, and `cppcheck` on `src/`.
- **Layer 3 — Host-Native DSP & MIDI Unit Tests (`pio test -e native`, `test/test_native/test_main.cpp`):** Runs pitch LUT, battery curve, MIDI CC routing, ring-buffer wrap, and `NaN`/`Inf` safety checks natively on macOS.
- **Layer 4 — HIL USB-MIDI Soak & Core-Dump Decoder (`scripts/hil_soak_test.py`, `scripts/decode_coredump.sh`, `[env:lilygo-stress-test]`):** Drives automated USB-MIDI sweeps while asserting zero `audioUnderflows`/`phaseTears`/`>160k` DSP cycles and decodes `0xFF0000` panic core dumps.
- **Layer 5 — KiCad-to-Firmware Pin Verifier (`scripts/verify_kicad_pinmap.py`):** Cross-checks `olekopyto/audiofx` PCB nets and `HARDWARE_REF.md` against `BoardHAL.h`, `PowerManager.h`, and `include/tft_setup.h`.
