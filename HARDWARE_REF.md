# MultiFX Hardware & Library Reference (LilyGO T-Display-S3)

Verified against `T_Display_S3.pdf` (`T_Display_S3.SchDoc`, dated `4/29/2024`, `U2 = ESP32_S3R8`) and `platformio.ini` (`[env:lilygo-t-display-s3]`).
Use this file alongside `AUDIT_RULES.md` to catch real hardware, power-rail, pin-sharing, and ESP-IDF v6.1.1 API bugs without false positives.

---

## 1. SoC, Memory & Reserved Pins (`U2 = ESP32_S3R8`, `U3 = W25Q128JV`)
- **MCU:** `ESP32-S3R8` (240 MHz dual-core Xtensa LX7, 40 MHz crystal `U1`, 8 MB integrated Octal PSRAM @ 80 MHz, `qio_opi`).
- **Flash:** `U3` = `W25Q128JV` (16 MB QIO Flash @ 80 MHz) wired to `SPICS0`, `SPICLK`, `SPID`, `SPIQ`, `SPIWP`, `SPIHD` (`GPIO 26–32`) on `VDD_SDIO`.
- **Reserved / Do-Not-Use Pins (`GPIO 26–37`):** `GPIO 26–32` drive QIO Flash (`U3`); `GPIO 33–37` (pins 38–42) are reserved for internal Octal PSRAM (marked NC on `U2`). Never assign `GPIO 26–37` in firmware.
- **Strapping Pins:** `GPIO 0` (Boot mode, `S2` + `R1 10K` pull-up), `GPIO 3` (JTAG signal source; used as `par1` ADC1 input on `P2-9`), `GPIO 45` (`ESP_LCD_D4`), `GPIO 46` (`ESP_LCD_D5`).

---

## 2. Power Entry, Battery Switching & `GPIO 15` (`PWR_EN`) — CRITICAL
- **Always-On Logic Rail (`VDD3V3`):**
  - USB Type-C (`U5` `VBUS`) feeds `+5V` through Schottky diode `D3` (`1N5819`).
  - Battery (`P3` -> `R10` 5V/2A fuse -> `VBAT` 3.7–4.2 V) feeds `+5V` through P-MOSFET `Q4` (`SI2307`, auto-cut off when `VBUS` is present via `R14 100K`).
  - Charger `U6` (`TP4065`, `R13 = 2K`, `IBAT = 580 mA`, `LED1` Red on `CHRG`) charges `VBAT` from `VBUS`.
  - LDO `U7` (`AP2112K-3.3V` / `RT9013`, 600 mA) regulates `+5V` -> **`VDD3V3`** (always powers `ESP32_S3R8` and ST7789 logic on `CN1` pin 2).
- **Switched `V3V` & `BAT` Rail (`GPIO 15` = `PWR_EN`):**
  - Schematic note verbatim: **`Battery power must set IO15 to HIGH`**.
  - `VBUS` (`D1` `1N4148`) OR `PWR_EN` (`GPIO 15` via `D2` `1N4148` -> `R5 10K`) drives NPN `Q1` (`PMBT3904`), which pulls down the gates of two P-MOSFETs:
    - **`Q3` (`SI2301`):** switches `VDD3V3` -> **`V3V`** (powers LCD backlight driver `U4` `AW9364DNR` `VIN`, LCD connector `CN1` pin 20 `V3V`, and green power `LED8`).
    - **`Q2` (`SI2301`):** switches `VBAT` -> **`BAT`** (feeds the battery ADC divider `R2`/`R4`).
  - **Firmware Audit Implications:**
    1. **On USB (`VBUS` present):** `D1` holds `Q1` ON continuously regardless of `GPIO 15`. Calling `digitalWrite(15, LOW)` does **NOT** shut off `V3V` or blank the backlight—only **`GPIO 38` (`ESP_LCD_BLK` -> `U4` `AW9364DNR` `EN` pin 2)** turns off the backlight on both USB and battery.
    2. **On Battery (`VBUS` absent):** Setting `GPIO 15 LOW` cuts both `V3V` (LCD `CN1` pin 20 + `U4` backlight) and `BAT` (`BAT_ADC` on `GPIO 4` drops to 0 V). When `GPIO 15` returns `HIGH`, verify whether the ST7789 panel needs re-initialization or backlight re-enable (`GPIO 38`).

---

## 3. Complete T-Display-S3 Pin Map vs. MultiFX Assignment

| GPIO | Schematic Net & On-Board Circuit (`T_Display_S3.pdf`) | Header / Conn | MultiFX Assignment (`TARGET_LILYGO`) | Audit / Conflict Notes |
| :--- | :--- | :--- | :--- | :--- |
| **0** | `GPIO0`, `S2` BOOT button + `R1 10K` pull-up to `VDD3V3` | On-board | `BOOT_SENSE_PIN` (`INPUT_PULLUP`) | Strapping pin; active-LOW button. |
| **1** | `GPIO1` (`ADC1_CH0`) | `P2-11` | `pb1` (`analogRead(1)` / `ADC_CHANNEL_0`) | Safe ADC1 input. |
| **2** | `GPIO2` (`ADC1_CH1`) | `P2-10` | `pb2` (`analogRead(2)` / `ADC_CHANNEL_1`) | Safe ADC1 input. |
| **3** | `GPIO3` (`ADC1_CH2`, strapping pin) | `P2-9` | `par1` (`analogRead(3)` / `ADC_CHANNEL_2`) | Safe ADC1 input (default eFuses). |
| **4** | `BAT_ADC` (`ADC1_CH3`): `BAT` -> `R2 100K 1%` / `R4 100K 1%` + `C13 10nF` -> `GND` | On-board | Battery sense (`analogRead(4)` / `ADC_CHANNEL_3`) | Exact 2:1 divider; reads 0 V on battery if `GPIO 15` is `LOW`. |
| **5–9** | `ESP_LCD_RES` (5), `CS` (6), `D/C` (7), `WR` (8), `RD` (9) | `CN1` 5–9 | `TFT_eSPI` parallel control (`tft_setup.h`) | Matches schematic 100%. |
| **10** | `GPIO10` (`ADC1_CH9`) | `P2-8` | `pb3` (`analogRead(10)` / `ADC_CHANNEL_9`) | Safe ADC1 input. |
| **11–13** | `GPIO11`, `GPIO12`, `GPIO13` (`ADC2_CH0..2`) | `P2-7..5` | Unused in `TARGET_LILYGO` (`PK2..PK4` pots on `audiofx` PCB) | **`ADC2` pins** (cannot be added to `ADC1`-only `adc_continuous` DMA; inactive while Wi-Fi/BT active). |
| **14** | `KEY`, `S3` user button + `R3 100K` pull-up + `C14 100nF` | On-board | `BLE_TOGGLE_PIN` (`INPUT_PULLUP`) | Active-LOW hardware-debounced button. |
| **15** | `PWR_EN` (`XTAL_32K_P`) -> `D2` -> `Q1` -> `Q2`/`Q3` | On-board | `pinMode(15, OUTPUT)` / `HIGH` (`main.cpp`, `DisplayManager.h`) | Held `HIGH` so `V3V` and `BAT_ADC` stay powered; `SystemActions.h` toggles only `GPIO 38` (`TFT_BL`). |
| **16** | `ESP_TP_INT` + **`RINT 100K` pull-up** to `VDD3V3` | `P1-5`, `CN1-29` | Unused in `TARGET_LILYGO` (`PK5` pot on `audiofx` PCB) | **`ADC2_CH5`** + on-board `100 kOhm` `RINT` pull-up & optional touch INT. |
| **17** | `II2C_SCL` + **`RIIC 10K` pull-up** to `VDD3V3` | `P1-7`, `CN1-27` | **I2S `DIN`** (external ADC -> ESP32) | 10 kOhm on-board pull-up present; **collides if Touch LCD variant is fitted**. |
| **18** | `II2C_SDA` + **`RIID 10K` pull-up** to `VDD3V3` | `P1-8`, `CN1-28` | **I2S `WS`** (ESP32 -> ADC/DAC) | 10 kOhm on-board pull-up present; **collides if Touch LCD variant is fitted**. |
| **19–20** | `ESP_USB_DM` (19), `ESP_USB_DP` (20) | `U5` USB-C | Native TinyUSB (`ARDUINO_USB_MODE=0`, CDC/MIDI/MSC) | Dedicated USB D-/D+. |
| **21** | `ESP_TP_RESET` | `P1-6`, `CN1-26` | **I2S `DOUT`** (ESP32 -> PCM5102A DAC) | Free on non-touch LCD; **collides if Touch LCD variant is fitted**. |
| **26–37** | Internal QIO Flash (`U3`) & Octal PSRAM | Internal | Unused | **Reserved — never touch.** |
| **38** | `ESP_LCD_BLK` -> `U4` (`AW9364DNR`) `EN` pin 2 | On-board | `TFT_BL` (`DisplayManager::begin()`, `include/tft_setup.h`) | True backlight enable on both USB and battery. |
| **39–42, 45–48** | `ESP_LCD_D0..D3` (39–42), `D4..D7` (45–48) | `CN1` 11–18 | `TFT_eSPI` 8-bit parallel bus (`tft_setup.h`) | Matches schematic 100%. |
| **43** | `U0TXD` | `P1-10`, `CNC-3` | **I2S `MCLK`** (`BoardHAL.h` `init()`/`getI2SConfig()`, `PowerManager.h` `getI2SConfig()`) | `BoardHAL::init()` calls `Serial0.end()`; any `Serial0` init/write conflicts with `MCLK` (keep `CNC` JST unplugged). |
| **44** | `U0RXD` | `P1-9`, `CNC-4` | **I2S `BCLK`** (`BoardHAL.h` `init()`/`getI2SConfig()`, `PowerManager.h` `getI2SConfig()`) | Same UART0/`CNC` sharing as GPIO 43. |

---

## 4. External Audio Front-End & Pinned Software Stack
- **Carrier PCB & Analog Front-End (`notes/HW setup multiFX.md`, `olekopyto/audiofx` 4-layer PCB):**
  - **Analog Rail (`PSU`):** `PS1` (`CRE1S0505S3C`) + `L1`/`L2` (`4.7 uH`) generates `+5VA` (note: `L1.1` is wired to `+3.3V` instead of `+5V`, and `-VIN`/`-VOUT` tie to `GND`).
  - **Input & ADC (`Input`):** `J12` TRS Tip -> `R8` (`10 kOhm`) -> `R9` (`100 kOhm`) + `C20` (`1 nF`) -> `C1` (`47 nF`) -> self-biased `Q1` (`J201`, `R2 1 MOhm` to `GND`, `R1 10 kOhm` source load) -> `C2` (`100 nF`) -> `M1` (`PCM1808` `LIN`, 24-bit I2S slave; `DIN` on `GPIO 17`, `MCLK` 384x via `33 Ohm` `R12` on `GPIO 43`, `BCLK` via `33 Ohm` `R10` on `GPIO 44`, `WS` on `GPIO 18`).
  - **DAC & Output (`Output`):** `GY-PCM5102` (`J1`, `XSMT` tied to `3V3`, `DOUT` on `GPIO 21`, `BCLK` via `33 Ohm` `R11` on `GPIO 44`, `WS` on `GPIO 18`) -> `J5` post-filter (`470 Ohm + 2.2 nF` on module) -> `SW1` (`SP3T`) -> `J11` TRS jack.
- **Pinned Platform & Libraries (`platformio.ini` `[env:lilygo-t-display-s3]`):**
  - `pioarduino/platform-espressif32` **`61.04.00`** (Arduino-ESP32 v4.0.0 / **ESP-IDF v6.1.1**): uses `driver/i2s_std.h` (`i2s_new_channel`, `i2s_channel_init_std_mode`, `i2s_channel_register_event_callback`, `i2s_channel_enable`/`disable`/`del`), `esp_adc/adc_continuous.h`, and `esp_task_wdt_reconfigure` (`5000 ms`, `idle_core_mask = (1<<0)|(1<<1)`).
  - `Control-Surface` **`#2.1.2`** (`-D CS_USE_FREERTOS_THREAD=1`), `bodmer/TFT_eSPI` **`^2.5.43`** (8-bit parallel ST7789), `h2zero/NimBLE-Arduino` (`sdkconfig.h` sets `CONFIG_BT_NIMBLE_PINNED_TO_CORE=0` and `CONFIG_BT_CTRL_PINNED_TO_CORE=0` on Core 0, max 3 connections), and vendored `lib/esp-dsp` (`aes3` FFT uses 8-byte `ee.ldf.64.ip` loads and biquad uses 4-byte loads; `src/` uses **64-byte alignment**).

---

## 5. Flash Partition Table & Memory Alignment Contract
- **16 MB QIO Flash Partition Map (`partitions_16MB.csv`, `[env:lilygo-t-display-s3]`):**
  - `nvs` (`data/nvs`, `0x9000`, `0x5000` / `20 KB`) — `Preferences` storage (`sampleRate`, `latMode`, `pb2Wiper`, `fbIdx`, `AppSettings` `dspData`).
  - `otadata` (`data/ota`, `0xE000`, `0x2000` / `8 KB`) — active OTA boot slot metadata.
  - `app0` (`app/ota_0`, `0x10000`, `0x400000` / `4 MB`) & `app1` (`app/ota_1`, `0x410000`, `0x400000` / `4 MB`) — dual OTA firmware slots (`<Update.h>` in `FirmwareManager.h`).
  - `ffat` (`data/fat`, `0x810000`, `0x7E0000` / `7.875 MB`, `2016` x `4096 B` sectors) — FATFS volume exposed via TinyUSB MSC (`USBMscManager.h`) and checked at boot for staged `.bin` OTA images.
  - `coredump` (`data/coredump`, `0xFF0000`, `0x10000` / `64 KB`) — panic core-dump partition.
- **Cache-Line, DMA & ESP32-S3 SIMD Alignment (`platformio.ini` `[env:lilygo-t-display-s3]`, `AudioBufferManager.h`, `SystemBootloader.h`, `SystemState.cpp`):**
  - `CONFIG_ESP32S3_DATA_CACHE_LINE_64B=y` and `CONFIG_ESP32S3_INSTRUCTION_CACHE_LINE_64B=y` (`32 KB` I-cache) enforce **64-byte** cache lines on `ESP32-S3R8` Octal PSRAM/QIO Flash.
  - `lib/esp-dsp` `aes3` SIMD functions require aligned non-null pointers (8-byte alignment for `dsps_fft2r_fc32_aes3_`, 4-byte for `dsps_biquad_f32_aes3`; misalignment causes `LoadStoreAlignment` panic). Firmware enforces three intentional alignment tiers: **64-byte** (`heap_caps_aligned_alloc(64, ...)` and `__attribute__((aligned(64)))`) for PSRAM buffers (`sramPitchLow`, `sramPitchHigh`, `delayBuffer`, `pitchLutBufferA/B`), internal DSP buffers, I2S DMA buffers, and static DMA/telemetry globals; **16-byte** (`heap_caps_aligned_alloc(16, ...)`) for static FreeRTOS task stacks/TCBs in `SystemBootloader.h`; and **>=8-byte** minimum for `aes3` SIMD inputs.
  - Raw SPI Flash erase/write (`ffat` MSC sectors, OTA `Update.write`) disables XIP cache across **both** cores; `AudioDSPTask` and `LUTUpdateTask` MUST be parked (`dsp_ack_parked && lut_ack_parked`) beforehand.
