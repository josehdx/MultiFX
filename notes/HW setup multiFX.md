# MultiFX Carrier PCB Hardware Specification (`audiofx` Rev 2026-11-10)

Passive hardware reference derived from the KiCad 10.0.4 carrier board repository (`olekopyto/audiofx`, silkscreen: `AudioFX board for Antonio by A.Kopyto 10.11.2026`). Pairs with `HARDWARE_REF.md` (`LilyGO T-Display-S3` module schematic) and `AUDIT_RULES.md`.

---

## 1. PCB Physical Layout & 4-Layer Stackup (`audiofx.kicad_pcb`, `audiofx-job.gbrjob`)
- **Dimensions & Substrate:** `100.05 mm x 150.05 mm`, `1.6 mm` 4-layer FR-4 (`0.035 mm` / 1 oz copper on all four layers; `0.1 mm` outer prepregs `F.Cu/In1.Cu` and `In2.Cu/B.Cu`; `1.24 mm` inner core `In1.Cu/In2.Cu`).
- **Hierarchical Schematic Sheets (`audiofx.kicad_sch`):**
  1. `ESP32.kicad_sch` — `U1` (`LilyGO T-Display-S3`), 5 rotary potentiometers (`VR1..VR5`), 3 expression pedal ports (`J2..J4`), rail LEDs (`D1..D3`), and off-board button breakouts (`SW2`/`J6`, `SW3`/`J7`).
  2. `PSU.kicad_sch` — Bulk rail decoupling and `PS1` (`CRE1S0505S3C`) LC-filtered `+5VA` analog supply.
  3. `input.kicad_sch` — `J12` 6.35 mm guitar input, `Q1` (`J201`) self-biased JFET source follower, and `M1` (`PCM1808`) 24-bit I2S ADC module.
  4. `Output.kicad_sch` — `J1`/`J5` (`GY-PCM5102` / `PCM5102A`) I2S DAC module, `SW1` (`SP3T`) output mode switch, and `J11` 6.35 mm TRS output jack.
- **Copper Planes & Zones:**
  - **`In1.Cu` (L2) & `B.Cu` (L4):** Solid `GND` reference planes.
  - **`In2.Cu` (L3):** Split internal power zones for `+3.3V` and `+5VA`.
  - **`F.Cu` (L1):** Signal routing plus local copper pours for `+3.3V`, `+5VA`, `Net-(M1-5V)`, and `GND`.

---

## 2. Power Entry & Rail Architecture (`PSU.kicad_sch`, `ESP32.kicad_sch`)
- **Battery & Chassis Switch:** An external enclosure power switch is wired in series with the battery positive lead directly into the LilyGO T-Display-S3 JST battery connector (off-carrier-PCB).
- **Digital `+5V` Rail:** Sourced from/to `U1` (`T-Display-S3` pin 12), decoupled by `C17` (`100 uF / 16 V` radial electrolytic), with status LED `R5` (`1 kOhm`) -> `D1` (Blue LED).
- **Digital `+3.3V` Rail:** Connected to `U1` (`T-Display-S3` pins 1 & 24), decoupled by `C19` (`100 uF / 16 V`), `C18` (`100 nF`), and `C6` (`4.7 uF` 0603 MLCC `GRM188Z71C475ME21D`), with status LED `R7` (`1 kOhm`) -> `D3` (Green LED). Supplies `M1` (`PCM1808` pin 15 `VDD`), potentiometers `VR1..VR5`, and pedal jacks `J2..J4`.
- **Analog `+5VA` Rail (`PS1` = Murata `CRE1S0505S3C`, 1 W DC-DC Converter):**
  - Input filter: `+3.3V` -> `L1` (`4.7 uH`, `0.8 A`, Murata `82472C`) -> `Net-(PS1-+VIN)` (`PS1` pin 2).
  - Output filter: `PS1` pin 4 (`+VOUT`) -> `L2` (`4.7 uH`, `82472C`) -> `+5VA`, decoupled by `C7` (`4.7 uF` 0603 MLCC) and `C8` (`100 uF / 16 V`), with status LED `R6` (`1 kOhm`) -> `D2` (Blue LED).
  - **Hardware Design Notes:**
    1. `CRE1S0505S3C` specifies a `4.5-5.5 V` nominal input, whereas `L1.1` on the PCB is tied to `+3.3V` (under-volting `+VIN` unless populated with a 3.3V-input `CRE1S0305S3C` or strapped to `+5V`).
    2. `PS1` pin 1 (`-VIN`) and pin 3 (`-VOUT`) both tie to `GND`, so `+5VA` shares a common ground reference with digital `GND`.

---

## 3. Guitar Analog Front-End & `PCM1808` I2S ADC (`input.kicad_sch`)
- **Instrument Input (`J12`, Neutrik `NRJ3HF-1` 6.35 mm TRS):** Sleeve (`S`) and Ground (`G`) tie to `GND`; Ring (`R`, `/Input/InputR`) is unconnected; Tip (`T`, `/Input/InputT`) carries the mono guitar input.
- **Input Divider & RF Filter:** `J12.T` -> `R8` (`10 kOhm`) -> node `Net-(C1-Pad1)`, shunted to `GND` by `R9` (`100 kOhm`) and `C20` (`1 nF` RF/ultrasonic shunt capacitor). Note: `R8 + R9` presents an ~`110 kOhm` load to passive guitar pickups ahead of `C1`.
- **J201 JFET Buffer (`Q1`, TO-92, Self-Biased Source Follower):**
  - **Gate (`Q1.3`):** AC-coupled from `Net-(C1-Pad1)` through `C1` (`47 nF`) and referenced to `GND` via `R2` (`1 MOhm`, `0 V` DC self-bias).
  - **Drain (`Q1.1`):** Powered from `+5VA` via RC decoupling filter `R3` (`100 Ohm`) and `C3` (`100 nF` to `GND`).
  - **Source (`Q1.2`):** Loaded by `R1` (`10 kOhm` to `GND`) and AC-coupled through `C2` (`100 nF`) onto `/Input/PreampOut`.
- **External I2S ADC (`M1`, `PCM1808` Breakout Module):**
  - **Analog Supply Filtering:** `+5VA` -> `R4` (`10 Ohm`) -> `Net-(M1-5V)` (`M1` pin 6 `5V`), bypassed to `GND` by `C4` (`100 nF`) and `C5` (`1 uF` 0805).
  - **Digital Supply & Grounds:** `M1` pin 15 (`3.3V`) -> `+3.3V`; `M1` pin 5 (`3.3V` header pin) unconnected; pins 4, 14, 16, 17, 18, 19 -> `GND`.
  - **Mode Strapping:** `FMY/FMT` (pin 1) = `GND`, `MD1` (pin 2) = `GND`, `MD0` (pin 3) = `GND` -> **Slave mode, 24-bit standard I2S**.
  - **Audio Channel:** `/Input/PreampOut` drives `LIN` (`M1` pin 9, internally self-biased to `2.5 V`); `RIN` (`M1` pin 7) and pin 8 are unconnected (mono input arrives on the Left I2S slot).

---

## 4. I2S Digital Audio Bus (`audiofx.kicad_sch` <-> `TARGET_LILYGO`)

| T-Display-S3 Pin (`U1`) | ESP32-S3 GPIO | Series Damping | Destination Module Pin(s) | Signal Role (`Mode 0 I2S`) |
| :--- | :--- | :--- | :--- | :--- |
| `U1.15` | **`GPIO 43`** | `R12` (`33 Ohm`) | `M1.13` (`PCM1808 SCK`) | Master Clock (`MCLK`, `384 x fs`); `Serial0` detached via `Serial0.end()` |
| `U1.16` | **`GPIO 44`** | `R10` (`33 Ohm`) / `R11` (`33 Ohm`) | `M1.10` (`PCM1808 BCK`), `J1.7` (`PCM5102A BCK`) | Bit Clock (`BCLK`), dual-branch star termination |
| `U1.17` | **`GPIO 18`** | Direct (`0 Ohm`) | `M1.12` (`PCM1808 LRC`), `J1.9` (`PCM5102A LCK`) | Word Select / Frame Clock (`WS` / `LRCK`) |
| `U1.18` | **`GPIO 17`** | Direct (`0 Ohm`) | `M1.11` (`PCM1808 OUT`) | ADC Serial Data In (`I2S DIN` -> ESP32-S3) |
| `U1.19` | **`GPIO 21`** | Direct (`0 Ohm`) | `J1.8` (`PCM5102A DIN`) | DAC Serial Data Out (ESP32-S3 -> `I2S DOUT`) |

---

## 5. `PCM5102A` I2S DAC & Line Output Stage (`Output.kicad_sch`)
- **DAC Module Header (`J1`, `1x11` Socket for `GY-PCM5102`):**
  - `J1.1` (`VIN`) -> `+5VA`.
  - `J1.2` (`3V3` module LDO output) strapped directly to `J1.11` (`XSMT` via `/Output/XMT{slash}3V3`), holding soft-mute disabled (`HIGH`) whenever `+5VA` is active.
  - `J1.3` (`GND`), `J1.4` (`FLT` = Normal latency FIR), `J1.5` (`DMP` = De-emphasis OFF), `J1.6` (`SCL/SCK` = `GND` to select internal BCK PLL), and `J1.10` (`FMT` = `GND` for standard I2S) all tied to `GND`.
  - `J1.7` (`BCK`) <- `R11` (`33 Ohm`) <- `GPIO 44`; `J1.8` (`DIN`) <- `GPIO 21`; `J1.9` (`LCK`) <- `GPIO 18`.
- **Analog Output Routing (`J5`, `SW1`, `J11`):**
  - `J5` (`1x03` `PCM5102A_out`, post-module `470 Ohm + 2.2 nF` filter): `J5.1` -> `/Output/OutputL` (`J11.T` Tip & `SW1.1`), `J5.2` -> `GND`, `J5.3` -> `/Output/PCMOutputR` (`SW1.2`).
  - `SW1` (`SW_SP3T_PCM13` slide switch): `SW1.1` = `/Output/OutputL`, `SW1.2` = `/Output/PCMOutputR`, `SW1.3` = `/Output/OutputR` (`J11.R` Ring), `SW1.4` = NC — selects stereo (`L/R`) vs. dual-mono (`L/L`) or isolated Ring on `J11` (`Neutrik NRJ3HF-1` 6.35 mm TRS, `S` & `G` -> `GND`).

---

## 6. Analog Controls, Switches & Firmware ADC Mapping (`ESP32.kicad_sch`)

| Control / Ref | Hardware Component & Filter | `U1` Pin | ESP32-S3 GPIO & ADC Unit | `TARGET_LILYGO` Firmware Status (`BoardHAL.h` / `PowerManager.h`) |
| :--- | :--- | :--- | :--- | :--- |
| **`PB1`** (`J2`) | `1x03` header (`1=GND, 2=PB1, 3=+3.3V`) + `C9` (`10 nF`) | `U1.2` | **`GPIO 1`** (`ADC1_CH0`) | Active (`pb1`, `analogRead(1)` / `ADC_CHANNEL_0`) |
| **`PB2`** (`J3`) | `SJ1-3525NG-PI` 3.5 mm TRS (`1=GND, 2=+3.3V, 3=PB2`) + `C10` (`10 nF`) | `U1.3` | **`GPIO 2`** (`ADC1_CH1`) | Active (`pb2`, `analogRead(2)` / `ADC_CHANNEL_1`) |
| **`PB3`** (`J4`) | `SJ1-3525NG-PI` 3.5 mm TRS (`1=GND, 2=+3.3V, 3=PB3`) + `C11` (`10 nF`) | `U1.5` | **`GPIO 10`** (`ADC1_CH9`) | Active (`pb3`, `analogRead(10)` / `ADC_CHANNEL_9`) |
| **`PK1`** (`VR1`) | Alps `RK09K1130AAU` `10 kOhm` pot (`+3.3V`..`GND`) + `C12` (`10 nF`) | `U1.4` | **`GPIO 3`** (`ADC1_CH2`) | Active (`par1`, `analogRead(3)` / `ADC_CHANNEL_2`) |
| **`PK2`** (`VR2`) | Alps `RK09K1130AAU` `10 kOhm` pot (`+3.3V`..`GND`) + `C13` (`10 nF`) | `U1.6` | **`GPIO 11`** (`ADC2_CH0`) | Unsampled in `TARGET_LILYGO` (**`ADC2`** — do not add to `ADC1` DMA) |
| **`PK3`** (`VR3`) | Alps `RK09K1130AAU` `10 kOhm` pot (`+3.3V`..`GND`) + `C14` (`10 nF`) | `U1.7` | **`GPIO 12`** (`ADC2_CH1`) | Unsampled in `TARGET_LILYGO` (**`ADC2`** — do not add to `ADC1` DMA) |
| **`PK4`** (`VR4`) | Alps `RK09K1130AAU` `10 kOhm` pot (`+3.3V`..`GND`) + `C15` (`10 nF`) | `U1.8` | **`GPIO 13`** (`ADC2_CH2`) | Unsampled in `TARGET_LILYGO` (**`ADC2`** — do not add to `ADC1` DMA) |
| **`PK5`** (`VR5`) | Alps `RK09K1130AAU` `10 kOhm` pot (`+3.3V`..`GND`) + `C16` (`10 nF`) | `U1.20` | **`GPIO 16`** (`ADC2_CH5`) | Unsampled in `TARGET_LILYGO` (**`ADC2`** + T-Display-S3 `100 kOhm` `RINT` pull-up) |
| **`Button`** (`SW2`/`J6`) | Momentary THT push switch wired across `2x01` header `J6` | Off-header | Fly-wire to T-Display-S3 `S3` (`GPIO 14`) | `BLE_TOGGLE_PIN` (`INPUT_PULLUP`, active-LOW) once jumpered |
| **`Boot`** (`SW3`/`J7`) | Momentary THT push switch wired across `2x01` header `J7` | Off-header | Fly-wire to T-Display-S3 `S2` (`GPIO 0`) | `BOOT_SENSE_PIN` (`INPUT_PULLUP`, active-LOW) once jumpered |
