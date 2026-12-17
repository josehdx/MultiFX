# MultiFX ESP32-S3 Firmware Audit Rules (Canonical Source of Truth)

This file defines the canonical live-rig QA audit rules for the `MultiFX` firmware repository and pairs with **`HARDWARE_REF.md`**, **`GEMINI.md`**, and **`notes/HW setup multiFX.md`** (verified against `T_Display_S3.pdf`, `olekopyto/audiofx`, and `platformio.ini`).
These rules govern both:
1. **Online Multi-Stage Chat Audits (Gemini / Claude / ChatGPT):** Sequential Stage 1 -> Stage 5 repository reviews over uploaded project archives (see `GEMINI.md` for the 40-file active manifest).
2. **Automated & CLI Local Audits:** Local AST-sliced `run-chain` / `run_stage.py` and CLI agent workflows.

---

## 1. Hard Scope & Mode Constraints
1. **READ-ONLY AUDIT:** Do NOT edit, write, create, or delete any repository files during an audit pass. Report findings and minimal fixes in output text only.
2. **TARGET HARDWARE ONLY:** Audit ONLY code compiled and executed for the **LilyGO T-Display-S3 (`ESP32-S3R8`, `-D TARGET_LILYGO`, `[env:lilygo-t-display-s3]`)**. Explicitly ignore `[env:bpi-leaf-s3]`, `TARGET_BANANA`, `src/hardware/BananaHardware.h`, and third-party `lib/esp-dsp/` internals.
3. **LIVE-RIG PRIORITY:** Focus strictly on real bugs that can crash, freeze, watchdog-reset, break hardware power/backlight/audio behavior, or corrupt audio/memory while playing live on stage. Do not report code style issues, minor parameter zipper noise, or speculative risks without a concrete trigger path.
4. **NON-LIVE UI & EDITOR EXCLUSIONS:** Completely ignore **Knob / Editor mode** (`isKnobEditMode`, `showKnobModeScreen`, `ESP.restart()` toggle), **Saving screens** (`showSavingScreen`, `manualSaveRequested` NVS save UI flow), cosmetic UI quirks, compile-time disabled `src/system/StressTester.h`, and inactive `#if 0` / `#if ENABLE_SERIAL_DEBUG` blocks (`ENABLE_SERIAL_DEBUG == 0` in `BoardHAL.h`).

---

## 2. Zero-Hallucination & Proof Standard
1. **Direct Verification Only:** Never cite a file path, symbol name, line number, FreeRTOS handle, or GPIO pin from memory. Every claim must come directly from source files inspected in the active session and `HARDWARE_REF.md`.
2. **Symbol + Verbatim Quote Citations (Online Chat) vs. Numbered Slices:**
   - **Unnumbered repository files (Gemini / online chat uploads / CLI reads):** Cite the exact **relative file path + class/function symbol name + verbatim 3–8 line code quote** instead of guessing line numbers.
   - **`L0001:`-prefixed source slices (automated local runners):** Cite exact `file:Lstart-Lend` ranges plus a verbatim code quote.
3. **Full Context Proof:** Before reporting a bug, verify the execution context (core pinning, task priority, ISR/critical-section/cache state, locks held, caller/callee) and schematic behavior in `HARDWARE_REF.md` to confirm the path is reachable in `TARGET_LILYGO`.
4. **No Guessing:** If a cross-file caller/callee is not visible in the current stage and cannot be verified, mark it `UNVERIFIED — NEEDS CROSS-FILE CHECK` rather than claiming a confirmed crash.

---

## 3. Target ESP32-S3 Live-Rig Failure Modes
- **Memory & Cache Panics:** `LoadProhibited`, `StoreProhibited`, `LoadStoreAlignment` (e.g., unaligned `esp-dsp` SIMD buffers), stack/heap out-of-bounds reads/writes, unchecked `ps_malloc`/`malloc`/`heap_caps_malloc` `nullptr`, live-loop heap fragmentation, or `Cache disabled but cached memory region accessed` (flash/NVS/FATFS writes while ISRs or Core 0 DSP touch flash).
- **Concurrency & Watchdogs:** Cross-core TOCTOU / UAF / non-atomic pointer or multi-field struct swaps, spinlocks held across blocking/SPI/I2S/flash calls, `Interrupt wdt`, `Task wdt` (`IDLE0`/`IDLE1` starvation), or unbounded DSP park/wait deadlocks.
- **Hardware, Power Rails & Peripherals (Cross-Check `HARDWARE_REF.md`):** Reserved ESP32-S3R8 Flash/Octal-PSRAM `GPIO 26–37` collisions; power-rail / backlight control mismatches between `GPIO 15` (`PWR_EN`, diode-ORed with USB `VBUS` into `Q1` -> `Q2`/`Q3`) and `GPIO 38` (`ESP_LCD_BLK` -> `AW9364DNR` `EN`); reading `BAT_ADC` (`GPIO 4`) while `GPIO 15` is `LOW` on battery; runtime `Serial0` UART0 re-activation colliding with active I2S `MCLK`/`BCLK` (`GPIO 43`/`44`); I2S DMA error/resume deadlocks; and NimBLE / TinyUSB / `TFT_eSPI` bus or callback races.

---

## 4. Severity Classification
Sort all confirmed findings strictly by severity:
- **`P0-Crash`** — Deterministic or triggerable panic/abort (`Guru Meditation Error`, OOB write, `nullptr` dereference, alignment fault, cache-disabled flash access, heap corruption).
- **`P1-Freeze`** — Deadlock, infinite spin, `Task wdt` / `Interrupt wdt` reset, permanent DSP mute/park hang, or failed wake/I2S/display resume.
- **`P2-Risk`** — Real race condition, schematic/power-rail control bug (e.g., broken USB backlight blanking or uninitialized panel after `V3V` rail cut), audio/state corruption, or edge-case resource leak with a concrete live-rig trigger path.

---

## 5. Known Safe-Behavior & False-Positive Registry (FP-01 through FP-08)

Do **NOT** flag any intentional behavior below as a bug unless you prove the specific failure mode in the right-hand column:

| ID | Subsystem | Intended Safe Behavior (DO NOT FLAG) | ONLY Flag If You Prove This Specific Failure Mode |
| :--- | :--- | :--- | :--- |
| **FP-01** | Power / Standby / Screen-Off | **2-Minute Inactivity Standby Timer:** Triggering `goToLightSleep()` / `turnScreenOff()` (blanking display, parking DSP/LUT tasks, tearing down I2S, pausing ADC) after `LIGHT_SLEEP_TIMEOUT` (`120000 ms` / 120 s) of inactivity is **intentional**. | Calling sleep/standby from an ISR or while holding a shared SPI/I2C mutex; toggling `GPIO 15` (`PWR_EN`) instead of `GPIO 38` (`ESP_LCD_BLK`) so the backlight stays ON under USB `VBUS` or `V3V` cuts LCD power on battery without proper ST7789/`GPIO 38` wake restore (see `HARDWARE_REF.md` §2); failing to re-enable I2S DMA on wake; or timer overflow/wrap while playing. |
| **FP-02** | Dual-Board Macros & Non-Touch Pin Map | **Banana Pi Conditionals & Mode 0 Non-Touch I2S Pin Map:** Unused `#ifdef TARGET_BANANA` / `BananaHardware.h` code, AND Mode 0 I2S routing on non-touch T-Display-S3 (`GPIO 43=MCLK`, `44=BCLK` after `Serial0.end()`, `18=WS`, `17=DIN`, `21=DOUT`; see `HARDWARE_REF.md` §3) are **intentional**. | A leaked Banana Pi GPIO compiled into `TARGET_LILYGO`; any use of reserved Flash/Octal-PSRAM `GPIO 26–37`; runtime code re-enabling `Serial0` UART0 on `GPIO 43/44` while Mode 0 I2S is active; or enabling a touch driver on `GPIO 16/17/18/21` alongside I2S. |
| **FP-03** | Real-Time Audio Loop & Core Pinning | **Core 0 Priority-20 Blocking Audio Task + Intentional DSP Parking:** `AudioDSPTask` is intentionally pinned to **Core 0 at Priority 20** (`SystemBootloader.h` `run()`) blocking on `i2s_channel_read`/`i2s_channel_write` (`50 ms` timeouts) and yielding (`vTaskDelay`) on error/idle branches, while `LUTUpdateTask`, `USB_MSC_Task`, and Arduino `loop()` run on **Core 1** (note: `sdkconfig.h` redefines `CONFIG_BT_*_PINNED_TO_CORE` to `0` on Core 0). Intentional DSP parking via `tryParkAudioTasks(500)` / `unparkAudioTasks(500)` (`dsp_is_paused`/`dsp_ack_parked`) during flash writes, sample-rate swaps, or `recoverDeadI2S()` is safe. | An error, mute, or startup branch inside `AudioDSPTask` skips blocking/delay calls and spins at 100% CPU starving `IDLE0` (`TWDT`, since TWDT watches both Core 0 and Core 1); parking fails to abort cleanly on timeout; or resume skips required I2S/state reset. |
| **FP-04** | Lockless Scalar Parameters | **Single-Writer / Single-Reader Aligned 32-bit Scalars:** Independent `volatile` or `std::atomic` 32-bit scalars written on Core 1 and read per block on Core 0 on 32-bit Xtensa LX7 are acceptable lock-free audio practice (minor zipper noise is not a crash). | Non-atomic multi-field struct updates, unsynchronized pointer/buffer swaps across cores without acquire/release or park synchronization, or array indices modified by UI/ISR/MIDI and used unvalidated as buffer offsets on Core 0 (`LoadProhibited` / OOB write). |
| **FP-05** | Boot PSRAM, Knob/Editor Mode, Saving Screens & `#if 0` | **Boot Allocations & Non-Live Editor/Save Flows:** Dynamic `malloc`/`ps_malloc`/`heap_caps_malloc` once during boot (`setup()`/`init()`), **Knob/Editor Mode** (`isKnobEditMode`, `showKnobModeScreen`, `ESP.restart()` in `InputManager.h`), **Saving Screens** (`showSavingScreen` and the parked `manualSaveRequested` NVS save sequence in `main.cpp` / `InputManager.h` / `DisplayManager.h`), disabled `StressTester.h`, and `#if 0` inside `processPedals()` are **intentional / out of live scope**. | Unchecked `nullptr` return from `ps_malloc`/`malloc`/`heap_caps_malloc` dereferenced later in live paths; or repeated heap allocation/deallocation (`new`, `delete`, `String` growth, `std::vector::push_back`) inside live audio loops, ISRs, or rapid MIDI CC handlers. |
| **FP-06** | Vendored `lib/esp-dsp` & Alignment Tiers | **Espressif `lib/esp-dsp` Internals & Tiered Alignment:** Assembly (`aes3`/`ae32`), pointer casts, and loop unrolling inside `lib/esp-dsp/` are out of scope. Firmware intentionally uses **64-byte** alignment (`heap_caps_aligned_alloc(64, ...)`) for PSRAM/DMA/DSP buffers, **16-byte** alignment for static FreeRTOS task stacks/TCBs (`SystemBootloader.h`), and **>=8-byte** alignment for `aes3` SIMD inputs. | Firmware in `src/` passing `nullptr`, under-aligned buffers (`<16B` for task stacks/TCBs, `<8B` for `dsps_fft2r_fc32_aes3_`, `<4B` for `dsps_biquad_f32_aes3`, or unaligned DMA/PSRAM buffers), or mismatched element counts into `dsps_*` / `dspi_*` (`LoadStoreAlignment` / OOB panic). |
| **FP-07** | Fast-Math & NaN Guards | **`-ffast-math` Paired With `-fno-finite-math-only`:** `[env:lilygo-t-display-s3]` intentionally passes `-ffast-math` together with `-fno-finite-math-only` (and `-fsingle-precision-constant`), preserving `std::isfinite()` / `isnan()` checks in DSP code. | Removing `-fno-finite-math-only`, or introducing an unguarded division by zero / `NaN` / `Inf` feedback loop in DSP code that bypasses `isfinite()` clamping and latches audio output to silence or full-scale DC. |
| **FP-08** | NimBLE Core-Pinning Override | **`sdkconfig.h` Core 0 Override vs. `platformio.ini` Flags:** `platformio.ini` retains `-D CONFIG_BT_NIMBLE_PINNED_TO_CORE=1` and `-D CONFIG_BT_CTRL_PINNED_TO_CORE=1`, but precompiled Arduino-ESP32 `sdkconfig.h` pins both NimBLE Host and Controller to **Core 0** (see §6). Do **NOT** flag the macro mismatch alone as a bug. | A concrete Core 0 preemption hazard or lock-inversion/race between Core 0 NimBLE callbacks (`BluetoothManager.h`) and Core 0 `AudioDSPTask` (Priority 20) or shared Core 1 `loopTask` state. |

---

## 6. Execution Context, Task Priority & Lock Matrix (`TARGET_LILYGO`)

Use this cross-file concurrency map when auditing single-function slices (`TWDT` is reconfigured at `5000 ms` with `trigger_panic = true` watching both `IDLE0` and `IDLE1` in `SystemBootloader.h` `run()`, and `AudioDSPTask` subscribes via `esp_task_wdt_add(NULL)`):

| Context / Task | Core | Priority | Stack | Placement / Role | Preemption & Synchronization Contract |
| :--- | :---: | :---: | :---: | :--- | :--- |
| **`AudioDSPTask`** (`src/dsp/AudioTask.h` `AudioDSPTask`, `src/core/SystemBootloader.h` `run()`) | **0** | **20** | `DSP_TASK_STACK_BYTES` (`16384` bytes / `16 KB` static) | `IRAM_ATTR` real-time I2S DMA + DSP block loop | Blocks on `i2s_channel_read`/`write` (`50 ms` timeout); error/idle branches MUST yield (`vTaskDelay`) and feed TWDT (`esp_task_wdt_reset()`). Reads `dspActiveState` & `activePitchLUT` lock-free (`acquire`); parks via `tryParkAudioTasks(500)` / `unparkAudioTasks(500)`. **Never** acquires `MidiRouter::paramMux`. |
| **`USB_MSC_Task`** (`src/hardware/USBMscManager.h` `init()`, `usbMscWorkerTask()`) | **1** | **2** | `4096 B` | Background TinyUSB FATFS (`ffat`) sector flush & resume worker | Entered at boot only after `300 ms` hold with both `BOOT_SENSE_PIN` (`GPIO 0`) and `BLE_TOGGLE_PIN` (`GPIO 14`) `LOW`. Calls `ensureDSPPaused()` (`tryParkAudioTasks(500)` + `I2SManager::disableAndDestroyChannels()`) before `esp_partition_erase_range`/`write`, then resumes via `I2SManager::bringUpWithRetry()` + `unparkAudioTasks(500)`. |
| **NimBLE Host & Controller** (`src/hardware/BluetoothManager.h`, `platformio.ini`) | **0** (`sdkconfig.h` override) | ESP-IDF BT (>1) | `sdkconfig.h` host stack | Dual-role BLE MIDI client/server (`max 3` conns) | `sdkconfig.h` defines `CONFIG_BT_NIMBLE_PINNED_TO_CORE=0` and `CONFIG_BT_CTRL_PINNED_TO_CORE=0`. Callbacks (`onConnect`, `onDisconnect`, `pedalNotifyCallback`, `onResult`, `onWrite`) enqueue MIDI (`xQueueSend(..., 0)`) or guard state with `isConnectingClient` / `connectingIsPedal` and `bleClientCharMutex`. |
| **TinyUSB & `Control_Surface`** (`src/hardware/USBMscManager.h`, `platformio.ini`) | **1 / USB** | Driver (>1) | ESP-IDF TinyUSB | Native USB CDC/MIDI/MSC callbacks & `CS_USE_FREERTOS_THREAD` | `MSC` `read_cb`/`write_cb`/`start_stop_cb` run outside `loopTask` (`write_cb` can trigger `flush_cb()` on 4 KB sector rollover); `dspNeedsCommit` is `std::atomic<bool>` consumed via `exchange(false)` with lock-guarded `commitDSPState()`. |
| **`loopTask`** (`setup()`/`loop()`, `src/core/main.cpp`, `platformio.ini`) | **1** | **1** | `16384 B` | UI (`TFT_eSPI`), ADC polling, BLE state machine, NVS, deferred actions | **Sole owner of 8-bit parallel `TFT_eSPI` / `DisplayManager` (`320x170` sprites).** Runs `BoardHAL::fetchADC()` (`adcLock` `std::atomic_flag`), `commitDSPState()`, `recoverDeadI2S()`, `SettingsManager` NVS saves, `executeModeSwitch()`/`executeSampleRateCycle()`, and `goToLightSleep()`. |
| **`LUTUpdateTask`** (`src/dsp/LUTTask.h` `LUTUpdateTask`, `src/core/SystemBootloader.h` `run()`) | **1** | **1** | `LUT_TASK_STACK_BYTES` (`6144` bytes / `6 KB` static) | `IRAM_ATTR` async `16384`-float PSRAM pitch LUT builder (`15 ms` loop) | Locks `MidiRouter::paramMux` to copy `effectMemory[10]`, writes inactive `pitchLutBufferA`/`B`, issues release fence + atomic `activePitchLUT` swap and `pitchShiftFactor` update under `paramMux`, and parks via `dsp_is_paused` -> `lut_ack_parked`. |

### Lock & Barrier Invariants
- **`MidiRouter::paramMux` (`portMUX_TYPE` via `CriticalSectionGuard`, `src/core/SpinlockGuard.h`, `src/control/MidiRouter.h`):** Protects `effectMemory[10]`, `fxParams[10][5]`, and atomic `pitchShiftFactor` / `activePitchLUT` handoffs. **Forbidden inside `CriticalSectionGuard`:** `vTaskDelay`, `Serial`/`Serial0`, `TFT_eSPI`, `I2S`, `Preferences`/NVS/Flash writes, NimBLE TX, or heap allocation (`malloc`/`free`/`String`).
- **`dspStates[2]` Double-Buffer (`src/core/SystemActions.h` `commitDSPState()`, `src/core/main.cpp` `loop()`):** Core 1 consumes `dspNeedsCommit.exchange(false)`, checks `dspAckCommit` inside `paramMux`, writes `&dspStates[dspWriteIndex]`, and publishes `dspActiveState` (`memory_order_release`); Core 0 reads `dspActiveState` (`memory_order_acquire`) without locking.
- **Flash-Write DSP/LUT Park Barrier (`tryParkAudioTasks(500)` / `unparkAudioTasks(500)`):** Mandatory before raw SPI Flash erase/write (`ffat` MSC, `<Update.h>` OTA) or I2S channel teardown/reconfiguration via `I2SManager::bringUpWithRetry()`, aborting cleanly if parking times out so XIP cache disabling or channel teardown never faults active tasks.

---

## 7. Active `TARGET_LILYGO` File Scope vs. Ignored Archive Paths
- **In-Scope Active Live Firmware (`40` files):** `platformio.ini` (`[env:lilygo-t-display-s3]`), `partitions_16MB.csv`, `include/tft_setup.h` (defines 8-bit parallel ST7789 pins and `TFT_BL 38` for `DisplayManager.h`), and the `37` live `src/**` headers/sources (excluding `src/hardware/BananaHardware.h` and disabled `src/system/StressTester.h`).
- **Out-of-Scope Archive Paths (Ignore Completely):** `lib/esp-dsp/**` (410 vendored Espressif files), `src/hardware/BananaHardware.h`, `partitions.csv` (8 MB Banana Pi table), `src/system/StressTester.h` (`ENABLE_STRESS_TESTER` off), `Whammy_S3_MultiFX_User_Manual.pdf`, `VERSION.txt`, `CHANGELOG.md`, `scripts/**`, `test/**`, `.githooks/**`, `.vscode/**`, `include/README`, and `lib/README`.

---

## 8. Local Mode A -> Mode B Handoff & Disproof-First Contract
- **Mode A (Static Triage) Gate:** Report only concrete live-rig candidates (`P0-Crash`, `P1-Freeze`, `P2-Risk`) with an exact `file:Lstart-Lend` citation and verbatim 3-8 line code quote. Tag every finding as `CONFIRMED` or `UNVERIFIED — NEEDS CROSS-FILE CHECK`, drop style nits or speculative risks, and cap output to the highest-signal candidates per slice.
- **Mode B (Adversarial Audit) Disproof-First Rule:** Treat every Mode A seed as guilty of being a false positive until proven otherwise. First attempt to falsify each seed against `FP-01` through `FP-08`, the §6 Core/Task/Lock Matrix, and `HARDWARE_REF.md`. Promote a finding to the final report ONLY if a concrete `TARGET_LILYGO` live-rig trigger path survives disproof with a verified verbatim quote.
- **Zero-Hallucination Quote Rule:** Any finding whose quoted snippet does not appear verbatim in the cited file is invalid and MUST be dropped before Stage 5 / final reporting.
