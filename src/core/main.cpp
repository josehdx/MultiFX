#include <Arduino.h>
#include <Preferences.h>
#include <Update.h>
#include "esp_log.h"

#define FW_VERSION "v5.00H"

// Core System Includes
#include "SystemState.h"
#include "BoardHAL.h"
#include "USBMscManager.h"
#include "SystemBootloader.h"
#include "TelemetryManager.h"
#include "InputManager.h"
#include "MidiHandler.h"

#if defined(TARGET_LILYGO)
#include "DisplayManager.h"
DisplayManager displayManager;
#endif

#include "FirmwareManager.h"

// Define the global flags
volatile bool pendingModeSwitch = false;
volatile int targetEffectMode = 0;

volatile bool pendingLatencyCycle = false;
volatile bool pendingSampleRateCycle = false;
volatile bool pendingPanicReset = false;

void dispatchBleMidi(uint8_t header, uint8_t data1, uint8_t data2) {
    ChannelMessage cm(MIDIMessage(header, data1, data2, Cable_1));
    g_inBleMidiDispatch = true;
    channelMessageCallback(cm);
    g_inBleMidiDispatch = false;
}

void setup() {
    esp_log_level_set("task_wdt", ESP_LOG_NONE);
    
#if defined(TARGET_LILYGO)
    pinMode(15, OUTPUT);
    digitalWrite(15, HIGH);
    // Initialize display early so update logs appear on screen
    displayManager.begin();
#endif

    Serial.begin(115200);
    BoardHAL::init();

    if (!dspLifecycleMutex) {
        dspLifecycleMutex = xSemaphoreCreateMutex();
    }
    
    // Check and apply OTA update with live TFT on-screen feedback
    FirmwareManager::checkAndApplyUpdate();
    
    pinMode(BOOT_SENSE_PIN, INPUT_PULLUP);
    pinMode(BLE_TOGGLE_PIN, INPUT_PULLUP);
    if (digitalRead(BOOT_SENSE_PIN) == LOW && digitalRead(BLE_TOGGLE_PIN) == LOW) {
        bool mscHoldConfirmed = true;
        for (int i = 0; i < 30; ++i) {
            delay(10);
            if (digitalRead(BOOT_SENSE_PIN) != LOW || digitalRead(BLE_TOGGLE_PIN) != LOW) {
                mscHoldConfirmed = false;
                break;
            }
        }
        if (mscHoldConfirmed) {
            USBMscManager::init();
        }
    }
    
    SystemBootloader::run();
}

void loop() {
    Control_Surface.loop();

#if !defined(FW_MODE_KNOBS_ONLY)
    BluetoothManager::process();
#endif

    {
        uint32_t lastAct = lastActivityTime.load(std::memory_order_relaxed);
        uint32_t nowMs   = (uint32_t)millis();
        if ((int32_t)(nowMs - lastAct) > (int32_t)LIGHT_SLEEP_TIMEOUT) goToLightSleep();
    }

#if !ENABLE_STRESS_TESTER
    BoardHAL::fetchADC(multifx_adc_handle, isAdcPaused, latestPB1, latestPB2, latestPB3, latestPar1, latestBat);
#endif

    bool btConnected = false;
#if !defined(FW_MODE_KNOBS_ONLY)
    btConnected = BluetoothManager::isMvaveConnected || BluetoothManager::isHostConnected || BluetoothManager::isNuxConnected;
#endif

    InputManager::processInputs(btConnected);
    InputManager::processPedals();

    if (dspNeedsCommit.exchange(false, std::memory_order_acq_rel)) {
        if (!commitDSPState()) {
            dspNeedsCommit.store(true, std::memory_order_release);
        }
    }

    DSPCoreState* activeDSP = dspActiveState.load(std::memory_order_acquire);
    
    if (activeDSP) {
        uint32_t watermarkVal = 0;
#ifdef ENABLE_ADVANCED_TELEMETRY
        watermarkVal = dsp_stack_watermark.load(std::memory_order_relaxed);
#endif

#if defined(TARGET_LILYGO)
        BoardHAL::updateUI(activeDSP, currentPB1, currentPB2, currentPB3, currentCC11,
                            ui_audio_level.load(std::memory_order_acquire),
                            ui_output_level.load(std::memory_order_acquire),
                            core0_dsp_load.load(std::memory_order_relaxed),
                            core1_ctrl_load.load(std::memory_order_relaxed),
                            currentSampleRate.load(std::memory_order_acquire),
                            max_loop_latency_ms.exchange(0, std::memory_order_relaxed),
                            audio_underflow_count.load(std::memory_order_relaxed),
                            watermarkVal, btConnected, latestBat,
                            isMonoPolyActive.load(std::memory_order_acquire),
                            uiDebugMessage);
#endif

        TelemetryManager::report(activeDSP);
    }

    // Process deferred system actions OUTSIDE of all locks and interrupts
    if (pendingModeSwitch) {
        pendingModeSwitch = false;
        executeModeSwitch();
    }
    
    if (pendingLatencyCycle) {
        pendingLatencyCycle = false;
        executeLatencyCycle();
    }
    
    if (pendingSampleRateCycle) {
        pendingSampleRateCycle = false;
        executeSampleRateCycle();
    }
    
    if (pendingPanicReset) {
        pendingPanicReset = false;
        executePanicReset();
    }

    if (pendingRoutingApply.load(std::memory_order_acquire)) {
        executePendingRoutingApply();
    }

    if (pendingChainExitToBle) {
        pendingChainExitToBle = false;
        executeChainExitToBle(btConnected);
    }

    {
        static bool prevBleHostConnected = false;
        static uint32_t bleRoutingSyncAtMs = 0;
        const bool nowBleHostConnected = BluetoothManager::isHostConnected;
        if (nowBleHostConnected && !prevBleHostConnected) {
            bleRoutingSyncAtMs = millis() + 300;
        } else if (!nowBleHostConnected) {
            bleRoutingSyncAtMs = 0;
        }
        prevBleHostConnected = nowBleHostConnected;

        if (bleRoutingSyncAtMs != 0 && static_cast<int32_t>(millis() - bleRoutingSyncAtMs) >= 0) {
            bleRoutingSyncAtMs = 0;
            FxRoutingState snapshot;
            {
                CriticalSectionGuard lock(MidiRouter::paramMux);
                snapshot = activeFxRouting;
            }
            broadcastFxRoutingOverBle(snapshot);
        }
    }

    {
        static uint32_t lastI2sHealCheck = 0;
        uint32_t nowMs = (uint32_t)millis();
        if (!dsp_is_paused.load(std::memory_order_acquire) &&
            (I2SManager::rx_chan == NULL || I2SManager::tx_chan == NULL) &&
            (int32_t)(nowMs - lastI2sHealCheck) >= 2000) {
            lastI2sHealCheck = nowMs;
            recoverDeadI2S();
        }
    }

    if (manualSaveRequested.exchange(false, std::memory_order_acq_rel)) {
        snprintf(uiDebugMessage, sizeof(uiDebugMessage), "SAVING NVS...");
        
#if defined(TARGET_LILYGO)
        BoardHAL::updateUI(activeDSP, currentPB1, currentPB2, currentPB3, currentCC11,
                           ui_audio_level.load(std::memory_order_acquire),
                           ui_output_level.load(std::memory_order_acquire),
                           core0_dsp_load.load(std::memory_order_relaxed),
                           core1_ctrl_load.load(std::memory_order_relaxed),
                           currentSampleRate.load(std::memory_order_acquire),
                           max_loop_latency_ms.exchange(0, std::memory_order_relaxed),
                           audio_underflow_count.load(std::memory_order_relaxed),
                           0, false, latestBat, isMonoPolyActive.load(std::memory_order_acquire), uiDebugMessage);
        vTaskDelay(pdMS_TO_TICKS(50)); // Allow time for the SPI bus to paint the TFT
#endif
        if (tryParkAudioTasks(500)) {
            pedals.pauseDma();
            I2SManager::disableAndDestroyChannels();
            
            AppSettings currentSettings;
            memset(&currentSettings, 0, sizeof(AppSettings));
            uint16_t currentFxStates = 0;
            int saveActiveMode = 0;
            int saveLatMode = 0;
            int saveFbIdx = 0;
            {
                CriticalSectionGuard lock(MidiRouter::paramMux);
                for(int i = 0; i < 10; i++) {
                    currentSettings.fxMem[i] = effectMemory[i];
                    for(int p = 0; p < 5; p++) {
                        currentSettings.params[i][p] = fxParams[i][p];
                    }
                }
                currentFxStates = packLiveFxStatesMaskLocked();
                saveActiveMode = activeEffectMode.load(std::memory_order_relaxed);
                saveLatMode = latencyMode.load(std::memory_order_relaxed);
                saveFbIdx = constrain(feedbackIntervalIdx.load(std::memory_order_relaxed), 0, 4);
            }
            
            uint32_t sr = currentSampleRate.load(std::memory_order_acquire);
            settingsMgr.save(preferences,
                               saveActiveMode,
                               saveLatMode,
                               saveFbIdx,
                               isPB2WiperMode,
                               isVolumeMode,
                               currentFxStates,
                               sr,
                               &currentSettings,
                               sizeof(AppSettings));
            settingsMgr.saveRouting(preferences, activeFxRouting);
            pedals.resumeDma();
                               
            settingsNeedSaving = false;
            
            memset(delayBuffer, 0, MAX_BUFFER_SIZE * sizeof(int16_t));
            memset(sramPitchLow, 0, SRAM_PITCH_BUF_SIZE * sizeof(int16_t));
            memset(sramPitchHigh, 0, SRAM_PITCH_BUF_SIZE * sizeof(int16_t));
            memset(fbDelayBuffer, 0, FB_BUFFER_SIZE * sizeof(int16_t));
            memset(freezeBuffer, 0, FREEZE_BUFFER_SIZE * sizeof(int16_t));
            if (diffuserBuf) memset(diffuserBuf, 0, 1024 * sizeof(float));
            
            hardwareSyncMuteFrames.store((sr / HOP_SIZE) * 0.40f, std::memory_order_release);
            if (I2SManager::bringUpWithRetry(BoardHAL::getI2SConfig(sr), HOP_SIZE, 3)) {
                vTaskDelay(pdMS_TO_TICKS(30));
            }
            
            snprintf(uiDebugMessage, sizeof(uiDebugMessage), "SAVE COMPLETE");
            
            globalAudioResetRequested.store(true, std::memory_order_release);
            std::atomic_thread_fence(std::memory_order_seq_cst);
            
            unparkAudioTasks(500);
        } else {
            snprintf(uiDebugMessage, sizeof(uiDebugMessage), "SAVE ABORTED");
        }
    }

    // panicResetRequested is cleared exclusively by Core 0 in AudioPipeline::handlePanicReset()
    
    vTaskDelay(pdMS_TO_TICKS(5));
}