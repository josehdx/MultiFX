#pragma once
#include <Arduino.h>
#include "esp_task_wdt.h"
#include "SystemState.h"
#include "SettingsManager.h"
#include "BananaHardware.h"
#include "LUTManager.h"
#include "AudioBufferManager.h"
#include "I2SManager.h"
#include "BluetoothManager.h"
#include "SystemActions.h"
#include "MidiHandler.h"
#include "StressTester.h"
#include "AudioTask.h"
#include "LUTTask.h"

class SystemBootloader {
public:
    static void run() {
        if (!dspLifecycleMutex) dspLifecycleMutex = xSemaphoreCreateMutex();
        DBG_PRINTLN("[INIT 1/8] Initializing NVS Flash...");
        esp_err_t err = nvs_flash_init();
        if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
            ESP_ERROR_CHECK(nvs_flash_erase());
            err = nvs_flash_init();
        }
        ESP_ERROR_CHECK(err);
        settingsMgr.init(preferences);
        
        isKnobEditMode = preferences.getBool("knobEditMode", false);
        
        DBG_PRINTLN("[INIT 2/8] Setting up Control Surface MIDI & Bluetooth...");
        if (!isKnobEditMode) {
            Control_Surface >> pipes >> usbmidi;
            usbmidi >> pipes >> Control_Surface;
            Control_Surface.setMIDIInputCallbacks(channelMessageCallback, nullptr, nullptr, nullptr);
            Control_Surface.begin();
            
            BluetoothManager::initDualRole();
        } else {
            Control_Surface >> pipes >> usbmidi;
            usbmidi >> pipes >> Control_Surface;
            Control_Surface.setMIDIInputCallbacks(channelMessageCallback, nullptr, nullptr, nullptr);
            Control_Surface.begin();
        }

        DBG_PRINTLN("[INIT 3/8] Allocating System Tables, Audio Buffers & Task Stacks...");
        dspTaskStack = (StackType_t*)heap_caps_aligned_alloc(16, DSP_TASK_STACK_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        dspTaskTCB = (StaticTask_t*)heap_caps_aligned_alloc(16, sizeof(StaticTask_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        lutTaskStack = (StackType_t*)heap_caps_aligned_alloc(16, LUT_TASK_STACK_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        lutTaskTCB   = (StaticTask_t*)heap_caps_aligned_alloc(16, sizeof(StaticTask_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (!dspTaskStack || !dspTaskTCB || !lutTaskStack || !lutTaskTCB) {
            abort();
        }

        LUTManager::allocateAll();
        LUTManager::generateStaticTables();
        AudioBufferManager::allocate();
        monoPolyEngine.allocateBuffers();

        uint32_t rawSr = preferences.getUInt("sampleRate", 96000);
        uint32_t loadedSr = (rawSr == 48000 || rawSr == 96000) ? rawSr : 96000;
        currentSampleRate.store(loadedSr, std::memory_order_release);
        
        padVectorFilter.setLPF(1200.0f, (float)loadedSr);

        DBG_PRINTLN("[INIT 4/8] Setting up Analog Inputs...");
        analogReadResolution(12);
#if defined(TARGET_LILYGO) && USE_ESP32S3_ADC_DMA
        static const uint8_t kLilygoAdc1Pins[] = {1, 2, 3, 4, 10};
        pedals.begin(kLilygoAdc1Pins, sizeof(kLilygoAdc1Pins) / sizeof(kLilygoAdc1Pins[0]), true);
#endif

        DBG_PRINTLN("[INIT 5/8] Configuring Power Lock...");
        esp_pm_lock_create(ESP_PM_CPU_FREQ_MAX, 0, "DSP_Max_CPU", &dsp_cpu_lock);
        if(dsp_cpu_lock != NULL) esp_pm_lock_acquire(dsp_cpu_lock);

        activeEffectMode.store(0, std::memory_order_release);
        latencyMode.store(constrain(preferences.getInt("latMode", 0), 0, 3), std::memory_order_release);
        
        isPB2WiperMode = preferences.getBool("pb2Wiper", false);
        // Always boot in normal Whammy/Expression mode
        isVolumeMode = false;
        volumePedalGain = 1.0f;
        
        freezeLength = loadedSr;
        feedbackIntervalIdx.store(constrain(preferences.getInt("fbIdx", 0), 0, 4), std::memory_order_release);

        activeFxRouting = settingsMgr.loadRouting(preferences);
        pendingFxRouting = activeFxRouting;
        dspStates[0].routing = activeFxRouting;
        dspStates[1].routing = activeFxRouting;

        AppSettings savedSettings;
        size_t len = preferences.getBytes("dspData", &savedSettings, sizeof(AppSettings));
        if(len == sizeof(AppSettings)) {
            for(int i = 0; i < 10; i++) {
                effectMemory[i] = savedSettings.fxMem[i];
                for(int p = 0; p < 5; p++) fxParams[i][p] = savedSettings.params[i][p];
            }
        }

        commitDSPState();
        pedals.resetToCenter();

        pinMode(BOOT_SENSE_PIN, INPUT_PULLUP);
        pinMode(BLE_TOGGLE_PIN, INPUT_PULLUP);
        lastActivityTime.store((uint32_t)millis(), std::memory_order_relaxed);

        DBG_PRINTLN("[INIT 6/8] Calibrating Expression Pedals...");
        calibratePBs();

        DSPCoreState* activeDSP = dspActiveState.load(std::memory_order_acquire);
        LUTManager::updateDynamicLUT(activeDSP->cp, activeDSP->w, activeDSP->activeMode, effectMemory, activeDSP->fbIdx, loadedSr);
        
        // --- SYNC ACTIVE DSP BUFFER ON BOOT ---
        float* sourceLut = LUTManager::pitchShiftLUT.load(std::memory_order_acquire);
        float* destLut = activePitchLUT.load(std::memory_order_acquire);
        if (sourceLut && destLut) {
            memcpy(destLut, sourceLut, 16384 * sizeof(float));
        }
        if (destLut) pitchShiftFactor.store(destLut[8192], std::memory_order_release);

        DBG_PRINTLN("[INIT 7/8] Configuring Watchdog & Spawning Core 0 (Audio) / Core 1 (LUT) Tasks...");

#if defined(ESP_IDF_VERSION) && ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
        esp_task_wdt_config_t twdt_config = {
            .timeout_ms = 5000,
            .idle_core_mask = (1 << 0) | (1 << 1),
            .trigger_panic = true,
        };
        esp_task_wdt_reconfigure(&twdt_config);
#else
        esp_task_wdt_init(5, true);
#endif
        
        // CRITICAL FIX: Ensure tasks start in a parked state before spawning
        if (dspLifecycleMutex) xSemaphoreTake(dspLifecycleMutex, portMAX_DELAY);
        dsp_is_paused.store(true, std::memory_order_release);

        if (dspTaskStack != nullptr && dspTaskTCB != nullptr) {
            audioTaskHandle = xTaskCreateStaticPinnedToCore(AudioDSPTask, "DSP", DSP_TASK_STACK_BYTES, NULL, 20, dspTaskStack, dspTaskTCB, 0);
        }
        if (lutTaskStack != nullptr && lutTaskTCB != nullptr) {
            lutTaskHandle = xTaskCreateStaticPinnedToCore(LUTUpdateTask, "LUT_Task", LUT_TASK_STACK_BYTES, NULL, 1, lutTaskStack, lutTaskTCB, 1);
        }

        // Wait for tasks to spin up and park safely (bounded)
        for (int w = 0; w < 500 && (!dsp_ack_parked.load(std::memory_order_acquire) || !lut_ack_parked.load(std::memory_order_acquire)); ++w) {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        
        // CRITICAL FIX: Enable hardware DMA *before* unparking the task. 
        // This ensures the hardware starts pumping data EXACTLY as the software wakes up to consume it.
        hardwareSyncMuteFrames.store((loadedSr / HOP_SIZE) * 0.40f, std::memory_order_release);
        if (I2SManager::bringUpWithRetry(BoardHAL::getI2SConfig(loadedSr), HOP_SIZE, 3)) {
            vTaskDelay(pdMS_TO_TICKS(30)); // Allow external DAC/ADC PLLs to lock with live MCLK/BCLK
        }

        // Immediately unpark the tasks to consume the perfectly aligned Phase 0 frame
        dsp_is_paused.store(false, std::memory_order_release);
        if (audioTaskHandle) xTaskNotifyGive(audioTaskHandle);
        if (lutTaskHandle) xTaskNotifyGive(lutTaskHandle);
        
        for (int w = 0; w < 500 && (dsp_ack_parked.load(std::memory_order_acquire) || lut_ack_parked.load(std::memory_order_acquire)); ++w) {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        if (dspLifecycleMutex) xSemaphoreGive(dspLifecycleMutex);

        // Hardware Mute Frames already armed prior to task unpark
        DBG_PRINTLN("--- SETUP COMPLETE: ENTERING MAIN SYSTEM LOOP ---");
    }
};