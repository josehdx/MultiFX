#pragma once
#include "RoutingConfig.h"
#include "ChainEditorUI.h"
#define ENABLE_ADVANCED_TELEMETRY 

#include <Arduino.h>

#if defined(TARGET_BANANA)
    #define ENABLE_STRESS_TESTER false
#else
    #define ENABLE_STRESS_TESTER false
#endif

#include <atomic>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "driver/i2s_std.h"
#include "esp_adc/adc_continuous.h"
#include "esp_pm.h"
#include <USB.h>
#include <USBMIDI.h>
#include <Control_Surface.h>
#include <NimBLEDevice.h>
#include "PedalManager.h"
#include "SettingsManager.h"
#define HOP_SIZE 64

#include "DSPEngine.h"
#include "MonoPolyTracker.h"
#define MAX_BUFFER_SIZE 65536
#define BUFFER_MASK 0xFFFF
#define FB_BUFFER_SIZE 8192
#define FB_BUFFER_MASK 0x1FFF
#define FREEZE_BUFFER_SIZE 131072
#define DSP_TASK_STACK_BYTES 16384
#define LUT_TASK_STACK_BYTES 6144

struct __attribute__((aligned(64))) DSPCoreState {
    float fxMem[10];
    float params[10][5];
    int activeMode;
    int latMode;
    int fbIdx;
    bool w, fz, fb, hr, cp, sy, pd, ch, sw, vb;
    float vg;
    FxRoutingState routing;
    uint8_t _padding[36]; 
};

struct AppSettings {
    float fxMem[10];
    float params[10][5];
};

extern std::atomic<bool> isMonoPolyActive;
extern std::atomic<int> monoPolyAlgo;
extern VectorBiquadS3 padVectorFilter;
extern Preferences preferences;
extern SettingsManager settingsMgr;

extern volatile bool settingsNeedSaving;
extern volatile unsigned long lastParameterChangeTime;

// DEFERRED SYSTEM ACTIONS FLAGS
extern volatile bool pendingModeSwitch;
extern volatile int targetEffectMode;
extern volatile bool pendingLatencyCycle;
extern volatile bool pendingSampleRateCycle;
extern volatile bool pendingPanicReset;
extern FxRoutingState activeFxRouting;
extern FxRoutingState pendingFxRouting;
extern std::atomic<bool> pendingRoutingApply;
extern std::atomic<bool> routingFilterResetRequested;
extern bool isChainEditMode;
inline ChainEditorSession chainEditSession;
inline volatile bool pendingChainExitToBle = false;
extern bool g_inBleMidiDispatch;
extern uint8_t chainEditSlot;
extern FxRoutingState draftFxRouting;
extern int chainEditAnchorPar[10];
extern bool chainEditPotPickedUp[10];
extern char uiDebugMessage[64];
extern float fxParams[10][5];

extern const bool INVERT_PB3;

extern SemaphoreHandle_t dspLifecycleMutex;
extern std::atomic<bool> dsp_is_paused, dsp_ack_parked, lut_ack_parked, ui_clear_meters_requested, globalAudioResetRequested, panicResetRequested, bleEnabled;
extern std::atomic<bool> manualSaveRequested;

extern std::atomic<bool> dsp_ready_for_i2s;

extern std::atomic<float> pitchShiftFactor;
extern std::atomic<uint32_t> currentSampleRate;

extern bool isKnobEditMode, showBleWarning, showSavingScreen, showKnobModeScreen;
extern unsigned long warningTimer;

extern std::atomic<bool> isScreenOff;
extern std::atomic<bool> wakeupPending;
extern const unsigned long LIGHT_SLEEP_TIMEOUT;
extern const unsigned long SCREEN_OFF_TIMEOUT;

extern const float LATENCY_WINDOWS[];

extern int32_t *i2s_in_block, *i2s_out_block;
extern float *inBuf, *envBuf, *fzOutBuf, *masterGainBuf, *w1Buf, *w2Buf, *w3Buf, *padFilterBuf, *dryBuf, *fbOutBuf, *sMixBuf;

extern esp_pm_lock_handle_t dsp_cpu_lock;

extern int16_t dmaPingBuffer[HOP_SIZE];
extern int16_t dmaPongBuffer[HOP_SIZE];
extern int16_t* activeDmaReadBuf;
extern int16_t* activeDmaWriteBuf;

extern int16_t sramDryBlock[HOP_SIZE];

extern DSPCoreState dspStates[2];
extern std::atomic<DSPCoreState*> dspActiveState;
extern int dspWriteIndex;
extern std::atomic<bool> dspNeedsCommit;
extern std::atomic<bool> dspAckCommit;

extern std::atomic<uint16_t> lastActivePedal;
extern volatile uint8_t activePedalSource; // 0=CC11, 1=PB1, 2=PB2, 3=PB3

extern volatile float effectMemory[10]; 
extern volatile bool isWhammyActive, isFrozen, isFeedbackActive, isHarmonizerMode, isSynthMode, isPadMode, isCapoMode, isChorusMode, isSwellMode, isVibratoMode, isVolumeMode, isPB2WiperMode;
extern volatile float volumePedalGain;

extern std::atomic<int> latencyMode, activeEffectMode, feedbackIntervalIdx;

extern int16_t *sramPitchLow, *sramPitchHigh, *delayBuffer, *fbDelayBuffer, *freezeBuffer;
extern float *diffuserBuf;
extern int diffuserIdx;

extern TaskHandle_t audioTaskHandle, lutTaskHandle;
extern StackType_t *dspTaskStack, *lutTaskStack;
extern StaticTask_t *dspTaskTCB, *lutTaskTCB;

inline bool tryParkAudioTasks(int timeoutMs = 500) {
    if (dspLifecycleMutex) xSemaphoreTake(dspLifecycleMutex, portMAX_DELAY);
    dsp_is_paused.store(true, std::memory_order_release);
    for (int w = 0; w < timeoutMs && (!dsp_ack_parked.load(std::memory_order_acquire) || !lut_ack_parked.load(std::memory_order_acquire)); ++w) {
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    if (!dsp_ack_parked.load(std::memory_order_acquire) || !lut_ack_parked.load(std::memory_order_acquire)) {
        dsp_is_paused.store(false, std::memory_order_release);
        if (audioTaskHandle) xTaskNotifyGive(audioTaskHandle);
        if (lutTaskHandle) xTaskNotifyGive(lutTaskHandle);
        for (int w = 0; w < 100 && (dsp_ack_parked.load(std::memory_order_acquire) || lut_ack_parked.load(std::memory_order_acquire)); ++w) {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        if (dspLifecycleMutex) xSemaphoreGive(dspLifecycleMutex);
        return false;
    }
    return true;
}

inline void unparkAudioTasks(int timeoutMs = 500) {
    dsp_is_paused.store(false, std::memory_order_release);
    if (audioTaskHandle) xTaskNotifyGive(audioTaskHandle);
    if (lutTaskHandle) xTaskNotifyGive(lutTaskHandle);
    for (int w = 0; w < timeoutMs && (dsp_ack_parked.load(std::memory_order_acquire) || lut_ack_parked.load(std::memory_order_acquire)); ++w) {
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    if (dspLifecycleMutex) xSemaphoreGive(dspLifecycleMutex);
}

extern int writeIndex, fbDelayWriteIdx, sramWriteIdx;

extern std::atomic<bool> asyncLutUpdateRequested;
extern volatile bool lutNeedsUpdate;
extern float *pitchLutBufferA, *pitchLutBufferB;
extern std::atomic<float*> activePitchLUT;

extern uint32_t tap_w1_lo_1, tap_w1_lo_2, tap_w1_hi_1, tap_w1_hi_2;
extern uint32_t tap_w2_lo_1, tap_w2_lo_2, tap_w2_hi_1, tap_w2_hi_2;
extern uint32_t tap_w3_1, tap_w3_2, tap_w4_1, tap_w4_2, tap_w5_1, tap_w5_2;

extern float currentWindowSize;
extern int freezeLength;
extern bool wasFrozen;
extern volatile bool apfNeedsClear;

extern volatile float freezeRamp, chorusLfoPhase, feedbackLfoPhase, vibratoLfoPhase, swellGain, feedbackRamp;
extern float fbHpfState, feedbackFilter; 

extern std::atomic<int> hardwareSyncMuteFrames;
extern volatile bool sampleRateToggleRequested, pb2ToggleRequested;

extern std::atomic<uint32_t> lastActivityTime;

extern std::atomic<float> core0_dsp_load, core1_ctrl_load;
extern std::atomic<uint32_t> max_loop_latency_ms;
extern std::atomic<float> ui_audio_level, ui_output_level;

// --- ADVANCED DEBUG METRICS ---
extern std::atomic<uint32_t> dbg_peak_rx_cyc;
extern std::atomic<uint32_t> dbg_peak_dsp_cyc;
extern std::atomic<uint32_t> dbg_peak_tx_cyc;
extern std::atomic<uint32_t> dbg_partial_rx;
extern std::atomic<uint32_t> dbg_phase_tears;
extern std::atomic<uint32_t> dbg_rx_errors;
extern std::atomic<uint32_t> dbg_tx_errors;

#ifdef ENABLE_ADVANCED_TELEMETRY
    extern std::atomic<uint32_t> audio_underflow_count;
    extern std::atomic<uint32_t> i2s_rx_overflow_count;
    extern std::atomic<uint32_t> i2s_tx_underflow_count;
    extern std::atomic<uint32_t> dsp_stack_watermark;
    extern std::atomic<uint32_t> lut_stack_watermark;
#endif

extern volatile bool isAdcPaused;
inline std::atomic_flag adcLock = ATOMIC_FLAG_INIT;
extern adc_continuous_handle_t multifx_adc_handle;

extern volatile int latestPB1, latestPB2, latestPB3, latestPar1;
extern std::atomic<int> latestBat;
extern const int BOOT_SENSE_PIN, BLE_TOGGLE_PIN;

extern volatile uint16_t currentPB1, currentPB2, currentPB3, currentCC11;

extern USBMIDI_Interface usbmidi;
extern MIDI_PipeFactory<4> pipes;

extern PedalManager pedals;
extern volatile int latestPar2, latestPar3, latestPar4, latestPar5;