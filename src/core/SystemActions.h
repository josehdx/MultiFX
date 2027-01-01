#pragma once

#include "SystemState.h"
#include "BoardHAL.h"
#include "MidiRouter.h"
#include "I2SManager.h"
#include "SpinlockGuard.h"

// Non-blocking trigger
inline void switchEffectMode(int newMode) {
    targetEffectMode = (newMode % 10 + 10) % 10;
    pendingModeSwitch = true;
}

// Executed safely outside interrupts
inline void executeModeSwitch() {
    int safeMode = (targetEffectMode % 10 + 10) % 10;
    snprintf(uiDebugMessage, sizeof(uiDebugMessage), "MODE: %d", safeMode);

    {
        CriticalSectionGuard lock(MidiRouter::paramMux);
        activeEffectMode.store(safeMode, std::memory_order_release);
        
        // Clear secondary effect states first for a clean mode swap
        isFrozen         = false;
        isFeedbackActive = false;
        isHarmonizerMode = false;
        isCapoMode       = false;
        isSynthMode      = false;
        isPadMode        = false;
        isChorusMode     = false;
        isSwellMode      = false;
        isVibratoMode    = false;
        
        // Polyphonic Whammy is global whenever Mono Whammy is not active
        bool monoActive = isMonoPolyActive.load(std::memory_order_acquire);
        isWhammyActive = !monoActive;
        
        // Activate only the selected mode's effect
        switch (safeMode) {
            case 0: break;
            case 1: isFrozen         = true; break;
            case 2: isFeedbackActive = true; break;
            case 3: isHarmonizerMode = true; break;
            case 4: isCapoMode       = true; break;
            case 5: isSynthMode      = true; break;
            case 6: isPadMode        = true; break;
            case 7: isChorusMode     = true; break;
            case 8: isSwellMode      = true; break;
            case 9: isVibratoMode    = true; break;
        }
    }
    DBG_PRINTF("[SYSTEM] Switched Effect Mode cleanly to: %d\n", safeMode);
    
    dspNeedsCommit = true;
    lutNeedsUpdate = true;
    asyncLutUpdateRequested.store(true, std::memory_order_release);
    settingsNeedSaving = true; 
    lastParameterChangeTime = millis();
}

// Non-blocking trigger
inline void triggerPanicReset() {
    pendingPanicReset = true;
}

// Executed safely outside interrupts
inline void executePanicReset() {
    snprintf(uiDebugMessage, sizeof(uiDebugMessage), "PANIC RESET");
    panicResetRequested.store(true, std::memory_order_release);
    
    bool exitedVolumeMode = false;
    {
        CriticalSectionGuard lock(MidiRouter::paramMux);
        // Disable Mono Whammy and re-engage Poly Whammy
        isMonoPolyActive.store(false, std::memory_order_release);
        isWhammyActive = true;
        
        if (isVolumeMode) {
            isVolumeMode = false;
            volumePedalGain = 1.0f; 
            pedals.lockPB3Whammy(); 
            currentPB3 = 8192; 
            lastActivePedal.store(8192, std::memory_order_release);
            activePedalSource = 0;
            exitedVolumeMode = true;
        }
    }

    if (exitedVolumeMode) {
        Control_Surface.sendPitchBend(Channel_3, 8192);
        float* currentLUT = activePitchLUT.load(std::memory_order_acquire);
        if (currentLUT) pitchShiftFactor.store(currentLUT[8192], std::memory_order_release);
    }
    
    switchEffectMode(0);
}

inline bool commitDSPState() {
    CriticalSectionGuard lock(MidiRouter::paramMux);
    if (!dspAckCommit.load(std::memory_order_acquire)) return false;
    
    DSPCoreState* backBuffer = &dspStates[dspWriteIndex];
    
    for(int i=0; i<10; i++) {
        backBuffer->fxMem[i] = effectMemory[i];
        for(int j=0; j<5; j++) backBuffer->params[i][j] = fxParams[i][j];
    }
    
    backBuffer->activeMode = activeEffectMode.load(std::memory_order_relaxed);
    backBuffer->latMode = latencyMode.load(std::memory_order_relaxed);
    backBuffer->fbIdx = feedbackIntervalIdx.load(std::memory_order_relaxed);
    
    backBuffer->w = isWhammyActive;
    backBuffer->fz = isFrozen;
    backBuffer->fb = isFeedbackActive;
    backBuffer->hr = isHarmonizerMode;
    backBuffer->cp = isCapoMode;
    backBuffer->sy = isSynthMode;
    backBuffer->pd = isPadMode;
    backBuffer->ch = isChorusMode;
    backBuffer->sw = isSwellMode;
    backBuffer->vb = isVibratoMode;
    backBuffer->vg = volumePedalGain;
    backBuffer->routing = activeFxRouting;
    
    dspAckCommit.store(false, std::memory_order_release); 
    dspActiveState.store(backBuffer, std::memory_order_release);
    dspWriteIndex = (dspWriteIndex + 1) & 1;          
    
    return true;
}

inline void calibratePBs() {
    if (pedals.isDmaActive()) {
        // Keep the float centers already captured in pedals.begin(); just drain DMA once
        // and sync initial PAR knob positions so boot frame 1 does not overwrite saved NVS CC 24.
        pedals.pollDma();
        pedals.syncInitialPars();
        return;
    }

    for(int i=0; i<50; i++) { 
        BoardHAL::fetchADC(multifx_adc_handle, isAdcPaused, latestPB1, latestPB2, latestPB3, latestPar1, latestBat); 
        vTaskDelay(pdMS_TO_TICKS(1)); 
    }
    long s1=0, s2=0, s3=0; 
    for(int i=1; i<=250; i++) { 
        BoardHAL::fetchADC(multifx_adc_handle, isAdcPaused, latestPB1, latestPB2, latestPB3, latestPar1, latestBat); 
        s1+=latestPB1; s2+=latestPB2; s3+=latestPB3; 
    } 
    pedals.setCenters(s1/250, s2/250, s3/250);
    pedals.syncInitialPars();
}

// Non-blocking trigger for constrained Modular FX Routing updates
inline void requestFxRoutingUpdate(const FxRoutingState& nextRouting) {
    FxRoutingState clean = nextRouting;
    sanitizeFxRouting(clean);
    {
        CriticalSectionGuard lock(MidiRouter::paramMux);
        pendingFxRouting = clean;
    }
    pendingRoutingApply.store(true, std::memory_order_release);
}

// Executed safely outside interrupts on Core 1 via park-and-mute barrier (~40 ms pause)
inline bool executePendingRoutingApply() {
    if (!pendingRoutingApply.exchange(false, std::memory_order_acq_rel)) {
        return false;
    }

    FxRoutingState nextRouting;
    {
        CriticalSectionGuard lock(MidiRouter::paramMux);
        nextRouting = pendingFxRouting;
        if (fxRoutingEquals(activeFxRouting, nextRouting)) {
            return false;
        }
    }

    snprintf(uiDebugMessage, sizeof(uiDebugMessage), "ROUTE APPLY");
    uint32_t currentSr = currentSampleRate.load(std::memory_order_acquire);
    int muteFrames = static_cast<int>((currentSr / HOP_SIZE) * 0.04f);
    if (muteFrames < 12) muteFrames = 12;
    hardwareSyncMuteFrames.store(muteFrames, std::memory_order_release);

    if (!tryParkAudioTasks(500)) {
        snprintf(uiDebugMessage, sizeof(uiDebugMessage), "ROUTE PARK ERR");
        return false;
    }

    {
        CriticalSectionGuard lock(MidiRouter::paramMux);
        activeFxRouting = nextRouting;
        dspStates[0].routing = nextRouting;
        dspStates[1].routing = nextRouting;
    }

    if (diffuserBuf) memset(diffuserBuf, 0, 1024 * sizeof(float));
    routingFilterResetRequested.store(true, std::memory_order_release);
    hardwareSyncMuteFrames.store(muteFrames, std::memory_order_release);
    dspNeedsCommit.store(true, std::memory_order_release);
    std::atomic_thread_fence(std::memory_order_seq_cst);

    unparkAudioTasks(500);

    settingsNeedSaving = true;
    lastParameterChangeTime = millis();
    DBG_PRINTF("[ROUTING] Applied SW=%u FZ=%u SY=%u PD=%u/%u VB=%u CH=%u\n",
               nextRouting.swellPos, nextRouting.freezeMode, nextRouting.synthPos,
               nextRouting.padSource, nextRouting.padEnvScope,
               nextRouting.vibTarget, nextRouting.chorusOut);
    return true;
}

// Broadcast current Modular FX Routing over BLE-MIDI (CC 20..23, 29..30)
inline void broadcastFxRoutingOverBle(const FxRoutingState& r) {
    BluetoothManager::sendMidiToHost(0xB0, RoutingMidiCC::SWELL_POS,   encodeSwellPositionCC(r.swellPos));
    BluetoothManager::sendMidiToHost(0xB0, RoutingMidiCC::FREEZE_MODE, encodeFreezeRouteCC(r.freezeMode));
    BluetoothManager::sendMidiToHost(0xB0, RoutingMidiCC::SYNTH_POS,   encodeSynthPositionCC(r.synthPos));
    BluetoothManager::sendMidiToHost(0xB0, RoutingMidiCC::PAD_ROUTE,   encodePadRouteCC(r.padSource, r.padEnvScope));
    BluetoothManager::sendMidiToHost(0xB0, RoutingMidiCC::VIB_TARGET,  encodeVibratoTargetCC(r.vibTarget));
    BluetoothManager::sendMidiToHost(0xB0, RoutingMidiCC::CHORUS_OUT,  encodeChorusOutputCC(r.chorusOut));
}

inline void enterChainEditMode() {
    {
        CriticalSectionGuard lock(MidiRouter::paramMux);
        draftFxRouting = activeFxRouting;
    }
    for (int i = 0; i < 5; i++) {
        chainEditAnchorPar[i] = pedals.getCalPar(i);
        chainEditPotPickedUp[i] = false;
    }
    chainEditSlot = 0;
    isChainEditMode = true;
    snprintf(uiDebugMessage, sizeof(uiDebugMessage), "CHAIN EDIT");
}

inline void cancelChainEditMode() {
    {
        CriticalSectionGuard lock(MidiRouter::paramMux);
        draftFxRouting = activeFxRouting;
    }
    isChainEditMode = false;
    snprintf(uiDebugMessage, sizeof(uiDebugMessage), "CHAIN CANCEL");
}

inline bool commitChainEditMode() {
    FxRoutingState staged;
    bool changed = false;
    {
        CriticalSectionGuard lock(MidiRouter::paramMux);
        staged = draftFxRouting;
        sanitizeFxRouting(staged);
        changed = !fxRoutingEquals(staged, activeFxRouting);
    }
    isChainEditMode = false;
    if (changed) {
        requestFxRoutingUpdate(staged);
        snprintf(uiDebugMessage, sizeof(uiDebugMessage), "CHAIN COMMIT");
    } else {
        snprintf(uiDebugMessage, sizeof(uiDebugMessage), "CHAIN OK");
    }
    return changed;
}

inline void applyChainPotValue(int slot, uint8_t val7) {
    val7 &= 0x7F;
    CriticalSectionGuard lock(MidiRouter::paramMux);
    switch (slot) {
        case 0:
            draftFxRouting.swellPos = static_cast<uint8_t>(decodeSwellPositionCC(val7));
            break;
        case 1:
            draftFxRouting.synthPos = static_cast<uint8_t>(decodeSynthPositionCC(val7));
            break;
        case 2:
            draftFxRouting.freezeMode = static_cast<uint8_t>(decodeFreezeRouteCC(val7));
            break;
        case 3:
            decodePadRouteCC(val7, draftFxRouting.padSource, draftFxRouting.padEnvScope);
            break;
        case 4: {
            // 6 detented zones combining VibratoTarget (3) x ChorusOutputMode (2)
            if (val7 <= 21) {
                draftFxRouting.vibTarget = static_cast<uint8_t>(VibratoTarget::WHAMMY_ONLY);
                draftFxRouting.chorusOut = static_cast<uint8_t>(ChorusOutputMode::SHARED_DIFFUSER);
            } else if (val7 <= 42) {
                draftFxRouting.vibTarget = static_cast<uint8_t>(VibratoTarget::GLOBAL_PITCH_BUS);
                draftFxRouting.chorusOut = static_cast<uint8_t>(ChorusOutputMode::SHARED_DIFFUSER);
            } else if (val7 <= 63) {
                draftFxRouting.vibTarget = static_cast<uint8_t>(VibratoTarget::HARMONY_ONLY);
                draftFxRouting.chorusOut = static_cast<uint8_t>(ChorusOutputMode::SHARED_DIFFUSER);
            } else if (val7 <= 84) {
                draftFxRouting.vibTarget = static_cast<uint8_t>(VibratoTarget::WHAMMY_ONLY);
                draftFxRouting.chorusOut = static_cast<uint8_t>(ChorusOutputMode::DIRECT_MIXDOWN);
            } else if (val7 <= 105) {
                draftFxRouting.vibTarget = static_cast<uint8_t>(VibratoTarget::GLOBAL_PITCH_BUS);
                draftFxRouting.chorusOut = static_cast<uint8_t>(ChorusOutputMode::DIRECT_MIXDOWN);
            } else {
                draftFxRouting.vibTarget = static_cast<uint8_t>(VibratoTarget::HARMONY_ONLY);
                draftFxRouting.chorusOut = static_cast<uint8_t>(ChorusOutputMode::DIRECT_MIXDOWN);
            }
            break;
        }
        default:
            break;
    }
}

// Non-blocking trigger
inline void cycleLatencyMode() {
    pendingLatencyCycle = true;
}

// Executed safely outside interrupts
inline void executeLatencyCycle() {
    snprintf(uiDebugMessage, sizeof(uiDebugMessage), "LATENCY CYCLE");
    if (!tryParkAudioTasks(500)) {
        snprintf(uiDebugMessage, sizeof(uiDebugMessage), "PARK TIMEOUT");
        return;
    }
    
    I2SManager::disableAndDestroyChannels();
    
    latencyMode.store((latencyMode.load(std::memory_order_acquire) + 1) % 4, std::memory_order_release);
    
    memset(delayBuffer, 0, MAX_BUFFER_SIZE * sizeof(int16_t)); 
    memset(sramPitchLow, 0, SRAM_PITCH_BUF_SIZE * sizeof(int16_t));
    memset(sramPitchHigh, 0, SRAM_PITCH_BUF_SIZE * sizeof(int16_t));
    memset(fbDelayBuffer, 0, FB_BUFFER_SIZE * sizeof(int16_t)); 
    memset(freezeBuffer, 0, FREEZE_BUFFER_SIZE * sizeof(int16_t));
    if (diffuserBuf) memset(diffuserBuf, 0, 1024 * sizeof(float));
    
    uint32_t currentSr = currentSampleRate.load(std::memory_order_acquire);
    hardwareSyncMuteFrames.store((currentSr / HOP_SIZE) * 0.40f, std::memory_order_release);
    if (!I2SManager::bringUpWithRetry(BoardHAL::getI2SConfig(currentSr), HOP_SIZE, 3)) {
        snprintf(uiDebugMessage, sizeof(uiDebugMessage), "I2S REINIT ERR");
    }

    globalAudioResetRequested.store(true, std::memory_order_release);
    dspNeedsCommit.store(true, std::memory_order_release);
    std::atomic_thread_fence(std::memory_order_seq_cst);
    
    unparkAudioTasks(500);
    
    settingsNeedSaving = true; 
    lastParameterChangeTime = millis();
}

// Non-blocking trigger
inline void setSampleRate(uint32_t targetSr) {
    if (currentSampleRate.load(std::memory_order_acquire) == targetSr) return;
    pendingSampleRateCycle = true;
}

// Executed safely outside interrupts
inline void executeSampleRateCycle() {
    uint32_t prevSr = currentSampleRate.load(std::memory_order_acquire);
    uint32_t targetSr = (prevSr == 96000) ? 48000 : 96000;
    snprintf(uiDebugMessage, sizeof(uiDebugMessage), "SR TOGGLE: %lu", targetSr);
    
    if (!tryParkAudioTasks(500)) {
        snprintf(uiDebugMessage, sizeof(uiDebugMessage), "PARK TIMEOUT");
        return;
    }
    
    settingsNeedSaving = false;
    DBG_PRINTF("[SYSTEM] Reconfiguring I2S Clock to %lu Hz...\n", targetSr);
    
    I2SManager::disableAndDestroyChannels();
    vTaskDelay(pdMS_TO_TICKS(250));
    
    memset(delayBuffer, 0, MAX_BUFFER_SIZE * sizeof(int16_t)); 
    memset(sramPitchLow, 0, SRAM_PITCH_BUF_SIZE * sizeof(int16_t)); 
    memset(sramPitchHigh, 0, SRAM_PITCH_BUF_SIZE * sizeof(int16_t)); 
    memset(fbDelayBuffer, 0, FB_BUFFER_SIZE * sizeof(int16_t)); 
    memset(freezeBuffer, 0, FREEZE_BUFFER_SIZE * sizeof(int16_t)); 
    if(diffuserBuf) memset(diffuserBuf, 0, 1024 * sizeof(float));

    bool i2sOk = I2SManager::bringUpWithRetry(BoardHAL::getI2SConfig(targetSr), HOP_SIZE, 3);
    if (!i2sOk) {
        targetSr = prevSr;
        snprintf(uiDebugMessage, sizeof(uiDebugMessage), "SR REVERT: %lu", targetSr);
        i2sOk = I2SManager::bringUpWithRetry(BoardHAL::getI2SConfig(targetSr), HOP_SIZE, 3);
    }

    currentSampleRate.store(targetSr, std::memory_order_release);
    padVectorFilter.setLPF(1200.0f, (float)targetSr);
    freezeLength = targetSr;
    lutNeedsUpdate = true;
    asyncLutUpdateRequested.store(true, std::memory_order_release);
    globalAudioResetRequested.store(true, std::memory_order_release); 
    hardwareSyncMuteFrames.store((targetSr/HOP_SIZE)*0.40f, std::memory_order_release);

    if (i2sOk) {
        vTaskDelay(pdMS_TO_TICKS(30));
    }
    
    std::atomic_thread_fence(std::memory_order_seq_cst);
    
    unparkAudioTasks(500);
    
    pedals.triggerSystemRecovery(); 
    settingsNeedSaving = true; 
    lastParameterChangeTime = millis();
}

inline void turnScreenOff() {
    if(!isScreenOff.load(std::memory_order_acquire)) {
#if defined(TFT_BL)
        digitalWrite(TFT_BL, LOW);
#else
        digitalWrite(38, LOW);
#endif
        isScreenOff.store(true, std::memory_order_release);
    }
}

inline void turnScreenOn() {
    if(isScreenOff.load(std::memory_order_acquire)) {
#if defined(TFT_BL)
        digitalWrite(TFT_BL, HIGH);
#else
        digitalWrite(38, HIGH);
#endif
        isScreenOff.store(false, std::memory_order_release);
    }
}

inline void goToLightSleep() {
    if (!tryParkAudioTasks(500)) {
        lastActivityTime.store((uint32_t)millis(), std::memory_order_relaxed);
        return;
    }
    turnScreenOff();
    
    I2SManager::disableAndDestroyChannels();
    
    isAdcPaused = true;
    pedals.pauseDma();
    if (multifx_adc_handle != NULL) {
        adc_continuous_stop(multifx_adc_handle);
    }
    
    if (dsp_cpu_lock != NULL) esp_pm_lock_release(dsp_cpu_lock);
    
    while ((REG_READ(GPIO_IN_REG) & (1 << BOOT_SENSE_PIN)) &&
           (REG_READ(GPIO_IN_REG) & (1 << BLE_TOGGLE_PIN))) {
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    
    if (dsp_cpu_lock != NULL) esp_pm_lock_acquire(dsp_cpu_lock);
    
    if (multifx_adc_handle != NULL) {
        adc_continuous_start(multifx_adc_handle);
    }
    pedals.resumeDma();
    isAdcPaused = false;
    
    memset(delayBuffer, 0, MAX_BUFFER_SIZE * sizeof(int16_t)); 
    memset(sramPitchLow, 0, SRAM_PITCH_BUF_SIZE * sizeof(int16_t));
    memset(sramPitchHigh, 0, SRAM_PITCH_BUF_SIZE * sizeof(int16_t));
    memset(fbDelayBuffer, 0, FB_BUFFER_SIZE * sizeof(int16_t)); 
    memset(freezeBuffer, 0, FREEZE_BUFFER_SIZE * sizeof(int16_t));
    if (diffuserBuf) memset(diffuserBuf, 0, 1024 * sizeof(float));
    
    uint32_t wakeSr = currentSampleRate.load(std::memory_order_acquire);
    hardwareSyncMuteFrames.store((wakeSr / HOP_SIZE) * 0.40f, std::memory_order_release);
    globalAudioResetRequested.store(true, std::memory_order_release);

    // Enable hardware DMA with bounded retry BEFORE stabilization wait so external codec PLLs receive live clocks
    if (I2SManager::bringUpWithRetry(BoardHAL::getI2SConfig(wakeSr), HOP_SIZE, 3)) {
        vTaskDelay(pdMS_TO_TICKS(30));
    }

    std::atomic_thread_fence(std::memory_order_seq_cst);
    
    unparkAudioTasks(500);
    
    turnScreenOn();
    pedals.triggerSystemRecovery(); 
    lastActivityTime.store((uint32_t)millis(), std::memory_order_relaxed);
}

inline void recoverDeadI2S() {
    if (dsp_is_paused.load(std::memory_order_acquire)) return;
    if (I2SManager::rx_chan != NULL && I2SManager::tx_chan != NULL) return;
    if (!tryParkAudioTasks(500)) return;

    if (I2SManager::rx_chan == NULL || I2SManager::tx_chan == NULL) {
        I2SManager::disableAndDestroyChannels();
        uint32_t sr = currentSampleRate.load(std::memory_order_acquire);
        hardwareSyncMuteFrames.store((sr / HOP_SIZE) * 0.40f, std::memory_order_release);
        globalAudioResetRequested.store(true, std::memory_order_release);
        if (I2SManager::bringUpWithRetry(BoardHAL::getI2SConfig(sr), HOP_SIZE, 3)) {
            snprintf(uiDebugMessage, sizeof(uiDebugMessage), "I2S RECOVERED");
            vTaskDelay(pdMS_TO_TICKS(30));
        } else {
            snprintf(uiDebugMessage, sizeof(uiDebugMessage), "I2S RETRY FAIL");
        }
        std::atomic_thread_fence(std::memory_order_seq_cst);
    }
    unparkAudioTasks(500);
}