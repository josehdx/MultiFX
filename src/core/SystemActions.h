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
    DBG_PRINTF("[ROUTING] Applied SW=%u FZ=%u SY=%u PD=%u/%u VB=0x%X CH=%u FB=%u H=0x%02X E=0x%02X P=0x%02X B=0x%02X A=0x%02X M=0x%02X\n",
               nextRouting.swellPos, nextRouting.freezeMode, nextRouting.synthPos,
               nextRouting.padSource, nextRouting.padEnvScope,
               nextRouting.vibMask, nextRouting.chorusOut, nextRouting.fbSource,
               nextRouting.hubFlags, nextRouting.extFlags, nextRouting.pathFlags,
               nextRouting.bandEnvFlags, nextRouting.advFlags, nextRouting.modFlags);
    return true;
}

// Broadcast current Modular FX Routing over BLE-MIDI (CC 20..23, 29..36)
inline void broadcastFxRoutingOverBle(const FxRoutingState& r) {
    BluetoothManager::sendMidiToHost(0xB0, RoutingMidiCC::SWELL_POS,      encodeSwellPositionCC(r.swellPos));
    BluetoothManager::sendMidiToHost(0xB0, RoutingMidiCC::FREEZE_MODE,    encodeFreezeRouteCC(r.freezeMode));
    BluetoothManager::sendMidiToHost(0xB0, RoutingMidiCC::SYNTH_POS,      encodeSynthPositionCC(r.synthPos));
    BluetoothManager::sendMidiToHost(0xB0, RoutingMidiCC::PAD_ROUTE,      encodePadRouteCC(r.padSource, r.padEnvScope));
    BluetoothManager::sendMidiToHost(0xB0, RoutingMidiCC::VIB_TARGET,     encodeVibratoMaskCC(r.vibMask));
    BluetoothManager::sendMidiToHost(0xB0, RoutingMidiCC::CHORUS_OUT,     encodeChorusOutputCC(r.chorusOut));
    BluetoothManager::sendMidiToHost(0xB0, RoutingMidiCC::HUB_FLAGS,      encodeHubFlagsCC(r.hubFlags));
    BluetoothManager::sendMidiToHost(0xB0, RoutingMidiCC::FEEDBACK_SRC,   encodeFeedbackSourceCC(r.fbSource));
    BluetoothManager::sendMidiToHost(0xB0, RoutingMidiCC::EXT_FLAGS,      encodeExtFlagsCC(r.extFlags));
    BluetoothManager::sendMidiToHost(0xB0, RoutingMidiCC::PATH_FLAGS,     encodePathFlagsCC(r.pathFlags));
    BluetoothManager::sendMidiToHost(0xB0, RoutingMidiCC::BAND_ENV_FLAGS, encodeBandEnvFlagsCC(r.bandEnvFlags));
    BluetoothManager::sendMidiToHost(0xB0, RoutingMidiCC::ADV_FLAGS,      encodeAdvFlagsCC(r.advFlags));
    BluetoothManager::sendMidiToHost(0xB0, RoutingMidiCC::MOD_FLAGS,      encodeModFlagsCC(r.modFlags));
}

inline uint16_t packLiveFxStatesMaskLocked() {
    uint16_t mask = 0;
    if (isWhammyActive)   mask |= (1u << 0);
    if (isFrozen)         mask |= (1u << 1);
    if (isFeedbackActive) mask |= (1u << 2);
    if (isHarmonizerMode) mask |= (1u << 3);
    if (isCapoMode)       mask |= (1u << 4);
    if (isSynthMode)      mask |= (1u << 5);
    if (isPadMode)        mask |= (1u << 6);
    if (isChorusMode)     mask |= (1u << 7);
    if (isSwellMode)      mask |= (1u << 8);
    if (isVibratoMode)    mask |= (1u << 9);
    return mask;
}

inline float currentChainPotNorm() {
    int raw7 = pedals.getCalPar(0);
    if (raw7 < 0) raw7 = 0;
    if (raw7 > 127) raw7 = 127;
    return static_cast<float>(raw7) / 127.0f;
}

inline void syncChainSessionMirrors() {
    char statusBuf[64] = {};
    {
        CriticalSectionGuard lock(MidiRouter::paramMux);
        draftFxRouting = chainEditSession.draftRouting;
        chainEditSlot = modeToChainSlot(chainEditSession.cursorMode);
        chainEditSession.formatStatusLine(statusBuf);
    }
    snprintf(uiDebugMessage, sizeof(uiDebugMessage), "%s", statusBuf);
}

inline void updateChainEditStatusMessage(int /*slot*/) {
    syncChainSessionMirrors();
}

inline void enterChainEditMode() {
    const float potNorm = currentChainPotNorm();
    const int curMode = (activeEffectMode.load(std::memory_order_acquire) % 10 + 10) % 10;
    {
        CriticalSectionGuard lock(MidiRouter::paramMux);
        const bool liveFx[10] = {
            isWhammyActive, isFrozen, isFeedbackActive, isHarmonizerMode, isCapoMode,
            isSynthMode, isPadMode, isChorusMode, isSwellMode, isVibratoMode
        };
        const bool liveMono = isMonoPolyActive.load(std::memory_order_acquire);
        const float polyDry = fxParams[0][0];
        const float monoDry = 1.0f - fxParams[0][4];
        chainEditSession.begin(activeFxRouting, liveFx, liveMono, isVolumeMode, curMode, potNorm, polyDry, monoDry, monoPolyAlgo.load(std::memory_order_relaxed));
        draftFxRouting = chainEditSession.draftRouting;
        chainEditSlot = modeToChainSlot(chainEditSession.cursorMode);
    }
    for (int i = 0; i < 10; i++) {
        chainEditAnchorPar[i] = pedals.getCalPar(i % 5);
        chainEditPotPickedUp[i] = false;
    }
    isChainEditMode = true;
    syncChainSessionMirrors();
}

inline void cancelChainEditMode() {
    {
        CriticalSectionGuard lock(MidiRouter::paramMux);
        draftFxRouting = activeFxRouting;
        chainEditSession.draftRouting = chainEditSession.liveRouting;
        for (int i = 0; i < 10; ++i) {
            chainEditSession.draftFxEnabled[i] = chainEditSession.liveFxEnabled[i];
        }
        chainEditSession.draftMonoPoly = chainEditSession.liveMonoPoly;
        chainEditSession.exitToBle = false;
    }
    isChainEditMode = false;
    pedals.syncInitialPars();
    snprintf(uiDebugMessage, sizeof(uiDebugMessage), "CHAIN CANCEL");
}

inline bool commitChainEditMode() {
    FxRoutingState stagedRouting;
    bool routingChanged = false;
    bool fxChanged = false;
    bool needLutRefresh = false;
    bool wantExitToBle = false;
    int focusMode = 0;
    {
        CriticalSectionGuard lock(MidiRouter::paramMux);
        stagedRouting = chainEditSession.draftRouting;
        sanitizeFxRouting(stagedRouting);
        routingChanged = !fxRoutingEquals(stagedRouting, activeFxRouting);
        fxChanged = chainEditSession.hasFxStateChanges();
        wantExitToBle = chainEditSession.exitToBle;
        focusMode = chainEditSession.cursorMode % 10;

        if (fxChanged) {
            const bool prevCapo = isCapoMode;
            const bool prevMono = isMonoPolyActive.load(std::memory_order_acquire);
            isWhammyActive   = chainEditSession.draftFxEnabled[0];
            isFrozen         = chainEditSession.draftFxEnabled[1];
            isFeedbackActive = chainEditSession.draftFxEnabled[2];
            isHarmonizerMode = chainEditSession.draftFxEnabled[3];
            isCapoMode       = chainEditSession.draftFxEnabled[4];
            isSynthMode      = chainEditSession.draftFxEnabled[5];
            isPadMode        = chainEditSession.draftFxEnabled[6];
            isChorusMode     = chainEditSession.draftFxEnabled[7];
            isSwellMode      = chainEditSession.draftFxEnabled[8];
            isVibratoMode    = chainEditSession.draftFxEnabled[9];
            isMonoPolyActive.store(chainEditSession.draftMonoPoly, std::memory_order_release);
            if (prevCapo != isCapoMode || prevMono != chainEditSession.draftMonoPoly) {
                needLutRefresh = true;
            }
        }
        activeEffectMode.store(focusMode, std::memory_order_release);
        draftFxRouting = stagedRouting;
    }

    isChainEditMode = false;
    pedals.syncInitialPars();

    if (needLutRefresh) {
        lutNeedsUpdate = true;
        asyncLutUpdateRequested.store(true, std::memory_order_release);
    }
    dspNeedsCommit.store(true, std::memory_order_release);
    if (fxChanged || routingChanged) {
        settingsNeedSaving = true;
        lastParameterChangeTime = millis();
    }

    if (wantExitToBle) {
        {
            CriticalSectionGuard lock(MidiRouter::paramMux);
            activeFxRouting = stagedRouting;
            pendingFxRouting = stagedRouting;
        }
        pendingRoutingApply.store(false, std::memory_order_release);
        pendingChainExitToBle = true;
        snprintf(uiDebugMessage, sizeof(uiDebugMessage), "SAVE -> BLE...");
        return fxChanged || routingChanged;
    }

    if (routingChanged) {
        requestFxRoutingUpdate(stagedRouting);
        snprintf(uiDebugMessage, sizeof(uiDebugMessage), "CHAIN COMMIT");
    } else if (fxChanged) {
        snprintf(uiDebugMessage, sizeof(uiDebugMessage), "FX CHAIN SET");
    } else {
        snprintf(uiDebugMessage, sizeof(uiDebugMessage), "CHAIN OK");
    }
    return fxChanged || routingChanged;
}

inline void stepChainEditorCursor(int delta) {
    const float potNorm = currentChainPotNorm();
    {
        CriticalSectionGuard lock(MidiRouter::paramMux);
        chainEditSession.stepCursor(delta, potNorm);
    }
    syncChainSessionMirrors();
}

inline void stepChainEditorSubTab(int delta = 1) {
    const float potNorm = currentChainPotNorm();
    {
        CriticalSectionGuard lock(MidiRouter::paramMux);
        chainEditSession.stepSubTab(delta, potNorm);
    }
    syncChainSessionMirrors();
}

inline void toggleChainEditorFocusedFx() {
    const float potNorm = currentChainPotNorm();
    {
        CriticalSectionGuard lock(MidiRouter::paramMux);
        chainEditSession.toggleFocusedFxEnabled(potNorm);
    }
    syncChainSessionMirrors();
}

inline void applyChainEditorPot(uint8_t val7) {
    {
        CriticalSectionGuard lock(MidiRouter::paramMux);
        chainEditSession.applyPot7Bit(val7);
    }
    syncChainSessionMirrors();
}

inline void applyChainPotValue(int /*slot*/, uint8_t val7) {
    applyChainEditorPot(val7);
}

inline void toggleChainEditorEffectFromMidi(int targetEffect) {
    const float potNorm = currentChainPotNorm();
    {
        CriticalSectionGuard lock(MidiRouter::paramMux);
        chainEditSession.toggleEffectFromMidiTarget(targetEffect, potNorm);
    }
    syncChainSessionMirrors();
}

inline void applyChainEditorRoutingCcFromMidi(uint8_t cc, uint8_t val7) {
    const float potNorm = currentChainPotNorm();
    {
        CriticalSectionGuard lock(MidiRouter::paramMux);
        chainEditSession.applyRoutingMidiCc(cc, val7, potNorm);
    }
    syncChainSessionMirrors();
}

inline void executeChainExitToBle(bool btConnected) {
#if defined(FW_MODE_HYBRID)
    DSPCoreState* activeDSP = dspActiveState.load(std::memory_order_acquire);
    uint32_t watermarkVal = 0;
    #ifdef ENABLE_ADVANCED_TELEMETRY
    watermarkVal = lut_stack_watermark.load(std::memory_order_relaxed);
    #endif

    showSavingScreen = true;
    if (activeDSP) {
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
    }
    vTaskDelay(pdMS_TO_TICKS(150));

    tryParkAudioTasks(500);
    pedals.pauseDma();
    I2SManager::disableAndDestroyChannels();

    AppSettings cs;
    memset(&cs, 0, sizeof(AppSettings));
    uint16_t fxStatesMask = 0;
    int actMode = 0;
    int latM = 0;
    int fbI = 0;
    FxRoutingState routeToSave;
    {
        CriticalSectionGuard lock(MidiRouter::paramMux);
        for (int i = 0; i < 10; ++i) {
            cs.fxMem[i] = effectMemory[i];
            for (int p = 0; p < 5; ++p) cs.params[i][p] = fxParams[i][p];
        }
        fxStatesMask = packLiveFxStatesMaskLocked();
        actMode = activeEffectMode.load(std::memory_order_relaxed);
        latM = latencyMode.load(std::memory_order_relaxed);
        fbI = constrain(feedbackIntervalIdx.load(std::memory_order_relaxed), 0, 4);
        routeToSave = activeFxRouting;
    }

    settingsMgr.save(preferences, actMode, latM, fbI, isPB2WiperMode,
                     isVolumeMode, fxStatesMask, currentSampleRate.load(std::memory_order_acquire),
                     &cs, sizeof(AppSettings));
    settingsMgr.saveRouting(preferences, routeToSave);
    preferences.putBool("knobEditMode", false);
    ESP.restart();
#else
    (void)btConnected;
#endif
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