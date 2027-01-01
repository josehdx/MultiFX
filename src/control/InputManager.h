#pragma once
#include "SystemState.h"
#include "SystemActions.h"
#include "MidiRouter.h"
#include "BluetoothManager.h"

class InputManager {
public:
    static void processInputs(bool currentBtState) {
        static unsigned long gpio14PressTime = 0, lastDebounceTime = 0;
        static bool gpio14LastState = HIGH, lastBootState = HIGH;

        bool reading = (REG_READ(GPIO_IN_REG) & (1 << BLE_TOGGLE_PIN)) != 0;
        bool bootComboRead = (REG_READ(GPIO_IN_REG) & (1 << BOOT_SENSE_PIN)) != 0;
        static unsigned long comboPressStart = 0;
        static bool comboConsumed = false;
        static bool comboTriggered = false;

        #if defined(FW_MODE_HYBRID)
        if (isKnobEditMode) {
            const bool key2Pressed = !reading;
            const bool bootPressed = !bootComboRead;
            if (key2Pressed && bootPressed) {
                if (comboPressStart == 0) {
                    comboPressStart = millis();
                } else if (!comboTriggered && (millis() - comboPressStart >= 350)) {
                    comboTriggered = true;
                    comboConsumed = true;
                    lastActivityTime.store((uint32_t)millis(), std::memory_order_relaxed);
                    if (!isChainEditMode) {
                        enterChainEditMode();
                    } else {
                        commitChainEditMode();
                    }
                }
                gpio14LastState = reading;
                lastBootState = bootComboRead;
                return;
            } else {
                comboPressStart = 0;
                comboTriggered = false;
                if (comboConsumed) {
                    if (!key2Pressed && !bootPressed) {
                        comboConsumed = false;
                    }
                    gpio14LastState = reading;
                    lastBootState = bootComboRead;
                    return;
                }
            }
        } else {
            comboPressStart = 0;
            comboTriggered = false;
            comboConsumed = false;
        }
        #endif

        if (reading != gpio14LastState && (millis() - lastDebounceTime) > 50) {
            lastDebounceTime = millis();
            
            if (!reading) { 
                gpio14PressTime = millis();
                lastActivityTime.store((uint32_t)millis(), std::memory_order_relaxed);
            } else {
                unsigned long pressDuration = millis() - gpio14PressTime;
                if (pressDuration >= 1000) {
                    #if defined(FW_MODE_HYBRID)
                        DSPCoreState* activeDSP = dspActiveState.load(std::memory_order_acquire);
                        uint32_t watermarkVal = 0;
                        #ifdef ENABLE_ADVANCED_TELEMETRY
                            watermarkVal = lut_stack_watermark.load(std::memory_order_relaxed);
                        #endif
                        if (!isKnobEditMode) {
                            showKnobModeScreen = true;
                            BoardHAL::updateUI(activeDSP, currentPB1, currentPB2, currentPB3, currentCC11,
                                               ui_audio_level.load(std::memory_order_acquire),
                                               ui_output_level.load(std::memory_order_acquire),
                                               core0_dsp_load.load(std::memory_order_relaxed),
                                               core1_ctrl_load.load(std::memory_order_relaxed),
                                               currentSampleRate.load(std::memory_order_acquire),
                                               max_loop_latency_ms.exchange(0, std::memory_order_relaxed),
                                               audio_underflow_count.load(std::memory_order_relaxed),
                                               watermarkVal, currentBtState, latestBat,
                                               isMonoPolyActive.load(std::memory_order_acquire),
                                               uiDebugMessage);
                            vTaskDelay(pdMS_TO_TICKS(150));
                        } else {
                            showSavingScreen = true;
                            BoardHAL::updateUI(activeDSP, currentPB1, currentPB2, currentPB3, currentCC11,
                                               ui_audio_level.load(std::memory_order_acquire),
                                               ui_output_level.load(std::memory_order_acquire),
                                               core0_dsp_load.load(std::memory_order_relaxed),
                                               core1_ctrl_load.load(std::memory_order_relaxed),
                                               currentSampleRate.load(std::memory_order_acquire),
                                               max_loop_latency_ms.exchange(0, std::memory_order_relaxed),
                                               audio_underflow_count.load(std::memory_order_relaxed),
                                               watermarkVal, currentBtState, latestBat,
                                               isMonoPolyActive.load(std::memory_order_acquire),
                                               uiDebugMessage);
                            vTaskDelay(pdMS_TO_TICKS(150));
                            
                            dsp_is_paused.store(true, std::memory_order_release);
                            while(!dsp_ack_parked.load(std::memory_order_acquire) || !lut_ack_parked.load(std::memory_order_acquire)) {
                                 vTaskDelay(pdMS_TO_TICKS(1)); 
                             }
                             
                            // CRITICAL FIX: Pause ADC DMA and destroy I2S channels BEFORE flash write
                            pedals.pauseDma();
                            I2SManager::disableAndDestroyChannels();
                             
                            AppSettings cs; 
                            {
                                CriticalSectionGuard lock(MidiRouter::paramMux);
                                for(int i=0; i<10; i++) {
                                    cs.fxMem[i]=activeDSP->fxMem[i];
                                    for(int p=0; p<5; p++) cs.params[i][p]=activeDSP->params[i][p];
                                }
                            }
                            
                            uint16_t fxStates=0; 
                            if(activeDSP->w) fxStates|=(1<<0); if(activeDSP->fz) fxStates|=(1<<1); 
                            if(activeDSP->fb) fxStates|=(1<<2); if(activeDSP->hr) fxStates|=(1<<3); 
                            if(activeDSP->cp) fxStates|=(1<<4); if(activeDSP->sy) fxStates|=(1<<5); 
                            if(activeDSP->pd) fxStates|=(1<<6); if(activeDSP->ch) fxStates|=(1<<7); 
                            if(activeDSP->sw) fxStates|=(1<<8); if(activeDSP->vb) fxStates|=(1<<9); 
                            
                            settingsMgr.save(preferences, activeDSP->activeMode, activeDSP->latMode,
                                              constrain(activeDSP->fbIdx,0,4), isPB2WiperMode,
                                              isVolumeMode, fxStates, currentSampleRate.load(std::memory_order_acquire),
                                              &cs, sizeof(AppSettings));
                            if (isChainEditMode) {
                                activeFxRouting = draftFxRouting;
                                sanitizeFxRouting(activeFxRouting);
                                isChainEditMode = false;
                            }
                            settingsMgr.saveRouting(preferences, activeFxRouting);
                        }
                        
                        preferences.putBool("knobEditMode", !isKnobEditMode);
                        ESP.restart();
                    #endif
                } else if (pressDuration >= 50) {
                    #if defined(FW_MODE_HYBRID)
                        if (isKnobEditMode) {
                            if (isChainEditMode) {
                                cancelChainEditMode();
                            } else {
                                showBleWarning = true;
                                warningTimer = millis();
                            }
                        } else {
                            cycleLatencyMode();
                        }
                    #else
                        cycleLatencyMode();
                    #endif
                }
            }
            gpio14LastState = reading;
        }

        if (showBleWarning && (millis() - warningTimer > 3000)) showBleWarning = false;

        // BOOT BUTTON LOGIC (GPIO 0)
        static unsigned long bootPressTime = 0;
        static bool bootHandled = false;
        static bool wakeUpConsumed = false;
        
        bool currentBootState = (REG_READ(GPIO_IN_REG) & (1 << BOOT_SENSE_PIN)) != 0; // LOW when pressed
        
        if (!currentBootState && lastBootState) { // Button just pressed
            bootPressTime = millis();
            bootHandled = false;
            lastActivityTime.store((uint32_t)millis(), std::memory_order_relaxed);
            
            // If the screen was off, consume this press solely for waking up
            if (isScreenOff.load(std::memory_order_acquire)) {
                wakeUpConsumed = true;
            } else {
                wakeUpConsumed = false;
            }
        } 
        else if (!currentBootState && !lastBootState) { // Button is being held
            if (!bootHandled && !wakeUpConsumed && (millis() - bootPressTime >= 1000)) {
                if (isKnobEditMode && isChainEditMode) {
                    commitChainEditMode();
                }
                // Trigger manual save
                manualSaveRequested.store(true, std::memory_order_release);
                bootHandled = true; // Prevent multiple triggers
                lastActivityTime.store((uint32_t)millis(), std::memory_order_relaxed);
            }
        } 
        else if (currentBootState && !lastBootState) { // Button just released
            if (!bootHandled && !wakeUpConsumed && (millis() - bootPressTime < 1000)) {
                if (isKnobEditMode && isChainEditMode) {
                    static const char* kSlotNames[5] = {"SW", "SY", "FZ", "PD", "HUB"};
                    chainEditSlot = static_cast<uint8_t>((chainEditSlot + 1) % 5);
                    chainEditAnchorPar[chainEditSlot] = pedals.getCalPar(0);
                    chainEditPotPickedUp[chainEditSlot] = false;
                    snprintf(uiDebugMessage, sizeof(uiDebugMessage), "CHAIN SLOT: %s", kSlotNames[chainEditSlot]);
                } else {
                    // Short press: cycle mode
                    switchEffectMode(activeEffectMode.load(std::memory_order_acquire) + 1);
                }
                lastActivityTime.store((uint32_t)millis(), std::memory_order_relaxed);
            }
            wakeUpConsumed = false; // Reset wake-up consumption on release
        }
        
        lastBootState = currentBootState;
    }

    static void processPedals() {
        // Continuous DMA drain + 200 Hz (5 ms) float DSP tick with MIDI_HYST_14BIT
        // and exact snap-to-0 / snap-to-8192 / snap-to-16383 already applied in PedalManager.
        if (!pedals.update(isVolumeMode, INVERT_PB3)) {
            return;
        }

        currentPB1 = static_cast<uint16_t>(pedals.getCalA());
        currentPB2 = static_cast<uint16_t>(pedals.getCalB());
        currentPB3 = static_cast<uint16_t>(pedals.getCalC());

        static int32_t lastSentA = 8192;
        static int32_t lastSentB = 8192;
        static int32_t lastSentC = 8192;
        static uint32_t lastBleSendA = 0;
        static uint32_t lastBleSendB = 0;
        static uint32_t lastBleSendC = 0;

        const uint32_t nowMs = static_cast<uint32_t>(millis());
        const int32_t valA = static_cast<int32_t>(currentPB1);
        const int32_t valB = static_cast<int32_t>(currentPB2);
        const int32_t valC = static_cast<int32_t>(currentPB3);

        // PB1: 14-bit Pitch Bend on Channel 1 (no legacy delta gate; transmit on every clean 14-bit change)
        if (!pedals.isUnpluggedA() && valA != lastSentA) {
            lastSentA = valA;
            activePedalSource = 1;
            lastActivePedal = static_cast<uint16_t>(valA);
            lastActivityTime = nowMs;

            if (!asyncLutUpdateRequested.load(std::memory_order_acquire)) {
                float* currentLUT = activePitchLUT.load(std::memory_order_acquire);
                if (currentLUT) pitchShiftFactor.store(currentLUT[valA], std::memory_order_release);
            }
            Control_Surface.sendPitchBend(Channel_1, static_cast<uint16_t>(valA));
            const bool isSnapA = (valA == 0 || valA == 8192 || valA == 16383);
            if (isSnapA || static_cast<uint32_t>(nowMs - lastBleSendA) >= 10u) {
                lastBleSendA = nowMs;
                BluetoothManager::sendMidiToHost(0xE0, static_cast<uint8_t>(valA & 0x7F), static_cast<uint8_t>((valA >> 7) & 0x7F));
            }
            pedals.updateLastMidiA();
        }
        // PB2: 14-bit Pitch Bend on Channel 2 (independent if so simultaneous movements do not starve)
        if (!pedals.isUnpluggedB() && valB != lastSentB) {
            lastSentB = valB;
            activePedalSource = 2;
            lastActivePedal = static_cast<uint16_t>(valB);
            lastActivityTime = nowMs;

            if (!asyncLutUpdateRequested.load(std::memory_order_acquire)) {
                float* currentLUT = activePitchLUT.load(std::memory_order_acquire);
                if (currentLUT) pitchShiftFactor.store(currentLUT[valB], std::memory_order_release);
            }
            Control_Surface.sendPitchBend(Channel_2, static_cast<uint16_t>(valB));
            const bool isSnapB = (valB == 0 || valB == 8192 || valB == 16383);
            if (isSnapB || static_cast<uint32_t>(nowMs - lastBleSendB) >= 10u) {
                lastBleSendB = nowMs;
                BluetoothManager::sendMidiToHost(0xE1, static_cast<uint8_t>(valB & 0x7F), static_cast<uint8_t>((valB >> 7) & 0x7F));
            }
            pedals.updateLastMidiB();
        }
        // PB3: Physical Expression Treadle (Channel 3 output; independent if)
        if (!pedals.isUnpluggedC() && valC != lastSentC) {
            lastSentC = valC;
            activePedalSource = 3;
            lastActivePedal = static_cast<uint16_t>(valC);
            lastActivityTime = nowMs;

            uint8_t msb = static_cast<uint8_t>((valC >> 7) & 0x7F);

            if (isVolumeMode) {
                volumePedalGain = static_cast<float>(valC) / 16383.0f;
                dspNeedsCommit = true;
                // 7-bit Volume: CC 19 on Channel 3 (hysteresis applied in PedalDspProcessor)
                if (pedals.hasChangedC()) {
                    Control_Surface.sendControlChange({19, Channel_3}, msb);
                    BluetoothManager::sendMidiToHost(0xB2, 19, msb); // 0xB2 = Control Change on Channel 3
                }
            } else {
                if (!asyncLutUpdateRequested.load(std::memory_order_acquire)) {
                    float* currentLUT = activePitchLUT.load(std::memory_order_acquire);
                    if (currentLUT) pitchShiftFactor.store(currentLUT[valC], std::memory_order_release);
                }
                // 14-bit Pitch Bend on Channel 3 (no legacy delta gate)
                Control_Surface.sendPitchBend(Channel_3, static_cast<uint16_t>(valC));
                const bool isSnapC = (valC == 0 || valC == 8192 || valC == 16383);
                if (isSnapC || static_cast<uint32_t>(nowMs - lastBleSendC) >= 10u) {
                    lastBleSendC = nowMs;
                    BluetoothManager::sendMidiToHost(0xE2, static_cast<uint8_t>(valC & 0x7F), msb);
                }
            }
            pedals.updateLastMidiC();
        }

        // PAR knobs: only PAR1 (i < 1) is active on TARGET_LILYGO; PAR1-5 on other targets
#if defined(TARGET_LILYGO)
        static constexpr int kActiveParCount = 1;
#else
        static constexpr int kActiveParCount = 5;
#endif
        for (int i = 0; i < kActiveParCount; i++) {
            int currentParVal = pedals.getCalPar(i);
            int deltaPar = abs(currentParVal - pedals.getLastMidiPar(i));

            if (isKnobEditMode && isChainEditMode) {
                const int targetSlot = (kActiveParCount == 1) ? static_cast<int>(chainEditSlot % 5) : i;
                if (!chainEditPotPickedUp[targetSlot]) {
                    if (abs(currentParVal - chainEditAnchorPar[targetSlot]) >= 6) {
                        chainEditPotPickedUp[targetSlot] = true;
                    } else {
                        continue;
                    }
                }
                if (deltaPar >= MIDI_HYST_7BIT_CC) {
                    pedals.updateLastMidiPar(i);
                    lastActivityTime = nowMs;
                    applyChainPotValue(targetSlot, static_cast<uint8_t>(currentParVal & 0x7F));
                }
                continue;
            }

            // Standard 7-bit CC threshold (96-count 14-bit hysteresis already applied in PedalDspProcessor).
            if (deltaPar >= MIDI_HYST_7BIT_CC) {
                pedals.updateLastMidiPar(i);
                lastActivityTime = nowMs;

                uint8_t ccCoarse = static_cast<uint8_t>(24 + i);
                uint8_t val = static_cast<uint8_t>(currentParVal & 0x7F);

                // Update internal DSP state
                int currentMode = activeEffectMode.load(std::memory_order_acquire);
                {
                    CriticalSectionGuard lock(MidiRouter::paramMux);
                    MidiRouter::updateParameter(ccCoarse, val, currentMode, effectMemory, fxParams, lutNeedsUpdate, dspNeedsCommit, feedbackIntervalIdx, isMonoPolyActive.load(std::memory_order_acquire), &monoPolyAlgo);
                    settingsNeedSaving = true;
                    lastParameterChangeTime = nowMs;
                }

                // Forward 7-bit CC via USB-MIDI
                Control_Surface.sendControlChange({ccCoarse, Channel_1}, val);
                // Forward 7-bit CC via BLE-MIDI
                BluetoothManager::sendMidiToHost(0xB0, ccCoarse, val);
            }
        }
    }
};