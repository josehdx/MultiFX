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
                             
                            // CRITICAL FIX: Destroy channels BEFORE flash write to protect DMA memory mapping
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
                        }
                        
                        preferences.putBool("knobEditMode", !isKnobEditMode);
                        ESP.restart();
                    #endif
                } else if (pressDuration >= 50) {
                    #if defined(FW_MODE_HYBRID)
                        if (isKnobEditMode) {
                            showBleWarning = true;
                            warningTimer = millis();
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
                // Trigger manual save
                manualSaveRequested.store(true, std::memory_order_release);
                bootHandled = true; // Prevent multiple triggers
                lastActivityTime.store((uint32_t)millis(), std::memory_order_relaxed);
            }
        } 
        else if (currentBootState && !lastBootState) { // Button just released
            if (!bootHandled && !wakeUpConsumed && (millis() - bootPressTime < 1000)) {
                // Short press: cycle mode
                switchEffectMode(activeEffectMode.load(std::memory_order_acquire) + 1);
                lastActivityTime.store((uint32_t)millis(), std::memory_order_relaxed);
            }
            wakeUpConsumed = false; // Reset wake-up consumption on release
        }
        
        lastBootState = currentBootState;
    }

    static void processPedals() {
        // ==============================================================================
        // POLLING PAUSED: Physical PB 1-3 and PAR 1-5 processing is explicitly disabled.
        // PB4 (CC 11) will continue working as it is driven natively by MidiHandler.h
        // ==============================================================================
        return; 

#if 0
        pedals.process(latestPB1, latestPB2, latestPB3, latestPar1, latestPar2, latestPar3, latestPar4, latestPar5, isVolumeMode, INVERT_PB3);
        
        currentPB1 = pedals.getCalA(); 
        currentPB2 = pedals.getCalB(); 
        currentPB3 = pedals.getCalC(); 
        
        static int lastProcessedA = 8192;
        static int lastProcessedB = 8192;
        static int lastProcessedC = 8192;
        
        int deltaA = abs((int)currentPB1 - lastProcessedA);
        int deltaB = abs((int)currentPB2 - lastProcessedB);
        int deltaC = abs((int)currentPB3 - lastProcessedC);

        // PB1: 14-bit Pitch Bend on Channel 1
        if (!pedals.isUnpluggedA() && deltaA > 48) {
            lastProcessedA = currentPB1;
            activePedalSource = 1;
            lastActivePedal = currentPB1;
            lastActivityTime = millis();
            
            if (!asyncLutUpdateRequested.load(std::memory_order_acquire)) {
                float* currentLUT = activePitchLUT.load(std::memory_order_acquire);
                if (currentLUT) pitchShiftFactor.store(currentLUT[currentPB1], std::memory_order_release);
            }
            Control_Surface.sendPitchBend(Channel_1, currentPB1);
            BluetoothManager::sendMidiToHost(0xE0, currentPB1 & 0x7F, (currentPB1 >> 7) & 0x7F);
            pedals.updateLastMidiA();
        }
        // PB2: 14-bit Pitch Bend on Channel 2
        else if (!pedals.isUnpluggedB() && deltaB > 48) {
            lastProcessedB = currentPB2;
            activePedalSource = 2;
            lastActivePedal = currentPB2;
            lastActivityTime = millis();
            
            if (!asyncLutUpdateRequested.load(std::memory_order_acquire)) {
                float* currentLUT = activePitchLUT.load(std::memory_order_acquire);
                if (currentLUT) pitchShiftFactor.store(currentLUT[currentPB2], std::memory_order_release);
            }
            Control_Surface.sendPitchBend(Channel_2, currentPB2);
            BluetoothManager::sendMidiToHost(0xE1, currentPB2 & 0x7F, (currentPB2 >> 7) & 0x7F);
            pedals.updateLastMidiB();
        }
        // PB3: Physical Expression Treadle (Channel 3 output)
        else if (!pedals.isUnpluggedC() && deltaC > 48) {
            lastProcessedC = currentPB3;
            activePedalSource = 3;
            lastActivePedal = currentPB3;
            lastActivityTime = millis();
            
            uint8_t msb = (uint8_t)((currentPB3 >> 7) & 0x7F);
            
            if (isVolumeMode) {
                volumePedalGain = (float)currentPB3 / 16383.0f;
                dspNeedsCommit = true;
                // 7-bit Volume: CC 19 on Channel 3
                Control_Surface.sendControlChange({19, Channel_3}, msb);
                BluetoothManager::sendMidiToHost(0xB2, 19, msb); // 0xB2 = Control Change on Channel 3
            } else {
                if (!asyncLutUpdateRequested.load(std::memory_order_acquire)) {
                    float* currentLUT = activePitchLUT.load(std::memory_order_acquire);
                    if (currentLUT) pitchShiftFactor.store(currentLUT[currentPB3], std::memory_order_release);
                }
                // 14-bit Pitch Bend on Channel 3
                Control_Surface.sendPitchBend(Channel_3, currentPB3);
                BluetoothManager::sendMidiToHost(0xE2, currentPB3 & 0x7F, (currentPB3 >> 7) & 0x7F);
            }
            pedals.updateLastMidiC();
        }

        // PAR 1-5: 7-bit UI Knob Controllers (CC 24-28)
        for (int i = 0; i < 5; i++) {
            int currentParVal = pedals.getCalPar(i);
            int deltaPar = abs(currentParVal - pedals.getLastMidiPar(i));
            
            // Standard 7-bit threshold. The EMA inside PedalManager already prevents ADC noise jitter.
            if (deltaPar >= 1) { 
                pedals.updateLastMidiPar(i);
                lastActivityTime = millis();
                
                uint8_t ccCoarse = 24 + i;
                uint8_t val = (uint8_t)(currentParVal & 0x7F);
                
                // Update internal DSP state
                int currentMode = activeEffectMode.load(std::memory_order_acquire);
                {
                    CriticalSectionGuard lock(MidiRouter::paramMux);
                    MidiRouter::updateParameter(ccCoarse, val, currentMode, effectMemory, fxParams, lutNeedsUpdate, dspNeedsCommit, feedbackIntervalIdx);
                    settingsNeedSaving = true; 
                    lastParameterChangeTime = millis();
                }

                // Forward 7-bit CC via USB-MIDI
                Control_Surface.sendControlChange({ccCoarse, Channel_1}, val);
                // Forward 7-bit CC via BLE-MIDI
                BluetoothManager::sendMidiToHost(0xB0, ccCoarse, val);
            }
        }
#endif
    }
};