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
        static bool gpio14Handled = false;
        static unsigned long bootPressTime = 0;
        static bool bootHandled = false;
        static bool wakeUpConsumed = false;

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
                    gpio14Handled = true;
                    bootHandled = true;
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
                gpio14Handled = false;
                lastActivityTime.store((uint32_t)millis(), std::memory_order_relaxed);
            } else {
                if (!gpio14Handled) {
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

                                pedals.pauseDma();
                                I2SManager::disableAndDestroyChannels();

                                AppSettings cs;
                                uint16_t fxStates = 0;
                                {
                                    CriticalSectionGuard lock(MidiRouter::paramMux);
                                    for(int i=0; i<10; i++) {
                                        cs.fxMem[i] = effectMemory[i];
                                        for(int p=0; p<5; p++) cs.params[i][p] = fxParams[i][p];
                                    }
                                    fxStates = packLiveFxStatesMaskLocked();
                                }

                                settingsMgr.save(preferences, activeEffectMode.load(std::memory_order_acquire),
                                                  latencyMode.load(std::memory_order_acquire),
                                                  constrain(feedbackIntervalIdx.load(std::memory_order_acquire), 0, 4),
                                                  isPB2WiperMode, isVolumeMode, fxStates,
                                                  currentSampleRate.load(std::memory_order_acquire),
                                                  &cs, sizeof(AppSettings));
                                settingsMgr.saveRouting(preferences, activeFxRouting);
                            }

                            preferences.putBool("knobEditMode", !isKnobEditMode);
                            ESP.restart();
                        #endif
                    } else if (pressDuration >= 50) {
                        #if defined(FW_MODE_HYBRID)
                            if (isKnobEditMode) {
                                if (isChainEditMode) {
                                    stepChainEditorSubTab(1);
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
                gpio14Handled = false;
            }
            gpio14LastState = reading;
        } else if (!reading && !gpio14LastState && !gpio14Handled) {
            #if defined(FW_MODE_HYBRID)
            if (isKnobEditMode && isChainEditMode && (millis() - gpio14PressTime >= 700)) {
                cancelChainEditMode();
                gpio14Handled = true;
                lastActivityTime.store((uint32_t)millis(), std::memory_order_relaxed);
            }
            #endif
        }

        if (showBleWarning && (millis() - warningTimer > 3000)) showBleWarning = false;

        bool currentBootState = (REG_READ(GPIO_IN_REG) & (1 << BOOT_SENSE_PIN)) != 0;

        if (!currentBootState && lastBootState) {
            bootPressTime = millis();
            bootHandled = false;
            lastActivityTime.store((uint32_t)millis(), std::memory_order_relaxed);

            if (isScreenOff.load(std::memory_order_acquire)) {
                wakeUpConsumed = true;
            } else {
                wakeUpConsumed = false;
            }
        }
        else if (!currentBootState && !lastBootState) {
            if (!bootHandled && !wakeUpConsumed && (millis() - bootPressTime >= 1000)) {
                if (isKnobEditMode && isChainEditMode) {
                    commitChainEditMode();
                }
                if (!pendingChainExitToBle) {
                    manualSaveRequested.store(true, std::memory_order_release);
                }
                bootHandled = true;
                lastActivityTime.store((uint32_t)millis(), std::memory_order_relaxed);
            }
        }
        else if (currentBootState && !lastBootState) {
            if (!bootHandled && !wakeUpConsumed && (millis() - bootPressTime < 1000)) {
                if (isKnobEditMode && isChainEditMode) {
                    stepChainEditorCursor(1);
                } else {
                    switchEffectMode(activeEffectMode.load(std::memory_order_acquire) + 1);
                }
                lastActivityTime.store((uint32_t)millis(), std::memory_order_relaxed);
            }
            wakeUpConsumed = false;
        }

        lastBootState = currentBootState;
    }

    static void processPedals() {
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

        if (!pedals.isUnpluggedA() && valA != lastSentA) {
            lastSentA = valA;
            activePedalSource = 1;
            lastActivePedal = static_cast<uint16_t>(valA);
            lastActivityTime = nowMs;

            if (!asyncLutUpdateRequested.load(std::memory_order_acquire)) {
                float* currentLUT = activePitchLUT.load(std::memory_order_acquire);
                if (currentLUT) pitchShiftFactor.store(currentLUT[valA], std::memory_order_release);
            }
            if (!isChainEditMode) {
                Control_Surface.sendPitchBend(Channel_1, static_cast<uint16_t>(valA));
                const bool isSnapA = (valA == 0 || valA == 8192 || valA == 16383);
                if (isSnapA || static_cast<uint32_t>(nowMs - lastBleSendA) >= 10u) {
                    lastBleSendA = nowMs;
                    BluetoothManager::sendMidiToHost(0xE0, static_cast<uint8_t>(valA & 0x7F), static_cast<uint8_t>((valA >> 7) & 0x7F));
                }
            }
            pedals.updateLastMidiA();
        }
        if (!pedals.isUnpluggedB() && valB != lastSentB) {
            lastSentB = valB;
            activePedalSource = 2;
            lastActivePedal = static_cast<uint16_t>(valB);
            lastActivityTime = nowMs;

            if (!asyncLutUpdateRequested.load(std::memory_order_acquire)) {
                float* currentLUT = activePitchLUT.load(std::memory_order_acquire);
                if (currentLUT) pitchShiftFactor.store(currentLUT[valB], std::memory_order_release);
            }
            if (!isChainEditMode) {
                Control_Surface.sendPitchBend(Channel_2, static_cast<uint16_t>(valB));
                const bool isSnapB = (valB == 0 || valB == 8192 || valB == 16383);
                if (isSnapB || static_cast<uint32_t>(nowMs - lastBleSendB) >= 10u) {
                    lastBleSendB = nowMs;
                    BluetoothManager::sendMidiToHost(0xE1, static_cast<uint8_t>(valB & 0x7F), static_cast<uint8_t>((valB >> 7) & 0x7F));
                }
            }
            pedals.updateLastMidiB();
        }
        if (!pedals.isUnpluggedC() && valC != lastSentC) {
            lastSentC = valC;
            activePedalSource = 3;
            lastActivePedal = static_cast<uint16_t>(valC);
            lastActivityTime = nowMs;

            uint8_t msb = static_cast<uint8_t>((valC >> 7) & 0x7F);

            if (isVolumeMode) {
                volumePedalGain = static_cast<float>(valC) / 16383.0f;
                dspNeedsCommit = true;
                if (!isChainEditMode && pedals.hasChangedC()) {
                    Control_Surface.sendControlChange({19, Channel_3}, msb);
                    BluetoothManager::sendMidiToHost(0xB2, 19, msb);
                }
            } else {
                if (!asyncLutUpdateRequested.load(std::memory_order_acquire)) {
                    float* currentLUT = activePitchLUT.load(std::memory_order_acquire);
                    if (currentLUT) pitchShiftFactor.store(currentLUT[valC], std::memory_order_release);
                }
                if (!isChainEditMode) {
                    Control_Surface.sendPitchBend(Channel_3, static_cast<uint16_t>(valC));
                    const bool isSnapC = (valC == 0 || valC == 8192 || valC == 16383);
                    if (isSnapC || static_cast<uint32_t>(nowMs - lastBleSendC) >= 10u) {
                        lastBleSendC = nowMs;
                        BluetoothManager::sendMidiToHost(0xE2, static_cast<uint8_t>(valC & 0x7F), msb);
                    }
                }
            }
            pedals.updateLastMidiC();
        }

#if defined(TARGET_LILYGO)
        static constexpr int kActiveParCount = 1;
#else
        static constexpr int kActiveParCount = 5;
#endif
        for (int i = 0; i < kActiveParCount; i++) {
            int currentParVal = pedals.getCalPar(i);
            int deltaPar = abs(currentParVal - pedals.getLastMidiPar(i));

            if (isKnobEditMode && isChainEditMode) {
                if (i == 0) {
                    const int clamped7 = constrain(currentParVal, 0, 127);
                    if (deltaPar >= MIDI_HYST_7BIT_CC || !chainEditSession.pickup.hasBaseline) {
                        pedals.updateLastMidiPar(0);
                        lastActivityTime = nowMs;
                        applyChainEditorPot(static_cast<uint8_t>(clamped7));
                    }
                }
                continue;
            }

            if (deltaPar >= MIDI_HYST_7BIT_CC) {
                pedals.updateLastMidiPar(i);
                lastActivityTime = nowMs;

                uint8_t ccCoarse = static_cast<uint8_t>(24 + i);
                uint8_t val = static_cast<uint8_t>(currentParVal & 0x7F);

                int currentMode = activeEffectMode.load(std::memory_order_acquire);
                {
                    CriticalSectionGuard lock(MidiRouter::paramMux);
                    MidiRouter::updateParameter(ccCoarse, val, currentMode, effectMemory, fxParams, lutNeedsUpdate, dspNeedsCommit, feedbackIntervalIdx, isMonoPolyActive.load(std::memory_order_acquire), &monoPolyAlgo);
                    settingsNeedSaving = true;
                    lastParameterChangeTime = nowMs;
                }

                Control_Surface.sendControlChange({ccCoarse, Channel_1}, val);
                BluetoothManager::sendMidiToHost(0xB0, ccCoarse, val);
            }
        }
    }
};
