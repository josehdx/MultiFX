#pragma once
#include "SystemState.h"
#include "SystemActions.h"
#include "MidiRouter.h"
#include "BluetoothManager.h"

inline char lastMidiDebug[64] = "MIDI: WAITING FOR PACKET...";

inline bool channelMessageCallback(ChannelMessage cm) {
    lastActivityTime.store((uint32_t)millis(), std::memory_order_relaxed);

    snprintf(lastMidiDebug, sizeof(lastMidiDebug), "RX -> H:0x%02X D1:%03d D2:%03d", cm.header, cm.data1, cm.data2);
    DBG_PRINTLN(lastMidiDebug);

    if (cm.header != 0xB0) return false;

    MidiAction action = MidiRouter::parseMessage(cm.data1, cm.data2);
    if (action.event == MidiEvent::NONE) return false;

    int currentMode = (activeEffectMode.load(std::memory_order_acquire) % 10 + 10) % 10;

    switch (action.event) {
        case MidiEvent::EXPRESSION_UPDATE: {
            if (isChainEditMode) break;
            uint8_t original7Bit = action.val & 0x7F;
            uint16_t safeRawVal = (action.rawValue < 16384) ? action.rawValue : 16383;
            bool localIsVolMode = false;

            {
                CriticalSectionGuard lock(MidiRouter::paramMux);
                currentCC11 = safeRawVal;
                lastActivePedal.store(safeRawVal, std::memory_order_release);
                activePedalSource = 0;
                localIsVolMode = isVolumeMode;

                if (localIsVolMode) {
                    volumePedalGain = (float)safeRawVal / 16383.0f;
                    dspNeedsCommit.store(true, std::memory_order_release);
                } else {
                    float* currentLUT = activePitchLUT.load(std::memory_order_acquire);
                    if (currentLUT) pitchShiftFactor.store(currentLUT[safeRawVal], std::memory_order_release);
                }
            }

            if (localIsVolMode) {
                Control_Surface.sendControlChange({19, Channel_1}, original7Bit);
                BluetoothManager::sendMidiToHost(0xB0, 19, original7Bit);
            } else {
                Control_Surface.sendPitchBend(Channel_4, safeRawVal);
                BluetoothManager::sendMidiToHost(0xE3, safeRawVal & 0x7F, (safeRawVal >> 7) & 0x7F);
            }
            break;
        }
        case MidiEvent::KNOB_UPDATE: {
            if (isChainEditMode) break;
            MidiRouter::updateParameter(action.cc, action.val, currentMode, effectMemory, fxParams, lutNeedsUpdate, dspNeedsCommit, feedbackIntervalIdx, isMonoPolyActive.load(std::memory_order_acquire), &monoPolyAlgo);
            settingsNeedSaving = true;
            lastParameterChangeTime = millis();
            break;
        }
        case MidiEvent::PREV_MODE: {
            static unsigned long lastPrev = 0;
            if (action.val > 0 && millis() - lastPrev > 250) {
                lastPrev = millis();
                if (isChainEditMode) {
                    stepChainEditorCursor(-1);
                } else {
                    switchEffectMode(currentMode - 1);
                }
            }
            break;
        }
        case MidiEvent::NEXT_MODE: {
            static unsigned long lastNext = 0;
            if (action.val > 0 && millis() - lastNext > 250) {
                lastNext = millis();
                if (isChainEditMode) {
                    stepChainEditorCursor(1);
                } else {
                    switchEffectMode(currentMode + 1);
                }
            }
            break;
        }
        case MidiEvent::LATENCY_CYCLE: {
            if (isChainEditMode) break;
            static unsigned long lastLat = 0;
            if (action.val > 0 && millis() - lastLat > 500) {
                lastLat = millis();
                cycleLatencyMode();
            }
            break;
        }
        case MidiEvent::PANIC_RESET: {
            static unsigned long lastPanic = 0;
            if (action.val > 0 && millis() - lastPanic > 500) {
                lastPanic = millis();
                if (isChainEditMode) {
                    cancelChainEditMode();
                }
                triggerPanicReset();
            }
            break;
        }
        case MidiEvent::SR_TOGGLE: {
            if (isChainEditMode) break;
            static unsigned long lastSrToggle = 0;
            if (action.val > 0 && millis() - lastSrToggle > 500) {
                lastSrToggle = millis();
                uint32_t currentSr = currentSampleRate.load(std::memory_order_acquire);
                uint32_t targetSr = (currentSr == 96000) ? 48000 : 96000;
                setSampleRate(targetSr);
            }
            break;
        }
        case MidiEvent::PB2_WIPER_TOGGLE: {
            if (isChainEditMode) break;
            bool targetState = (action.val >= 64);
            if (isPB2WiperMode != targetState) {
                CriticalSectionGuard lock(MidiRouter::paramMux);
                isPB2WiperMode = targetState;
                dspNeedsCommit = true;
                pb2ToggleRequested = true;
            }
            break;
        }
        case MidiEvent::VOL_MODE_TOGGLE: {
            if (isChainEditMode) break;
            static unsigned long lastVolToggle = 0;
            if (action.val > 0 && millis() - lastVolToggle > 250) {
                lastVolToggle = millis();

                bool localIsVolMode = false;
                {
                    CriticalSectionGuard lock(MidiRouter::paramMux);
                    isVolumeMode = !isVolumeMode;
                    localIsVolMode = isVolumeMode;

                    if (!localIsVolMode) {
                        volumePedalGain = 1.0f;
                        pedals.lockPB3Whammy();
                        currentPB3 = 8192;
                        lastActivePedal.store(8192, std::memory_order_release);
                        activePedalSource = 0;
                    } else {
                        pedals.lockPB3Volume();
                        lastActivePedal.store(8192, std::memory_order_release);
                        activePedalSource = 0;
                        volumePedalGain = (float)currentPB3 / 16383.0f;
                    }

                    float* currentLUT = activePitchLUT.load(std::memory_order_acquire);
                    if (currentLUT) pitchShiftFactor.store(currentLUT[8192], std::memory_order_release);

                    dspNeedsCommit.store(true, std::memory_order_release);
                    settingsNeedSaving = true;
                    lastParameterChangeTime = millis();
                }

                if (!localIsVolMode) {
                    Control_Surface.sendPitchBend(Channel_3, 8192);
                }
                if (!g_inBleMidiDispatch) {
                    BluetoothManager::sendMidiToHost(0xB0, 6, 127);
                }
            }
            break;
        }
        case MidiEvent::TOGGLE_EFFECT: {
            static unsigned long lastTgl = 0;
            if (action.val > 0 && millis() - lastTgl > 250) {
                lastTgl = millis();

                if (isChainEditMode) {
                    toggleChainEditorEffectFromMidi(action.targetEffect);
                    break;
                }

                CriticalSectionGuard lock(MidiRouter::paramMux);
                if (action.targetEffect == 99) {
                    bool newState = !isMonoPolyActive.load(std::memory_order_acquire);
                    isMonoPolyActive.store(newState, std::memory_order_release);
                    isWhammyActive = !newState;
                }
                else if (action.targetEffect == 1) isFrozen = !isFrozen;
                else if (action.targetEffect == 2) isFeedbackActive = !isFeedbackActive;
                else if (action.targetEffect == 3) isHarmonizerMode = !isHarmonizerMode;
                else if (action.targetEffect == 4) {
                    isCapoMode = !isCapoMode;
                    lutNeedsUpdate = true;
                    asyncLutUpdateRequested.store(true, std::memory_order_release);
                }
                else if (action.targetEffect == 5) isSynthMode = !isSynthMode;
                else if (action.targetEffect == 6) isPadMode = !isPadMode;
                else if (action.targetEffect == 7) isChorusMode = !isChorusMode;
                else if (action.targetEffect == 8) isSwellMode = !isSwellMode;
                else if (action.targetEffect == 9) isVibratoMode = !isVibratoMode;

                dspNeedsCommit = true;
                settingsNeedSaving = true;
                lastParameterChangeTime = millis();
            }
            break;
        }
        case MidiEvent::STEP_TOE: {
            if (isChainEditMode) break;
            float step = (action.val >= 64) ? -1.0f : 1.0f;
            {
                CriticalSectionGuard lock(MidiRouter::paramMux);
                if (currentMode == 0 || currentMode == 1 || currentMode == 8) {
                    effectMemory[0] = constrain(effectMemory[0] + step, -24.0f, 24.0f);
                } else if (currentMode == 4) {
                    fxParams[4][1] = constrain(fxParams[4][1] + (step * 0.01f), -1.0f, 1.0f);
                } else {
                    effectMemory[currentMode] = constrain(effectMemory[currentMode] + step, -24.0f, 24.0f);
                }
            }
            lutNeedsUpdate = true;
            asyncLutUpdateRequested.store(true, std::memory_order_release);
            dspNeedsCommit = true;
            settingsNeedSaving = true;
            lastParameterChangeTime = millis();
            break;
        }
        case MidiEvent::STEP_HEEL: {
            if (isChainEditMode) break;
            float step = (action.val >= 64) ? -1.0f : 1.0f;
            {
                CriticalSectionGuard lock(MidiRouter::paramMux);
                if (currentMode == 0 || currentMode == 1 || currentMode == 8) {
                    effectMemory[1] = constrain(effectMemory[1] + step, -24.0f, 24.0f);
                } else if (currentMode == 4) {
                    effectMemory[4] = constrain(effectMemory[4] + step, -24.0f, 24.0f);
                } else if (currentMode == 2) {
                    int fbIdx = feedbackIntervalIdx.load(std::memory_order_acquire);
                    feedbackIntervalIdx.store(step > 0 ? (fbIdx + 1) % 5 : (fbIdx + 4) % 5, std::memory_order_release);
                } else {
                    effectMemory[currentMode] = constrain(effectMemory[currentMode] + step, -24.0f, 24.0f);
                }
            }
            lutNeedsUpdate = true;
            asyncLutUpdateRequested.store(true, std::memory_order_release);
            dspNeedsCommit = true;
            settingsNeedSaving = true;
            lastParameterChangeTime = millis();
            break;
        }
        case MidiEvent::ROUTING_UPDATE: {
            const uint8_t val7 = action.val & 0x7F;
            if (isChainEditMode) {
                applyChainEditorRoutingCcFromMidi(action.cc, val7);
                break;
            }

            FxRoutingState nextRouting;
            {
                CriticalSectionGuard lock(MidiRouter::paramMux);
                nextRouting = pendingRoutingApply.load(std::memory_order_acquire)
                                  ? pendingFxRouting
                                  : activeFxRouting;
            }
            switch (action.cc) {
                case RoutingMidiCC::SWELL_POS:
                    nextRouting.swellPos = static_cast<uint8_t>(decodeSwellPositionCC(val7));
                    break;
                case RoutingMidiCC::FREEZE_MODE:
                    nextRouting.freezeMode = static_cast<uint8_t>(decodeFreezeRouteCC(val7));
                    break;
                case RoutingMidiCC::SYNTH_POS:
                    nextRouting.synthPos = static_cast<uint8_t>(decodeSynthPositionCC(val7));
                    break;
                case RoutingMidiCC::PAD_ROUTE:
                    decodePadRouteCC(val7, nextRouting.padSource, nextRouting.padEnvScope);
                    break;
                case RoutingMidiCC::VIB_TARGET:
                    nextRouting.vibMask = decodeVibratoMaskCC(val7);
                    break;
                case RoutingMidiCC::CHORUS_OUT:
                    nextRouting.chorusOut = static_cast<uint8_t>(decodeChorusOutputCC(val7));
                    break;
                case RoutingMidiCC::HUB_FLAGS:
                    nextRouting.hubFlags = decodeHubFlagsCC(val7);
                    break;
                case RoutingMidiCC::FEEDBACK_SRC:
                    nextRouting.fbSource = static_cast<uint8_t>(decodeFeedbackSourceCC(val7));
                    break;
                case RoutingMidiCC::EXT_FLAGS:
                    nextRouting.extFlags = decodeExtFlagsCC(val7);
                    break;
                case RoutingMidiCC::PATH_FLAGS:
                    nextRouting.pathFlags = decodePathFlagsCC(val7);
                    break;
                case RoutingMidiCC::BAND_ENV_FLAGS:
                    nextRouting.bandEnvFlags = decodeBandEnvFlagsCC(val7);
                    break;
                case RoutingMidiCC::ADV_FLAGS:
                    nextRouting.advFlags = decodeAdvFlagsCC(val7);
                    break;
                case RoutingMidiCC::MOD_FLAGS:
                    nextRouting.modFlags = decodeModFlagsCC(val7);
                    break;
                default:
                    break;
            }
            requestFxRoutingUpdate(nextRouting);
            break;
        }
        case MidiEvent::NONE:
            break;
    }
    return false;
}
