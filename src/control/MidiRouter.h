#pragma once

#include <Arduino.h>
#include <atomic>
#include "SystemState.h"
#include "freertos/FreeRTOS.h"
#include "SpinlockGuard.h"

enum class MidiEvent : uint8_t {
    NONE = 0,
    EXPRESSION_UPDATE,
    KNOB_UPDATE,
    PREV_MODE,
    NEXT_MODE,
    LATENCY_CYCLE,
    PANIC_RESET,
    SR_TOGGLE,
    PB2_WIPER_TOGGLE,
    VOL_MODE_TOGGLE,
    TOGGLE_EFFECT,
    STEP_TOE,   // CC 17
    STEP_HEEL,  // CC 18
    ROUTING_UPDATE  // CC 20..23, 29..30
};

struct MidiAction {
    MidiEvent event = MidiEvent::NONE;
    uint8_t cc = 0;
    uint8_t val = 0;
    uint16_t rawValue = 0;
    int targetEffect = 0;
};

class MidiRouter {
public:
    inline static portMUX_TYPE paramMux = portMUX_INITIALIZER_UNLOCKED;

    static inline MidiAction parseMessage(uint8_t data1, uint8_t data2) {
        MidiAction action;
        action.cc = data1;
        action.val = data2;

        switch (data1) {
            case 0: action.event = MidiEvent::PREV_MODE; break;
            case 1: action.event = MidiEvent::NEXT_MODE; break;
            case 2: action.event = MidiEvent::SR_TOGGLE; break;
            case 3: action.event = MidiEvent::LATENCY_CYCLE; break;
            case 4: action.event = MidiEvent::PANIC_RESET; break;
            case 5: action.event = MidiEvent::TOGGLE_EFFECT; action.targetEffect = 99; break;
            case 6: action.event = MidiEvent::VOL_MODE_TOGGLE; break;
            case 11:
                action.event = MidiEvent::EXPRESSION_UPDATE;
                action.rawValue = (uint16_t)(data2 & 0x7F) * 128;
                break;
            case 17: action.event = MidiEvent::STEP_TOE; break;
            case 18: action.event = MidiEvent::STEP_HEEL; break;
            case 7:  action.event = MidiEvent::TOGGLE_EFFECT; action.targetEffect = 9; break;
            case 8:  action.event = MidiEvent::TOGGLE_EFFECT; action.targetEffect = 1; break;
            case 9:  action.event = MidiEvent::TOGGLE_EFFECT; action.targetEffect = 2; break;
            case 10: action.event = MidiEvent::TOGGLE_EFFECT; action.targetEffect = 3; break;
            case 12: action.event = MidiEvent::TOGGLE_EFFECT; action.targetEffect = 4; break;
            case 13: action.event = MidiEvent::TOGGLE_EFFECT; action.targetEffect = 5; break;
            case 14: action.event = MidiEvent::TOGGLE_EFFECT; action.targetEffect = 6; break;
            case 15: action.event = MidiEvent::TOGGLE_EFFECT; action.targetEffect = 7; break;
            case 16: action.event = MidiEvent::TOGGLE_EFFECT; action.targetEffect = 8; break;
            case RoutingMidiCC::SWELL_POS:
            case RoutingMidiCC::FREEZE_MODE:
            case RoutingMidiCC::SYNTH_POS:
            case RoutingMidiCC::PAD_ROUTE:
            case RoutingMidiCC::VIB_TARGET:
            case RoutingMidiCC::CHORUS_OUT:
            case RoutingMidiCC::HUB_FLAGS:
            case RoutingMidiCC::FEEDBACK_SRC:
            case RoutingMidiCC::EXT_FLAGS:
            case RoutingMidiCC::PATH_FLAGS:
            case RoutingMidiCC::BAND_ENV_FLAGS:
            case RoutingMidiCC::ADV_FLAGS:
            case RoutingMidiCC::MOD_FLAGS:
                action.event = MidiEvent::ROUTING_UPDATE;
                break;
            case 24: case 25: case 26: case 27: case 28:
                action.event = MidiEvent::KNOB_UPDATE;
                break;
            default:
                action.event = MidiEvent::NONE;
                break;
        }
        return action;
    }

    static inline void updateParameter(
        uint8_t cc, 
        uint8_t val, 
        int currentMode, 
        volatile float* effectMemory, 
        float fxParams[10][5], 
        volatile bool& lutNeedsUpdate, 
        std::atomic<bool>& dspNeedsCommit, 
        std::atomic<int>& feedbackIntervalIdx,
        bool monoPolyMode = false,
        std::atomic<int>* monoAlgoOut = nullptr) 
    {
        int paramIdx = (int)cc - 24;
        if (paramIdx < 0 || paramIdx >= 5) return;
        
        int safeMode = (currentMode % 10 + 10) % 10;
        float normalizedVal = (float)(val & 0x7F) / 127.0f;
        bool lutChanged = false;
        
        {
            CriticalSectionGuard lock(paramMux);
            
            if (safeMode == 0 && !monoPolyMode && paramIdx == 2) {
                effectMemory[0] = roundf((normalizedVal * 48.0f) - 24.0f);
                lutChanged = true;
            } 
            else if (safeMode == 0 && !monoPolyMode && paramIdx == 3) {
                effectMemory[1] = roundf((normalizedVal * 48.0f) - 24.0f);
                lutChanged = true;
            } 
            else {
                fxParams[safeMode][paramIdx] = normalizedVal;
            }

            if (safeMode == 0 && monoPolyMode && paramIdx == 0 && monoAlgoOut != nullptr) {
                int algoIdx = constrain((int)(normalizedVal * 4.99f), 0, 4);
                monoAlgoOut->store(algoIdx, std::memory_order_release);
            }
            
            if (safeMode == 2 && paramIdx == 0) {
                int fbIdx = constrain((int)(normalizedVal * 4.99f), 0, 4);
                feedbackIntervalIdx.store(fbIdx, std::memory_order_release);
                lutChanged = true;
            }
        }
        
        if (lutChanged) {
            lutNeedsUpdate = true;
            asyncLutUpdateRequested.store(true, std::memory_order_release);
        }
        dspNeedsCommit.store(true, std::memory_order_release);
    }
};