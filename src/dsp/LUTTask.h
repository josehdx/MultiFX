#pragma once

#include "SystemState.h"
#include "LUTManager.h"
#include "SpinlockGuard.h"
#include "MidiRouter.h"

static void IRAM_ATTR LUTUpdateTask(void * pvParameters) {
    for(;;) {
#ifdef ENABLE_ADVANCED_TELEMETRY
        // Record remaining Stack RAM in Bytes for Core 1 LUT Task
        lut_stack_watermark.store((uint32_t)uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t), std::memory_order_relaxed);
#endif

        if(__builtin_expect(dsp_is_paused.load(std::memory_order_acquire), 0)) {
            while (dsp_is_paused.load(std::memory_order_acquire)) {
                lut_ack_parked.store(true, std::memory_order_release);
                ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
            }
            lut_ack_parked.store(false, std::memory_order_release);
        }

        if (asyncLutUpdateRequested.exchange(false, std::memory_order_acq_rel)) {
            float safeEffectMemory[10];
            bool localCp = false;
            bool localW = false;
            int localMode = 0;
            int localFbIdx = 0;

            {
                CriticalSectionGuard lock(MidiRouter::paramMux);
                localCp = isCapoMode;
                localW = isWhammyActive;
                localMode = activeEffectMode.load(std::memory_order_relaxed);
                localFbIdx = feedbackIntervalIdx.load(std::memory_order_relaxed);
                for(int i=0; i<10; i++) safeEffectMemory[i] = effectMemory[i];
            }
            
            float* currentLUT = activePitchLUT.load(std::memory_order_acquire);
            float* targetLUT = (currentLUT == pitchLutBufferA) ? pitchLutBufferB : pitchLutBufferA;
            
            LUTManager::updateDynamicLUT(localCp, localW, localMode, safeEffectMemory, localFbIdx, currentSampleRate.load(std::memory_order_acquire));
            
            float* sourceLUT = LUTManager::pitchShiftLUT.load(std::memory_order_acquire);
            if(sourceLUT && targetLUT) { memcpy(targetLUT, sourceLUT, 16384 * sizeof(float)); }
            
            std::atomic_thread_fence(std::memory_order_release);
            if (targetLUT) {
                CriticalSectionGuard lock(MidiRouter::paramMux);
                activePitchLUT.store(targetLUT, std::memory_order_release);
                uint16_t ped = lastActivePedal.load(std::memory_order_acquire);
                pitchShiftFactor.store(targetLUT[(ped < 16384) ? ped : 16383], std::memory_order_release);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(15));
    }
}