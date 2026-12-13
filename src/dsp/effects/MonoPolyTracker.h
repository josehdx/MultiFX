#pragma once

#include "SystemState.h"
#include "LUTManager.h"
#include <dsps_fft2r.h>
#include <atomic>
#include <cmath>

extern std::atomic<uint32_t> currentSampleRate;

class MonoPolyTracker {
private:
    const int FADE_OUT_SAMPLES = 480;
    const int CONFIDENCE_WAIT = 2400;
    const int FADE_IN_SAMPLES = 1440;

    enum State { UNVOICED, WAITING, FADING_IN, LOCKED, FADING_OUT };
    State currentState = UNVOICED;

    int timerCount = 0;
    float confidenceMix = 0.0f;

    // CRITICAL FIX: Expanded from 4096 to 8192 to prevent buffer wrap-around corruption 
    // at 96kHz. 96kHz grain spans can exceed 4096 samples, reading overwritten memory.
    float analysisBuffer[8192] __attribute__((aligned(16))) = {0.0f};
    int writeIdx = 0;
    
    float detectedT0 = 200.0f; // Default safe period (~240 Hz)
    int sweepCounter = 0;
    bool lastVoicedState = false;
    int ptLag = 0;
    int ptLagMax = 0;
    int ptBestLag = 20;
    float ptR0 = 0.0f;
    float ptMaxR = 0.0f;

    // --- Algo 0: TD-PSOLA State ---
    struct PSOLAGrain {
        bool active = false;
        int anchorIdx = 0;
        float currentPhase = 0.0f;
        float phaseInc = 0.0f;
        float winSpan = 0.0f;
    };
    PSOLAGrain grains[8];
    float synthesisPhase = 0.0f;

    // --- Algo 1: YIN Synth State ---
    float synthOscPhase = 0.0f;
    float smoothedFreq = 0.0f;

    // --- Algo 2: ECKF State ---
    float kf_freq = 0.0f;
    float kf_p = 1.0f;
    float eckfPhase = 0.0f;

    // --- Algo 3: Variable Delay Line State (Pointers for PSRAM) ---
    float* varDelayBuffer = nullptr;
    int varWriteIdx = 0;
    uint32_t tap_w1_1 = 0;
    uint32_t tap_w1_2 = 2048 << 16;

    // --- Algo 4: Phase Vocoder State (Pointers) ---
    bool pvInitialized = false;
    float* pvInput = nullptr;
    float* pvOutput = nullptr;
    float* pvWorkspace = nullptr;
    float* pvMagWorkspace = nullptr;
    float* pvPhaseWorkspace = nullptr;
    float* pvLastPhase = nullptr;
    float* pvSumPhase = nullptr;
    
    int pvWriteIdx = 0;
    int pvReadIdx = 0;
    int pvHopCounter = 0;
    float pvEnv = 0.0f;
    float pvTransientMix = 0.0f;

public:
    void allocateBuffers() {
        varDelayBuffer   = (float*)heap_caps_aligned_alloc(64, 8192 * sizeof(float), MALLOC_CAP_SPIRAM);
        pvInput          = (float*)heap_caps_aligned_alloc(64, 512 * sizeof(float), MALLOC_CAP_SPIRAM);
        pvOutput         = (float*)heap_caps_aligned_alloc(64, 512 * sizeof(float), MALLOC_CAP_SPIRAM);
        
        pvWorkspace      = (float*)heap_caps_aligned_alloc(64, 1024 * sizeof(float), MALLOC_CAP_SPIRAM);
        pvMagWorkspace   = (float*)heap_caps_aligned_alloc(64, 257 * sizeof(float), MALLOC_CAP_SPIRAM);
        pvPhaseWorkspace = (float*)heap_caps_aligned_alloc(64, 257 * sizeof(float), MALLOC_CAP_SPIRAM);
        pvLastPhase      = (float*)heap_caps_aligned_alloc(64, 257 * sizeof(float), MALLOC_CAP_SPIRAM);
        pvSumPhase       = (float*)heap_caps_aligned_alloc(64, 257 * sizeof(float), MALLOC_CAP_SPIRAM);

        if (varDelayBuffer) memset(varDelayBuffer, 0, 8192 * sizeof(float));
        if (pvInput) memset(pvInput, 0, 512 * sizeof(float));
        if (pvOutput) memset(pvOutput, 0, 512 * sizeof(float));
        if (pvWorkspace) memset(pvWorkspace, 0, 1024 * sizeof(float));
        if (pvMagWorkspace) memset(pvMagWorkspace, 0, 257 * sizeof(float));
        if (pvPhaseWorkspace) memset(pvPhaseWorkspace, 0, 257 * sizeof(float));
        if (pvLastPhase) memset(pvLastPhase, 0, 257 * sizeof(float));
        if (pvSumPhase) memset(pvSumPhase, 0, 257 * sizeof(float));
        pvInitialized = (dsps_fft2r_init_fc32(NULL, 512) == ESP_OK);
    }

    inline void process(float inSample, float targetPitch, float& outSample, float& drySample,
                        float p1, float p2, float p3, float p4, float p5) __attribute__((always_inline)) {
        
        analysisBuffer[writeIdx] = inSample;
        writeIdx = (writeIdx + 1) & 8191; // Mask updated to match new buffer size
        
        int algo = constrain((int)(p1 * 4.99f), 0, 4);
        
        // CRITICAL FIX: Filter/LFO Math Scaling. At 96kHz, running the 512-sample autocorrelation 
        // every 256 samples takes 2.75ms. 256 samples at 96kHz is only 2.66ms of audio. Processing slower 
        // than real-time drains the DMA buffer over a few seconds, completely muting the audio.
        // Scaling the sweep to 512 at 96kHz ensures processing remains under 50% CPU.
        uint32_t currentSr = currentSampleRate.load(std::memory_order_relaxed);
        if (currentSr > 48000 && algo > 3) algo = 3;
        if (algo <= 2) {
            if (++sweepCounter >= HOP_SIZE) {
                sweepCounter = 0;
                int minFreq = (algo == 0) ? (70 + (int)(p2 * 230.0f)) : 70;
                stepPitchTrackerIncremental(currentSr, minFreq);
            }
        } else {
            ptLag = 0;
            sweepCounter = 0;
        }

        switch(currentState) {
            case UNVOICED:
                confidenceMix = 0.0f;
                if (lastVoicedState) { currentState = WAITING; timerCount = 0; }
                break;
            case WAITING:
                confidenceMix = 0.0f;
                if (!lastVoicedState) { currentState = UNVOICED; }
                else if (++timerCount >= CONFIDENCE_WAIT) { currentState = FADING_IN; timerCount = 0; }
                break;
            case FADING_IN:
                if (!lastVoicedState) { currentState = FADING_OUT; timerCount = (int)(confidenceMix * FADE_OUT_SAMPLES); }
                else {
                    confidenceMix += (1.0f / FADE_IN_SAMPLES);
                    if (confidenceMix >= 1.0f) { confidenceMix = 1.0f; currentState = LOCKED; }
                }
                break;
            case LOCKED:
                confidenceMix = 1.0f;
                if (!lastVoicedState) { currentState = FADING_OUT; timerCount = FADE_OUT_SAMPLES; }
                break;
            case FADING_OUT:
                confidenceMix -= (1.0f / FADE_OUT_SAMPLES);
                if (confidenceMix <= 0.0f || --timerCount <= 0) { confidenceMix = 0.0f; currentState = UNVOICED; }
                break;
        }

        float shiftedSample = 0.0f;
        
        switch(algo) {
            case 0: shiftedSample = executeTDPSOLA(inSample, targetPitch, detectedT0, p3, p4); break;
            case 1: shiftedSample = executeYinSynth(targetPitch, detectedT0, p2, p3, p4, currentSr); break;
            case 2: shiftedSample = executeECKF(targetPitch, detectedT0, p2, p3, p4, currentSr); break;
            case 3: 
                 if (varDelayBuffer) shiftedSample = executeVarDelay(inSample, targetPitch, detectedT0, p2, p3, p4, currentSr); 
                 break;
            case 4: 
                if (pvInput && pvOutput && pvWorkspace && pvMagWorkspace && pvPhaseWorkspace && pvLastPhase && pvSumPhase) {
                    shiftedSample = executePhaseVocoder(inSample, targetPitch, p2, p3, p4, currentSr); 
                 }
                break;
        }
        
        outSample = shiftedSample;
    }

private:
    inline void stepPitchTrackerIncremental(uint32_t sr, int minFreq) __attribute__((always_inline)) {
        if (sr < 24000) sr = 48000;
        if (minFreq < 70) minFreq = 70;
        const int stride = (sr == 96000) ? 4 : 2;
        const int decWin = 128;

        if (ptLag == 0) {
            ptR0 = 0.0f;
            for (int i = 0; i < decWin; i++) {
                uint32_t idx = (uint32_t)(writeIdx - (decWin - i) * stride) & 8191u;
                float val = analysisBuffer[idx];
                ptR0 = __builtin_fmaf(val, val, ptR0);
            }
            if (ptR0 < 0.01f) {
                lastVoicedState = false;
                return;
            }
            ptLag = (int)((sr / stride) / 1200);
            if (ptLag < 1) ptLag = 1;
            ptLagMax = (int)((sr / stride) / minFreq);
            ptMaxR = 0.0f;
            ptBestLag = ptLag;
        }

        int endLag = (ptLag + 15 <= ptLagMax) ? (ptLag + 15) : ptLagMax;
        for (int lag = ptLag; lag <= endLag; lag++) {
            float rLag = 0.0f;
            int lagOff = lag * stride;
            for (int i = 0; i < decWin; i++) {
                int base = writeIdx - (decWin - i) * stride;
                uint32_t idx1 = (uint32_t)(base - lagOff) & 8191u;
                uint32_t idx2 = (uint32_t)base & 8191u;
                rLag = __builtin_fmaf(analysisBuffer[idx1], analysisBuffer[idx2], rLag);
            }
            if (rLag > ptMaxR) { ptMaxR = rLag; ptBestLag = lag; }
        }

        if (endLag >= ptLagMax) {
            if (ptR0 > 0.01f && (ptMaxR / ptR0) > 0.85f) {
                detectedT0 = (float)(ptBestLag * stride);
                lastVoicedState = true;
            } else {
                lastVoicedState = false;
            }
            ptLag = 0;
        } else {
            ptLag = endLag + 1;
        }
    }

    inline float processTap(uint32_t tapPhase, const float* buffer, int currentWriteIdx, uint32_t windowMask, uint32_t hannIntMult) __attribute__((always_inline)) {
        int T = (tapPhase >> 16) & windowMask;
        float frac = (tapPhase & 0xFFFF) * 0.0000152587890625f;

        int effTap = T + 2;
        int idx1 = (currentWriteIdx - effTap + 8192) & 8191;
        int idx0 = (idx1 + 1) & 8191;
        int idx2 = (idx1 - 1 + 8192) & 8191;
        int idx3 = (idx1 - 2 + 8192) & 8191;

        float y0 = buffer[idx0];
        float y1 = buffer[idx1];
        float y2 = buffer[idx2];
        float y3 = buffer[idx3];

        float d1 = y2 - y0;
        float d2 = y1 - y2;
        float d3 = y3 - y0;

        float c1 = 0.5f * d1;
        float c3 = __builtin_fmaf(1.5f, d2, 0.5f * d3);
        float c2 = y0 - y1 + c1 - c3;

        float sample = __builtin_fmaf(__builtin_fmaf(__builtin_fmaf(c3, frac, c2), frac, c1), frac, y1);
        int lutIdx = ((uint32_t)(T * hannIntMult) >> 16) & 4095;
        float val = sample * LUTManager::hannLUT[lutIdx];
        
        union { float f; uint32_t i; } u = { .f = val };
        if (__builtin_expect((u.i & 0x7F800000) == 0, 0)) return 0.0f;
        return val;
    }

    inline float executeTDPSOLA(float sample, float targetPitch, float T0, float p_frm, float p_tol) __attribute__((always_inline)) {
        if (T0 < 2.0f || targetPitch < 0.01f) return 0.0f;

        float T1 = T0 / targetPitch; 
        synthesisPhase += 1.0f;
        
        if (synthesisPhase >= T1) {
            synthesisPhase -= T1; 
            int searchStart = (writeIdx - (int)(2.5f * T0) + 8192) & 8191; 
            int searchLen = (int)(T0 * (0.1f + p_tol * 0.9f));
            float maxVal = -1.0f; int epochIdx = searchStart;

            for (int i = 0; i < searchLen; i++) {
                int idx = (searchStart + i) & 8191;
                float absVal = fabsf(analysisBuffer[idx]);
                if (absVal > maxVal) { maxVal = absVal; epochIdx = idx; }
            }

            float windowMultiplier = 1.5f + (p_frm * 1.5f);
            
            for (int i = 0; i < 8; i++) {
                if (!grains[i].active) {
                    grains[i].active = true; grains[i].winSpan = windowMultiplier * T0;
                    grains[i].anchorIdx = (epochIdx - (int)(grains[i].winSpan * 0.5f) + 8192) & 8191; 
                    grains[i].currentPhase = 0.0f; grains[i].phaseInc = 1.0f / grains[i].winSpan; break;
                }
            }
        }

        float outSample = 0.0f;
        for (int i = 0; i < 8; i++) {
            if (grains[i].active) {
                int readOffset = (int)(grains[i].currentPhase * grains[i].winSpan);
                int readIdx = (grains[i].anchorIdx + readOffset) & 8191; 
                float rawSample = analysisBuffer[readIdx];
                int lutIdx = ((int)(grains[i].currentPhase * 4095.0f)) & 4095;

                outSample = __builtin_fmaf(rawSample, LUTManager::hannLUT[lutIdx], outSample);
                grains[i].currentPhase += grains[i].phaseInc;
                if (grains[i].currentPhase >= 1.0f) grains[i].active = false;
            }
        }
        
        float overlapCompensation = 1.0f / sqrtf(targetPitch);
        return outSample * overlapCompensation;
    }

    inline float executeYinSynth(float targetPitch, float T0, float p_wav, float p_gld, float p_oct, float sr) __attribute__((always_inline)) {
        if (T0 <= 0.1f || !(targetPitch > 0.01f && targetPitch < 16.0f)) return 0.0f;

        float F0 = sr / T0;
        if (p_oct > 0.5f) targetPitch = exp2f(roundf(log2f(targetPitch)));
        float F1 = F0 * targetPitch;

        if (currentState == UNVOICED || currentState == WAITING) smoothedFreq = F1;

        float alpha = (p_gld > 0.01f) ? (1.0f / (p_gld * sr * 0.5f)) : 1.0f;
        
        // CRITICAL FIX: Wrapped exponential decays to prevent unhandled CPU FPU Subnormal Traps
        smoothedFreq = DSPEngine::AntiDenormal(smoothedFreq + (F1 - smoothedFreq) * alpha); 

        synthOscPhase += smoothedFreq / sr;
        if (synthOscPhase >= 1.0f) synthOscPhase -= 1.0f;

        float sine = sinf(synthOscPhase * 6.2831853f);
        float tri = 2.0f * fabsf(2.0f * synthOscPhase - 1.0f) - 1.0f;
        float saw = 2.0f * synthOscPhase - 1.0f;
        
        if (p_wav < 0.5f) return __builtin_fmaf(tri - sine, p_wav * 2.0f, sine);
        return __builtin_fmaf(saw - tri, (p_wav - 0.5f) * 2.0f, tri);
    }

    inline float executeECKF(float targetPitch, float T0, float p_Q, float p_R, float p_spd, float sr) __attribute__((always_inline)) {
        if (T0 <= 0.1f) return 0.0f;

        float F0_meas = sr / T0;
        if (currentState == UNVOICED) { kf_freq = F0_meas; kf_p = 1.0f; }
        
        float Q = 0.0001f + (p_Q * 0.05f); 
        float R = 0.01f + (p_R * 10.0f);  
        
        float p_pred = kf_p + Q;
        float K = __builtin_fminf(p_pred / (p_pred + R), 0.1f + (p_spd * 0.9f));
        
        // CRITICAL FIX: Wrapped exponential decays to prevent unhandled CPU FPU Subnormal Traps
        kf_freq = DSPEngine::AntiDenormal(kf_freq + K * (F0_meas - kf_freq)); 
        kf_p = DSPEngine::AntiDenormal((1.0f - K) * p_pred); 
        
        eckfPhase += (kf_freq * targetPitch) / sr;
        if (eckfPhase >= 1.0f) eckfPhase -= 1.0f;
        
        return sinf(eckfPhase * 6.2831853f);
    }

    inline float executeVarDelay(float sample, float targetPitch, float T0, float p_win, float p_zc, float p_trn, float sr) __attribute__((always_inline)) {
        (void)T0; (void)p_win; (void)p_zc; (void)p_trn; (void)sr;  
        
        varDelayBuffer[varWriteIdx] = sample;

        uint32_t windowSize = 4096;
        uint32_t windowMask = 4095;
        uint32_t hannIntMult = (4096U << 16) / windowSize; 

        float outSample = processTap(tap_w1_1, varDelayBuffer, varWriteIdx, windowMask, hannIntMult) + 
                          processTap(tap_w1_2, varDelayBuffer, varWriteIdx, windowMask, hannIntMult);

        int32_t step = (int32_t)((1.0f - targetPitch) * 65536.0f);
        tap_w1_1 += step;
        tap_w1_2 += step;
        
        varWriteIdx = (varWriteIdx + 1) & 8191;
        return outSample;
    }

    inline float executePhaseVocoder(float sample, float targetPitch, float p_blr, float p_phs, float p_trn, float sr) __attribute__((always_inline)) {
        float absSample = fabsf(sample);
        
        // CRITICAL FIX: Wrapped exponential decays to prevent unhandled CPU FPU Subnormal Traps
        pvEnv = DSPEngine::AntiDenormal(__builtin_fmaxf(0.0f, __builtin_fmaf(absSample - pvEnv, (absSample > pvEnv) ? 0.2f : 0.001f, pvEnv))); 
        
        float transientSpike = absSample / (pvEnv + 0.001f);
        if (p_trn > 0.05f && transientSpike > (10.0f - p_trn * 8.0f)) pvTransientMix = 1.0f;
        
        // CRITICAL FIX: Wrapped exponential decays to prevent unhandled CPU FPU Subnormal Traps
        pvTransientMix = DSPEngine::AntiDenormal(pvTransientMix * 0.995f); 

        float currentShift = (p_trn > 0.05f) ? __builtin_fmaf(1.0f - targetPitch, pvTransientMix, targetPitch) : targetPitch;
        
        pvInput[pvWriteIdx] = sample;
        pvWriteIdx = (pvWriteIdx + 1) & 511;

        int hopSize = 128; 
        float outSample = pvOutput[pvReadIdx];
        pvOutput[pvReadIdx] = 0.0f; 
        pvReadIdx = (pvReadIdx + 1) & 511;
        
        if (++pvHopCounter >= hopSize) {
            pvHopCounter = 0;
            
            if (!pvInitialized) return outSample;

            memset(pvMagWorkspace, 0, 257 * sizeof(float));
            memset(pvPhaseWorkspace, 0, 257 * sizeof(float));
            for (int i = 0; i < 512; i++) {
                int idx = (pvWriteIdx - 512 + i + 512) & 511;
                pvWorkspace[i*2] = pvInput[idx] * LUTManager::hannLUT[(i * 8) & 4095];
                pvWorkspace[i*2+1] = 0.0f;
            }

            dsps_fft2r_fc32(pvWorkspace, 512);
            dsps_bit_rev_fc32(pvWorkspace, 512);

            for (int k = 0; k <= 256; k++) {
                float re = pvWorkspace[k*2];
                float im = pvWorkspace[k*2+1];
                
                float mag = sqrtf(re*re + im*im);
                float phase = atan2f(im, re);

                float deltaPhase = phase - pvLastPhase[k];
                pvLastPhase[k] = phase;

                deltaPhase -= (float)k * 6.2831853f * (float)hopSize / 512.0f;
                
                deltaPhase = deltaPhase - 6.2831853f * roundf(deltaPhase * 0.1591549f);
                float trueFreq = ((float)k * 6.2831853f / 512.0f) + (deltaPhase / (float)hopSize);

                int newBin = (int)((float)k * currentShift);
                
                if (newBin >= 0 && newBin <= 256) {
                    float blur = 1.0f - (p_blr * 0.8f); 
                    pvMagWorkspace[newBin] += mag * blur; 

                    float synthPhase = pvSumPhase[k] + trueFreq * (float)hopSize * currentShift;
                    synthPhase -= 6.2831853f * roundf(synthPhase * 0.1591549f);
                    float phaseDiff = phase - synthPhase;
                    phaseDiff -= 6.2831853f * roundf(phaseDiff * 0.1591549f);
                    float wrappedPhase = __builtin_fmaf(phaseDiff, p_phs, synthPhase);
                    wrappedPhase -= 6.2831853f * roundf(wrappedPhase * 0.1591549f);
                    pvPhaseWorkspace[newBin] = wrappedPhase;
                    pvSumPhase[newBin] = wrappedPhase;
                }
            }

            for (int k = 0; k <= 256; k++) {
                float mag = pvMagWorkspace[k];
                float phase = pvPhaseWorkspace[k];

                pvWorkspace[k*2] = mag * cosf(phase);
                pvWorkspace[k*2+1] = mag * sinf(phase);
                
                if (k > 0 && k < 256) {
                    pvWorkspace[(512-k)*2] = pvWorkspace[k*2];
                    pvWorkspace[(512-k)*2+1] = -pvWorkspace[k*2+1];
                }
            }

            dsps_fft2r_fc32(pvWorkspace, 512);
            dsps_bit_rev_fc32(pvWorkspace, 512);
            
            for (int i = 0; i < 512; i++) {
                int idx = (pvReadIdx + i) & 511;
                float val = pvWorkspace[i*2] * 0.001953125f * LUTManager::hannLUT[(i * 8) & 4095];
                pvOutput[idx] += val;
            }
        }

        return outSample;
    }
};

extern MonoPolyTracker monoPolyEngine;