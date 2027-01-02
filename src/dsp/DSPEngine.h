#ifndef DSP_ENGINE_H
#define DSP_ENGINE_H

#include <math.h>
#include <stdint.h>
#include <string.h>
#include "dsps_mul.h"
#include "dsps_add.h"
#include "dsps_biquad.h"
#include "FX_Swell.h"
#include "RoutingConfig.h"
#include "MixdownHeadroom.h"

#define SRAM_PITCH_BUF_SIZE 8192
#define SRAM_PITCH_BUF_MASK 0x1FFF

struct __attribute__((aligned(64))) VectorBiquadS3 {
    __attribute__((aligned(64))) float coeffs[5] = {0.0f}; 
    __attribute__((aligned(64))) float delay_state[2] = {0.0f, 0.0f};

    void setLPF(float cutoffHz, float sampleRate, float Q = 0.7071f) {
        float w0 = 2.0f * M_PI * cutoffHz / sampleRate;
        float alpha = sinf(w0) / (2.0f * Q);
        float cosw0 = cosf(w0);

        float a0 = 1.0f + alpha;

        coeffs[0] = ((1.0f - cosw0) / 2.0f) / a0; 
        coeffs[1] = (1.0f - cosw0) / a0;           
        coeffs[2] = ((1.0f - cosw0) / 2.0f) / a0; 
        coeffs[3] = (-2.0f * cosw0) / a0;          
        coeffs[4] = (1.0f - alpha) / a0;           
    }

    void inline process(const float* input, float* output, int len) {
        dsps_biquad_f32_aes3(input, output, len, coeffs, delay_state);
        // Explicitly flush subnormal values generated during decay
        if (fabsf(delay_state[0]) < 1e-15f) delay_state[0] = 0.0f;
        if (fabsf(delay_state[1]) < 1e-15f) delay_state[1] = 0.0f;
    }

    void reset() {
        delay_state[0] = 0.0f;
        delay_state[1] = 0.0f;
    }
};

class DSPEngine {
public:
    // FPU-native AntiDenormal (Zero cross-register stalls)
    static inline float __attribute__((always_inline)) __attribute__((optimize("Ofast"))) AntiDenormal(float value) {
        return (fabsf(value) < 1e-15f) ? 0.0f : value;
    }

    // Bit-level finite check immune to -ffast-math / -ffinite-math-only elision
    static inline bool __attribute__((always_inline)) isNonFinite(float value) {
        uint32_t bits = 0;
        memcpy(&bits, &value, sizeof(bits));
        return (bits & 0x7F800000u) == 0x7F800000u;
    }

    static inline float __attribute__((always_inline)) getLfoInterpolated(float phase, const float* lfoLUT) {
        int idx = (int)phase & 1023;
        float frac = phase - (float)idx;
        float v1 = lfoLUT[idx];
        float v2 = lfoLUT[(idx + 1) & 1023];
        return __builtin_fmaf(v2 - v1, frac, v1);
    }

    // Hardware FPU Fused Single-Tap Interpolation (Factorized Scaling & Power-of-2 Masking)
    static inline float __attribute__((hot)) __attribute__((always_inline)) __attribute__((optimize("Ofast"))) processPitchTap_SIMD(
        uint32_t tapPhase, const int16_t* sramBuffer, int currentSramWriteIdx, 
        uint32_t windowMask, uint32_t hannIntMult, const float* hannLUT, const float* pitchSincLUT) 
    {
        int T = (int)(tapPhase >> 16) & windowMask;
        uint32_t fracInt = tapPhase & 0xFFFF;
        int lutIdxFrac = (fracInt >> 6) << 2;

        int startIdx = (currentSramWriteIdx - T - 2 + SRAM_PITCH_BUF_SIZE) & SRAM_PITCH_BUF_MASK;
        float rawSum;

        const float* sincPtr = &pitchSincLUT[lutIdxFrac];

        if (__builtin_expect(startIdx <= SRAM_PITCH_BUF_MASK - 3, 1)) {
            rawSum = __builtin_fmaf((float)sramBuffer[startIdx + 3], sincPtr[0],
                      __builtin_fmaf((float)sramBuffer[startIdx + 2], sincPtr[1],
                      __builtin_fmaf((float)sramBuffer[startIdx + 1], sincPtr[2],
                                     (float)sramBuffer[startIdx]     * sincPtr[3])));
        } else {
            rawSum = __builtin_fmaf((float)sramBuffer[(startIdx + 3) & SRAM_PITCH_BUF_MASK], sincPtr[0],
                      __builtin_fmaf((float)sramBuffer[(startIdx + 2) & SRAM_PITCH_BUF_MASK], sincPtr[1],
                      __builtin_fmaf((float)sramBuffer[(startIdx + 1) & SRAM_PITCH_BUF_MASK], sincPtr[2],
                                     (float)sramBuffer[(startIdx + 0) & SRAM_PITCH_BUF_MASK] * sincPtr[3])));
        }

        int hannIdx = ((uint32_t)(T * hannIntMult) >> 16) & 4095;
        float scale = hannLUT[hannIdx] * 3.0517578125e-5f;
        return AntiDenormal(rawSum * scale);
    }

    // Hardware FPU Fused Dual-Tap Interpolation (Factorized Scaling & Power-of-2 Masking)
    static inline float __attribute__((hot)) __attribute__((always_inline)) __attribute__((optimize("Ofast"))) processDualPitchTap_SIMD(
        uint32_t tapPhase1, uint32_t tapPhase2, const int16_t* sramBuffer, int currentSramWriteIdx, 
        uint32_t windowMask, uint32_t hannIntMult, const float* hannLUT, const float* pitchSincLUT) 
    {
        int T1 = (int)(tapPhase1 >> 16) & windowMask;
        uint32_t fracInt1 = tapPhase1 & 0xFFFF;
        int lutIdxFrac1 = (fracInt1 >> 6) << 2;
        int startIdx1 = (currentSramWriteIdx - T1 - 2 + SRAM_PITCH_BUF_SIZE) & SRAM_PITCH_BUF_MASK;

        int T2 = (int)(tapPhase2 >> 16) & windowMask;
        uint32_t fracInt2 = tapPhase2 & 0xFFFF;
        int lutIdxFrac2 = (fracInt2 >> 6) << 2;
        int startIdx2 = (currentSramWriteIdx - T2 - 2 + SRAM_PITCH_BUF_SIZE) & SRAM_PITCH_BUF_MASK;

        float rawSum1, rawSum2;
        const float* sincPtr1 = &pitchSincLUT[lutIdxFrac1];
        const float* sincPtr2 = &pitchSincLUT[lutIdxFrac2];

        if (__builtin_expect(startIdx1 <= SRAM_PITCH_BUF_MASK - 3, 1)) {
            rawSum1 = __builtin_fmaf((float)sramBuffer[startIdx1 + 3], sincPtr1[0],
                       __builtin_fmaf((float)sramBuffer[startIdx1 + 2], sincPtr1[1],
                       __builtin_fmaf((float)sramBuffer[startIdx1 + 1], sincPtr1[2],
                                      (float)sramBuffer[startIdx1]     * sincPtr1[3])));
        } else {
            rawSum1 = __builtin_fmaf((float)sramBuffer[(startIdx1 + 3) & SRAM_PITCH_BUF_MASK], sincPtr1[0],
                       __builtin_fmaf((float)sramBuffer[(startIdx1 + 2) & SRAM_PITCH_BUF_MASK], sincPtr1[1],
                       __builtin_fmaf((float)sramBuffer[(startIdx1 + 1) & SRAM_PITCH_BUF_MASK], sincPtr1[2],
                                      (float)sramBuffer[(startIdx1 + 0) & SRAM_PITCH_BUF_MASK] * sincPtr1[3])));
        }

        if (__builtin_expect(startIdx2 <= SRAM_PITCH_BUF_MASK - 3, 1)) {
            rawSum2 = __builtin_fmaf((float)sramBuffer[startIdx2 + 3], sincPtr2[0],
                       __builtin_fmaf((float)sramBuffer[startIdx2 + 2], sincPtr2[1],
                       __builtin_fmaf((float)sramBuffer[startIdx2 + 1], sincPtr2[2],
                                      (float)sramBuffer[startIdx2]     * sincPtr2[3])));
        } else {
            rawSum2 = __builtin_fmaf((float)sramBuffer[(startIdx2 + 3) & SRAM_PITCH_BUF_MASK], sincPtr2[0],
                       __builtin_fmaf((float)sramBuffer[(startIdx2 + 2) & SRAM_PITCH_BUF_MASK], sincPtr2[1],
                       __builtin_fmaf((float)sramBuffer[(startIdx2 + 1) & SRAM_PITCH_BUF_MASK], sincPtr2[2],
                                      (float)sramBuffer[(startIdx2 + 0) & SRAM_PITCH_BUF_MASK] * sincPtr2[3])));
        }

        int hannIdx1 = ((uint32_t)(T1 * hannIntMult) >> 16) & 4095;
        int hannIdx2 = ((uint32_t)(T2 * hannIntMult) >> 16) & 4095;

        float scale1 = hannLUT[hannIdx1] * 3.0517578125e-5f;
        float scale2 = hannLUT[hannIdx2] * 3.0517578125e-5f;

        return AntiDenormal(rawSum1 * scale1 + rawSum2 * scale2);
    }

    static void __attribute__((optimize("Ofast"))) processInput(
        int framesRead, int32_t* i2s_in_block, float normFactor, float dc_alpha, 
        float envRetain, float envAttack, float p_sw_thr, float p_sw_att, 
        float p_sw_rel, float srScale, bool swellActive, float localVolGain, 
        float vol_alpha, float& input_dc_offset, float& inputEnvelope, 
        float& localSwellGain, float& smoothedVolGain, float& currentPitch, 
        float targetPitch, float portamentoCoeff, float* envBuf, float* masterGainBuf, 
        float* inBuf, float* fzOutBuf,
        uint8_t swellPos = 0, float* swellGainBuf = nullptr) 
    {
        if (__builtin_expect(isNonFinite(input_dc_offset), 0)) input_dc_offset = 0.0f;
        if (__builtin_expect(isNonFinite(inputEnvelope), 0)) inputEnvelope = 0.0f;

        float localPitch = currentPitch, localDC = input_dc_offset, localEnv = inputEnvelope;
        float localSwell = localSwellGain, localSmVol = smoothedVolGain;
        
        #pragma GCC unroll 4
        for(int i = 0; i < framesRead; i++) {
            // Smoothly glide currentPitch toward targetPitch according to portamentoCoeff
            localPitch = __builtin_fmaf(targetPitch - localPitch, portamentoCoeff, localPitch);
            
            // Explicit (int32_t) cast prevents unsigned promotion from stripping sign bit on negative values
            float raw_in = ((float)(int32_t)(i2s_in_block[i * 2] & 0xFFFFFF00) * normFactor);
            
            localDC = AntiDenormal(__builtin_fmaf(raw_in, dc_alpha, localDC * (1.0f - dc_alpha)));
            float inSample = raw_in - localDC;
            
            localEnv = AntiDenormal(__builtin_fmaf(fabsf(inSample), envAttack, __builtin_fmaf(localEnv, envRetain, 1e-9f)));
            
            FX_Swell::process(swellActive, localEnv, p_sw_thr, p_sw_att, p_sw_rel, srScale, localSwell);
            localSmVol = __builtin_fmaf(localVolGain, vol_alpha, __builtin_fmaf(localSmVol, (1.0f - vol_alpha), 1e-9f));
            
            envBuf[i] = localEnv;
            if (swellPos == static_cast<uint8_t>(SwellPosition::PRE_FX_INPUT)) {
                masterGainBuf[i] = localSmVol;
                inBuf[i] = inSample * localSwell;
                if (swellGainBuf) swellGainBuf[i] = 1.0f;
            } else if (swellPos == static_cast<uint8_t>(SwellPosition::POST_FREEZE) ||
                       swellPos == static_cast<uint8_t>(SwellPosition::PITCH_VOICES) ||
                       swellPos == static_cast<uint8_t>(SwellPosition::SECONDARY_VOICES) ||
                       swellPos == static_cast<uint8_t>(SwellPosition::ALL_WET_BUSES) ||
                       swellPos == static_cast<uint8_t>(SwellPosition::AMBIENT_DUCK) ||
                       swellPos == static_cast<uint8_t>(SwellPosition::SECONDARY_DUCK) ||
                       swellPos == static_cast<uint8_t>(SwellPosition::ALL_WET_DUCK) ||
                       swellPos == static_cast<uint8_t>(SwellPosition::AMBIENT_ONLY) ||
                       swellPos == static_cast<uint8_t>(SwellPosition::DRY_WET_XFADE)) {
                masterGainBuf[i] = localSmVol;
                inBuf[i] = inSample;
                if (swellGainBuf) swellGainBuf[i] = localSwell;
            } else {
                masterGainBuf[i] = localSwell * localSmVol;
                inBuf[i] = inSample;
                if (swellGainBuf) swellGainBuf[i] = 1.0f;
            }
            fzOutBuf[i] = 0.0f;
        }
        
        currentPitch = localPitch; 
        input_dc_offset = localDC; 
        inputEnvelope = localEnv;
        localSwellGain = localSwell; 
        smoothedVolGain = localSmVol;
    }

    // Fused Single-Pass Mixdown, Master Gain, Peak Output Tracking & I2S Buffer Formatting
    static void __attribute__((optimize("Ofast"))) mixdownAndOutput(
        int framesRead, bool activeGroup, float localFrzRamp, float localFbRamp,
        float g_whammy, float g_dry, float g_base, float g_w2, float g_w3,
        float g_pad, float g_frz, float g_fb, float* padFilterBuf, float* dryBuf,
        float* w1Buf, float* w2Buf, float* w3Buf, float* fzOutBuf, float* fbOutBuf,
        float* sMixBuf, float* masterGainBuf, float* inBuf, int32_t* i2s_out_block,
        float& peakInputVal, float& peakOutputVal,
        const float* extraBusBuf = nullptr, float g_extra = 0.0f,
        bool applyMasterAndPack = true, const float* preLimGainBuf = nullptr)
    {
        float localPeakIn = peakInputVal, localPeakOut = peakOutputVal;

        #pragma GCC ivdep
        #pragma GCC unroll 4
        for(int i = 0; i < framesRead; i++) {
            float sMix = 1e-9f;
            if(__builtin_expect(!activeGroup && localFrzRamp <= 0.0f && localFbRamp <= 0.0f && fabsf(padFilterBuf[i]) <= 0.001f, 0)) {
                sMix = dryBuf[i];
            } else {
                sMix = __builtin_fmaf(__builtin_fmaf(w1Buf[i], g_whammy, dryBuf[i] * g_dry), g_base, sMix);
                sMix = __builtin_fmaf(w2Buf[i], g_w2, sMix);
                sMix = __builtin_fmaf(w3Buf[i], g_w3, sMix);
                sMix = __builtin_fmaf(padFilterBuf[i], g_pad, sMix);
                sMix = __builtin_fmaf(fzOutBuf[i], g_frz, sMix);
                sMix = __builtin_fmaf(fbOutBuf[i], g_fb, sMix);
                if (extraBusBuf && g_extra != 0.0f) {
                    sMix = __builtin_fmaf(extraBusBuf[i], g_extra, sMix);
                }
                if (preLimGainBuf) {
                    sMix *= preLimGainBuf[i];
                }
                if (applyMasterAndPack) {
                    sMix = MixdownHeadroom::softLimitSample(sMix);
                }
            }

            float abs_in = fabsf(inBuf[i]);
            if(__builtin_expect(abs_in > localPeakIn, 0)) localPeakIn = abs_in;

            if (!applyMasterAndPack) {
                if (__builtin_expect(isNonFinite(sMix), 0)) sMix = 0.0f;
                sMixBuf[i] = sMix;
                continue;
            }

            sMix *= masterGainBuf[i];
            if (__builtin_expect(isNonFinite(sMix), 0)) sMix = 0.0f;
            sMixBuf[i] = sMix;

            float abs_out = fabsf(sMix);
            if(__builtin_expect(abs_out > localPeakOut, 0)) localPeakOut = abs_out;

            int32_t finalOut = MixdownHeadroom::quantizeI2s24In32(sMix);
            i2s_out_block[i * 2]     = finalOut;
            i2s_out_block[i * 2 + 1] = finalOut;
        }

        peakInputVal = localPeakIn;
        peakOutputVal = localPeakOut;
    }
};

#endif