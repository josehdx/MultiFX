#ifndef FX_PAD_H
#define FX_PAD_H

#include "DSPEngine.h"

class FX_Pad {
public:
    static inline void processEnv(bool active, float env, float srScale, float& padEnv, float& inSample) __attribute__((always_inline)) {
        if(active) {
            padEnv = (env > 0.005f) ? __builtin_fminf(1.0f, __builtin_fmaf(0.00002f, srScale, padEnv)) : __builtin_fmaxf(0.0f, __builtin_fmaf(-0.000005f, srScale, padEnv));
            inSample *= padEnv;
        }
    }

    // Isolated Dual-Tank All-Pass Diffuser (2 x 512 samples inside 1024-float diffuserBuf):
    //   - Tank A [0..511]   : Dedicated to Pad (padFilterOut)
    //   - Tank B [512..1023]: Dedicated to Aux port (Chorus w3Buf, Par SY synthParBuf, or FB fbOutBuf)
    // Preserves unit all-pass gain on each bus without cross-bleed across polarity flips,
    // Ambient Swell gates, Post-Pad Synth, or Isolated Freeze Drones.
    static inline void processDiffuser(bool chorusActive, bool padActive, float padOut, float diffInBase, float* diffuserBuf, int& diffuserIdx, float& w3Out, float& padFilterOut) __attribute__((always_inline)) {
        const int idx = diffuserIdx & 511;
        diffuserIdx = (idx + 1) & 511;

        if (padActive) {
            const float pdDelay = diffuserBuf ? diffuserBuf[idx] : 0.0f;
            const float pdNext = DSPEngine::AntiDenormal(padOut + 0.6f * pdDelay);
            if (diffuserBuf) diffuserBuf[idx] = pdNext;
            padFilterOut = DSPEngine::AntiDenormal(pdDelay - 0.6f * pdNext);
        } else {
            if (diffuserBuf) diffuserBuf[idx] = 0.0f;
            padFilterOut = padOut;
        }

        const int auxIdx = 512 + idx;
        if (chorusActive) {
            const float auxDelay = diffuserBuf ? diffuserBuf[auxIdx] : 0.0f;
            const float auxNext = DSPEngine::AntiDenormal(diffInBase + 0.6f * auxDelay);
            if (diffuserBuf) diffuserBuf[auxIdx] = auxNext;
            w3Out = DSPEngine::AntiDenormal(auxDelay - 0.6f * auxNext);
        } else {
            if (diffuserBuf) diffuserBuf[auxIdx] = 0.0f;
            w3Out = 0.0f;
        }
    }
};

#endif
