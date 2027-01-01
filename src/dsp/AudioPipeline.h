#pragma once

#include "SystemState.h"
#include "LUTManager.h"
#include "FX_Whammy.h"
#include "FX_Freeze.h"
#include "FX_Feedback.h"
#include "FX_Harmony.h"
#include "FX_Capo.h"
#include "FX_Synth.h"
#include "FX_Pad.h"
#include "FX_Chorus.h"
#include "FX_Swell.h"
#include "FX_Vibrato.h"

class AudioPipeline {
private:
    static inline float input_dc_offset = 0.0f, synthEnv = 0.0f, synthFilter = 0.0f, synthBandpass = 0.0f, padEnv = 0.0f, inputEnvelope = 0.0f, feedbackFilterVar = 0.0f, smoothedVolGain = 1.0f, currentPitch = 1.0f, fbOutNode = 0.0f, smoothed_delay_samples = 0.0f, dampState = 0.0f, wowState = 0.0f;
    static inline uint32_t wowRng = 123456789;
    static inline bool wasFeedbackActive = false;
    static inline int freezeWriteIdxVar = 0, freezePlayCounterVar = 0, freezeStartIdxVar = 0, activeFreezeLength = 96000;
    static inline float c_fx[10][5] = {0.0f};
    static inline int c_lat = 0, c_act = 0;
    alignas(64) static inline float swellGainBuf[HOP_SIZE] = {0.0f};
    static inline bool c_w = true, c_fz = false, c_fb = false, c_hr = false, c_cp = false, c_sy = false, c_pd = false, c_ch = false, c_sw = false, c_vb = false;
    static inline float c_vg = 1.0f;
    static constexpr float normFactor = 1.0f / 2147483648.0f;
    static constexpr float DC_OFFSET = 1e-9f;
    static inline float lastPadCutoff = -1.0f;
    static inline int apf1Idx = 0, apf2Idx = 0;
    static inline float cross_lp1 = 0.0f, cross_lp2 = 0.0f;

public:
    static inline __attribute__((always_inline)) void handlePanicReset() {
        memset(activeDmaReadBuf, 0, HOP_SIZE * sizeof(int16_t)); memset(activeDmaWriteBuf, 0, HOP_SIZE * sizeof(int16_t));
        memset(fbDelayBuffer, 0, FB_BUFFER_SIZE * sizeof(int16_t));
        synthEnv=0.0f; synthFilter=0.0f; synthBandpass=0.0f; padEnv=0.0f; inputEnvelope=0.0f; feedbackFilterVar=0.0f; currentPitch=1.0f; freezeWriteIdxVar=0; freezePlayCounterVar=0; freezeStartIdxVar=0; activeFreezeLength=currentSampleRate.load(std::memory_order_acquire); fbDelayWriteIdx=0; apfNeedsClear=true; freezeRamp=0.0f; feedbackRamp=0.0f; vibratoLfoPhase=0.0f; chorusLfoPhase=0.0f; feedbackLfoPhase=0.0f; dampState=0.0f; wowState=0.0f; diffuserIdx=0; if(diffuserBuf) memset(diffuserBuf, 0, 1024*sizeof(float));
        cross_lp1 = 0.0f; cross_lp2 = 0.0f;
        tap_w1_lo_1=0; tap_w1_lo_2=2048<<16; tap_w1_hi_1=0; tap_w1_hi_2=256<<16;
        tap_w2_lo_1=0; tap_w2_lo_2=2048<<16; tap_w2_hi_1=0; tap_w2_hi_2=256<<16;
        uint32_t halfWinFixed=((uint32_t)currentWindowSize/2)<<16;
        tap_w3_1=0; tap_w3_2=halfWinFixed; tap_w4_1=0; tap_w4_2=halfWinFixed; tap_w5_1=0; tap_w5_2=halfWinFixed;
        panicResetRequested.store(false, std::memory_order_release); padVectorFilter.reset(); lastPadCutoff = -1.0f;
    }

    static inline __attribute__((always_inline)) void handleGlobalReset() {
        memset(activeDmaReadBuf, 0, HOP_SIZE * sizeof(int16_t)); memset(activeDmaWriteBuf, 0, HOP_SIZE * sizeof(int16_t));
        memset(fbDelayBuffer, 0, FB_BUFFER_SIZE * sizeof(int16_t));
        synthEnv=0.0f; synthFilter=0.0f; synthBandpass=0.0f; padEnv=0.0f; inputEnvelope=0.0f; feedbackFilterVar=0.0f; smoothedVolGain=volumePedalGain; currentPitch=1.0f; freezeWriteIdxVar=0; freezePlayCounterVar=0; freezeStartIdxVar=0; activeFreezeLength=currentSampleRate.load(std::memory_order_acquire); fbDelayWriteIdx=0; writeIndex=0; sramWriteIdx=0; apfNeedsClear=true; input_dc_offset=0.0f; ui_audio_level.store(0.0f, std::memory_order_release); ui_output_level.store(0.0f, std::memory_order_release); freezeRamp=0.0f; feedbackRamp=0.0f; vibratoLfoPhase=0.0f; chorusLfoPhase=0.0f; feedbackLfoPhase=0.0f; dampState=0.0f; wowState=0.0f; diffuserIdx=0; if(diffuserBuf) memset(diffuserBuf, 0, 1024*sizeof(float));
        cross_lp1 = 0.0f; cross_lp2 = 0.0f;
        tap_w1_lo_1=0; tap_w1_lo_2=2048<<16; tap_w1_hi_1=0; tap_w1_hi_2=256<<16;
        tap_w2_lo_1=0; tap_w2_lo_2=2048<<16; tap_w2_hi_1=0; tap_w2_hi_2=256<<16;
        uint32_t halfWinFixed=((uint32_t)currentWindowSize/2)<<16;
        tap_w3_1=0; tap_w3_2=halfWinFixed; tap_w4_1=0; tap_w4_2=halfWinFixed; tap_w5_1=0; tap_w5_2=halfWinFixed;
        globalAudioResetRequested.store(false, std::memory_order_release); smoothed_delay_samples=0.0f;
        if(hardwareSyncMuteFrames.load(std::memory_order_acquire) < 10) hardwareSyncMuteFrames.store((currentSampleRate.load(std::memory_order_acquire)/HOP_SIZE)*0.40f, std::memory_order_release);
        lastPadCutoff = -1.0f; padVectorFilter.reset();
    }

    static inline __attribute__((always_inline)) void processBlock(int framesRead, DSPCoreState* activeDSP) {
        static float smoothedBusScale = 1.0f;
        if (__builtin_expect(routingFilterResetRequested.exchange(false, std::memory_order_acq_rel), 0)) {
            synthEnv = 0.0f; synthFilter = 0.0f; synthBandpass = 0.0f;
            smoothedBusScale = 1.0f;
            padEnv = 0.0f; padVectorFilter.reset(); lastPadCutoff = -1.0f;
            apfNeedsClear = true; diffuserIdx = 0;
            if (diffuserBuf) memset(diffuserBuf, 0, 1024 * sizeof(float));
        }

        const FxRoutingState route = activeDSP->routing;
        const uint8_t rFlags = sanitizeRoutingFlags(route.routingFlags);
        const FeedbackSourceTap fbSrc = getFeedbackSourceTap(rFlags);
        const bool whLockBender   = (rFlags & RoutingFlags::WH_LOCK_BENDER) != 0;
        const bool hrDecoupleBend = (rFlags & RoutingFlags::HR_DECOUPLE_BEND) != 0;
        const bool chDecoupleBend = (rFlags & RoutingFlags::CH_DECOUPLE_BEND) != 0;
        const bool fbDecoupleBend = (rFlags & RoutingFlags::FB_DECOUPLE_BEND) != 0;
        const bool cpPrimHarmOnly = (rFlags & RoutingFlags::CP_PRIMARY_HARMONY_ONLY) != 0;

        const bool freezeParallelDrone = (route.freezeMode == static_cast<uint8_t>(FreezeRouteMode::PARALLEL_DRONE));
        const bool freezePostHubDrone  = (route.freezeMode == static_cast<uint8_t>(FreezeRouteMode::POST_HUB_DRONE));
        const bool freezeIsDrone       = freezeParallelDrone || freezePostHubDrone;
        const bool freezePreSynth      = (route.freezeMode == static_cast<uint8_t>(FreezeRouteMode::PRE_SYNTH_SERIAL));

        const bool synthPreFreeze   = (route.synthPos == static_cast<uint8_t>(SynthPosition::PRE_FREEZE)) && !freezePreSynth;
        const bool synthPostFreeze  = (route.synthPos == static_cast<uint8_t>(SynthPosition::POST_FREEZE)) ||
                                      ((route.synthPos == static_cast<uint8_t>(SynthPosition::PRE_FREEZE)) && freezePreSynth);
        const bool synthPostWhammy  = (route.synthPos == static_cast<uint8_t>(SynthPosition::POST_WHAMMY_VOICE));
        const bool synthPostHarmony = (route.synthPos == static_cast<uint8_t>(SynthPosition::POST_HARMONY_VOICE));

        const bool swellPostFreeze  = (route.swellPos == static_cast<uint8_t>(SwellPosition::POST_FREEZE));
        const bool swellPitchVoices = (route.swellPos == static_cast<uint8_t>(SwellPosition::PITCH_VOICES));
        const bool padEnvBranchOnly = (route.padEnvScope == static_cast<uint8_t>(PadEnvScope::PAD_BRANCH_ONLY));

        const uint8_t vibTgt = route.vibTarget;
        const bool vibOnWhammy   = (vibTgt == static_cast<uint8_t>(VibratoTarget::WHAMMY_ONLY)) ||
                                   (vibTgt == static_cast<uint8_t>(VibratoTarget::GLOBAL_PITCH_BUS)) ||
                                   (vibTgt == static_cast<uint8_t>(VibratoTarget::WHAMMY_AND_HARMONY));
        const bool vibOnHarmony  = (vibTgt == static_cast<uint8_t>(VibratoTarget::HARMONY_ONLY)) ||
                                   (vibTgt == static_cast<uint8_t>(VibratoTarget::GLOBAL_PITCH_BUS)) ||
                                   (vibTgt == static_cast<uint8_t>(VibratoTarget::WHAMMY_AND_HARMONY));
        const bool vibOnChorus   = (vibTgt == static_cast<uint8_t>(VibratoTarget::CHORUS_ONLY)) ||
                                   (vibTgt == static_cast<uint8_t>(VibratoTarget::GLOBAL_PITCH_BUS));
        const bool vibOnFeedback = (vibTgt == static_cast<uint8_t>(VibratoTarget::GLOBAL_PITCH_BUS));
        const bool chorusDirect  = (route.chorusOut == static_cast<uint8_t>(ChorusOutputMode::DIRECT_MIXDOWN));

        const int localMonoAlgo = monoPolyAlgo.load(std::memory_order_relaxed);
        float sr = (float)currentSampleRate.load(std::memory_order_relaxed);
        float srScale = 48000.0f / sr;

        for(int j=0; j<10; j++) for(int k=0; k<5; k++) c_fx[j][k] = activeDSP->params[j][k];

        c_lat = activeDSP->latMode & 3; c_act = activeDSP->activeMode; c_w = activeDSP->w; c_fz = activeDSP->fz; c_fb = activeDSP->fb; c_hr = activeDSP->hr; c_cp = activeDSP->cp; c_sy = activeDSP->sy; c_pd = activeDSP->pd; c_ch = activeDSP->ch; c_sw = activeDSP->sw; c_vb = activeDSP->vb; c_vg = activeDSP->vg;

        float c_pt = pitchShiftFactor.load(std::memory_order_acquire);
        if (__builtin_expect(DSPEngine::isNonFinite(c_pt) || c_pt <= 0.01f, 0)) c_pt = 1.0f;

        float targetWindow = LATENCY_WINDOWS[c_lat];
        if(__builtin_expect(currentWindowSize!=targetWindow, 0)) {
            currentWindowSize=targetWindow; uint32_t halfWindowFixed=((uint32_t)targetWindow/2)<<16;
            tap_w3_1=0; tap_w3_2=halfWindowFixed; tap_w4_1=0; tap_w4_2=halfWindowFixed; tap_w5_1=0; tap_w5_2=halfWindowFixed;
        }

        uint32_t windowSizeLow = 4096; uint32_t windowSizeHigh = 512;
        uint32_t maskLow = windowSizeLow - 1; uint32_t maskHigh = windowSizeHigh - 1;
        uint32_t hannMultLow = (4096U<<16)/windowSizeLow; uint32_t hannMultHigh = (4096U<<16)/windowSizeHigh;
        uint32_t hannIntMult=(4096U<<16)/(uint32_t)currentWindowSize, windowMask=(uint32_t)currentWindowSize-1;

        bool localMonoPolyActive = isMonoPolyActive.load(std::memory_order_acquire);

        float p_w_dry = localMonoPolyActive ? (1.0f - c_fx[0][4]) : c_fx[0][0];
        float p_w_wet = localMonoPolyActive ? c_fx[0][4] : c_fx[0][1];

        float p_fz_apf=c_fx[1][0], p_fz_att=c_fx[1][1], p_fz_rel=c_fx[1][2];
        float p_fb_spd = (c_fx[2][0] <= 1.0f) ? (2048.0f + c_fx[2][0] * 6144.0f) : c_fx[2][0];
        float p_fb_drv = (c_fx[2][1] <= 1.0f) ? (1.0f + c_fx[2][1] * 38.6667f) : c_fx[2][1];
        float p_fb_off = c_fx[2][2];
        float p_hr_mix=c_fx[3][0];
        float p_sy_att=c_fx[5][0], p_sy_rel=c_fx[5][1], p_sy_flt=c_fx[5][2], p_sy_mix=c_fx[5][3];
        float p_pd_sm=c_fx[6][0];
        float p_pd_mix = (c_fx[6][1] <= 1.0f) ? (c_fx[6][1] * 1.5f) : c_fx[6][1];
        float p_ch_spd = (c_fx[7][0] <= 1.0f) ? (128.0f + c_fx[7][0] * 2816.0f) : c_fx[7][0];
        float p_ch_mix=c_fx[7][1];
        float p_sw_thr=c_fx[8][0], p_sw_att=c_fx[8][1], p_sw_rel=c_fx[8][2];
        float p_vb_dep=c_fx[9][0];

        float glideParam = localMonoPolyActive ? 0.0f : c_fx[0][4];
        float glideSec = 0.015f + (glideParam * 0.185f);
        float portamentoCoeff = 1.0f - expf(-1.0f / (glideSec * sr));

        float chorusPhaseIncr = p_ch_spd / sr;
        float feedbackPhaseIncr = p_fb_spd / sr;

        float targetPitch = FX_Whammy::getSpd(c_pt);
        const float lutCapoRatio = LUTManager::globalCapoRatio.load(std::memory_order_relaxed);
        const float lutInvCapoRatio = LUTManager::globalInvCapoRatio.load(std::memory_order_relaxed);

        bool frzActive = c_fz;

        int boundedFreezeLen = (freezeLength >= 64 && freezeLength <= FREEZE_BUFFER_SIZE) ? freezeLength : 96000;
        if(__builtin_expect(frzActive && !wasFrozen, 0)) { freezePlayCounterVar=0; int startSeed = (freezeWriteIdxVar >= 0 && freezeWriteIdxVar < boundedFreezeLen) ? freezeWriteIdxVar : 0; int bestStart=startSeed, tempIdx=startSeed; for(int s=0; s<4000; s++) { int prev=tempIdx-1; if(prev<0) prev+=boundedFreezeLen; if(freezeBuffer[tempIdx]>=0 && freezeBuffer[prev]<0) { bestStart=tempIdx; break; } tempIdx=prev; } freezeStartIdxVar=bestStart; activeFreezeLength=boundedFreezeLen; int searchEnd=bestStart-1; if(searchEnd<0) searchEnd+=boundedFreezeLen; tempIdx=searchEnd; for(int s=0; s<4000; s++) { int prev=tempIdx-1; if(prev<0) prev+=boundedFreezeLen; if(freezeBuffer[tempIdx]>=0 && freezeBuffer[prev]<0) { activeFreezeLength=s; break; } tempIdx=prev; } if(activeFreezeLength<64 || activeFreezeLength>boundedFreezeLen) activeFreezeLength=boundedFreezeLen; }
        if(__builtin_expect(!frzActive && wasFrozen, 0)) apfNeedsClear=true;
        wasFrozen=frzActive;

        uint32_t safeFreezeLen = (activeFreezeLength >= 64 && activeFreezeLength <= FREEZE_BUFFER_SIZE) ? (uint32_t)activeFreezeLength : (uint32_t)boundedFreezeLen;
        float activeInvFreqLength = 1.0f / (float)safeFreezeLen;

        bool synthActive = c_sy;
        bool padActive = c_pd;
        bool harmActive = c_hr;
        bool swellActive = c_sw;
        bool chorusActive = c_ch;
        bool feedbackActive = c_fb;

        if(__builtin_expect(feedbackActive && !wasFeedbackActive, 0)) { fbOutNode=0.0f; fbHpfState=0.0f; feedbackFilterVar=0.0f; } wasFeedbackActive=feedbackActive;
        bool vibratoActive = c_vb;
        bool capoActive = c_cp;

        float localSwellGain=swellGain, localVolGain=c_vg, localFrzRamp=freezeRamp, localFbRamp=feedbackRamp, target_delay=constrain((float)(sr*p_fb_off), 0.0f, (float)(FB_BUFFER_SIZE-1)); smoothed_delay_samples+= (target_delay-smoothed_delay_samples)*0.01f*srScale+DC_OFFSET; int delaySamples=(int)smoothed_delay_samples;

        float fbHpfCoeff = (sr == 96000) ? 0.025f : 0.05f;
        float fbLpfCoeff = (sr == 96000) ? 0.05f : 0.1f;
        float fbLpfRetain = 1.0f - fbLpfCoeff; float dc_alpha = (sr == 96000) ? 0.0005f : 0.001f;
        float meter_decay = (sr == 96000) ? 0.999f : 0.998f;
        int halfWindow=(int)currentWindowSize/2;

        const bool useW1ForPostSynth = synthActive && synthPostWhammy && !c_w && !localMonoPolyActive;
        const bool useW2ForPostSynth = synthActive && synthPostHarmony && !harmActive;
        const bool needW2Tap = harmActive || (synthActive && synthPostHarmony) ||
                               (padActive && route.padSource == static_cast<uint8_t>(PadSourceTap::HARMONY_W2));

        bool activeGroup = c_w || localMonoPolyActive || harmActive || chorusActive || feedbackActive || synthActive || padActive || frzActive || vibratoActive || capoActive;
        const bool frzInDryGroup = !freezeIsDrone && (frzActive || (localFrzRamp > 0.0f));
        bool dryGroup = chorusActive || padActive || frzInDryGroup || feedbackActive || (localFbRamp > 0.0f);
        float g_base = dryGroup ? 0.4f : ((harmActive || useW2ForPostSynth) ? 0.5f : 1.0f);
        float g_w2 = harmActive ? p_hr_mix : (useW2ForPostSynth ? 1.0f : 0.0f);
        float g_w3 = chorusActive ? p_ch_mix : 0.0f;

        bool padIsAudible = padActive || (fabsf(padVectorFilter.delay_state[0]) > 0.001f);
        float g_pad = padIsAudible ? p_pd_mix : 0.0f;
        float g_frz = freezeIsDrone
            ? ((frzActive || localFrzRamp > 0.0f) ? 0.5f : 0.0f)
            : ((!frzActive && localFrzRamp > 0.0f) ? 0.5f : 0.0f);
        float g_fb  = (feedbackActive || localFbRamp > 0.0f) ? 0.6f : 0.0f;

        const float rawW1Gain = (c_w || localMonoPolyActive) ? p_w_wet : (useW1ForPostSynth ? 1.0f : 0.0f);
        const float rawW2Gain = harmActive ? p_hr_mix : (useW2ForPostSynth ? 1.0f : 0.0f);
        const float postHubCaptureScale = (harmActive && (c_w || localMonoPolyActive)) ? 0.7f : 1.0f;

        float g_whammy = rawW1Gain;
        float g_dry    = (c_w || localMonoPolyActive) ? p_w_dry : (useW1ForPostSynth ? 0.0f : 1.0f);

        const float targetBusScale = MixdownHeadroom::computeBusHeadroomScale(
            g_whammy, g_dry, g_base, g_w2, g_w3, g_pad, g_frz, g_fb);
        if (__builtin_expect(DSPEngine::isNonFinite(smoothedBusScale), 0)) {
            smoothedBusScale = 1.0f;
        }
        const float busSlewAlpha = (targetBusScale < smoothedBusScale)
            ? (0.35f * srScale)
            : (0.08f * srScale);
        smoothedBusScale += (targetBusScale - smoothedBusScale) * __builtin_fminf(1.0f, busSlewAlpha);
        g_base *= smoothedBusScale;
        g_w2   *= smoothedBusScale;
        g_w3   *= smoothedBusScale;
        g_pad  *= smoothedBusScale;
        g_frz  *= smoothedBusScale;
        g_fb   *= smoothedBusScale;

        float vol_alpha=0.01f*srScale, envRetain=powf(0.99f,srScale), envAttack=1.0f-envRetain;

        if(__builtin_expect(DSPEngine::isNonFinite(synthFilter), 0)) synthFilter=0.0f; if(__builtin_expect(DSPEngine::isNonFinite(synthBandpass), 0)) synthBandpass=0.0f; if(__builtin_expect(DSPEngine::isNonFinite(feedbackFilterVar), 0)) feedbackFilterVar=0.0f; if(__builtin_expect(DSPEngine::isNonFinite(fbHpfState), 0)) fbHpfState=0.0f;

        float localVibPhase=vibratoLfoPhase, localChoPhase=chorusLfoPhase, localFbPhase=feedbackLfoPhase, localFbHpf=fbHpfState;
        float cross_alpha = (sr == 96000) ? 0.0163f : 0.0326f;
        const float vibPhaseIncr = LUTManager::globalVibratoPhaseInc.load(std::memory_order_relaxed);
        const float harmRatio = LUTManager::globalHarmRatio.load(std::memory_order_relaxed);
        const float chorusRatio = LUTManager::globalChorusRatio.load(std::memory_order_relaxed);
        const float fbRatio = LUTManager::globalFbRatio.load(std::memory_order_relaxed);

        int prefetchIdx = (writeIndex - halfWindow + MAX_BUFFER_SIZE) & BUFFER_MASK;
        if (__builtin_expect(MAX_BUFFER_SIZE - prefetchIdx >= HOP_SIZE, 1)) {
            memcpy(activeDmaWriteBuf, &delayBuffer[prefetchIdx], HOP_SIZE * sizeof(int16_t));
        } else {
            for (int i = 0; i < HOP_SIZE; i++) activeDmaWriteBuf[i] = delayBuffer[(prefetchIdx + i) & BUFFER_MASK];
        }

        int prefetchIdxFB = (fbDelayWriteIdx - delaySamples + FB_BUFFER_SIZE) & FB_BUFFER_MASK;
        int aheadFB = (prefetchIdxFB + 32) & FB_BUFFER_MASK;
        __builtin_prefetch(&fbDelayBuffer[aheadFB], 0, 3);

        float peakInputVal=0.0f, peakOutputVal=0.0f;

        DSPEngine::processInput(framesRead, i2s_in_block, normFactor, dc_alpha, envRetain, envAttack, p_sw_thr, p_sw_att, p_sw_rel, srScale, swellActive, localVolGain, vol_alpha, input_dc_offset, inputEnvelope, localSwellGain, smoothedVolGain, currentPitch, targetPitch, portamentoCoeff, envBuf, masterGainBuf, inBuf, fzOutBuf, route.swellPos, swellGainBuf);

        if(__builtin_expect(synthActive && synthPreFreeze, 0)) for(int i=0; i<framesRead; i++) FX_Synth::process(synthActive, envBuf[i], p_sy_att, p_sy_rel, p_sy_flt, p_sy_mix, srScale, LUTManager::synthLUT, inBuf[i], synthEnv, synthFilter, synthBandpass);
        if(__builtin_expect(padActive && !padEnvBranchOnly, 0)) for(int i=0; i<framesRead; i++) FX_Pad::processEnv(padActive, envBuf[i], srScale, padEnv, inBuf[i]);

        for(int i=0; i<framesRead; i++) {
            float procSample=inBuf[i];

            if(__builtin_expect(apfNeedsClear, 0)) { memset(LUTManager::apf1Buffer,0,1009*sizeof(float)); memset(LUTManager::apf2Buffer,0,863*sizeof(float)); apf1Idx=0; apf2Idx=0; apfNeedsClear=false; }
            if (!freezePostHubDrone) {
                FX_Freeze::process(frzActive, procSample, p_fz_att, p_fz_rel, srScale, p_fz_apf, activeInvFreqLength, activeFreezeLength, freezeLength, LUTManager::hannLUT, freezeBuffer, LUTManager::apf1Buffer, LUTManager::apf2Buffer, freezeWriteIdxVar, freezePlayCounterVar, freezeStartIdxVar, localFrzRamp, fzOutBuf[i], apf1Idx, apf2Idx);
            }

            float delayIn = freezeIsDrone
                ? procSample
                : ((localFrzRamp > 0.0f) ? __builtin_fmaf(procSample, (1.0f - localFrzRamp), fzOutBuf[i]) : procSample);
            if (__builtin_expect(synthActive && synthPostFreeze, 0)) {
                FX_Synth::process(synthActive, envBuf[i], p_sy_att, p_sy_rel, p_sy_flt, p_sy_mix, srScale, LUTManager::synthLUT, delayIn, synthEnv, synthFilter, synthBandpass);
            }
            if (__builtin_expect(swellPostFreeze, 0)) {
                delayIn *= swellGainBuf[i];
            }
            cross_lp1 = DSPEngine::AntiDenormal(cross_lp1 + cross_alpha * (delayIn - cross_lp1));
            cross_lp2 = DSPEngine::AntiDenormal(cross_lp2 + cross_alpha * (cross_lp1 - cross_lp2));

            float lowBand = cross_lp2; float highBand = delayIn - lowBand;

            sramDryBlock[i] = (int16_t)(__builtin_fmaxf(-1.0f,__builtin_fminf(delayIn,1.0f))*32767.0f);
            sramPitchLow[sramWriteIdx] = (int16_t)(__builtin_fmaxf(-1.0f,__builtin_fminf(lowBand,1.0f))*32767.0f);
            sramPitchHigh[sramWriteIdx] = (int16_t)(__builtin_fmaxf(-1.0f,__builtin_fminf(highBand,1.0f))*32767.0f);

            // Per-voice zero-latency Pitch Hub coupling multipliers
            const float pureBend = currentPitch * lutInvCapoRatio;
            const float vibFactor = FX_Vibrato::stepFactor(vibratoActive, localVibPhase, vibPhaseIncr, p_vb_dep, LUTManager::lfoLUT);

            const float w1BasePitch = whLockBender ? lutCapoRatio : currentPitch;
            const float hrBasePitch = hrDecoupleBend ? lutCapoRatio : currentPitch;
            const float chBasePitch = chDecoupleBend
                ? (cpPrimHarmOnly ? 1.0f : lutCapoRatio)
                : (cpPrimHarmOnly ? pureBend : currentPitch);
            const float fbBasePitch = fbDecoupleBend
                ? (cpPrimHarmOnly ? 1.0f : lutCapoRatio)
                : (cpPrimHarmOnly ? pureBend : currentPitch);

            const float spd1 = vibOnWhammy ? (w1BasePitch * vibFactor) : w1BasePitch;
            const float harmPitchIn = vibOnHarmony ? (hrBasePitch * vibFactor) : hrBasePitch;
            const float choPitchIn  = vibOnChorus ? (chBasePitch * vibFactor) : chBasePitch;
            const float fbPitchIn   = vibOnFeedback ? (fbBasePitch * vibFactor) : fbBasePitch;

            const float spd2 = FX_Harmony::getSpd(harmPitchIn, harmRatio);
            const float spd3 = FX_Chorus::getSpd(chorusActive, choPitchIn, chorusRatio, localChoPhase, chorusPhaseIncr, LUTManager::lfoLUT);
            float spd4 = 1.0f, spd5 = 1.0f;
            float w4 = 0.0f, w5 = 0.0f;

            if (__builtin_expect(localMonoPolyActive, 0)) {
                const float monoPitchIn = (vibOnWhammy && localMonoAlgo != 4) ? spd1 : w1BasePitch;
                monoPolyEngine.process(
                    delayIn,
                    monoPitchIn,
                    w1Buf[i],
                    dryBuf[i],
                    c_fx[0][0],
                    c_fx[0][1],
                    c_fx[0][2],
                    c_fx[0][3],
                    c_fx[0][4]
                );
                w4 = w1Buf[i];
                w5 = 0.0f;
            } else {
                if (__builtin_expect((feedbackActive || localFbRamp > 0.0f) && fbSrc == FeedbackSourceTap::PITCH_HUB, 0)) {
                    w4 = DSPEngine::processDualPitchTap_SIMD(tap_w4_1, tap_w4_2, sramPitchHigh, sramWriteIdx, windowMask, hannIntMult, LUTManager::hannLUT, LUTManager::pitchSincLUT);
                    w5 = DSPEngine::processDualPitchTap_SIMD(tap_w5_1, tap_w5_2, sramPitchHigh, sramWriteIdx, windowMask, hannIntMult, LUTManager::hannLUT, LUTManager::pitchSincLUT);
                }
                float w1_lo = DSPEngine::processDualPitchTap_SIMD(tap_w1_lo_1, tap_w1_lo_2, sramPitchLow, sramWriteIdx, maskLow, hannMultLow, LUTManager::hannLUT, LUTManager::pitchSincLUT);
                float w1_hi = DSPEngine::processDualPitchTap_SIMD(tap_w1_hi_1, tap_w1_hi_2, sramPitchHigh, sramWriteIdx, maskHigh, hannMultHigh, LUTManager::hannLUT, LUTManager::pitchSincLUT);
                float rawW1 = w1_lo + w1_hi;

                float dampCutoff = (w1BasePitch > 1.498f) ? __builtin_fmaxf(0.1f, 1.0f - (w1BasePitch - 1.498f) * 0.5f) : 1.0f;
                dampState = DSPEngine::AntiDenormal(__builtin_fmaf(dampCutoff, (rawW1 - dampState), dampState));
                w1Buf[i] = dampState;
            }

            w2Buf[i]=0.0f;
            if(__builtin_expect(needW2Tap, 0)) {
                float w2_lo = DSPEngine::processDualPitchTap_SIMD(tap_w2_lo_1, tap_w2_lo_2, sramPitchLow, sramWriteIdx, maskLow, hannMultLow, LUTManager::hannLUT, LUTManager::pitchSincLUT);
                float w2_hi = DSPEngine::processDualPitchTap_SIMD(tap_w2_hi_1, tap_w2_hi_2, sramPitchHigh, sramWriteIdx, maskHigh, hannMultHigh, LUTManager::hannLUT, LUTManager::pitchSincLUT);
                w2Buf[i] = w2_lo + w2_hi;
            }

            w3Buf[i]=0.0f; if(__builtin_expect(chorusActive, 0)) w3Buf[i]=DSPEngine::processDualPitchTap_SIMD(tap_w3_1, tap_w3_2, sramPitchHigh, sramWriteIdx, windowMask, hannIntMult, LUTManager::hannLUT, LUTManager::pitchSincLUT);

            if (__builtin_expect(synthActive && synthPostWhammy, 0)) {
                FX_Synth::process(true, envBuf[i], p_sy_att, p_sy_rel, p_sy_flt, p_sy_mix, srScale, LUTManager::synthLUT, w1Buf[i], synthEnv, synthFilter, synthBandpass);
            } else if (__builtin_expect(synthActive && synthPostHarmony, 0)) {
                FX_Synth::process(true, envBuf[i], p_sy_att, p_sy_rel, p_sy_flt, p_sy_mix, srScale, LUTManager::synthLUT, w2Buf[i], synthEnv, synthFilter, synthBandpass);
            }

            if (__builtin_expect(swellPitchVoices, 0)) {
                const float sg = swellGainBuf[i];
                w1Buf[i] *= sg;
                w2Buf[i] *= sg;
                w3Buf[i] *= sg;
            }

            if (__builtin_expect(freezePostHubDrone, 0)) {
                const float postHubSample = __builtin_fmaf(w1Buf[i], rawW1Gain, w2Buf[i] * rawW2Gain) * postHubCaptureScale;
                FX_Freeze::process(frzActive, postHubSample, p_fz_att, p_fz_rel, srScale, p_fz_apf, activeInvFreqLength, activeFreezeLength, freezeLength, LUTManager::hannLUT, freezeBuffer, LUTManager::apf1Buffer, LUTManager::apf2Buffer, freezeWriteIdxVar, freezePlayCounterVar, freezeStartIdxVar, localFrzRamp, fzOutBuf[i], apf1Idx, apf2Idx);
            }

            const float alignedDrySample = (float)activeDmaReadBuf[i] * 3.0517578125e-5f;
            const bool fbUseExt = (fbSrc != FeedbackSourceTap::PITCH_HUB);
            const float fbExtSample = (fbSrc == FeedbackSourceTap::CLEAN_DRY) ? alignedDrySample : fzOutBuf[i];
            const bool fbUsesSerialFreeze = (!fbUseExt) && (!freezeIsDrone) && frzActive;
            const float fbFrzRamp = freezeIsDrone ? 0.0f : localFrzRamp;

            FX_Feedback::process(feedbackActive, srScale, p_fb_drv, fbHpfCoeff, fbLpfCoeff, fbLpfRetain, fbRatio, fbPitchIn, LUTManager::lfoLUT, localFbPhase, feedbackPhaseIncr, wowRng, wowState, spd4, spd5, w4, w5, envBuf[i], localFbRamp, fzOutBuf[i], fbUsesSerialFreeze, fbFrzRamp, localFbHpf, feedbackFilterVar, fbDelayBuffer, delaySamples, fbDelayWriteIdx, fbOutNode, fbUseExt, fbExtSample);

            int32_t step1=(int32_t)((1.0f-spd1)*65536.0f); tap_w1_lo_1+=step1; tap_w1_lo_2+=step1; tap_w1_hi_1+=step1; tap_w1_hi_2+=step1;
            int32_t step2=(int32_t)((1.0f-spd2)*65536.0f); tap_w2_lo_1+=step2; tap_w2_lo_2+=step2; tap_w2_hi_1+=step2; tap_w2_hi_2+=step2;
            int32_t step3=(int32_t)((1.0f-spd3)*65536.0f); tap_w3_1+=step3; tap_w3_2+=step3;
            int32_t step4=(int32_t)((1.0f-spd4)*65536.0f); tap_w4_1+=step4; tap_w4_2+=step4;
            int32_t step5=(int32_t)((1.0f-spd5)*65536.0f); tap_w5_1+=step5; tap_w5_2+=step5;

            dryBuf[i] = alignedDrySample;
            fbOutNode = DSPEngine::AntiDenormal(fbOutNode);
            fbOutBuf[i] = fbOutNode;
            writeIndex=(writeIndex+1)&BUFFER_MASK; sramWriteIdx=(sramWriteIdx+1)&SRAM_PITCH_BUF_MASK;
        }

        vibratoLfoPhase=localVibPhase; chorusLfoPhase=localChoPhase; feedbackLfoPhase=localFbPhase; fbHpfState=localFbHpf;

        int16_t* tempDmaPtr = activeDmaReadBuf; activeDmaReadBuf = activeDmaWriteBuf; activeDmaWriteBuf = tempDmaPtr;

        int targetPsramIdx = (writeIndex - framesRead + MAX_BUFFER_SIZE) & BUFFER_MASK;
        if (__builtin_expect(MAX_BUFFER_SIZE - targetPsramIdx >= HOP_SIZE, 1)) {
            memcpy(&delayBuffer[targetPsramIdx], sramDryBlock, HOP_SIZE * sizeof(int16_t));
        } else {
            for (int i = 0; i < HOP_SIZE; i++) delayBuffer[(targetPsramIdx + i) & BUFFER_MASK] = sramDryBlock[i];
        }

        if (__builtin_expect(padActive, 0)) {
            float padCutoff = __builtin_fmaxf(150.0f, (1.0f - p_pd_sm) * 12000.0f);
            if (fabsf(padCutoff - lastPadCutoff) > 10.0f) { padVectorFilter.setLPF(padCutoff, sr); lastPadCutoff = padCutoff; }
            float* padSrcBuf = w1Buf;
            if (route.padSource == static_cast<uint8_t>(PadSourceTap::CLEAN_DRY)) {
                padSrcBuf = dryBuf;
            } else if (route.padSource == static_cast<uint8_t>(PadSourceTap::HARMONY_W2)) {
                padSrcBuf = w2Buf;
            } else if (route.padSource == static_cast<uint8_t>(PadSourceTap::FREEZE_DRONE)) {
                padSrcBuf = fzOutBuf;
            }
            padVectorFilter.process(padSrcBuf, padFilterBuf, framesRead);
            if (padEnvBranchOnly) {
                for (int i = 0; i < framesRead; i++) {
                    FX_Pad::processEnv(true, envBuf[i], srScale, padEnv, padFilterBuf[i]);
                }
            }
        } else { memset(padFilterBuf, 0, framesRead * sizeof(float)); }

        if (chorusDirect) {
            if (__builtin_expect(padActive, 0)) {
                float dummyW3 = 0.0f;
                for (int i = 0; i < framesRead; i++) {
                    FX_Pad::processDiffuser(false, true, padFilterBuf[i], 0.0f, diffuserBuf, diffuserIdx, dummyW3, padFilterBuf[i]);
                }
            }
        } else {
            for (int i = 0; i < framesRead; i++) {
                FX_Pad::processDiffuser(chorusActive, padActive, padFilterBuf[i], w3Buf[i], diffuserBuf, diffuserIdx, w3Buf[i], padFilterBuf[i]);
            }
        }

        DSPEngine::mixdownAndOutput(framesRead, activeGroup, localFrzRamp, localFbRamp, g_whammy, g_dry, g_base, g_w2, g_w3, g_pad, g_frz, g_fb, padFilterBuf, dryBuf, w1Buf, w2Buf, w3Buf, fzOutBuf, fbOutBuf, sMixBuf, masterGainBuf, inBuf, i2s_out_block, peakInputVal, peakOutputVal);

        swellGain=localSwellGain; freezeRamp=localFrzRamp; feedbackRamp=localFbRamp;

        if (__builtin_expect(ui_clear_meters_requested.exchange(false, std::memory_order_acq_rel), 0)) {
            ui_audio_level.store(0.0f, std::memory_order_release); ui_output_level.store(0.0f, std::memory_order_release);
        } else {
            float current_in = ui_audio_level.load(std::memory_order_acquire);
            if(peakInputVal > current_in) { ui_audio_level.store(peakInputVal, std::memory_order_release); }
            else { current_in *= meter_decay; ui_audio_level.store((current_in < 1e-5f) ? 0.0f : current_in, std::memory_order_release); }

            float current_out = ui_output_level.load(std::memory_order_acquire);
            if(peakOutputVal > current_out) { ui_output_level.store(peakOutputVal, std::memory_order_release); }
            else { current_out *= meter_decay; ui_output_level.store((current_out < 1e-5f) ? 0.0f : current_out, std::memory_order_release); }
        }

        if (peakInputVal > 0.005f) {
            lastActivityTime.store((uint32_t)millis(), std::memory_order_relaxed);
        }
    }
};
