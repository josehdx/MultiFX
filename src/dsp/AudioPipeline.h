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
    static inline float postFreezeEnv = 0.0f, postSwellGain = 0.0f, envHpLp = 0.0f, monoW1Lp = 0.0f, smoothedExpWah = 0.5f, lastVibLfoOffset = 0.0f;
    static inline uint32_t wowRng = 123456789;
    static inline uint32_t tap_w3_lo_1 = 0, tap_w3_lo_2 = 2048u << 16;
    static inline uint32_t tap_w4_lo_1 = 0, tap_w4_lo_2 = 2048u << 16;
    static inline uint32_t tap_w5_lo_1 = 0, tap_w5_lo_2 = 2048u << 16;
    static inline bool wasFeedbackActive = false, wasDiffuserPad = false, wasDiffuserAux = false;
    static inline int freezeWriteIdxVar = 0, freezePlayCounterVar = 0, freezeStartIdxVar = 0, activeFreezeLength = 96000;
    static inline float c_fx[10][5] = {0.0f};
    static inline int c_lat = 0, c_act = 0;
    alignas(64) static inline float swellGainBuf[HOP_SIZE] = {0.0f};
    alignas(64) static inline float synthParBuf[HOP_SIZE] = {0.0f};
    alignas(64) static inline float padMixTapBuf[HOP_SIZE] = {0.0f};
    alignas(64) static inline float lowBandBuf[HOP_SIZE] = {0.0f};
    alignas(64) static inline float w1LowBuf[HOP_SIZE] = {0.0f};
    alignas(64) static inline float postEnvBuf[HOP_SIZE] = {0.0f};
    static inline bool c_w = true, c_fz = false, c_fb = false, c_hr = false, c_cp = false, c_sy = false, c_pd = false, c_ch = false, c_sw = false, c_vb = false;
    static inline float c_vg = 1.0f;
    static constexpr float normFactor = 1.0f / 2147483648.0f;
    static constexpr float DC_OFFSET = 1e-9f;
    static inline float lastPadCutoff = -1.0f;
    static inline int apf1Idx = 0, apf2Idx = 0;
    static inline float cross_lp1 = 0.0f, cross_lp2 = 0.0f;

    static inline float __attribute__((always_inline)) resolveHubPitch(
        bool hasCapo, bool hasBend, bool contraryBend,
        float currentPitch, float capoRatio, float pureBend, float invPureBend) {
        if (!hasBend) return hasCapo ? capoRatio : 1.0f;
        if (contraryBend) return hasCapo ? (capoRatio * invPureBend) : invPureBend;
        return hasCapo ? currentPitch : pureBend;
    }

    static inline float __attribute__((always_inline)) resolveSynthEnv(float env, bool inverted) {
        if (!inverted) return env;
        return __builtin_fmaxf(0.0f, 1.0f - __builtin_fminf(1.0f, env * 3.0f));
    }

public:
    static inline __attribute__((always_inline)) void handlePanicReset() {
        memset(activeDmaReadBuf, 0, HOP_SIZE * sizeof(int16_t)); memset(activeDmaWriteBuf, 0, HOP_SIZE * sizeof(int16_t));
        memset(fbDelayBuffer, 0, FB_BUFFER_SIZE * sizeof(int16_t));
        synthEnv=0.0f; synthFilter=0.0f; synthBandpass=0.0f; padEnv=0.0f; inputEnvelope=0.0f; postFreezeEnv=0.0f; postSwellGain=0.0f; envHpLp=0.0f; monoW1Lp=0.0f; wasDiffuserPad=false; wasDiffuserAux=false; smoothedExpWah=0.5f; lastVibLfoOffset=0.0f; feedbackFilterVar=0.0f; currentPitch=1.0f; freezeWriteIdxVar=0; freezePlayCounterVar=0; freezeStartIdxVar=0; activeFreezeLength=currentSampleRate.load(std::memory_order_acquire); fbDelayWriteIdx=0; apfNeedsClear=true; freezeRamp=0.0f; feedbackRamp=0.0f; vibratoLfoPhase=0.0f; chorusLfoPhase=0.0f; feedbackLfoPhase=0.0f; dampState=0.0f; wowState=0.0f; diffuserIdx=0; if(diffuserBuf) memset(diffuserBuf, 0, 1024*sizeof(float));
        cross_lp1 = 0.0f; cross_lp2 = 0.0f;
        tap_w1_lo_1=0; tap_w1_lo_2=2048<<16; tap_w1_hi_1=0; tap_w1_hi_2=256<<16;
        tap_w2_lo_1=0; tap_w2_lo_2=2048<<16; tap_w2_hi_1=0; tap_w2_hi_2=256<<16;
        tap_w3_lo_1=0; tap_w3_lo_2=2048<<16; tap_w4_lo_1=0; tap_w4_lo_2=2048<<16; tap_w5_lo_1=0; tap_w5_lo_2=2048<<16;
        uint32_t halfWinFixed=((uint32_t)currentWindowSize/2)<<16;
        tap_w3_1=0; tap_w3_2=halfWinFixed; tap_w4_1=0; tap_w4_2=halfWinFixed; tap_w5_1=0; tap_w5_2=halfWinFixed;
        panicResetRequested.store(false, std::memory_order_release); padVectorFilter.reset(); lastPadCutoff = -1.0f;
    }

    static inline __attribute__((always_inline)) void handleGlobalReset() {
        memset(activeDmaReadBuf, 0, HOP_SIZE * sizeof(int16_t)); memset(activeDmaWriteBuf, 0, HOP_SIZE * sizeof(int16_t));
        memset(fbDelayBuffer, 0, FB_BUFFER_SIZE * sizeof(int16_t));
        synthEnv=0.0f; synthFilter=0.0f; synthBandpass=0.0f; padEnv=0.0f; inputEnvelope=0.0f; postFreezeEnv=0.0f; postSwellGain=0.0f; envHpLp=0.0f; monoW1Lp=0.0f; wasDiffuserPad=false; wasDiffuserAux=false; smoothedExpWah=0.5f; lastVibLfoOffset=0.0f; feedbackFilterVar=0.0f; smoothedVolGain=volumePedalGain; currentPitch=1.0f; freezeWriteIdxVar=0; freezePlayCounterVar=0; freezeStartIdxVar=0; activeFreezeLength=currentSampleRate.load(std::memory_order_acquire); fbDelayWriteIdx=0; writeIndex=0; sramWriteIdx=0; apfNeedsClear=true; input_dc_offset=0.0f; ui_audio_level.store(0.0f, std::memory_order_release); ui_output_level.store(0.0f, std::memory_order_release); freezeRamp=0.0f; feedbackRamp=0.0f; vibratoLfoPhase=0.0f; chorusLfoPhase=0.0f; feedbackLfoPhase=0.0f; dampState=0.0f; wowState=0.0f; diffuserIdx=0; if(diffuserBuf) memset(diffuserBuf, 0, 1024*sizeof(float));
        cross_lp1 = 0.0f; cross_lp2 = 0.0f;
        tap_w1_lo_1=0; tap_w1_lo_2=2048<<16; tap_w1_hi_1=0; tap_w1_hi_2=256<<16;
        tap_w2_lo_1=0; tap_w2_lo_2=2048<<16; tap_w2_hi_1=0; tap_w2_hi_2=256<<16;
        tap_w3_lo_1=0; tap_w3_lo_2=2048<<16; tap_w4_lo_1=0; tap_w4_lo_2=2048<<16; tap_w5_lo_1=0; tap_w5_lo_2=2048<<16;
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
            postFreezeEnv = 0.0f; postSwellGain = 0.0f; envHpLp = 0.0f; monoW1Lp = 0.0f;
            wasDiffuserPad = false; wasDiffuserAux = false;
            smoothedExpWah = 0.5f; lastVibLfoOffset = 0.0f;
            smoothedBusScale = 1.0f;
            padEnv = 0.0f; padVectorFilter.reset(); lastPadCutoff = -1.0f;
            apfNeedsClear = true; diffuserIdx = 0;
            if (diffuserBuf) memset(diffuserBuf, 0, 1024 * sizeof(float));
        }

        const FxRoutingState route = activeDSP->routing;
        const uint8_t hFlags = sanitizeHubFlags(route.hubFlags);
        const uint8_t eFlags = sanitizeExtFlags(route.extFlags);
        const uint8_t pFlags = sanitizePathFlags(route.pathFlags);
        const uint8_t bFlags = sanitizeBandEnvFlags(route.bandEnvFlags);
        const uint8_t aFlags = sanitizeAdvFlags(route.advFlags);
        const uint8_t mFlags = sanitizeModFlags(route.modFlags);

        const FeedbackSourceTap fbSrc = static_cast<FeedbackSourceTap>(
            (route.fbSource <= static_cast<uint8_t>(FeedbackSourceTap::PITCH_HUB_SUBMIX)) ? route.fbSource : 0u);
        const uint8_t vibMask  = sanitizeVibratoMask(route.vibMask);
        const uint8_t capoMask = getCapoMask(aFlags);
        const VoiceBandMode chBand = getChorusBandMode(pFlags);
        const VoiceBandMode fbBand = getFeedbackBandMode(pFlags);
        const DualBandMode  hrBand = getHarmonyBandMode(bFlags);
        const DualBandMode  whBand = getWhammyBandMode(bFlags);
        const DualBandMode  dryBand = getDryBandMode(hFlags);
        const CrossoverSplitMode splitMode = getCrossoverSplitMode(pFlags);
        const DiffuserShareMode diffShareMode = getDiffuserShareMode(mFlags);

        const bool splitHighSynthFb = (splitMode == CrossoverSplitMode::HIGH_SYNTH_FB) ||
                                      (splitMode == CrossoverSplitMode::DUAL_SPLIT);
        const bool splitLowDronePad = (splitMode == CrossoverSplitMode::LOW_DRONE_PAD) ||
                                      (splitMode == CrossoverSplitMode::DUAL_SPLIT);
        const bool envPostFreeze      = (pFlags & SignalPathFlags::ENV_POST_FREEZE) != 0;
        const bool synthMultibandHigh = (bFlags & BandEnvFlags::SYNTH_MULTIBAND_HIGH) != 0;
        const bool envIncludeDrone    = (bFlags & BandEnvFlags::ENV_INCLUDE_DRONE) != 0;
        const bool synthInvEnv        = (bFlags & BandEnvFlags::SYNTH_INV_ENV) != 0;
        const bool envHighBandOnly    = (mFlags & ModRoutingFlags::ENV_HIGH_BAND_ONLY) != 0;
        const bool vibFilterMod       = (mFlags & ModRoutingFlags::VIB_FILTER_MOD) != 0;
        const bool vibAntiPhase       = (mFlags & ModRoutingFlags::VIB_ANTI_PHASE) != 0;
        const bool padSelfDuck        = (mFlags & ModRoutingFlags::PAD_SELF_DUCK) != 0;
        const bool dryPhaseInv        = (mFlags & ModRoutingFlags::DRY_PHASE_INV) != 0;
        const bool expWahFilter       = (hFlags & HubCouplingFlags::EXP_WAH_FILTER) != 0;
        const bool wetOnlyCapture     = (aFlags & AdvRoutingFlags::WET_ONLY_CAPTURE) != 0;
        const bool useCustomEnv       = envPostFreeze || envIncludeDrone || envHighBandOnly;

        const bool whHasBend = (hFlags & HubCouplingFlags::WH_LOCK_BENDER) == 0;
        const bool hrHasBend = (hFlags & HubCouplingFlags::HR_DECOUPLE_BEND) == 0;
        const bool chHasBend = (hFlags & HubCouplingFlags::CH_DECOUPLE_BEND) == 0;
        const bool fbHasBend = (hFlags & HubCouplingFlags::FB_DECOUPLE_BEND) == 0;

        const bool hrContraryBend      = (eFlags & ExtRoutingFlags::HR_CONTRARY_BEND) != 0;
        const bool chContraryBend      = (eFlags & ExtRoutingFlags::CH_CONTRARY_BEND) != 0;
        const bool padDirectLpf        = (eFlags & ExtRoutingFlags::PAD_DIRECT_LPF) != 0;
        const bool padContinuousFilter = (eFlags & ExtRoutingFlags::PAD_CONTINUOUS_FILTER) != 0;
        const bool fbContraryBend      = (eFlags & ExtRoutingFlags::FB_CONTRARY_BEND) != 0;
        const bool swellPreLimiter     = (eFlags & ExtRoutingFlags::SWELL_PRE_LIMITER) != 0;
        const bool secondaryPhaseInv   = (eFlags & ExtRoutingFlags::SECONDARY_PHASE_INV) != 0;
        const bool ambientPhaseInv     = (aFlags & AdvRoutingFlags::AMBIENT_PHASE_INV) != 0;
        const bool whContraryBend      = (aFlags & AdvRoutingFlags::WH_CONTRARY_BEND) != 0;

        const bool whHasCapo = (capoMask & VoiceMaskBits::WH) != 0;
        const bool hrHasCapo = (capoMask & VoiceMaskBits::HR) != 0;
        const bool chHasCapo = (capoMask & VoiceMaskBits::CH) != 0;
        const bool fbHasCapo = (capoMask & VoiceMaskBits::FB) != 0;

        const bool freezeParallelDrone  = (route.freezeMode == static_cast<uint8_t>(FreezeRouteMode::PARALLEL_DRONE));
        const bool freezePostHubDrone   = (route.freezeMode == static_cast<uint8_t>(FreezeRouteMode::POST_HUB_DRONE));
        const bool freezeFullMixDrone   = (route.freezeMode == static_cast<uint8_t>(FreezeRouteMode::FULL_MIX_DRONE));
        const bool freezeAdditivePreHub = (route.freezeMode == static_cast<uint8_t>(FreezeRouteMode::ADDITIVE_PRE_HUB));
        const bool freezeShimmerSubmix  = (route.freezeMode == static_cast<uint8_t>(FreezeRouteMode::SHIMMER_SUBMIX_DRONE));
        const bool freezeFeedbackDrone  = (route.freezeMode == static_cast<uint8_t>(FreezeRouteMode::FEEDBACK_DRONE));
        const bool freezeParSynthDrone  = (route.freezeMode == static_cast<uint8_t>(FreezeRouteMode::PAR_SYNTH_DRONE));
        const bool freezePadDrone       = (route.freezeMode == static_cast<uint8_t>(FreezeRouteMode::PAD_DRONE));
        const bool freezeWhammyW1Drone  = (route.freezeMode == static_cast<uint8_t>(FreezeRouteMode::WHAMMY_W1_DRONE));
        const bool freezeIsDrone        = freezeParallelDrone || freezePostHubDrone || freezeFullMixDrone ||
                                          freezeShimmerSubmix || freezeFeedbackDrone || freezeParSynthDrone ||
                                          freezePadDrone || freezeWhammyW1Drone;
        const bool freezePreSynth       = (route.freezeMode == static_cast<uint8_t>(FreezeRouteMode::PRE_SYNTH_SERIAL));

        const bool synthPreFreeze         = (route.synthPos == static_cast<uint8_t>(SynthPosition::PRE_FREEZE)) && !freezePreSynth;
        const bool synthPostFreeze        = (route.synthPos == static_cast<uint8_t>(SynthPosition::POST_FREEZE)) ||
                                            ((route.synthPos == static_cast<uint8_t>(SynthPosition::PRE_FREEZE)) && freezePreSynth);
        const bool synthPostWhammy        = (route.synthPos == static_cast<uint8_t>(SynthPosition::POST_WHAMMY_VOICE));
        const bool synthPostHarmony       = (route.synthPos == static_cast<uint8_t>(SynthPosition::POST_HARMONY_VOICE));
        const bool synthPostChorus        = (route.synthPos == static_cast<uint8_t>(SynthPosition::POST_CHORUS_VOICE));
        const bool synthPostDrone         = (route.synthPos == static_cast<uint8_t>(SynthPosition::POST_FREEZE_DRONE));
        const bool synthParallelDry       = (route.synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_DRY));
        const bool synthPostMix           = (route.synthPos == static_cast<uint8_t>(SynthPosition::POST_MIX_MASTER));
        const bool synthParallelWhammy    = (route.synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_WHAMMY));
        const bool synthParallelHarmony   = (route.synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_HARMONY));
        const bool synthPostFeedback      = (route.synthPos == static_cast<uint8_t>(SynthPosition::POST_FEEDBACK));
        const bool synthPostPad           = (route.synthPos == static_cast<uint8_t>(SynthPosition::POST_PAD));
        const bool synthParallelChorus    = (route.synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_CHORUS));
        const bool synthParallelDrone     = (route.synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_DRONE));
        const bool synthParallelFb        = (route.synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_FEEDBACK));
        const bool synthParallelPad       = (route.synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_PAD));
        const bool synthParallelHubSubmix = (route.synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_HUB_SUBMIX));
        const bool synthIsParallel        = synthParallelDry || synthParallelWhammy || synthParallelHarmony ||
                                            synthParallelChorus || synthParallelDrone || synthParallelFb ||
                                            synthParallelPad || synthParallelHubSubmix;
        const bool synthMultibandSerial   = synthMultibandHigh && (synthPreFreeze || synthPostFreeze);

        const bool swellPostFreeze      = (route.swellPos == static_cast<uint8_t>(SwellPosition::POST_FREEZE));
        const bool swellPitchVoices     = (route.swellPos == static_cast<uint8_t>(SwellPosition::PITCH_VOICES));
        const bool swellSecondaryVoices = (route.swellPos == static_cast<uint8_t>(SwellPosition::SECONDARY_VOICES));
        const bool swellPostMix         = (route.swellPos == static_cast<uint8_t>(SwellPosition::POST_MIXDOWN));
        const bool swellAllWet          = (route.swellPos == static_cast<uint8_t>(SwellPosition::ALL_WET_BUSES));
        const bool swellAmbientDuck     = (route.swellPos == static_cast<uint8_t>(SwellPosition::AMBIENT_DUCK));
        const bool swellSecondaryDuck   = (route.swellPos == static_cast<uint8_t>(SwellPosition::SECONDARY_DUCK));
        const bool swellAllWetDuck      = (route.swellPos == static_cast<uint8_t>(SwellPosition::ALL_WET_DUCK));
        const bool swellAmbientOnly     = (route.swellPos == static_cast<uint8_t>(SwellPosition::AMBIENT_ONLY));
        const bool swellDryWetXfade     = (route.swellPos == static_cast<uint8_t>(SwellPosition::DRY_WET_XFADE));
        const bool swellPostMixPreLim   = swellPostMix && swellPreLimiter;
        const bool padEnvBranchOnly     = (route.padEnvScope == static_cast<uint8_t>(PadEnvScope::PAD_BRANCH_ONLY));

        const bool vibOnWhammy   = (vibMask & VoiceMaskBits::WH) != 0;
        const bool vibOnHarmony  = (vibMask & VoiceMaskBits::HR) != 0;
        const bool vibOnChorus   = (vibMask & VoiceMaskBits::CH) != 0;
        const bool vibOnFeedback = (vibMask & VoiceMaskBits::FB) != 0;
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

        // Expression treadle -> Synth SVF & Pad LPF Wah (block-level smoothed, zero extra knobs)
        const float rawExpNorm = __builtin_fmaxf(
            0.0f, __builtin_fminf(1.0f, static_cast<float>(lastActivePedal.load(std::memory_order_relaxed)) * (1.0f / 16383.0f)));
        smoothedExpWah += (rawExpNorm - smoothedExpWah) * 0.25f;
        const float baseSyFlt = expWahFilter
            ? __builtin_fmaxf(0.02f, __builtin_fminf(0.98f, p_sy_flt * 0.35f + smoothedExpWah * 0.65f))
            : p_sy_flt;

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
        const bool useW3ForPostSynth = synthActive && synthPostChorus && !chorusActive;
        const bool needW2Tap = harmActive || (synthActive && (synthPostHarmony || synthParallelHarmony)) ||
                               (padActive && route.padSource == static_cast<uint8_t>(PadSourceTap::HARMONY_W2)) ||
                               ((feedbackActive || localFbRamp > 0.0f) && fbSrc == FeedbackSourceTap::HARMONY_W2) ||
                               freezeShimmerSubmix;
        const bool needW3Tap = chorusActive || (synthActive && (synthPostChorus || synthParallelChorus)) ||
                               (padActive && route.padSource == static_cast<uint8_t>(PadSourceTap::CHORUS_W3)) ||
                               ((feedbackActive || localFbRamp > 0.0f) && fbSrc == FeedbackSourceTap::CHORUS_W3) ||
                               freezeShimmerSubmix;

        bool activeGroup = c_w || localMonoPolyActive || harmActive || chorusActive || feedbackActive || synthActive || padActive || frzActive || vibratoActive || capoActive || (swellActive && swellPostMixPreLim);
        const bool frzInDryGroup = !freezeIsDrone && (frzActive || (localFrzRamp > 0.0f));
        bool dryGroup = chorusActive || useW3ForPostSynth || padActive || frzInDryGroup || feedbackActive || (localFbRamp > 0.0f);
        float g_base = dryGroup ? 0.4f : ((harmActive || useW2ForPostSynth) ? 0.5f : 1.0f);
        float g_w2 = harmActive ? p_hr_mix : (useW2ForPostSynth ? 1.0f : 0.0f);
        float g_w3 = chorusActive ? p_ch_mix : (useW3ForPostSynth ? 1.0f : 0.0f);

        bool padIsAudible = padActive || (fabsf(padVectorFilter.delay_state[0]) > 0.001f);
        float g_pad = padIsAudible ? p_pd_mix : 0.0f;
        float g_frz = freezeIsDrone
            ? ((frzActive || localFrzRamp > 0.0f) ? 0.5f : 0.0f)
            : ((!frzActive && localFrzRamp > 0.0f) ? 0.5f : 0.0f);
        float g_fb     = (feedbackActive || localFbRamp > 0.0f) ? 0.6f : 0.0f;
        float g_synPar = (synthActive && synthIsParallel) ? 1.0f : 0.0f;

        const float rawW1Gain = (c_w || localMonoPolyActive) ? p_w_wet : (useW1ForPostSynth ? 1.0f : 0.0f);
        const float rawW2Gain = g_w2;
        const float rawW3Gain = g_w3;
        const float postHubCaptureScale = (harmActive && (c_w || localMonoPolyActive)) ? 0.7f : 1.0f;
        const float shimmerCaptureScale = (harmActive && chorusActive) ? 0.7f : 1.0f;
        const int hubSubmixActiveCnt = ((rawW1Gain > 0.001f) ? 1 : 0) + ((rawW2Gain > 0.001f) ? 1 : 0) + ((rawW3Gain > 0.001f) ? 1 : 0);
        const float hubSubmixScale = (hubSubmixActiveCnt >= 3) ? 0.58f : ((hubSubmixActiveCnt == 2) ? 0.70f : 1.0f);

        float g_whammy = rawW1Gain;
        float g_dry    = (c_w || localMonoPolyActive) ? p_w_dry : (useW1ForPostSynth ? 0.0f : 1.0f);

        const float targetBusScale = MixdownHeadroom::computeBusHeadroomScale(
            g_whammy, g_dry, g_base, g_w2, g_w3, g_pad, g_frz, g_fb + g_synPar);
        if (__builtin_expect(DSPEngine::isNonFinite(smoothedBusScale), 0)) {
            smoothedBusScale = 1.0f;
        }
        const float busSlewAlpha = (targetBusScale < smoothedBusScale)
            ? (0.35f * srScale)
            : (0.08f * srScale);
        smoothedBusScale += (targetBusScale - smoothedBusScale) * __builtin_fminf(1.0f, busSlewAlpha);
        g_base   *= smoothedBusScale;
        g_w2     *= smoothedBusScale;
        g_w3     *= smoothedBusScale;
        g_pad    *= smoothedBusScale;
        g_frz    *= smoothedBusScale;
        g_fb     *= smoothedBusScale;
        g_synPar *= smoothedBusScale;

        // Zero-latency polarity flips (applied strictly after headroom calculation)
        if (secondaryPhaseInv) {
            g_w2     = -g_w2;
            g_w3     = -g_w3;
            g_synPar = -g_synPar;
        }
        if (ambientPhaseInv) {
            g_pad = -g_pad;
            g_frz = -g_frz;
            g_fb  = -g_fb;
        }
        if (dryPhaseInv) {
            g_dry = -g_dry;
        }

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

        const bool swellPostMixCustomEnv = swellPostMix && !swellPreLimiter && useCustomEnv;
        const uint8_t inputSwellPos = (swellPostMixPreLim || swellPostMixCustomEnv)
            ? static_cast<uint8_t>(SwellPosition::ALL_WET_BUSES)
            : route.swellPos;

        DSPEngine::processInput(framesRead, i2s_in_block, normFactor, dc_alpha, envRetain, envAttack, p_sw_thr, p_sw_att, p_sw_rel, srScale, swellActive, localVolGain, vol_alpha, input_dc_offset, inputEnvelope, localSwellGain, smoothedVolGain, currentPitch, targetPitch, portamentoCoeff, envBuf, masterGainBuf, inBuf, fzOutBuf, inputSwellPos, swellGainBuf);

        if(__builtin_expect(synthActive && synthPreFreeze && !synthMultibandHigh, 0)) {
            const float preSyFlt = (vibratoActive && vibFilterMod)
                ? __builtin_fmaxf(0.02f, __builtin_fminf(0.98f, baseSyFlt + lastVibLfoOffset))
                : baseSyFlt;
            for(int i=0; i<framesRead; i++) {
                FX_Synth::process(synthActive, resolveSynthEnv(envBuf[i], synthInvEnv), p_sy_att, p_sy_rel, preSyFlt, p_sy_mix, srScale, LUTManager::synthLUT, inBuf[i], synthEnv, synthFilter, synthBandpass);
            }
        }
        if(__builtin_expect(padActive && !padEnvBranchOnly && !padContinuousFilter, 0)) {
            for(int i=0; i<framesRead; i++) FX_Pad::processEnv(padActive, envBuf[i], srScale, padEnv, inBuf[i]);
        }

        const bool needVoiceMbWh = synthActive && synthPostWhammy && synthMultibandHigh && !localMonoPolyActive;
        const bool needVoiceMbHr = synthActive && synthPostHarmony && synthMultibandHigh;

        for(int i=0; i<framesRead; i++) {
            float procSample=inBuf[i];

            if(__builtin_expect(apfNeedsClear, 0)) { memset(LUTManager::apf1Buffer,0,1009*sizeof(float)); memset(LUTManager::apf2Buffer,0,863*sizeof(float)); apf1Idx=0; apf2Idx=0; apfNeedsClear=false; }

            if (freezeIsDrone) {
                FX_Freeze::playOnly(frzActive, p_fz_att, p_fz_rel, srScale, p_fz_apf, activeInvFreqLength, activeFreezeLength, freezeLength, LUTManager::hannLUT, freezeBuffer, LUTManager::apf1Buffer, LUTManager::apf2Buffer, freezePlayCounterVar, freezeStartIdxVar, localFrzRamp, fzOutBuf[i], apf1Idx, apf2Idx);
            } else {
                FX_Freeze::process(frzActive, procSample, p_fz_att, p_fz_rel, srScale, p_fz_apf, activeInvFreqLength, activeFreezeLength, freezeLength, LUTManager::hannLUT, freezeBuffer, LUTManager::apf1Buffer, LUTManager::apf2Buffer, freezeWriteIdxVar, freezePlayCounterVar, freezeStartIdxVar, localFrzRamp, fzOutBuf[i], apf1Idx, apf2Idx);
            }

            float delayIn;
            if (freezeIsDrone) {
                delayIn = procSample;
            } else if (freezeAdditivePreHub && localFrzRamp > 0.0f) {
                delayIn = __builtin_fmaf(procSample, (1.0f - 0.5f * localFrzRamp), fzOutBuf[i] * 0.5f);
            } else {
                delayIn = (localFrzRamp > 0.0f)
                    ? __builtin_fmaf(procSample, (1.0f - localFrzRamp), fzOutBuf[i])
                    : procSample;
            }

            // Step Vibrato LFO at top of sample loop so filter modulation & anti-phase ensemble stay sample-accurate
            const float vibFactor = FX_Vibrato::stepFactor(vibratoActive, localVibPhase, vibPhaseIncr, p_vb_dep, LUTManager::lfoLUT);
            const float invVibFactor = vibAntiPhase ? __builtin_fmaxf(0.5f, 2.0f - vibFactor) : vibFactor;
            lastVibLfoOffset = (vibratoActive && vibFilterMod) ? ((vibFactor - 1.0f) * 6.0f) : 0.0f;
            const float sampleSyFlt = __builtin_fmaxf(0.02f, __builtin_fminf(0.98f, baseSyFlt + lastVibLfoOffset));

            // Selectable sidechain envelope: Raw, Post-Freeze, High-Band (>250 Hz), and/or Parallel Drone
            float activeEnv = envBuf[i];
            if (__builtin_expect(useCustomEnv, 0)) {
                const float baseSrcSample = envPostFreeze ? delayIn : procSample;
                float envSrcAbs;
                if (envHighBandOnly) {
                    envHpLp = DSPEngine::AntiDenormal(envHpLp + cross_alpha * (baseSrcSample - envHpLp));
                    envSrcAbs = fabsf(baseSrcSample - envHpLp);
                } else {
                    envSrcAbs = fabsf(baseSrcSample);
                }
                if (envIncludeDrone) {
                    envSrcAbs = __builtin_fmaxf(envSrcAbs, fabsf(fzOutBuf[i]));
                }
                postFreezeEnv = DSPEngine::AntiDenormal(
                    __builtin_fmaf(postFreezeEnv, envRetain, envSrcAbs * envAttack));
                activeEnv = postFreezeEnv;
                if (swellActive && route.swellPos != static_cast<uint8_t>(SwellPosition::PRE_FX_INPUT)) {
                    postSwellGain = (postFreezeEnv > p_sw_thr)
                        ? __builtin_fminf(1.0f, __builtin_fmaf(p_sw_att, srScale, postSwellGain))
                        : __builtin_fmaxf(0.0f, __builtin_fmaf(-p_sw_rel, srScale, postSwellGain));
                    swellGainBuf[i] = postSwellGain;
                    if (swellPostMixCustomEnv) {
                        masterGainBuf[i] *= postSwellGain;
                    }
                }
            }
            postEnvBuf[i] = activeEnv;
            const float synthEnvIn = resolveSynthEnv(activeEnv, synthInvEnv);

            if (__builtin_expect(synthActive && synthPostFreeze && !synthMultibandHigh, 0)) {
                FX_Synth::process(synthActive, synthEnvIn, p_sy_att, p_sy_rel, sampleSyFlt, p_sy_mix, srScale, LUTManager::synthLUT, delayIn, synthEnv, synthFilter, synthBandpass);
            }
            if (__builtin_expect(swellActive && swellPostFreeze, 0)) {
                delayIn *= swellGainBuf[i];
            }
            cross_lp1 = DSPEngine::AntiDenormal(cross_lp1 + cross_alpha * (delayIn - cross_lp1));
            cross_lp2 = DSPEngine::AntiDenormal(cross_lp2 + cross_alpha * (cross_lp1 - cross_lp2));

            float lowBand = cross_lp2; float highBand = delayIn - lowBand;
            if (__builtin_expect(synthActive && synthMultibandSerial, 0)) {
                FX_Synth::process(true, synthEnvIn, p_sy_att, p_sy_rel, sampleSyFlt, p_sy_mix, srScale, LUTManager::synthLUT, highBand, synthEnv, synthFilter, synthBandpass);
                delayIn = lowBand + highBand;
            }
            lowBandBuf[i] = lowBand;

            if (__builtin_expect(freezeParallelDrone && !frzActive, 0)) {
                const float droneCap = splitLowDronePad ? lowBand : procSample;
                FX_Freeze::recordOnly(false, droneCap, freezeLength, freezeBuffer, freezeWriteIdxVar);
            }

            // Latency-Aligned Dry Bus 250 Hz Band Split (CC 31 bits 4..5)
            const float dryWriteSample = (dryBand == DualBandMode::LOW_BAND)
                ? lowBand
                : ((dryBand == DualBandMode::HIGH_BAND) ? highBand : delayIn);
            sramDryBlock[i] = (int16_t)(__builtin_fmaxf(-1.0f,__builtin_fminf(dryWriteSample,1.0f))*32767.0f);
            sramPitchLow[sramWriteIdx] = (int16_t)(__builtin_fmaxf(-1.0f,__builtin_fminf(lowBand,1.0f))*32767.0f);
            sramPitchHigh[sramWriteIdx] = (int16_t)(__builtin_fmaxf(-1.0f,__builtin_fminf(highBand,1.0f))*32767.0f);

            const float pureBend = currentPitch * lutInvCapoRatio;
            const float invPureBend = (whContraryBend || hrContraryBend || chContraryBend || fbContraryBend)
                ? __builtin_fmaxf(0.25f, __builtin_fminf(4.0f, (pureBend > 0.1f) ? (1.0f / pureBend) : 1.0f))
                : 1.0f;

            const float w1BasePitch = resolveHubPitch(whHasCapo, whHasBend, whContraryBend, currentPitch, lutCapoRatio, pureBend, invPureBend);
            const float hrBasePitch = resolveHubPitch(hrHasCapo, hrHasBend, hrContraryBend, currentPitch, lutCapoRatio, pureBend, invPureBend);
            const float chBasePitch = resolveHubPitch(chHasCapo, chHasBend, chContraryBend, currentPitch, lutCapoRatio, pureBend, invPureBend);
            const float fbBasePitch = resolveHubPitch(fbHasCapo, fbHasBend, fbContraryBend, currentPitch, lutCapoRatio, pureBend, invPureBend);

            // Anti-phase Vibrato ensemble applies invVibFactor to HR & CH against WH
            const float spd1 = vibOnWhammy ? (w1BasePitch * vibFactor) : w1BasePitch;
            const float harmPitchIn = vibOnHarmony ? (hrBasePitch * invVibFactor) : hrBasePitch;
            const float choPitchIn  = vibOnChorus ? (chBasePitch * invVibFactor) : chBasePitch;
            const float fbPitchIn   = vibOnFeedback ? (fbBasePitch * vibFactor) : fbBasePitch;

            const float spd2 = FX_Harmony::getSpd(harmPitchIn, harmRatio);
            const float spd3 = FX_Chorus::getSpd(needW3Tap, choPitchIn, chorusRatio, localChoPhase, chorusPhaseIncr, LUTManager::lfoLUT);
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
                monoW1Lp = DSPEngine::AntiDenormal(monoW1Lp + cross_alpha * (w1Buf[i] - monoW1Lp));
                w1LowBuf[i] = monoW1Lp;
                w4 = w1Buf[i];
                w5 = 0.0f;
            } else {
                if (__builtin_expect((feedbackActive || localFbRamp > 0.0f) && fbSrc == FeedbackSourceTap::PITCH_HUB, 0)) {
                    if (fbBand == VoiceBandMode::LOW_BAND) {
                        w4 = DSPEngine::processDualPitchTap_SIMD(tap_w4_lo_1, tap_w4_lo_2, sramPitchLow, sramWriteIdx, maskLow, hannMultLow, LUTManager::hannLUT, LUTManager::pitchSincLUT);
                        w5 = DSPEngine::processDualPitchTap_SIMD(tap_w5_lo_1, tap_w5_lo_2, sramPitchLow, sramWriteIdx, maskLow, hannMultLow, LUTManager::hannLUT, LUTManager::pitchSincLUT);
                    } else if (fbBand == VoiceBandMode::FULL_BAND) {
                        w4 = DSPEngine::processDualPitchTap_SIMD(tap_w4_lo_1, tap_w4_lo_2, sramPitchLow, sramWriteIdx, maskLow, hannMultLow, LUTManager::hannLUT, LUTManager::pitchSincLUT)
                           + DSPEngine::processDualPitchTap_SIMD(tap_w4_1, tap_w4_2, sramPitchHigh, sramWriteIdx, windowMask, hannIntMult, LUTManager::hannLUT, LUTManager::pitchSincLUT);
                        w5 = DSPEngine::processDualPitchTap_SIMD(tap_w5_lo_1, tap_w5_lo_2, sramPitchLow, sramWriteIdx, maskLow, hannMultLow, LUTManager::hannLUT, LUTManager::pitchSincLUT)
                           + DSPEngine::processDualPitchTap_SIMD(tap_w5_1, tap_w5_2, sramPitchHigh, sramWriteIdx, windowMask, hannIntMult, LUTManager::hannLUT, LUTManager::pitchSincLUT);
                    } else {
                        w4 = DSPEngine::processDualPitchTap_SIMD(tap_w4_1, tap_w4_2, sramPitchHigh, sramWriteIdx, windowMask, hannIntMult, LUTManager::hannLUT, LUTManager::pitchSincLUT);
                        w5 = DSPEngine::processDualPitchTap_SIMD(tap_w5_1, tap_w5_2, sramPitchHigh, sramWriteIdx, windowMask, hannIntMult, LUTManager::hannLUT, LUTManager::pitchSincLUT);
                    }
                }
                float rawW1Lo = 0.0f;
                float rawW1Hi = 0.0f;
                const bool needPadW1Low = padActive && splitLowDronePad &&
                    (route.padSource == static_cast<uint8_t>(PadSourceTap::WHAMMY_W1));
                if (whBand != DualBandMode::HIGH_BAND || needPadW1Low) {
                    const float shiftedW1Lo = DSPEngine::processDualPitchTap_SIMD(tap_w1_lo_1, tap_w1_lo_2, sramPitchLow, sramWriteIdx, maskLow, hannMultLow, LUTManager::hannLUT, LUTManager::pitchSincLUT);
                    w1LowBuf[i] = shiftedW1Lo;
                    if (whBand != DualBandMode::HIGH_BAND) {
                        rawW1Lo = shiftedW1Lo;
                    }
                } else {
                    w1LowBuf[i] = 0.0f;
                }
                if (whBand != DualBandMode::LOW_BAND) {
                    rawW1Hi = DSPEngine::processDualPitchTap_SIMD(tap_w1_hi_1, tap_w1_hi_2, sramPitchHigh, sramWriteIdx, maskHigh, hannMultHigh, LUTManager::hannLUT, LUTManager::pitchSincLUT);
                }
                if (__builtin_expect(needVoiceMbWh, 0)) {
                    FX_Synth::process(true, synthEnvIn, p_sy_att, p_sy_rel, sampleSyFlt, p_sy_mix, srScale, LUTManager::synthLUT, rawW1Hi, synthEnv, synthFilter, synthBandpass);
                }
                const float rawW1 = rawW1Lo + rawW1Hi;
                float dampCutoff = (w1BasePitch > 1.498f) ? __builtin_fmaxf(0.1f, 1.0f - (w1BasePitch - 1.498f) * 0.5f) : 1.0f;
                dampState = DSPEngine::AntiDenormal(__builtin_fmaf(dampCutoff, (rawW1 - dampState), dampState));
                w1Buf[i] = dampState;
            }

            w2Buf[i]=0.0f;
            if(__builtin_expect(needW2Tap, 0)) {
                float rawW2Lo = 0.0f;
                float rawW2Hi = 0.0f;
                if (hrBand != DualBandMode::HIGH_BAND) {
                    rawW2Lo = DSPEngine::processDualPitchTap_SIMD(tap_w2_lo_1, tap_w2_lo_2, sramPitchLow, sramWriteIdx, maskLow, hannMultLow, LUTManager::hannLUT, LUTManager::pitchSincLUT);
                }
                if (hrBand != DualBandMode::LOW_BAND) {
                    rawW2Hi = DSPEngine::processDualPitchTap_SIMD(tap_w2_hi_1, tap_w2_hi_2, sramPitchHigh, sramWriteIdx, maskHigh, hannMultHigh, LUTManager::hannLUT, LUTManager::pitchSincLUT);
                }
                if (__builtin_expect(needVoiceMbHr, 0)) {
                    FX_Synth::process(true, synthEnvIn, p_sy_att, p_sy_rel, sampleSyFlt, p_sy_mix, srScale, LUTManager::synthLUT, rawW2Hi, synthEnv, synthFilter, synthBandpass);
                }
                w2Buf[i] = rawW2Lo + rawW2Hi;
            }

            w3Buf[i]=0.0f;
            if(__builtin_expect(needW3Tap, 0)) {
                if (chBand == VoiceBandMode::LOW_BAND) {
                    w3Buf[i] = DSPEngine::processDualPitchTap_SIMD(tap_w3_lo_1, tap_w3_lo_2, sramPitchLow, sramWriteIdx, maskLow, hannMultLow, LUTManager::hannLUT, LUTManager::pitchSincLUT);
                } else if (chBand == VoiceBandMode::FULL_BAND) {
                    w3Buf[i] = DSPEngine::processDualPitchTap_SIMD(tap_w3_lo_1, tap_w3_lo_2, sramPitchLow, sramWriteIdx, maskLow, hannMultLow, LUTManager::hannLUT, LUTManager::pitchSincLUT)
                             + DSPEngine::processDualPitchTap_SIMD(tap_w3_1, tap_w3_2, sramPitchHigh, sramWriteIdx, windowMask, hannIntMult, LUTManager::hannLUT, LUTManager::pitchSincLUT);
                } else {
                    w3Buf[i] = DSPEngine::processDualPitchTap_SIMD(tap_w3_1, tap_w3_2, sramPitchHigh, sramWriteIdx, windowMask, hannIntMult, LUTManager::hannLUT, LUTManager::pitchSincLUT);
                }
            }

            if (__builtin_expect(synthActive && synthPostWhammy && !needVoiceMbWh, 0)) {
                FX_Synth::process(true, synthEnvIn, p_sy_att, p_sy_rel, sampleSyFlt, p_sy_mix, srScale, LUTManager::synthLUT, w1Buf[i], synthEnv, synthFilter, synthBandpass);
            } else if (__builtin_expect(synthActive && synthPostHarmony && !needVoiceMbHr, 0)) {
                FX_Synth::process(true, synthEnvIn, p_sy_att, p_sy_rel, sampleSyFlt, p_sy_mix, srScale, LUTManager::synthLUT, w2Buf[i], synthEnv, synthFilter, synthBandpass);
            } else if (__builtin_expect(synthActive && synthPostChorus, 0)) {
                FX_Synth::process(true, synthEnvIn, p_sy_att, p_sy_rel, sampleSyFlt, p_sy_mix, srScale, LUTManager::synthLUT, w3Buf[i], synthEnv, synthFilter, synthBandpass);
            }

            if (__builtin_expect(swellActive && swellPitchVoices, 0)) {
                const float sg = swellGainBuf[i];
                w1Buf[i] *= sg;
                w2Buf[i] *= sg;
                w3Buf[i] *= sg;
            } else if (__builtin_expect(swellActive && swellSecondaryVoices, 0)) {
                const float sg = swellGainBuf[i];
                w2Buf[i] *= sg;
                w3Buf[i] *= sg;
            } else if (__builtin_expect(swellActive && swellSecondaryDuck, 0)) {
                const float dg = 1.0f - swellGainBuf[i];
                w2Buf[i] *= dg;
                w3Buf[i] *= dg;
            }

            // Post-Hub, Shimmer Sub-Mix & Isolated WH w1 Freeze recording
            if (__builtin_expect(freezePostHubDrone && !frzActive, 0)) {
                const float postHubSample = __builtin_fmaf(w1Buf[i], rawW1Gain, w2Buf[i] * rawW2Gain) * postHubCaptureScale;
                FX_Freeze::recordOnly(false, postHubSample, freezeLength, freezeBuffer, freezeWriteIdxVar);
            } else if (__builtin_expect(freezeShimmerSubmix && !frzActive, 0)) {
                const float subMixSample = __builtin_fmaf(w2Buf[i], rawW2Gain, w3Buf[i] * rawW3Gain) * shimmerCaptureScale;
                FX_Freeze::recordOnly(false, subMixSample, freezeLength, freezeBuffer, freezeWriteIdxVar);
            } else if (__builtin_expect(freezeWhammyW1Drone && !frzActive, 0)) {
                FX_Freeze::recordOnly(false, w1Buf[i], freezeLength, freezeBuffer, freezeWriteIdxVar);
            }

            if (__builtin_expect(synthActive && synthPostDrone, 0)) {
                FX_Synth::process(true, synthEnvIn, p_sy_att, p_sy_rel, sampleSyFlt, p_sy_mix, srScale, LUTManager::synthLUT, fzOutBuf[i], synthEnv, synthFilter, synthBandpass);
            }

            const float alignedDrySample = (float)activeDmaReadBuf[i] * 3.0517578125e-5f;
            const float hubSubmixSample = (synthParallelHubSubmix || fbSrc == FeedbackSourceTap::PITCH_HUB_SUBMIX)
                ? (__builtin_fmaf(w1Buf[i], rawW1Gain, __builtin_fmaf(w2Buf[i], rawW2Gain, w3Buf[i] * rawW3Gain)) * hubSubmixScale)
                : 0.0f;

            if (__builtin_expect(synthActive && synthIsParallel && !synthParallelFb && !synthParallelPad, 0)) {
                float parSample = 0.0f;
                if (synthParallelDry)            parSample = splitHighSynthFb ? highBand : alignedDrySample;
                else if (synthParallelWhammy)    parSample = w1Buf[i];
                else if (synthParallelHarmony)   parSample = w2Buf[i];
                else if (synthParallelChorus)    parSample = w3Buf[i];
                else if (synthParallelDrone)     parSample = fzOutBuf[i];
                else if (synthParallelHubSubmix) parSample = hubSubmixSample;
                FX_Synth::process(true, synthEnvIn, p_sy_att, p_sy_rel, sampleSyFlt, p_sy_mix, srScale, LUTManager::synthLUT, parSample, synthEnv, synthFilter, synthBandpass);
                synthParBuf[i] = parSample;
            } else {
                synthParBuf[i] = 0.0f;
            }

            const bool fbUseExt = (fbSrc != FeedbackSourceTap::PITCH_HUB);
            float fbExtSample = 0.0f;
            if (fbUseExt) {
                switch (fbSrc) {
                    case FeedbackSourceTap::CLEAN_DRY:        fbExtSample = splitHighSynthFb ? highBand : alignedDrySample; break;
                    case FeedbackSourceTap::FREEZE_DRONE:     fbExtSample = fzOutBuf[i]; break;
                    case FeedbackSourceTap::WHAMMY_W1:        fbExtSample = w1Buf[i]; break;
                    case FeedbackSourceTap::HARMONY_W2:       fbExtSample = w2Buf[i]; break;
                    case FeedbackSourceTap::CHORUS_W3:        fbExtSample = w3Buf[i]; break;
                    case FeedbackSourceTap::PARALLEL_SYNTH:   fbExtSample = synthParBuf[i]; break;
                    case FeedbackSourceTap::PITCH_HUB_SUBMIX: fbExtSample = hubSubmixSample; break;
                    case FeedbackSourceTap::PITCH_HUB:
                    default:                                  fbExtSample = 0.0f; break;
                }
            }
            const bool fbUsesSerialFreeze = (!fbUseExt) && (!freezeIsDrone) && frzActive;
            const float fbFrzRamp = freezeIsDrone ? 0.0f : localFrzRamp;

            FX_Feedback::process(feedbackActive, srScale, p_fb_drv, fbHpfCoeff, fbLpfCoeff, fbLpfRetain, fbRatio, fbPitchIn, LUTManager::lfoLUT, localFbPhase, feedbackPhaseIncr, wowRng, wowState, spd4, spd5, w4, w5, activeEnv, localFbRamp, fzOutBuf[i], fbUsesSerialFreeze, fbFrzRamp, localFbHpf, feedbackFilterVar, fbDelayBuffer, delaySamples, fbDelayWriteIdx, fbOutNode, fbUseExt, fbExtSample);

            if (__builtin_expect(synthActive && synthPostFeedback, 0)) {
                FX_Synth::process(true, synthEnvIn, p_sy_att, p_sy_rel, sampleSyFlt, p_sy_mix, srScale, LUTManager::synthLUT, fbOutNode, synthEnv, synthFilter, synthBandpass);
            } else if (__builtin_expect(synthActive && synthParallelFb, 0)) {
                float parFb = fbOutNode;
                FX_Synth::process(true, synthEnvIn, p_sy_att, p_sy_rel, sampleSyFlt, p_sy_mix, srScale, LUTManager::synthLUT, parFb, synthEnv, synthFilter, synthBandpass);
                synthParBuf[i] = parFb;
            }

            int32_t step1=(int32_t)((1.0f-spd1)*65536.0f); tap_w1_lo_1+=step1; tap_w1_lo_2+=step1; tap_w1_hi_1+=step1; tap_w1_hi_2+=step1;
            int32_t step2=(int32_t)((1.0f-spd2)*65536.0f); tap_w2_lo_1+=step2; tap_w2_lo_2+=step2; tap_w2_hi_1+=step2; tap_w2_hi_2+=step2;
            int32_t step3=(int32_t)((1.0f-spd3)*65536.0f); tap_w3_1+=step3; tap_w3_2+=step3; tap_w3_lo_1+=step3; tap_w3_lo_2+=step3;
            int32_t step4=(int32_t)((1.0f-spd4)*65536.0f); tap_w4_1+=step4; tap_w4_2+=step4; tap_w4_lo_1+=step4; tap_w4_lo_2+=step4;
            int32_t step5=(int32_t)((1.0f-spd5)*65536.0f); tap_w5_1+=step5; tap_w5_2+=step5; tap_w5_lo_1+=step5; tap_w5_lo_2+=step5;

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
            if (expWahFilter) {
                padCutoff = 150.0f + (0.15f + 0.85f * smoothedExpWah) * __builtin_fmaxf(1200.0f, (1.0f - p_pd_sm) * 11850.0f);
            }
            if (vibratoActive && vibFilterMod) {
                padCutoff *= (1.0f + lastVibLfoOffset * 1.4f);
            }
            padCutoff = __builtin_fmaxf(150.0f, __builtin_fminf(12000.0f, padCutoff));
            if (fabsf(padCutoff - lastPadCutoff) > 10.0f) { padVectorFilter.setLPF(padCutoff, sr); lastPadCutoff = padCutoff; }
            float* padSrcBuf = w1Buf;
            switch (static_cast<PadSourceTap>(route.padSource)) {
                case PadSourceTap::CLEAN_DRY:      padSrcBuf = splitLowDronePad ? lowBandBuf : dryBuf; break;
                case PadSourceTap::HARMONY_W2:     padSrcBuf = w2Buf; break;
                case PadSourceTap::FREEZE_DRONE:   padSrcBuf = fzOutBuf; break;
                case PadSourceTap::CHORUS_W3:      padSrcBuf = w3Buf; break;
                case PadSourceTap::FEEDBACK_FB:    padSrcBuf = fbOutBuf; break;
                case PadSourceTap::PARALLEL_SYNTH: padSrcBuf = synthParBuf; break;
                case PadSourceTap::POST_MIX: {
                    const float capDryG = wetOnlyCapture ? 0.0f : g_dry;
                    for (int i = 0; i < framesRead; i++) {
                        float m = __builtin_fmaf(__builtin_fmaf(w1Buf[i], g_whammy, dryBuf[i] * capDryG), g_base, 0.0f);
                        m = __builtin_fmaf(w2Buf[i], g_w2, m);
                        m = __builtin_fmaf(w3Buf[i], g_w3, m);
                        m = __builtin_fmaf(fzOutBuf[i], g_frz, m);
                        m = __builtin_fmaf(fbOutBuf[i], g_fb, m);
                        if (g_synPar != 0.0f) m = __builtin_fmaf(synthParBuf[i], g_synPar, m);
                        padMixTapBuf[i] = m;
                    }
                    padSrcBuf = padMixTapBuf;
                    break;
                }
                case PadSourceTap::WHAMMY_W1:
                default:
                    padSrcBuf = splitLowDronePad ? w1LowBuf : w1Buf;
                    break;
            }
            padVectorFilter.process(padSrcBuf, padFilterBuf, framesRead);
            if (padEnvBranchOnly && !padContinuousFilter) {
                if (padSelfDuck) {
                    for (int i = 0; i < framesRead; i++) {
                        float unitGain = 1.0f;
                        FX_Pad::processEnv(true, postEnvBuf[i], srScale, padEnv, unitGain);
                        padFilterBuf[i] *= __builtin_fmaxf(0.0f, 1.0f - unitGain);
                    }
                } else {
                    for (int i = 0; i < framesRead; i++) {
                        FX_Pad::processEnv(true, postEnvBuf[i], srScale, padEnv, padFilterBuf[i]);
                    }
                }
            }
        } else { memset(padFilterBuf, 0, framesRead * sizeof(float)); }

        // Shared 1024-sample diffuser + Idle Diffuser Port Sharing (CC 37 bits 4..5)
        const bool diffuserChorusActive = !chorusDirect && (chorusActive || useW3ForPostSynth);
        const bool diffuserPadActive    = !padDirectLpf && padActive;
        const bool diffuserShareParSy   = !diffuserChorusActive && (diffShareMode == DiffuserShareMode::PAR_SYNTH) && synthActive && synthIsParallel && !synthParallelPad;
        const bool diffuserShareFb      = !diffuserChorusActive && (diffShareMode == DiffuserShareMode::FEEDBACK) && (feedbackActive || localFbRamp > 0.0f);
        const bool diffuserAuxActive    = diffuserChorusActive || diffuserShareParSy || diffuserShareFb;
        if (diffuserBuf) {
            if (__builtin_expect(diffuserPadActive && !wasDiffuserPad, 0)) {
                memset(diffuserBuf, 0, 512 * sizeof(float));
            }
            if (__builtin_expect(diffuserAuxActive && !wasDiffuserAux, 0)) {
                memset(diffuserBuf + 512, 0, 512 * sizeof(float));
            }
        }
        wasDiffuserPad = diffuserPadActive;
        wasDiffuserAux = diffuserAuxActive;
        if (diffuserAuxActive || diffuserPadActive) {
            float dummyOut = 0.0f;
            for (int i = 0; i < framesRead; i++) {
                float& auxTarget = diffuserChorusActive ? w3Buf[i]
                                 : (diffuserShareParSy ? synthParBuf[i]
                                 : (diffuserShareFb ? fbOutBuf[i] : dummyOut));
                float& pdTarget = diffuserPadActive ? padFilterBuf[i] : dummyOut;
                FX_Pad::processDiffuser(
                    diffuserAuxActive, diffuserPadActive,
                    diffuserPadActive ? padFilterBuf[i] : 0.0f,
                    diffuserAuxActive ? auxTarget : 0.0f,
                    diffuserBuf, diffuserIdx, auxTarget, pdTarget);
            }
        }

        const float blockSyFlt = __builtin_fmaxf(0.02f, __builtin_fminf(0.98f, baseSyFlt + lastVibLfoOffset));
        if (__builtin_expect(synthActive && synthPostPad && padActive, 0)) {
            for (int i = 0; i < framesRead; i++) {
                FX_Synth::process(true, resolveSynthEnv(postEnvBuf[i], synthInvEnv), p_sy_att, p_sy_rel, blockSyFlt, p_sy_mix, srScale, LUTManager::synthLUT, padFilterBuf[i], synthEnv, synthFilter, synthBandpass);
            }
        } else if (__builtin_expect(synthActive && synthParallelPad && padActive, 0)) {
            for (int i = 0; i < framesRead; i++) {
                float parPad = padFilterBuf[i];
                FX_Synth::process(true, resolveSynthEnv(postEnvBuf[i], synthInvEnv), p_sy_att, p_sy_rel, blockSyFlt, p_sy_mix, srScale, LUTManager::synthLUT, parPad, synthEnv, synthFilter, synthBandpass);
                synthParBuf[i] = parPad;
            }
        }

        // All-Wet Swell, Ambient Auto-Duck, All-Wet Auto-Duck, Ambient-Only Upward & Dry<->Wet Crossfade
        if (__builtin_expect(swellActive && swellAllWet, 0)) {
            for (int i = 0; i < framesRead; i++) {
                const float sg = swellGainBuf[i];
                w1Buf[i]        *= sg;
                w2Buf[i]        *= sg;
                w3Buf[i]        *= sg;
                padFilterBuf[i] *= sg;
                fzOutBuf[i]     *= sg;
                fbOutBuf[i]     *= sg;
                synthParBuf[i]  *= sg;
            }
        } else if (__builtin_expect(swellActive && swellAmbientDuck, 0)) {
            for (int i = 0; i < framesRead; i++) {
                const float dg = 1.0f - swellGainBuf[i];
                padFilterBuf[i] *= dg;
                fzOutBuf[i]     *= dg;
                fbOutBuf[i]     *= dg;
            }
        } else if (__builtin_expect(swellActive && swellAllWetDuck, 0)) {
            for (int i = 0; i < framesRead; i++) {
                const float dg = 1.0f - swellGainBuf[i];
                w1Buf[i]        *= dg;
                w2Buf[i]        *= dg;
                w3Buf[i]        *= dg;
                padFilterBuf[i] *= dg;
                fzOutBuf[i]     *= dg;
                fbOutBuf[i]     *= dg;
                synthParBuf[i]  *= dg;
            }
        } else if (__builtin_expect(swellActive && swellAmbientOnly, 0)) {
            for (int i = 0; i < framesRead; i++) {
                const float sg = swellGainBuf[i];
                padFilterBuf[i] *= sg;
                fzOutBuf[i]     *= sg;
                fbOutBuf[i]     *= sg;
            }
        } else if (__builtin_expect(swellActive && swellDryWetXfade, 0)) {
            for (int i = 0; i < framesRead; i++) {
                const float sg = swellGainBuf[i];
                const float dg = 1.0f - sg;
                dryBuf[i]       *= sg;
                w1Buf[i]        *= dg;
                w2Buf[i]        *= dg;
                w3Buf[i]        *= dg;
                padFilterBuf[i] *= dg;
                fzOutBuf[i]     *= dg;
                fbOutBuf[i]     *= dg;
                synthParBuf[i]  *= dg;
            }
        }

        // Isolated Feedback, Par Synth, Pad & Full-Mix Post-Hub Freeze recording
        if (__builtin_expect(freezeFullMixDrone && !frzActive, 0)) {
            const float capDryG = wetOnlyCapture ? 0.0f : g_dry;
            for (int i = 0; i < framesRead; i++) {
                float fullCap = __builtin_fmaf(__builtin_fmaf(w1Buf[i], g_whammy, dryBuf[i] * capDryG), g_base, 0.0f);
                fullCap = __builtin_fmaf(w2Buf[i], g_w2, fullCap);
                fullCap = __builtin_fmaf(w3Buf[i], g_w3, fullCap);
                fullCap = __builtin_fmaf(padFilterBuf[i], g_pad, fullCap);
                fullCap = __builtin_fmaf(fbOutBuf[i], g_fb, fullCap);
                if (g_synPar != 0.0f) fullCap = __builtin_fmaf(synthParBuf[i], g_synPar, fullCap);
                FX_Freeze::recordOnly(false, fullCap, freezeLength, freezeBuffer, freezeWriteIdxVar);
            }
        } else if (__builtin_expect(freezeFeedbackDrone && !frzActive, 0)) {
            for (int i = 0; i < framesRead; i++) {
                FX_Freeze::recordOnly(false, fbOutBuf[i], freezeLength, freezeBuffer, freezeWriteIdxVar);
            }
        } else if (__builtin_expect(freezeParSynthDrone && !frzActive, 0)) {
            for (int i = 0; i < framesRead; i++) {
                FX_Freeze::recordOnly(false, synthParBuf[i], freezeLength, freezeBuffer, freezeWriteIdxVar);
            }
        } else if (__builtin_expect(freezePadDrone && !frzActive, 0)) {
            for (int i = 0; i < framesRead; i++) {
                FX_Freeze::recordOnly(false, padFilterBuf[i], freezeLength, freezeBuffer, freezeWriteIdxVar);
            }
        }

        const bool doPostMixSynth = synthActive && synthPostMix;
        const float* preLimBuf = (swellActive && swellPostMixPreLim) ? swellGainBuf : nullptr;
        DSPEngine::mixdownAndOutput(
            framesRead, activeGroup, localFrzRamp, localFbRamp,
            g_whammy, g_dry, g_base, g_w2, g_w3, g_pad, g_frz, g_fb,
            padFilterBuf, dryBuf, w1Buf, w2Buf, w3Buf, fzOutBuf, fbOutBuf,
            sMixBuf, masterGainBuf, inBuf, i2s_out_block, peakInputVal, peakOutputVal,
            synthParBuf, g_synPar, !doPostMixSynth, preLimBuf);

        if (__builtin_expect(doPostMixSynth, 0)) {
            float localPeakOut = peakOutputVal;
            for (int i = 0; i < framesRead; i++) {
                float sMix = sMixBuf[i];
                FX_Synth::process(true, resolveSynthEnv(postEnvBuf[i], synthInvEnv), p_sy_att, p_sy_rel, blockSyFlt, p_sy_mix, srScale, LUTManager::synthLUT, sMix, synthEnv, synthFilter, synthBandpass);
                sMix = MixdownHeadroom::softLimitSample(sMix) * masterGainBuf[i];
                if (__builtin_expect(DSPEngine::isNonFinite(sMix), 0)) sMix = 0.0f;
                sMixBuf[i] = sMix;
                float abs_out = fabsf(sMix);
                if (abs_out > localPeakOut) localPeakOut = abs_out;
                int32_t finalOut = MixdownHeadroom::quantizeI2s24In32(sMix);
                i2s_out_block[i * 2]     = finalOut;
                i2s_out_block[i * 2 + 1] = finalOut;
            }
            peakOutputVal = localPeakOut;
        }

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
