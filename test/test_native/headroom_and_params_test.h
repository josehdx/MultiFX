#pragma once

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <limits>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include "MixdownHeadroom.h"
#include "RoutingConfig.h"
#include "ChainEditorUI.h"

inline void runHeadroomAndParamParityTests() {
    // 1. Single & dual-bus rigs stay at unity (1.0f) when active gain sum <= 1.20f
    const float singleWhammy = MixdownHeadroom::computeBusHeadroomScale(
        1.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    assert(fabsf(singleWhammy - 1.0f) < 1e-6f);

    // Restored g_base = 0.4f with Chorus (0.4f) + Capo/Vibrato -> sum = 0.80f -> unity scale
    const float chorusPlusCapo = MixdownHeadroom::computeBusHeadroomScale(
        1.0f, 0.0f, 0.4f, 0.0f, 0.4f, 0.0f, 0.0f, 0.0f);
    assert(fabsf(chorusPlusCapo - 1.0f) < 1e-6f);

    // 2. Worst-case 7-bus maxed stack (Whammy Dry 1 + Wet 1 @ g_base=0.4 -> 0.8,
    //    Harmony 1.0, Chorus Direct 1.0, Pad 1.5, Freeze Drone 0.5, Feedback 0.6 -> 5.40)
    const float sevenBusScale = MixdownHeadroom::computeBusHeadroomScale(
        1.0f, 1.0f, 0.4f, 1.0f, 1.0f, 1.5f, 0.5f, 0.6f);
    assert(sevenBusScale > 0.0f && sevenBusScale < 1.0f);
    assert(fabsf(5.4f * sevenBusScale - MixdownHeadroom::kHeadroomCeiling) < 1e-5f);

    // Non-finite gain inputs fall back safely to 1.0f
    const float nanGainScale = MixdownHeadroom::computeBusHeadroomScale(
        std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.4f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    assert(fabsf(nanGainScale - 1.0f) < 1e-6f);

    // 3. Soft-limiter exact linear unity below 0.75f & strict monotonicity across [-5.0, +5.0]
    for (int k = -75; k <= 75; ++k) {
        const float u = static_cast<float>(k) * 0.01f;
        const float y = MixdownHeadroom::softLimitSample(u);
        assert(fabsf(y - u) < 1e-6f);
    }

    float prevY = -1.0f;
    for (int k = -5000; k <= 5000; ++k) {
        const float u = static_cast<float>(k) * 0.001f;
        const float y = MixdownHeadroom::softLimitSample(u);
        assert(!MixdownHeadroom::isNonFinite(y));
        assert(y >= -1.0f - 1e-6f && y <= 1.0f + 1e-6f);
        assert(y + 1e-6f >= prevY); // Zero downward wavefolding
        prevY = y;
    }

    // 4. Simulated 7-bus phase-aligned 64-sample block at -6 dBFS (0.50) and 0 dBFS (1.00)
    for (int i = 0; i < 64; ++i) {
        const float pol = (i & 1) ? -1.0f : 1.0f;
        // At -6 dBFS (0.50 peak on all 7 correlated buses simultaneously): stays 100% linear!
        const float rawHalf = pol * 0.50f * 5.4f * sevenBusScale; // +/-0.60f <= 0.75f knee
        const float outHalf = MixdownHeadroom::softLimitSample(rawHalf);
        assert(fabsf(outHalf - rawHalf) < 1e-6f);

        // At 0 dBFS (1.00 peak on all 7 correlated buses simultaneously): smoothly bounded < 1.0f
        const float rawFull = pol * 1.00f * 5.4f * sevenBusScale; // +/-1.20f
        const float outFull = MixdownHeadroom::softLimitSample(rawFull);
        assert(fabsf(outFull) < 1.0f && fabsf(outFull) > 0.99f);
        const int32_t i2sWord = MixdownHeadroom::quantizeI2s24In32(outFull);
        assert((pol > 0.0f) ? (i2sWord > 0) : (i2sWord < 0));
    }

    // 5. NaN / +/-Inf I2S quantizer safety
    assert(MixdownHeadroom::quantizeI2s24In32(std::numeric_limits<float>::quiet_NaN()) == 0);
    assert(MixdownHeadroom::quantizeI2s24In32(std::numeric_limits<float>::infinity()) == 0);
    assert(MixdownHeadroom::quantizeI2s24In32(-std::numeric_limits<float>::infinity()) == 0);

#if MULTIFX_TEST_HAS_MIDI_ROUTER
    {
        volatile float mem[10] = {12.0f, -12.0f, 0, 5.0f, -2.0f, -12.0f, -12.0f, 12.0f, 0, 0};
        float params[10][5] = {};
        volatile bool lutFlag = false;
        std::atomic<bool> commitFlag{false};
        std::atomic<int> fbIdx{0};
        std::atomic<int> monoAlgo{0};

        // Poly Mode 0: CC 26/27 update effectMemory[0..1] (TOE/HEEL)
        MidiRouter::updateParameter(26, 127, 0, mem, params, lutFlag, commitFlag, fbIdx, false, &monoAlgo);
        MidiRouter::updateParameter(27, 0, 0, mem, params, lutFlag, commitFlag, fbIdx, false, &monoAlgo);
        assert(fabsf(mem[0] - 24.0f) < 1e-5f);
        assert(fabsf(mem[1] - (-24.0f)) < 1e-5f);
        assert(fabsf(params[0][2]) < 1e-6f);

        // MonoPoly Mode 0: CC 24 updates monoAlgo, CC 26/27 update params[0][2..3] without touching mem[0..1]
        MidiRouter::updateParameter(24, 127, 0, mem, params, lutFlag, commitFlag, fbIdx, true, &monoAlgo);
        MidiRouter::updateParameter(26, 64, 0, mem, params, lutFlag, commitFlag, fbIdx, true, &monoAlgo);
        MidiRouter::updateParameter(27, 127, 0, mem, params, lutFlag, commitFlag, fbIdx, true, &monoAlgo);
        assert(monoAlgo.load() == 4);
        assert(fabsf(mem[0] - 24.0f) < 1e-5f);
        assert(fabsf(mem[1] - (-24.0f)) < 1e-5f);
        assert(fabsf(params[0][2] - (64.0f / 127.0f)) < 1e-4f);
        assert(fabsf(params[0][3] - 1.0f) < 1e-5f);
    }
#endif

    // 6. Expanded 13-CC / 16-Byte Modular FX Routing contract (CC 20..23 & 29..37, 131,648 spatial combos)
    {
        static_assert(sizeof(FxRoutingState) == 16, "FxRoutingState size");
        const FxRoutingState def = makeDefaultFxRouting();
        assert(def.swellPos == static_cast<uint8_t>(SwellPosition::PRE_FX_INPUT));
        assert(encodeSwellPositionCC(def.swellPos) == 0);
        assert(encodeFreezeRouteCC(def.freezeMode) == 17);
        assert(encodeSynthPositionCC(def.synthPos) == 0);
        assert(encodePadRouteCC(def.padSource, def.padEnvScope) == 0);
        assert(encodeVibratoMaskCC(def.vibMask) == 0);
        assert(encodeChorusOutputCC(def.chorusOut) == 0);
        assert(encodeHubFlagsCC(def.hubFlags) == 0);
        assert(encodeFeedbackSourceCC(def.fbSource) == 0);
        assert(encodeExtFlagsCC(def.extFlags) == 0);
        assert(encodePathFlagsCC(def.pathFlags) == 0);
        assert(encodeBandEnvFlagsCC(def.bandEnvFlags) == 0);
        assert(encodeAdvFlagsCC(def.advFlags) == 0);
        assert(encodeModFlagsCC(def.modFlags) == 0);
        assert(getCapoMask(def.advFlags) == VoiceMaskBits::ALL);

        for (uint8_t sw = 0; sw <= 10; ++sw) {
            assert(static_cast<uint8_t>(decodeSwellPositionCC(encodeSwellPositionCC(sw))) == sw);
        }
        for (uint8_t fz = 0; fz <= 10; ++fz) {
            assert(static_cast<uint8_t>(decodeFreezeRouteCC(encodeFreezeRouteCC(fz))) == fz);
        }
        for (uint8_t sy = 0; sy <= 16; ++sy) {
            assert(static_cast<uint8_t>(decodeSynthPositionCC(encodeSynthPositionCC(sy))) == sy);
        }
        for (uint8_t tap = 0; tap <= 7; ++tap) {
            for (uint8_t env = 0; env <= 1; ++env) {
                uint8_t dTap = 99, dEnv = 99;
                decodePadRouteCC(encodePadRouteCC(tap, env), dTap, dEnv);
                assert(dTap == tap && dEnv == env);
            }
        }
        for (uint8_t vm = 1; vm <= 15; ++vm) {
            assert(decodeVibratoMaskCC(encodeVibratoMaskCC(vm)) == vm);
        }
        assert(decodeVibratoMaskCC(0) == VoiceMaskBits::WH);
        for (uint8_t ch = 0; ch <= 1; ++ch) {
            assert(static_cast<uint8_t>(decodeChorusOutputCC(encodeChorusOutputCC(ch))) == ch);
        }
        for (uint8_t fb = 0; fb <= 7; ++fb) {
            assert(static_cast<uint8_t>(decodeFeedbackSourceCC(encodeFeedbackSourceCC(fb))) == fb);
        }
        for (uint8_t cm = 1; cm <= 15; ++cm) {
            const uint8_t a = withCapoMask(
                AdvRoutingFlags::AMBIENT_PHASE_INV | AdvRoutingFlags::WH_CONTRARY_BEND | AdvRoutingFlags::WET_ONLY_CAPTURE, cm);
            assert(getCapoMask(decodeAdvFlagsCC(encodeAdvFlagsCC(a))) == cm);
            assert((a & AdvRoutingFlags::WET_ONLY_CAPTURE) != 0);
        }
        for (int flg = 0; flg < 128; ++flg) {
            const uint8_t hClean = sanitizeHubFlags(static_cast<uint8_t>(flg));
            assert(static_cast<uint8_t>(getDryBandMode(hClean)) <= 2u);
            assert(decodeHubFlagsCC(encodeHubFlagsCC(hClean)) == hClean);

            const uint8_t eClean = sanitizeExtFlags(static_cast<uint8_t>(flg));
            assert(decodeExtFlagsCC(encodeExtFlagsCC(eClean)) == eClean);

            const uint8_t pClean = sanitizePathFlags(static_cast<uint8_t>(flg));
            assert(static_cast<uint8_t>(getChorusBandMode(pClean)) <= 2u);
            assert(static_cast<uint8_t>(getFeedbackBandMode(pClean)) <= 2u);
            assert(decodePathFlagsCC(encodePathFlagsCC(pClean)) == pClean);

            const uint8_t bClean = sanitizeBandEnvFlags(static_cast<uint8_t>(flg));
            assert(static_cast<uint8_t>(getHarmonyBandMode(bClean)) <= 2u);
            assert(static_cast<uint8_t>(getWhammyBandMode(bClean)) <= 2u);
            assert(decodeBandEnvFlagsCC(encodeBandEnvFlagsCC(bClean)) == bClean);

            const uint8_t aClean = sanitizeAdvFlags(static_cast<uint8_t>(flg));
            assert(decodeAdvFlagsCC(encodeAdvFlagsCC(aClean)) == aClean);
            assert(getCapoMask(aClean) >= 1u && getCapoMask(aClean) <= 15u);

            const uint8_t mClean = sanitizeModFlags(static_cast<uint8_t>(flg));
            assert(static_cast<uint8_t>(getDiffuserShareMode(mClean)) <= 2u);
            assert(decodeModFlagsCC(encodeModFlagsCC(mClean)) == mClean);
        }

        // Verify buildLinearChainOrder emits all 10 unique modes across all 131,648 spatial combos
        int spatialCount = 0;
        for (uint8_t sw = 0; sw <= 10; ++sw) {
            for (uint8_t fz = 0; fz <= 10; ++fz) {
                for (uint8_t sy = 0; sy <= 16; ++sy) {
                    for (uint8_t pd = 0; pd <= 7; ++pd) {
                        for (uint8_t fb = 0; fb <= 7; ++fb) {
                            FxRoutingState r = def;
                            r.swellPos = sw;
                            r.freezeMode = fz;
                            r.synthPos = sy;
                            r.padSource = pd;
                            r.fbSource = fb;
                            int order[10] = {};
                            const int n = buildLinearChainOrder(r, order);
                            assert(n == 10);
                            uint16_t mask = 0;
                            for (int k = 0; k < 10; ++k) {
                                assert(order[k] >= 0 && order[k] < 10);
                                mask |= static_cast<uint16_t>(1u << order[k]);
                            }
                            assert(mask == 0x03FFu);
                            spatialCount++;
                        }
                    }
                }
            }
        }
        assert(spatialCount == 131648);
    }

    // 7. Full-Screen 320x170 Blueprint ChainEditorUI (13-CC Sub-Tabs, Pickup Guard & 131,648 Layouts)
    {
        PotPickupGuard g;
        g.arm(0.0f, 0.92f);
        assert(!g.captured);
        assert(g.status() == PickupStatus::LOCKED_TURN_LEFT);
        assert(!g.update(0.80f));
        assert(g.update(0.03f));
        assert(g.captured);

        const FxRoutingState defR = makeDefaultFxRouting();
        const bool bootFx[10] = {true, false, false, false, false, false, false, false, false, false};
        ChainEditorSession sess;
        sess.begin(defR, bootFx, false, false, 0, 0.5f);
        assert(!sess.isDirty());

        sess.stepCursor(+1, 0.90f);
        assert(sess.cursorMode == 8);
        sess.toggleFocusedFxEnabled(0.90f);
        assert(sess.isEffectVisibleInDraft(8));
        assert(sess.applyPot7Bit(0));
        assert(sess.applyPot7Bit(127));
        assert(sess.draftRouting.swellPos == static_cast<uint8_t>(SwellPosition::DRY_WET_XFADE));

        // Remote MIDI CC 37 stages into draft and focuses VB.LFO
        assert(sess.applyRoutingMidiCc(RoutingMidiCC::MOD_FLAGS,
            ModRoutingFlags::VIB_FILTER_MOD | ModRoutingFlags::VIB_ANTI_PHASE | ModRoutingFlags::DRY_PHASE_INV, 0.50f));
        assert(sess.cursorMode == 9);
        assert(sess.activeSubTabKind() == ChainSubTabKind::VB_MOD);
        assert((sess.draftRouting.modFlags & ModRoutingFlags::DRY_PHASE_INV) != 0);

        // Context-aware sub-tab & PAR1 zone filtering on minimal vs. expanded rigs
        {
            const bool whOnly[10] = {true, false, false, false, false, false, false, false, false, false};
            ChainEditorSession minSess;
            minSess.begin(defR, whOnly, false, false, 0, 0.0f, 0.0f, 0.0f);
            ChainSubTabKind visTabs[kMaxChainSubTabs] = {};
            // WH only + DRY=0% hides DRY, SPL & PHS -> 4 tabs (ON, BND, FRQ, EXT) instead of 7
            assert(minSess.getVisibleSubTabsForMode(0, visTabs) == 4);

            // Enable Synth (5) -> SY_POS narrows PAR1 0..127 across 5 valid zones instead of 17
            minSess.draftFxEnabled[5] = true;
            minSess.selectEffect(5, 0.0f);
            assert(minSess.activeSubTabKind() == ChainSubTabKind::SY_POS);
            uint8_t visZones[kMaxSubTabZones] = {};
            assert(minSess.buildVisibleZones(ChainSubTabKind::SY_POS, visZones) == 5);
            assert(strcmp(minSess.formatContextZoneLabel(ChainSubTabKind::SY_POS, 0), "Pre-Hub In") == 0);

            assert(minSess.applyPot7Bit(35));
            assert(minSess.draftRouting.synthPos == static_cast<uint8_t>(SynthPosition::POST_WHAMMY_VOICE));
            assert(minSess.applyPot7Bit(127));
            assert(minSess.draftRouting.synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_WHAMMY));

            // Enable Pad (6) in draft -> Post-Pad & Par-Pad immediately unlock (7 zones)
            minSess.draftFxEnabled[6] = true;
            assert(minSess.buildVisibleZones(ChainSubTabKind::SY_POS, visZones) == 7);
            assert(minSess.applyPot7Bit(127));
            assert(minSess.draftRouting.synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_PAD));

            // Bypass Pad while Synth is routed to Par Pad -> retained safely with [OFF] status tag
            minSess.draftFxEnabled[6] = false;
            assert(minSess.buildVisibleZones(ChainSubTabKind::SY_POS, visZones) == 6);
            char stLine[64] = {};
            minSess.formatStatusLine(stLine);
            assert(strstr(stLine, "[OFF]") != nullptr);
        }

        // Exact DSP-matched contextual predicates (Pure Wah lock, Split, Synth Env, Serial vs Drone Ambient, Vib Anti-Phase)
        {
            // 1. WH + Pad (Post-Mix) + Exp Wah ON (no HR/CH/FB) -> Lock WH unlocks for Pure Wah; Split hidden!
            const bool padOnly[10] = {true, false, false, false, false, false, true, false, false, false};
            ChainEditorSession s;
            FxRoutingState r = defR;
            r.padSource = static_cast<uint8_t>(PadSourceTap::POST_MIX);
            r.hubFlags = HubCouplingFlags::EXP_WAH_FILTER;
            s.begin(r, padOnly, false, false, 0, 0.0f, 0.0f, 0.0f);
            assert(s.isRawZoneAvailableInDraft(ChainSubTabKind::WH_BEND, 2));
            assert(strcmp(s.formatContextZoneLabel(ChainSubTabKind::WH_BEND, 2), "Lock(PureWah)") == 0);
            assert(!s.draftHasSplitLowConsumer() && !s.draftHasSplitHighConsumer());
            assert(!s.isSubTabRelevantInDraft(0, ChainSubTabKind::WH_SPLIT));

            // 2. Synth Pre-Freeze (Full Band) hides ENV_SRC & DIF; Par Dry unlocks ENV_SRC, DIF, DryBand & Split(Hi)
            const bool syOnly[10] = {true, false, false, false, false, true, false, false, false, false};
            s.begin(defR, syOnly, false, false, 5, 0.0f, 0.0f, 0.0f);
            assert(!s.draftSyReadsCustomEnv());
            assert(!s.isSubTabRelevantInDraft(5, ChainSubTabKind::ENV_SRC));
            assert(!s.isSubTabRelevantInDraft(5, ChainSubTabKind::DIFF_SHARE));
            assert(!s.draftShowDryBand());
            s.applyZoneIndex(ChainSubTabKind::SY_POS, static_cast<uint8_t>(SynthPosition::PARALLEL_DRY));
            assert(s.draftSyReadsCustomEnv());
            assert(s.isSubTabRelevantInDraft(5, ChainSubTabKind::ENV_SRC));
            assert(s.isSubTabRelevantInDraft(5, ChainSubTabKind::DIFF_SHARE));
            assert(s.draftShowDryBand() && s.draftHasSplitHighConsumer());

            // 3. Serial Freeze does NOT unlock Ambient Swell; Drone Freeze DOES
            const bool fzSw[10] = {true, true, false, false, false, false, false, false, true, false};
            s.begin(defR, fzSw, false, false, 8, 0.0f, 0.0f, 0.0f);
            assert(!s.draftHasAmbientBuses());
            assert(!s.isRawZoneAvailableInDraft(ChainSubTabKind::SW_POS, static_cast<uint8_t>(SwellPosition::AMBIENT_ONLY)));
            s.draftRouting.freezeMode = static_cast<uint8_t>(FreezeRouteMode::PARALLEL_DRONE);
            assert(s.draftHasAmbientBuses());
            assert(s.isRawZoneAvailableInDraft(ChainSubTabKind::SW_POS, static_cast<uint8_t>(SwellPosition::AMBIENT_ONLY)));

            // 4. Vibrato Anti-Phase requires HR or CH BOTH enabled AND in vibMask
            const bool hrVb[10] = {true, false, false, true, false, false, false, false, false, true};
            s.begin(defR, hrVb, false, false, 9, 0.0f, 0.0f, 0.0f);
            assert(!s.draftShowVibAntiPhase());
            assert(!s.isSubTabRelevantInDraft(9, ChainSubTabKind::VB_MOD));
            s.draftRouting.vibMask = VoiceMaskBits::WH | VoiceMaskBits::HR;
            assert(s.draftShowVibAntiPhase());
            assert(s.isSubTabRelevantInDraft(9, ChainSubTabKind::VB_MOD));
            // 5. Execution-order dead-tap guards: Par FB & Par Pad synth vs FB / Pad / Idle Diffuser / Freeze
            {
                const bool noCh[10] = {true, true, true, true, true, true, true, false, true, true};
                s.begin(defR, noCh, false, false, 5, 0.0f, 0.5f, 0.5f);
                s.draftRouting.synthPos = static_cast<uint8_t>(SynthPosition::PARALLEL_FEEDBACK);
                assert(!s.draftSyFeedsFeedback());
                assert(s.draftSyFeedsPad());
                assert(s.draftSyCanUseIdleDiffuser());
                assert(!s.isRawZoneAvailableInDraft(ChainSubTabKind::FB_TAP, static_cast<uint8_t>(FeedbackSourceTap::PARALLEL_SYNTH)));

                s.draftRouting.synthPos = static_cast<uint8_t>(SynthPosition::PARALLEL_PAD);
                assert(!s.draftSyFeedsFeedback());
                assert(!s.draftSyFeedsPad());
                assert(!s.draftSyCanUseIdleDiffuser());
                assert(!s.isRawZoneAvailableInDraft(ChainSubTabKind::PD_TAP, static_cast<uint8_t>(PadSourceTap::PARALLEL_SYNTH)));
                assert(!s.isRawZoneAvailableInDraft(ChainSubTabKind::DIFF_SHARE, 1));
                assert(!s.isSubTabRelevantInDraft(5, ChainSubTabKind::DIFF_SHARE));
                assert(s.isRawZoneAvailableInDraft(
                    ChainSubTabKind::FZ_POS,
                    ChainEditorSession::freezeModeToPotZone(static_cast<uint8_t>(FreezeRouteMode::PAR_SYNTH_DRONE))));
            }
        }

        // Feedback Hub Pitch Gating (FB_BEND, CP_MASK FB, VB_MASK FB) & Mode 0 STATE Zone 2 Parity
        {
            const bool whFbCpVb[10] = {true, false, true, false, true, false, false, false, false, true};
            ChainEditorSession s;
            s.begin(defR, whFbCpVb, false, false, 2, 0.0f, 0.0f, 0.0f);
            assert(s.draftFbUsesHubPitchTaps());
            assert(s.draftHasAnyHubCompanion());
            assert(s.isSubTabRelevantInDraft(2, ChainSubTabKind::FB_BEND));
            assert(s.isRawZoneAvailableInDraft(ChainSubTabKind::CP_MASK, VoiceMaskBits::FB));
            assert(s.isRawZoneAvailableInDraft(ChainSubTabKind::VB_MASK, VoiceMaskBits::FB - 1));

            // External Feedback tap (CLEAN_DRY) ignores fbPitchIn -> hides FB_BEND, CP/VB FB bits & WH Lock
            s.draftRouting.fbSource = static_cast<uint8_t>(FeedbackSourceTap::CLEAN_DRY);
            assert(!s.draftFbUsesHubPitchTaps());
            assert(!s.draftHasAnyHubCompanion());
            assert(!s.isSubTabRelevantInDraft(2, ChainSubTabKind::FB_BEND));
            assert(!s.isRawZoneAvailableInDraft(ChainSubTabKind::CP_MASK, VoiceMaskBits::FB));
            assert(!s.isRawZoneAvailableInDraft(ChainSubTabKind::VB_MASK, VoiceMaskBits::FB - 1));
            assert(!s.isRawZoneAvailableInDraft(ChainSubTabKind::WH_BEND, 2));

            // MonoPoly mode also sets w5=0 -> hides FB_BEND & clears draftFxEnabled[0] cleanly
            s.draftRouting.fbSource = static_cast<uint8_t>(FeedbackSourceTap::PITCH_HUB);
            s.selectEffect(0, 0.0f);
            s.applyZoneIndex(ChainSubTabKind::STATE, 2u);
            assert(s.draftMonoPoly && !s.draftFxEnabled[0]);
            assert(s.getZoneIndexForState(ChainSubTabKind::STATE, s.draftRouting, s.draftFxEnabled, s.draftMonoPoly) == 2u);
            assert(!s.draftFbUsesHubPitchTaps());
            assert(!s.isSubTabRelevantInDraft(2, ChainSubTabKind::FB_BEND));
        }

        // Every mode's sub-tabs round-trip all zones cleanly across all 13 CCs
        const bool allOn[10] = {true, true, true, true, true, true, true, true, true, true};
        sess.begin(defR, allOn, false, true, 0, 0.0f);
        for (uint8_t m = 0; m < 10; ++m) {
            sess.selectEffect(m, 0.0f);
            ChainSubTabKind tabs[kMaxChainSubTabs] = {};
            const uint8_t nTabs = ChainEditorSession::getSubTabsForMode(m, tabs);
            assert(nTabs >= 3 && nTabs <= 7);
            for (uint8_t t = 0; t < nTabs; ++t) {
                sess.subTabIdx = t;
                const ChainSubTabKind kind = tabs[t];
                const uint8_t zCount = sess.subTabZoneCount(kind);
                for (uint8_t z = 0; z < zCount; ++z) {
                    sess.applyZoneIndex(kind, z);
                    assert(sess.getZoneIndexForState(kind, sess.draftRouting, sess.draftFxEnabled, sess.draftMonoPoly) == z);
                    assert(strlen(ChainEditorSession::formatZoneLabel(kind, z)) > 0);
                }
            }
        }

        // Verify Font-1-safe 320x170 pixel bounding boxes across all 131,648 spatial topologies
        sess.begin(defR, allOn, false, true, 5, 0.0f);
        ChainBlueprintLayout layout;
        int checked = 0;
        for (uint8_t sw = 0; sw <= 10; ++sw) {
            for (uint8_t fz = 0; fz <= 10; ++fz) {
                for (uint8_t sy = 0; sy <= 16; ++sy) {
                    for (uint8_t pd = 0; pd <= 7; ++pd) {
                        for (uint8_t fb = 0; fb <= 7; ++fb) {
                            sess.draftRouting.swellPos = sw;
                            sess.draftRouting.freezeMode = fz;
                            sess.draftRouting.synthPos = sy;
                            sess.draftRouting.padSource = pd;
                            sess.draftRouting.fbSource = fb;
                            sess.cursorMode = static_cast<uint8_t>(checked % 10);

                            ChainBlueprintBuilder::buildChainBlueprintLayout(sess, layout);
                            assert(layout.nodeCount >= 12 && layout.nodeCount <= 28);
                            assert(layout.trayCount == 0);
                            uint16_t seen = 0;
                            for (uint8_t i = 0; i < layout.nodeCount; ++i) {
                                const auto& b = layout.nodes[i];
                                assert(b.x >= 0 && b.w >= 11 && (b.x + b.w) <= 320);
                                assert(b.y >= 19 && b.h >= 10 && (b.y + b.h) <= 92);
                                if (strcmp(b.label, "OUT") == 0) assert(b.w == 20);
                                if (b.modeIndex >= 0 && !b.isGhost) {
                                    seen |= static_cast<uint16_t>(1u << b.modeIndex);
                                }
                            }
                            assert(seen == 0x03FFu);
                            ++checked;
                        }
                    }
                }
            }
        }
        assert(checked == 131648);
    }

    printf("[PASS] 7-bus mixdown headroom, monotonic C2 soft-limiter & MonoPoly CC tests\n");
}
