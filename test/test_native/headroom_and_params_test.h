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

    // 6. Expanded Modular FX Routing contract (8-byte POD, Pre-FX Swell default, CC 20..23 & 29..31, 10-slot CHAIN EDIT)
    {
        static_assert(sizeof(FxRoutingState) == 8, "FxRoutingState size");
        const FxRoutingState def = makeDefaultFxRouting();
        assert(def.swellPos == static_cast<uint8_t>(SwellPosition::PRE_FX_INPUT));
        assert(encodeSwellPositionCC(def.swellPos) == 0);
        assert(encodeFreezeRouteCC(def.freezeMode) == 43);
        assert(encodeSynthPositionCC(def.synthPos) == 0);
        assert(encodePadRouteCC(def.padSource, def.padEnvScope) == 0);
        assert(encodeVibratoTargetCC(def.vibTarget) == 0);
        assert(encodeChorusOutputCC(def.chorusOut) == 0);
        assert(encodeHubFlagsCC(def.routingFlags) == 0);

        for (uint8_t sw = 0; sw <= 3; ++sw) {
            assert(static_cast<uint8_t>(decodeSwellPositionCC(encodeSwellPositionCC(sw))) == sw);
        }
        for (uint8_t fz = 0; fz <= 3; ++fz) {
            assert(static_cast<uint8_t>(decodeFreezeRouteCC(encodeFreezeRouteCC(fz))) == fz);
        }
        for (uint8_t sy = 0; sy <= 3; ++sy) {
            assert(static_cast<uint8_t>(decodeSynthPositionCC(encodeSynthPositionCC(sy))) == sy);
        }
        for (uint8_t tap = 0; tap <= 3; ++tap) {
            for (uint8_t env = 0; env <= 1; ++env) {
                uint8_t dTap = 99, dEnv = 99;
                decodePadRouteCC(encodePadRouteCC(tap, env), dTap, dEnv);
                assert(dTap == tap && dEnv == env);
            }
        }
        for (uint8_t vb = 0; vb <= 4; ++vb) {
            assert(static_cast<uint8_t>(decodeVibratoTargetCC(encodeVibratoTargetCC(vb))) == vb);
        }
        for (uint8_t ch = 0; ch <= 1; ++ch) {
            assert(static_cast<uint8_t>(decodeChorusOutputCC(encodeChorusOutputCC(ch))) == ch);
        }
        for (int flg = 0; flg < 128; ++flg) {
            const uint8_t clean = sanitizeRoutingFlags(static_cast<uint8_t>(flg));
            assert((clean & RoutingFlags::FB_SOURCE_MASK) <= 2u);
            assert(decodeHubFlagsCC(encodeHubFlagsCC(clean)) == clean);
        }

        // Verify buildLinearChainOrder always emits all 10 unique modes (0..9)
        for (uint8_t sw = 0; sw <= 3; ++sw) {
            for (uint8_t fz = 0; fz <= 3; ++fz) {
                for (uint8_t sy = 0; sy <= 3; ++sy) {
                    for (uint8_t pd = 0; pd <= 3; ++pd) {
                        for (uint8_t fb = 0; fb <= 2; ++fb) {
                            FxRoutingState r = def;
                            r.swellPos = sw;
                            r.freezeMode = fz;
                            r.synthPos = sy;
                            r.padSource = pd;
                            r.routingFlags = fb;
                            int order[10] = {};
                            const int n = buildLinearChainOrder(r, order);
                            assert(n == 10);
                            uint16_t mask = 0;
                            for (int k = 0; k < 10; ++k) {
                                assert(order[k] >= 0 && order[k] < 10);
                                mask |= static_cast<uint16_t>(1u << order[k]);
                            }
                            assert(mask == 0x03FFu);
                        }
                    }
                }
            }
        }

        // Verify all 10 CHAIN EDIT slots map 1-to-1 with modes 0..9 and detect Live vs Final diffs
        uint16_t modeMask = 0;
        for (int slot = 0; slot < 10; ++slot) {
            const int m = chainSlotToMode(slot);
            assert(static_cast<int>(modeToChainSlot(m)) == slot);
            modeMask |= static_cast<uint16_t>(1u << m);
            assert(!isChainSlotModified(slot, def, def));
        }
        assert(modeMask == 0x03FFu);

        FxRoutingState mod = def;
        mod.swellPos = static_cast<uint8_t>(SwellPosition::PITCH_VOICES);
        mod.routingFlags = RoutingFlags::HR_DECOUPLE_BEND | RoutingFlags::WH_LOCK_BENDER;
        assert(isChainSlotModified(0, def, mod));
        assert(isChainSlotModified(7, def, mod));
        assert(isChainSlotModified(8, def, mod));
        assert(!isChainSlotModified(1, def, mod));
    }

    printf("[PASS] 7-bus mixdown headroom, monotonic C2 soft-limiter & MonoPoly CC tests\n");
}
