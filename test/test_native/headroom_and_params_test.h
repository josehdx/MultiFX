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

    printf("[PASS] 7-bus mixdown headroom, monotonic C2 soft-limiter & MonoPoly CC tests\n");
}
