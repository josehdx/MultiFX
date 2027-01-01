// Layer 3: Host-Native C++17 Unit Tests for MultiFX DSP Math, Battery Curve, MIDI CC & Ring-Buffer Safety
// Executable via `pio test -e native` or standalone `clang++ -std=c++17 test/test_native/test_main.cpp`.
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace multifx_host_ref {

// Mirrors PowerManager::getBatteryVoltage & getBatteryPercentage (src/hardware/PowerManager.h)
float getBatteryVoltage(int raw) {
    return (static_cast<float>(raw) / 4095.0f) * 2.133f * 3.25f;
}

int getBatteryPercentage(float voltage) {
    float cv = std::fmax(3.30f, std::fmin(4.15f, voltage));
    if (cv >= 4.15f) return 100;
    if (cv <= 3.30f) return 0;
    if (cv >= 4.00f) return 90 + static_cast<int>((cv - 4.00f) / 0.15f * 10.0f);
    if (cv >= 3.90f) return 80 + static_cast<int>((cv - 3.90f) / 0.10f * 10.0f);
    if (cv >= 3.80f) return 70 + static_cast<int>((cv - 3.80f) / 0.10f * 10.0f);
    if (cv >= 3.75f) return 60 + static_cast<int>((cv - 3.75f) / 0.05f * 10.0f);
    if (cv >= 3.70f) return 50 + static_cast<int>((cv - 3.70f) / 0.05f * 10.0f);
    if (cv >= 3.65f) return 40 + static_cast<int>((cv - 3.65f) / 0.05f * 10.0f);
    if (cv >= 3.60f) return 30 + static_cast<int>((cv - 3.60f) / 0.10f * 10.0f);
    if (cv >= 3.55f) return 20 + static_cast<int>((cv - 3.55f) / 0.05f * 10.0f);
    if (cv >= 3.50f) return 10 + static_cast<int>((cv - 3.50f) / 0.05f * 10.0f);
    return static_cast<int>(std::fmax(0.0f, cv - 3.30f) / 0.20f * 10.0f);
}

// Mirrors LUTManager::updateDynamicLUT 16384-point pitch-shift table formula (src/dsp/LUTManager.h)
void buildPitchShiftLUT(std::vector<float>& lut, bool isCapo, int activeMode, float toeBend, float heelBend, float capoSemi) {
    lut.resize(16384);
    float basePitch = (isCapo || activeMode == 4) ? capoSemi : 0.0f;
    for (int i = 0; i < 16384; ++i) {
        float normalizedThrow = (i >= 8192) ? (static_cast<float>(i - 8192) / 8191.0f)
                                            : (static_cast<float>(i - 8192) / 8192.0f);
        float bend = (normalizedThrow >= 0.0f) ? (toeBend * normalizedThrow)
                                               : (heelBend * std::fabs(normalizedThrow));
        lut[i] = std::pow(2.0f, (basePitch + bend) / 12.0f);
    }
}

// Mirrors SystemActions.h mode wrap & MidiRouter.h CC parameter clamping
int wrapEffectMode(int newMode) {
    return (newMode % 10 + 10) % 10;
}

float mapWhammySemitones(uint8_t ccVal) {
    float norm = static_cast<float>(ccVal & 0x7F) / 127.0f;
    return std::round((norm * 48.0f) - 24.0f);
}

int mapFeedbackIntervalIdx(uint8_t ccVal) {
    float norm = static_cast<float>(ccVal & 0x7F) / 127.0f;
    int idx = static_cast<int>(norm * 4.99f);
    return idx < 0 ? 0 : (idx > 4 ? 4 : idx);
}

// Safe positive modulo ring-buffer index & NaN/Inf/denormal guard
int wrapRingIndex(int idx, int capacity) {
    int r = idx % capacity;
    return r < 0 ? r + capacity : r;
}

float sanitizeSample(float x) {
    if (!std::isfinite(x) || std::fabs(x) < 1e-15f) return 0.0f;
    return std::fmax(-1.0f, std::fmin(1.0f, x));
}

}  // namespace multifx_host_ref

#define MULTIFX_TEST_HAS_MIDI_ROUTER 0
#include "headroom_and_params_test.h"

int main() {
    runHeadroomAndParamParityTests();
    using namespace multifx_host_ref;

    // 1. Battery voltage & percentage curve
    assert(getBatteryVoltage(0) == 0.0f);
    assert(std::fabs(getBatteryVoltage(2457) - 4.159f) < 0.02f);
    assert(getBatteryPercentage(3.10f) == 0);
    assert(getBatteryPercentage(3.70f) == 50);
    assert(getBatteryPercentage(4.20f) == 100);

    // 2. 16384-point Pitch LUT endpoints & center unity
    std::vector<float> lut;
    buildPitchShiftLUT(lut, false, 0, 12.0f, -12.0f, 0.0f);
    assert(std::fabs(lut[8192] - 1.0f) < 1e-6f);
    assert(std::fabs(lut[16383] - 2.0f) < 1e-5f);
    assert(std::fabs(lut[0] - 0.5f) < 1e-5f);

    // 3. Capo mode offset (+7 semitones = perfect fifth)
    buildPitchShiftLUT(lut, true, 4, 0.0f, 0.0f, 7.0f);
    assert(std::fabs(lut[8192] - std::pow(2.0f, 7.0f / 12.0f)) < 1e-5f);

    // 4. Mode wrap-around & MIDI CC clamping
    assert(wrapEffectMode(-1) == 9);
    assert(wrapEffectMode(10) == 0);
    assert(mapWhammySemitones(0) == -24.0f);
    assert(mapWhammySemitones(127) == 24.0f);
    assert(mapFeedbackIntervalIdx(0) == 0);
    assert(mapFeedbackIntervalIdx(127) == 4);

    // 5. Ring-buffer negative index wrap & NaN/Inf/denormal sanitization
    assert(wrapRingIndex(-1, 131072) == 131071);
    assert(wrapRingIndex(-131073, 131072) == 131071);
    assert(wrapRingIndex(131072, 131072) == 0);
    assert(sanitizeSample(NAN) == 0.0f);
    assert(sanitizeSample(INFINITY) == 0.0f);
    assert(sanitizeSample(1e-20f) == 0.0f);
    assert(sanitizeSample(1.5f) == 1.0f);
    assert(sanitizeSample(-1.5f) == -1.0f);

    std::printf("[PASS] MultiFX host-native C++17 DSP, battery, MIDI & ring-buffer tests passed.\n");
    return 0;
}
