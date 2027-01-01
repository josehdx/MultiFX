#pragma once

#include <math.h>
#include <stdint.h>
#include <string.h>

namespace MixdownHeadroom {

static constexpr float kHeadroomCeiling = 1.20f;
static constexpr float kLinearKnee = 0.75f;
static constexpr float kShoulderSpan = 0.25f;      // 1.0f - kLinearKnee
static constexpr float kInvTwiceSpan = 2.0f;       // 1.0f / (2.0f * kShoulderSpan)
static constexpr float kI2sClampLimit = 0.999f;
static constexpr float kI2sScale24In32 = 2147483520.0f;

// Bit-level IEEE-754 finite check immune to -ffast-math / -Ofast elision.
static inline bool __attribute__((always_inline)) isNonFinite(float value) {
    uint32_t bits = 0;
    memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7F800000u) == 0x7F800000u;
}

// Per-block bus gain normalizer: leaves 1-2 voice rigs at unity (1.0f) when
// total active linear branch gain <= 1.20f, and scales 3-7 bus stacks smoothly
// into the clean headroom window.
static inline float __attribute__((always_inline)) computeBusHeadroomScale(
    float g_whammy,
    float g_dry,
    float g_base,
    float g_w2,
    float g_w3,
    float g_pad,
    float g_frz,
    float g_fb)
{
    const float baseVoice = (fabsf(g_whammy) + fabsf(g_dry)) * fabsf(g_base);
    const float gainSum = baseVoice +
                          fabsf(g_w2) +
                          fabsf(g_w3) +
                          fabsf(g_pad) +
                          fabsf(g_frz) +
                          fabsf(g_fb);
    if (isNonFinite(gainSum) || gainSum <= kHeadroomCeiling) {
        return 1.0f;
    }
    return kHeadroomCeiling / gainSum;
}

// Monotonic C2-continuous soft-limiter:
//   - |u| <= 0.75f : exact unity linear pass-through f(u) = u
//   - 0.75f < |u| < 1.25f : C2 polynomial shoulder 0.75 + 0.25 * t * (2 - 2*t^2 + t^3)
//     where t = 2 * (|u| - 0.75), matching f'=1, f''=0 at knee and f'=0, f''=0 at 1.25f
//   - |u| >= 1.25f : asymptotes cleanly to +/-1.0f with zero downward wavefolding
static inline float __attribute__((always_inline)) softLimitSample(float u) {
    if (__builtin_expect(isNonFinite(u), 0)) {
        return 0.0f;
    }
    const float ax = fabsf(u);
    if (ax <= kLinearKnee) {
        return u;
    }
    float t = (ax - kLinearKnee) * kInvTwiceSpan;
    if (t >= 1.0f) {
        return copysignf(1.0f, u);
    }
    const float t2 = t * t;
    const float shaped = kLinearKnee + kShoulderSpan * (t * (2.0f - 2.0f * t2 + t2 * t));
    return copysignf(shaped, u);
}

// Bounded 24-bit-in-32-bit I2S word formatter immune to NaN/Inf integer overflow.
static inline int32_t __attribute__((always_inline)) quantizeI2s24In32(float sample) {
    if (__builtin_expect(isNonFinite(sample), 0)) {
        return 0;
    }
    const float clamped = fmaxf(-kI2sClampLimit, fminf(sample, kI2sClampLimit));
    const int32_t scaled = static_cast<int32_t>(clamped * kI2sScale24In32);
    return static_cast<int32_t>(static_cast<uint32_t>(scaled) & 0xFFFFFF00u);
}

} // namespace MixdownHeadroom
