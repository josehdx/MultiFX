#pragma once

#include <stdint.h>
#include <type_traits>

// ============================================================================
// Modular FX Routing Contract (Pitch Hub + Movable Blocks)
//
// IMPORTANT: Value 0 for EVERY enum MUST match the original factory firmware
// topology so zero-initialized / memset DSPCoreState instances boot cleanly
// with identical baseline signal routing.
// ============================================================================

enum class SwellPosition : uint8_t {
  POST_MIXDOWN = 0,  // Factory default: Master VCA after soft-clipper
  PRE_FX_INPUT = 1,  // Start of chain (inBuf), raw inSample still drives envBuf
  POST_FREEZE  = 2   // Between Freeze and Anchored Pitch Hub (delayIn)
};

enum class FreezeRouteMode : uint8_t {
  POST_SYNTH_SERIAL = 0,  // Factory default: Serial after Synth, feeds delayIn
  PRE_SYNTH_SERIAL  = 1,  // Serial before Synth
  PARALLEL_DRONE    = 2   // Live guitar feeds Pitch Hub; frozen pad routes to mixdown
};

enum class SynthPosition : uint8_t {
  PRE_FREEZE        = 0,  // Factory default: First serial audio FX on inBuf
  POST_FREEZE       = 1,  // Serial after Freeze on delayIn
  POST_WHAMMY_VOICE = 2   // Post-Whammy voice tap (w1Buf) before Pad LPF
};

enum class PadSourceTap : uint8_t {
  WHAMMY_W1  = 0,  // Factory default: Filters w1Buf (Whammy + Vibrato)
  CLEAN_DRY  = 1,  // Filters latency-aligned dryBuf
  HARMONY_W2 = 2   // Filters w2Buf (Harmony voice)
};

enum class PadEnvScope : uint8_t {
  GLOBAL_INBUF    = 0,  // Factory default: Gates inBuf pre-Freeze
  PAD_BRANCH_ONLY = 1   // Gates only the Pad branch without dulling dry/whammy attack
};

enum class VibratoTarget : uint8_t {
  WHAMMY_ONLY      = 0,  // Factory default: Modulates spd1 only
  GLOBAL_PITCH_BUS = 1,  // Modulates Whammy + Harmony + Feedback pitch multiplier
  HARMONY_ONLY     = 2   // Modulates spd2 only
};

enum class ChorusOutputMode : uint8_t {
  SHARED_DIFFUSER = 0,  // Factory default: Shares 1024-smp all-pass diffuser with Pad
  DIRECT_MIXDOWN  = 1   // Routes w3Buf directly to mixdown, bypassing shared diffuser
};

// Unassigned BLE-MIDI CC numbers reserved for Modular FX Routing
namespace RoutingMidiCC {
  static constexpr uint8_t SWELL_POS   = 20;
  static constexpr uint8_t FREEZE_MODE = 21;
  static constexpr uint8_t SYNTH_POS   = 22;
  static constexpr uint8_t PAD_ROUTE   = 23;
  static constexpr uint8_t VIB_TARGET  = 29;
  static constexpr uint8_t CHORUS_OUT  = 30;
}

// Fixed 8-byte POD struct embedded inside DSPCoreState._padding
struct FxRoutingState {
  uint8_t swellPos;      // SwellPosition
  uint8_t freezeMode;    // FreezeRouteMode
  uint8_t synthPos;      // SynthPosition
  uint8_t padSource;     // PadSourceTap
  uint8_t padEnvScope;   // PadEnvScope
  uint8_t vibTarget;     // VibratoTarget
  uint8_t chorusOut;     // ChorusOutputMode
  uint8_t routingFlags;  // Reserved for future flags (must be 0)
};

static_assert(sizeof(FxRoutingState) == 8,
              "FxRoutingState must be exactly 8 bytes to preserve DSPCoreState alignment");
static_assert(std::is_trivially_copyable<FxRoutingState>::value,
              "FxRoutingState must be trivially copyable for double-buffered DSPCoreState");

inline FxRoutingState makeDefaultFxRouting() {
  FxRoutingState r = {0, 0, 0, 0, 0, 0, 0, 0};
  return r;
}

inline void sanitizeFxRouting(FxRoutingState& r) {
  if (r.swellPos > static_cast<uint8_t>(SwellPosition::POST_FREEZE)) {
    r.swellPos = static_cast<uint8_t>(SwellPosition::POST_MIXDOWN);
  }
  if (r.freezeMode > static_cast<uint8_t>(FreezeRouteMode::PARALLEL_DRONE)) {
    r.freezeMode = static_cast<uint8_t>(FreezeRouteMode::POST_SYNTH_SERIAL);
  }
  if (r.synthPos > static_cast<uint8_t>(SynthPosition::POST_WHAMMY_VOICE)) {
    r.synthPos = static_cast<uint8_t>(SynthPosition::PRE_FREEZE);
  }
  if (r.padSource > static_cast<uint8_t>(PadSourceTap::HARMONY_W2)) {
    r.padSource = static_cast<uint8_t>(PadSourceTap::WHAMMY_W1);
  }
  if (r.padEnvScope > static_cast<uint8_t>(PadEnvScope::PAD_BRANCH_ONLY)) {
    r.padEnvScope = static_cast<uint8_t>(PadEnvScope::GLOBAL_INBUF);
  }
  if (r.vibTarget > static_cast<uint8_t>(VibratoTarget::HARMONY_ONLY)) {
    r.vibTarget = static_cast<uint8_t>(VibratoTarget::WHAMMY_ONLY);
  }
  if (r.chorusOut > static_cast<uint8_t>(ChorusOutputMode::DIRECT_MIXDOWN)) {
    r.chorusOut = static_cast<uint8_t>(ChorusOutputMode::SHARED_DIFFUSER);
  }
  r.routingFlags = 0;
}

inline bool fxRoutingEquals(const FxRoutingState& a, const FxRoutingState& b) {
  return a.swellPos == b.swellPos &&
         a.freezeMode == b.freezeMode &&
         a.synthPos == b.synthPos &&
         a.padSource == b.padSource &&
         a.padEnvScope == b.padEnvScope &&
         a.vibTarget == b.vibTarget &&
         a.chorusOut == b.chorusOut &&
         a.routingFlags == b.routingFlags;
}

// ----------------------------------------------------------------------------
// 7-bit BLE-MIDI CC Codecs (matches MultiFX Companion protocol contract)
// ----------------------------------------------------------------------------

// CC 20: 0..42 = PRE_FX_INPUT, 43..84 = POST_FREEZE, 85..127 = POST_MIXDOWN
inline SwellPosition decodeSwellPositionCC(uint8_t ccVal) {
  if (ccVal <= 42) return SwellPosition::PRE_FX_INPUT;
  if (ccVal <= 84) return SwellPosition::POST_FREEZE;
  return SwellPosition::POST_MIXDOWN;
}

inline uint8_t encodeSwellPositionCC(uint8_t pos) {
  switch (static_cast<SwellPosition>(pos)) {
    case SwellPosition::PRE_FX_INPUT: return 0;
    case SwellPosition::POST_FREEZE:  return 64;
    case SwellPosition::POST_MIXDOWN:
    default:                          return 127;
  }
}

// CC 21: 0..42 = PRE_SYNTH_SERIAL, 43..84 = POST_SYNTH_SERIAL, 85..127 = PARALLEL_DRONE
inline FreezeRouteMode decodeFreezeRouteCC(uint8_t ccVal) {
  if (ccVal <= 42) return FreezeRouteMode::PRE_SYNTH_SERIAL;
  if (ccVal <= 84) return FreezeRouteMode::POST_SYNTH_SERIAL;
  return FreezeRouteMode::PARALLEL_DRONE;
}

inline uint8_t encodeFreezeRouteCC(uint8_t mode) {
  switch (static_cast<FreezeRouteMode>(mode)) {
    case FreezeRouteMode::PRE_SYNTH_SERIAL:  return 0;
    case FreezeRouteMode::POST_SYNTH_SERIAL: return 64;
    case FreezeRouteMode::PARALLEL_DRONE:    return 127;
    default:                                 return 64;
  }
}

// CC 22: 0..42 = PRE_FREEZE, 43..84 = POST_FREEZE, 85..127 = POST_WHAMMY_VOICE
inline SynthPosition decodeSynthPositionCC(uint8_t ccVal) {
  if (ccVal <= 42) return SynthPosition::PRE_FREEZE;
  if (ccVal <= 84) return SynthPosition::POST_FREEZE;
  return SynthPosition::POST_WHAMMY_VOICE;
}

inline uint8_t encodeSynthPositionCC(uint8_t pos) {
  switch (static_cast<SynthPosition>(pos)) {
    case SynthPosition::PRE_FREEZE:        return 0;
    case SynthPosition::POST_FREEZE:       return 64;
    case SynthPosition::POST_WHAMMY_VOICE: return 127;
    default:                               return 0;
  }
}

// CC 23: 6 zones combining PadSourceTap (0..2) + PadEnvScope (0..1)
//   0..21  (0)   -> WHAMMY_W1  + GLOBAL_INBUF (default)
//  22..42  (32)  -> CLEAN_DRY  + GLOBAL_INBUF
//  43..63  (53)  -> HARMONY_W2 + GLOBAL_INBUF
//  64..84  (74)  -> WHAMMY_W1  + PAD_BRANCH_ONLY
//  85..105 (95)  -> CLEAN_DRY  + PAD_BRANCH_ONLY
// 106..127 (127) -> HARMONY_W2 + PAD_BRANCH_ONLY
inline void decodePadRouteCC(uint8_t ccVal, uint8_t& outTap, uint8_t& outEnvScope) {
  if (ccVal <= 21) {
    outTap = static_cast<uint8_t>(PadSourceTap::WHAMMY_W1);
    outEnvScope = static_cast<uint8_t>(PadEnvScope::GLOBAL_INBUF);
  } else if (ccVal <= 42) {
    outTap = static_cast<uint8_t>(PadSourceTap::CLEAN_DRY);
    outEnvScope = static_cast<uint8_t>(PadEnvScope::GLOBAL_INBUF);
  } else if (ccVal <= 63) {
    outTap = static_cast<uint8_t>(PadSourceTap::HARMONY_W2);
    outEnvScope = static_cast<uint8_t>(PadEnvScope::GLOBAL_INBUF);
  } else if (ccVal <= 84) {
    outTap = static_cast<uint8_t>(PadSourceTap::WHAMMY_W1);
    outEnvScope = static_cast<uint8_t>(PadEnvScope::PAD_BRANCH_ONLY);
  } else if (ccVal <= 105) {
    outTap = static_cast<uint8_t>(PadSourceTap::CLEAN_DRY);
    outEnvScope = static_cast<uint8_t>(PadEnvScope::PAD_BRANCH_ONLY);
  } else {
    outTap = static_cast<uint8_t>(PadSourceTap::HARMONY_W2);
    outEnvScope = static_cast<uint8_t>(PadEnvScope::PAD_BRANCH_ONLY);
  }
}

inline uint8_t encodePadRouteCC(uint8_t tap, uint8_t envScope) {
  const bool localEnv = (envScope == static_cast<uint8_t>(PadEnvScope::PAD_BRANCH_ONLY));
  switch (static_cast<PadSourceTap>(tap)) {
    case PadSourceTap::CLEAN_DRY:  return localEnv ? 95 : 32;
    case PadSourceTap::HARMONY_W2: return localEnv ? 127 : 53;
    case PadSourceTap::WHAMMY_W1:
    default:                       return localEnv ? 74 : 0;
  }
}

// CC 29: 0..42 = WHAMMY_ONLY, 43..84 = GLOBAL_PITCH_BUS, 85..127 = HARMONY_ONLY
inline VibratoTarget decodeVibratoTargetCC(uint8_t ccVal) {
  if (ccVal <= 42) return VibratoTarget::WHAMMY_ONLY;
  if (ccVal <= 84) return VibratoTarget::GLOBAL_PITCH_BUS;
  return VibratoTarget::HARMONY_ONLY;
}

inline uint8_t encodeVibratoTargetCC(uint8_t target) {
  switch (static_cast<VibratoTarget>(target)) {
    case VibratoTarget::GLOBAL_PITCH_BUS: return 64;
    case VibratoTarget::HARMONY_ONLY:     return 127;
    case VibratoTarget::WHAMMY_ONLY:
    default:                              return 0;
  }
}

// CC 30: 0..63 = SHARED_DIFFUSER, 64..127 = DIRECT_MIXDOWN
inline ChorusOutputMode decodeChorusOutputCC(uint8_t ccVal) {
  return (ccVal >= 64) ? ChorusOutputMode::DIRECT_MIXDOWN
                       : ChorusOutputMode::SHARED_DIFFUSER;
}

inline uint8_t encodeChorusOutputCC(uint8_t mode) {
  return (mode == static_cast<uint8_t>(ChorusOutputMode::DIRECT_MIXDOWN)) ? 127 : 0;
}
