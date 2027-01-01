#pragma once

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <type_traits>

// ============================================================================
// Modular FX Routing Contract (Pitch Hub + Movable Blocks + Hub Couplings)
//
// Value 0 for every enum & flag byte represents the baseline boot topology:
// - Swell defaults to PRE_FX_INPUT (Before Pitch Engine).
// - FxRoutingState remains an 8-byte trivially-copyable POD struct so
//   DSPCoreState double-buffer alignment and NVS storage size stay intact.
// ============================================================================

enum class SwellPosition : uint8_t {
  PRE_FX_INPUT = 0,  // Default: Before Pitch Engine (inBuf; raw input drives envBuf)
  POST_FREEZE  = 1,  // Pre-Hub after Freeze (delayIn)
  PITCH_VOICES = 2,  // Pitch Hub voices only (gates shifted voices; dryBuf keeps attack)
  POST_MIXDOWN = 3   // Post-Mixdown Master VCA after soft-limiter
};

enum class FreezeRouteMode : uint8_t {
  POST_SYNTH_SERIAL = 0,  // Default: Serial after Synth, feeds Pitch Hub (delayIn)
  PRE_SYNTH_SERIAL  = 1,  // Serial before Synth, feeds Pitch Hub
  PARALLEL_DRONE    = 2,  // Pre-Hub unshifted capture; plays direct to SUM/MIX
  POST_HUB_DRONE    = 3   // Post-Hub shifted capture (w1+w2); plays direct to SUM/MIX
};

enum class SynthPosition : uint8_t {
  PRE_FREEZE         = 0,  // Default: First pre-hub serial audio FX on inBuf
  POST_FREEZE        = 1,  // Pre-Hub after Freeze on delayIn
  POST_WHAMMY_VOICE  = 2,  // Post-Whammy voice tap (w1Buf)
  POST_HARMONY_VOICE = 3   // Post-Harmony voice tap (w2Buf)
};

enum class PadSourceTap : uint8_t {
  WHAMMY_W1    = 0,  // Default: Filters w1Buf (Primary Pitch voice)
  CLEAN_DRY    = 1,  // Filters latency-aligned dryBuf
  HARMONY_W2   = 2,  // Filters w2Buf (Harmony voice)
  FREEZE_DRONE = 3   // Filters fzOutBuf (Freeze / Drone loop)
};

enum class PadEnvScope : uint8_t {
  GLOBAL_INBUF    = 0,  // Default: Gates inBuf pre-Freeze
  PAD_BRANCH_ONLY = 1   // Gates Pad branch only without dulling dry/whammy attack
};

enum class VibratoTarget : uint8_t {
  WHAMMY_ONLY        = 0,  // Default: Modulates primary Whammy voice (spd1)
  GLOBAL_PITCH_BUS   = 1,  // Modulates WH + HR + CH + FB
  HARMONY_ONLY       = 2,  // Modulates Harmony voice (spd2)
  WHAMMY_AND_HARMONY = 3,  // Modulates WH + HR (leaves CH & FB unmodulated)
  CHORUS_ONLY        = 4   // Modulates Chorus tap (spd3) only
};

enum class ChorusOutputMode : uint8_t {
  SHARED_DIFFUSER = 0,  // Default: Shares 1024-smp all-pass diffuser with Pad
  DIRECT_MIXDOWN  = 1   // Routes w3Buf directly to mixdown, bypassing shared diffuser
};

enum class FeedbackSourceTap : uint8_t {
  PITCH_HUB    = 0,  // Default: Pitch Hub taps w4/w5 (auto-uses serial Freeze when active)
  CLEAN_DRY    = 1,  // Unshifted latency-aligned clean dry guitar
  FREEZE_DRONE = 2   // Sustained Freeze / Drone loop (fzOutBuf)
};

// 7-bit bitfield stored in FxRoutingState::routingFlags and transmitted via CC 31
namespace RoutingFlags {
  static constexpr uint8_t FB_SOURCE_MASK          = 0x03u; // bits 0..1: FeedbackSourceTap (0..2)
  static constexpr uint8_t WH_LOCK_BENDER          = 0x04u; // bit 2: Lock w1Buf at root/Capo (pedal bends HR)
  static constexpr uint8_t HR_DECOUPLE_BEND        = 0x08u; // bit 3: Harmony ignores Whammy expression bends
  static constexpr uint8_t CH_DECOUPLE_BEND        = 0x10u; // bit 4: Chorus ignores Whammy expression bends
  static constexpr uint8_t FB_DECOUPLE_BEND        = 0x20u; // bit 5: Feedback ignores Whammy expression bends
  static constexpr uint8_t CP_PRIMARY_HARMONY_ONLY = 0x40u; // bit 6: Capo shifts WH+HR only (CH+FB untransposed)
  static constexpr uint8_t VALID_7BIT_MASK         = 0x7Fu;
}

// BLE-MIDI & USB-MIDI CC numbers reserved for Modular FX Routing
namespace RoutingMidiCC {
  static constexpr uint8_t SWELL_POS   = 20;
  static constexpr uint8_t FREEZE_MODE = 21;
  static constexpr uint8_t SYNTH_POS   = 22;
  static constexpr uint8_t PAD_ROUTE   = 23;
  static constexpr uint8_t VIB_TARGET  = 29;
  static constexpr uint8_t CHORUS_OUT  = 30;
  static constexpr uint8_t HUB_FLAGS   = 31;
}

// Fixed 8-byte POD struct embedded inside DSPCoreState
struct FxRoutingState {
  uint8_t swellPos;      // SwellPosition (0..3)
  uint8_t freezeMode;    // FreezeRouteMode (0..3)
  uint8_t synthPos;      // SynthPosition (0..3)
  uint8_t padSource;     // PadSourceTap (0..3)
  uint8_t padEnvScope;   // PadEnvScope (0..1)
  uint8_t vibTarget;     // VibratoTarget (0..4)
  uint8_t chorusOut;     // ChorusOutputMode (0..1)
  uint8_t routingFlags;  // RoutingFlags 7-bit mask (CC 31)
};

static_assert(sizeof(FxRoutingState) == 8,
              "FxRoutingState must remain 8 bytes to preserve DSPCoreState alignment");
static_assert(std::is_trivially_copyable<FxRoutingState>::value,
              "FxRoutingState must be trivially copyable for double-buffered DSPCoreState");

inline FxRoutingState makeDefaultFxRouting() {
  FxRoutingState r = {0, 0, 0, 0, 0, 0, 0, 0};
  return r;
}

inline uint8_t sanitizeRoutingFlags(uint8_t flags) {
  uint8_t clean = static_cast<uint8_t>(flags & RoutingFlags::VALID_7BIT_MASK);
  if ((clean & RoutingFlags::FB_SOURCE_MASK) >
      static_cast<uint8_t>(FeedbackSourceTap::FREEZE_DRONE)) {
    clean = static_cast<uint8_t>(clean & ~RoutingFlags::FB_SOURCE_MASK);
  }
  return clean;
}

inline FeedbackSourceTap getFeedbackSourceTap(uint8_t flags) {
  const uint8_t raw = static_cast<uint8_t>(flags & RoutingFlags::FB_SOURCE_MASK);
  if (raw == static_cast<uint8_t>(FeedbackSourceTap::CLEAN_DRY)) {
    return FeedbackSourceTap::CLEAN_DRY;
  }
  if (raw == static_cast<uint8_t>(FeedbackSourceTap::FREEZE_DRONE)) {
    return FeedbackSourceTap::FREEZE_DRONE;
  }
  return FeedbackSourceTap::PITCH_HUB;
}

inline uint8_t withFeedbackSourceTap(uint8_t flags, FeedbackSourceTap tap) {
  const uint8_t base = static_cast<uint8_t>(
      sanitizeRoutingFlags(flags) & ~RoutingFlags::FB_SOURCE_MASK);
  return sanitizeRoutingFlags(
      static_cast<uint8_t>(base | (static_cast<uint8_t>(tap) & RoutingFlags::FB_SOURCE_MASK)));
}

inline void sanitizeFxRouting(FxRoutingState& r) {
  if (r.swellPos > static_cast<uint8_t>(SwellPosition::POST_MIXDOWN)) {
    r.swellPos = static_cast<uint8_t>(SwellPosition::PRE_FX_INPUT);
  }
  if (r.freezeMode > static_cast<uint8_t>(FreezeRouteMode::POST_HUB_DRONE)) {
    r.freezeMode = static_cast<uint8_t>(FreezeRouteMode::POST_SYNTH_SERIAL);
  }
  if (r.synthPos > static_cast<uint8_t>(SynthPosition::POST_HARMONY_VOICE)) {
    r.synthPos = static_cast<uint8_t>(SynthPosition::PRE_FREEZE);
  }
  if (r.padSource > static_cast<uint8_t>(PadSourceTap::FREEZE_DRONE)) {
    r.padSource = static_cast<uint8_t>(PadSourceTap::WHAMMY_W1);
  }
  if (r.padEnvScope > static_cast<uint8_t>(PadEnvScope::PAD_BRANCH_ONLY)) {
    r.padEnvScope = static_cast<uint8_t>(PadEnvScope::GLOBAL_INBUF);
  }
  if (r.vibTarget > static_cast<uint8_t>(VibratoTarget::CHORUS_ONLY)) {
    r.vibTarget = static_cast<uint8_t>(VibratoTarget::WHAMMY_ONLY);
  }
  if (r.chorusOut > static_cast<uint8_t>(ChorusOutputMode::DIRECT_MIXDOWN)) {
    r.chorusOut = static_cast<uint8_t>(ChorusOutputMode::SHARED_DIFFUSER);
  }
  r.routingFlags = sanitizeRoutingFlags(r.routingFlags);
}

inline bool fxRoutingEquals(const FxRoutingState& a, const FxRoutingState& b) {
  return a.swellPos == b.swellPos &&
         a.freezeMode == b.freezeMode &&
         a.synthPos == b.synthPos &&
         a.padSource == b.padSource &&
         a.padEnvScope == b.padEnvScope &&
         a.vibTarget == b.vibTarget &&
         a.chorusOut == b.chorusOut &&
         sanitizeRoutingFlags(a.routingFlags) == sanitizeRoutingFlags(b.routingFlags);
}

// ----------------------------------------------------------------------------
// 7-bit BLE-MIDI CC Codecs (matches MultiFX Companion protocol contract)
// ----------------------------------------------------------------------------

// CC 20 (4 zones): 0..31=PRE_FX_INPUT(def), 32..63=POST_FREEZE, 64..95=PITCH_VOICES, 96..127=POST_MIXDOWN
inline SwellPosition decodeSwellPositionCC(uint8_t ccVal) {
  const uint8_t v = ccVal & 0x7Fu;
  if (v <= 31) return SwellPosition::PRE_FX_INPUT;
  if (v <= 63) return SwellPosition::POST_FREEZE;
  if (v <= 95) return SwellPosition::PITCH_VOICES;
  return SwellPosition::POST_MIXDOWN;
}

inline uint8_t encodeSwellPositionCC(uint8_t pos) {
  switch (static_cast<SwellPosition>(pos)) {
    case SwellPosition::POST_FREEZE:  return 43;
    case SwellPosition::PITCH_VOICES: return 85;
    case SwellPosition::POST_MIXDOWN: return 127;
    case SwellPosition::PRE_FX_INPUT:
    default:                          return 0;
  }
}

// CC 21 (4 zones): 0..31=PRE_SYNTH_SERIAL, 32..63=POST_SYNTH_SERIAL(def), 64..95=PARALLEL_DRONE, 96..127=POST_HUB_DRONE
inline FreezeRouteMode decodeFreezeRouteCC(uint8_t ccVal) {
  const uint8_t v = ccVal & 0x7Fu;
  if (v <= 31) return FreezeRouteMode::PRE_SYNTH_SERIAL;
  if (v <= 63) return FreezeRouteMode::POST_SYNTH_SERIAL;
  if (v <= 95) return FreezeRouteMode::PARALLEL_DRONE;
  return FreezeRouteMode::POST_HUB_DRONE;
}

inline uint8_t encodeFreezeRouteCC(uint8_t mode) {
  switch (static_cast<FreezeRouteMode>(mode)) {
    case FreezeRouteMode::PRE_SYNTH_SERIAL:  return 0;
    case FreezeRouteMode::PARALLEL_DRONE:    return 85;
    case FreezeRouteMode::POST_HUB_DRONE:    return 127;
    case FreezeRouteMode::POST_SYNTH_SERIAL:
    default:                                 return 43;
  }
}

// CC 22 (4 zones): 0..31=PRE_FREEZE(def), 32..63=POST_FREEZE, 64..95=POST_WHAMMY_VOICE, 96..127=POST_HARMONY_VOICE
inline SynthPosition decodeSynthPositionCC(uint8_t ccVal) {
  const uint8_t v = ccVal & 0x7Fu;
  if (v <= 31) return SynthPosition::PRE_FREEZE;
  if (v <= 63) return SynthPosition::POST_FREEZE;
  if (v <= 95) return SynthPosition::POST_WHAMMY_VOICE;
  return SynthPosition::POST_HARMONY_VOICE;
}

inline uint8_t encodeSynthPositionCC(uint8_t pos) {
  switch (static_cast<SynthPosition>(pos)) {
    case SynthPosition::POST_FREEZE:        return 43;
    case SynthPosition::POST_WHAMMY_VOICE:  return 85;
    case SynthPosition::POST_HARMONY_VOICE: return 127;
    case SynthPosition::PRE_FREEZE:
    default:                                return 0;
  }
}

// CC 23 (8 zones = 4 PadSourceTap x 2 PadEnvScope, 16 counts per zone):
//   zone 0 (0..15,   0)   -> WHAMMY_W1    + GLOBAL_INBUF (default)
//   zone 1 (16..31,  24)  -> CLEAN_DRY    + GLOBAL_INBUF
//   zone 2 (32..47,  40)  -> HARMONY_W2   + GLOBAL_INBUF
//   zone 3 (48..63,  56)  -> FREEZE_DRONE + GLOBAL_INBUF
//   zone 4 (64..79,  72)  -> WHAMMY_W1    + PAD_BRANCH_ONLY
//   zone 5 (80..95,  88)  -> CLEAN_DRY    + PAD_BRANCH_ONLY
//   zone 6 (96..111, 104) -> HARMONY_W2   + PAD_BRANCH_ONLY
//   zone 7 (112..127,127) -> FREEZE_DRONE + PAD_BRANCH_ONLY
inline void decodePadRouteCC(uint8_t ccVal, uint8_t& outTap, uint8_t& outEnvScope) {
  const uint8_t v = ccVal & 0x7Fu;
  const uint8_t zone = (v >= 112u) ? 7u : static_cast<uint8_t>(v >> 4);
  outTap = static_cast<uint8_t>(zone & 0x03u);
  outEnvScope = static_cast<uint8_t>((zone >> 2) & 0x01u);
}

inline uint8_t encodePadRouteCC(uint8_t tap, uint8_t envScope) {
  static constexpr uint8_t kZoneCenters[8] = {0, 24, 40, 56, 72, 88, 104, 127};
  const uint8_t safeTap = (tap <= 3u) ? tap : 0u;
  const uint8_t safeEnv = (envScope == 1u) ? 1u : 0u;
  return kZoneCenters[(safeEnv << 2) | safeTap];
}

// CC 29 (5 zones): 0..25=WH, 26..50=GLOBAL, 51..76=HR, 77..101=WH+HR, 102..127=CH
inline VibratoTarget decodeVibratoTargetCC(uint8_t ccVal) {
  const uint8_t v = ccVal & 0x7Fu;
  if (v <= 25) return VibratoTarget::WHAMMY_ONLY;
  if (v <= 50) return VibratoTarget::GLOBAL_PITCH_BUS;
  if (v <= 76) return VibratoTarget::HARMONY_ONLY;
  if (v <= 101) return VibratoTarget::WHAMMY_AND_HARMONY;
  return VibratoTarget::CHORUS_ONLY;
}

inline uint8_t encodeVibratoTargetCC(uint8_t target) {
  switch (static_cast<VibratoTarget>(target)) {
    case VibratoTarget::GLOBAL_PITCH_BUS:   return 38;
    case VibratoTarget::HARMONY_ONLY:       return 64;
    case VibratoTarget::WHAMMY_AND_HARMONY: return 89;
    case VibratoTarget::CHORUS_ONLY:        return 127;
    case VibratoTarget::WHAMMY_ONLY:
    default:                                return 0;
  }
}

// CC 30 (2 zones): 0..63=SHARED_DIFFUSER, 64..127=DIRECT_MIXDOWN
inline ChorusOutputMode decodeChorusOutputCC(uint8_t ccVal) {
  return ((ccVal & 0x7Fu) >= 64u) ? ChorusOutputMode::DIRECT_MIXDOWN
                                  : ChorusOutputMode::SHARED_DIFFUSER;
}

inline uint8_t encodeChorusOutputCC(uint8_t mode) {
  return (mode == static_cast<uint8_t>(ChorusOutputMode::DIRECT_MIXDOWN)) ? 127 : 0;
}

// CC 31 (7-bit Pitch Hub Coupling & Feedback Source flags)
inline uint8_t decodeHubFlagsCC(uint8_t ccVal) {
  return sanitizeRoutingFlags(ccVal);
}

inline uint8_t encodeHubFlagsCC(uint8_t flags) {
  return sanitizeRoutingFlags(flags);
}

// ----------------------------------------------------------------------------
// Linearized 10-Effect Chain Order & Hardware CHAIN EDIT Helpers
// ----------------------------------------------------------------------------

inline int buildLinearChainOrder(const FxRoutingState& raw, int outOrder[10]) {
  FxRoutingState r = raw;
  sanitizeFxRouting(r);
  const FeedbackSourceTap fbSrc = getFeedbackSourceTap(r.routingFlags);
  const bool syPreHub =
      (r.synthPos == static_cast<uint8_t>(SynthPosition::PRE_FREEZE)) ||
      (r.synthPos == static_cast<uint8_t>(SynthPosition::POST_FREEZE));
  const bool fzIsDrone =
      (r.freezeMode == static_cast<uint8_t>(FreezeRouteMode::PARALLEL_DRONE)) ||
      (r.freezeMode == static_cast<uint8_t>(FreezeRouteMode::POST_HUB_DRONE));

  int co = 0;
  if (r.swellPos == static_cast<uint8_t>(SwellPosition::PRE_FX_INPUT)) {
    outOrder[co++] = 8;
  }

  if (r.freezeMode == static_cast<uint8_t>(FreezeRouteMode::PRE_SYNTH_SERIAL)) {
    outOrder[co++] = 1;
    if (syPreHub) outOrder[co++] = 5;
  } else {
    if (r.synthPos == static_cast<uint8_t>(SynthPosition::PRE_FREEZE)) {
      outOrder[co++] = 5;
    }
    if (r.freezeMode == static_cast<uint8_t>(FreezeRouteMode::POST_SYNTH_SERIAL)) {
      outOrder[co++] = 1;
    }
    if (r.synthPos == static_cast<uint8_t>(SynthPosition::POST_FREEZE)) {
      outOrder[co++] = 5;
    }
  }

  if (r.swellPos == static_cast<uint8_t>(SwellPosition::POST_FREEZE)) {
    outOrder[co++] = 8;
  }

  // Pitch Hub Driver
  outOrder[co++] = 4; // CP
  outOrder[co++] = 0; // WH / MW
  outOrder[co++] = 9; // VB

  if (r.swellPos == static_cast<uint8_t>(SwellPosition::PITCH_VOICES)) {
    outOrder[co++] = 8;
  }
  if (r.synthPos == static_cast<uint8_t>(SynthPosition::POST_WHAMMY_VOICE)) {
    outOrder[co++] = 5;
  }

  // Parallel Hub Voices
  outOrder[co++] = 7; // CH
  outOrder[co++] = 3; // HR
  if (r.synthPos == static_cast<uint8_t>(SynthPosition::POST_HARMONY_VOICE)) {
    outOrder[co++] = 5;
  }
  if (fbSrc == FeedbackSourceTap::PITCH_HUB) {
    outOrder[co++] = 2; // FB inside Pitch Hub
  }

  // Post-Hub Pad / Drone / External Feedback / Master Swell
  if (r.padSource != static_cast<uint8_t>(PadSourceTap::FREEZE_DRONE)) {
    outOrder[co++] = 6;
  }
  if (fzIsDrone) {
    outOrder[co++] = 1;
  }
  if (r.padSource == static_cast<uint8_t>(PadSourceTap::FREEZE_DRONE)) {
    outOrder[co++] = 6;
  }
  if (fbSrc != FeedbackSourceTap::PITCH_HUB) {
    outOrder[co++] = 2;
  }
  if (r.swellPos == static_cast<uint8_t>(SwellPosition::POST_MIXDOWN)) {
    outOrder[co++] = 8;
  }
  return co;
}

static constexpr uint8_t kChainEditSlotCount = 10;

// Page 1 (slots 0..4): SW, SY, FZ, PD, FB | Page 2 (slots 5..9): VB, CH, WH, HR, CP
inline int chainSlotToMode(int slot) {
  static constexpr int kSlotModes[10] = {8, 5, 1, 6, 2, 9, 7, 0, 3, 4};
  const int s = (slot % 10 + 10) % 10;
  return kSlotModes[s];
}

inline uint8_t modeToChainSlot(int mode) {
  static constexpr uint8_t kModeSlots[10] = {7, 2, 4, 8, 9, 1, 3, 6, 0, 5};
  const int m = (mode % 10 + 10) % 10;
  return kModeSlots[m];
}

inline const char* chainSlotShortName(int slot) {
  static constexpr const char* kNames[10] = {
      "SW", "SY", "FZ", "PD", "FB", "VB", "CH", "WH", "HR", "CP"};
  const int s = (slot % 10 + 10) % 10;
  return kNames[s];
}

// 3-character max code per slot so "NOW>FIN" fits cleanly in 7 chars beneath a TFT dial
inline void formatChainSlotValue(int slot, const FxRoutingState& raw, char outBuf[8]) {
  FxRoutingState r = raw;
  sanitizeFxRouting(r);
  const int s = (slot % 10 + 10) % 10;
  switch (s) {
    case 0: {
      static constexpr const char* kSw[4] = {"PRE", "PFZ", "PIT", "MIX"};
      snprintf(outBuf, 8, "%s", kSw[r.swellPos]);
      break;
    }
    case 1: {
      static constexpr const char* kSy[4] = {"PFZ", "AFZ", "PWH", "PHR"};
      snprintf(outBuf, 8, "%s", kSy[r.synthPos]);
      break;
    }
    case 2: {
      static constexpr const char* kFz[4] = {"SER", "PSY", "DRN", "PHD"};
      snprintf(outBuf, 8, "%s", kFz[r.freezeMode]);
      break;
    }
    case 3: {
      static constexpr const char* kTap[4] = {"W1", "DR", "H2", "FZ"};
      const char sc = (r.padEnvScope == 1u) ? 'L' : 'G';
      snprintf(outBuf, 8, "%s%c", kTap[r.padSource], sc);
      break;
    }
    case 4: {
      const uint8_t tap = static_cast<uint8_t>(getFeedbackSourceTap(r.routingFlags));
      const bool fix = (r.routingFlags & RoutingFlags::FB_DECOUPLE_BEND) != 0;
      static constexpr const char* kFb[6] = {"HBB", "DRY", "FRZ", "HBF", "DRF", "FZF"};
      snprintf(outBuf, 8, "%s", kFb[(fix ? 3u : 0u) + tap]);
      break;
    }
    case 5: {
      static constexpr const char* kVb[5] = {"WH", "GLB", "HR", "W+H", "CH"};
      snprintf(outBuf, 8, "%s", kVb[r.vibTarget]);
      break;
    }
    case 6: {
      const bool dir = (r.chorusOut == 1u);
      const bool fix = (r.routingFlags & RoutingFlags::CH_DECOUPLE_BEND) != 0;
      static constexpr const char* kCh[4] = {"DFB", "DRB", "DFF", "DRF"};
      snprintf(outBuf, 8, "%s", kCh[(fix ? 2u : 0u) + (dir ? 1u : 0u)]);
      break;
    }
    case 7: {
      const bool lck = (r.routingFlags & RoutingFlags::WH_LOCK_BENDER) != 0;
      snprintf(outBuf, 8, "%s", lck ? "LCK" : "BND");
      break;
    }
    case 8: {
      const bool fix = (r.routingFlags & RoutingFlags::HR_DECOUPLE_BEND) != 0;
      snprintf(outBuf, 8, "%s", fix ? "FIX" : "BND");
      break;
    }
    case 9:
    default: {
      const bool sub = (r.routingFlags & RoutingFlags::CP_PRIMARY_HARMONY_ONLY) != 0;
      snprintf(outBuf, 8, "%s", sub ? "W+H" : "ALL");
      break;
    }
  }
}

inline float chainSlotNormValue(int slot, const FxRoutingState& raw) {
  FxRoutingState r = raw;
  sanitizeFxRouting(r);
  const int s = (slot % 10 + 10) % 10;
  switch (s) {
    case 0:
      return static_cast<float>(r.swellPos) / 3.0f;
    case 1:
      return static_cast<float>(r.synthPos) / 3.0f;
    case 2: {
      // Pot order: PSY(0.0), SER(0.33), DRN(0.67), PHD(1.0)
      static constexpr float kFzNorm[4] = {1.0f / 3.0f, 0.0f, 2.0f / 3.0f, 1.0f};
      return kFzNorm[r.freezeMode];
    }
    case 3:
      return static_cast<float>((r.padEnvScope << 2) | r.padSource) / 7.0f;
    case 4: {
      const uint8_t tap = static_cast<uint8_t>(getFeedbackSourceTap(r.routingFlags));
      const uint8_t fix = (r.routingFlags & RoutingFlags::FB_DECOUPLE_BEND) ? 3u : 0u;
      return static_cast<float>(fix + tap) / 5.0f;
    }
    case 5:
      return static_cast<float>(r.vibTarget) / 4.0f;
    case 6: {
      const uint8_t dir = (r.chorusOut == 1u) ? 1u : 0u;
      const uint8_t fix = (r.routingFlags & RoutingFlags::CH_DECOUPLE_BEND) ? 2u : 0u;
      return static_cast<float>(fix + dir) / 3.0f;
    }
    case 7:
      return (r.routingFlags & RoutingFlags::WH_LOCK_BENDER) ? 1.0f : 0.0f;
    case 8:
      return (r.routingFlags & RoutingFlags::HR_DECOUPLE_BEND) ? 1.0f : 0.0f;
    case 9:
    default:
      return (r.routingFlags & RoutingFlags::CP_PRIMARY_HARMONY_ONLY) ? 1.0f : 0.0f;
  }
}

inline bool isChainSlotModified(int slot, const FxRoutingState& liveRaw, const FxRoutingState& draftRaw) {
  char liveStr[8] = {};
  char draftStr[8] = {};
  formatChainSlotValue(slot, liveRaw, liveStr);
  formatChainSlotValue(slot, draftRaw, draftStr);
  return strcmp(liveStr, draftStr) != 0;
}
