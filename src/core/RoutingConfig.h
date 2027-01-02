#pragma once

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <type_traits>

// ============================================================================
// Modular FX Routing Contract (13-CC / 16-Byte Zero-Latency Architecture)
//
// Baseline boot topology encodes to 0 on every CC except Freeze Serial (17).
// - Swell defaults to PRE_FX_INPUT (Before Pitch Engine).
// - FxRoutingState remains a fixed 16-byte trivially-copyable POD struct paired
//   with DSPCoreState::_padding[36] to preserve 64-byte ESP32-S3 cache alignment
//   and NVS backwards compatibility (modFlags uses former reserved[0] == 0).
// - Zero new P1..P5 effect knobs, zero added buffer latency, VOL anchored Post-Mix.
// ============================================================================

enum class SwellPosition : uint8_t {
  PRE_FX_INPUT     = 0,  // Default: Before Pitch Engine (inBuf; raw input drives envBuf)
  POST_FREEZE      = 1,  // Pre-Hub after Freeze (delayIn)
  PITCH_VOICES     = 2,  // Gates w1 + w2 + w3; dryBuf retains crisp pick attack
  SECONDARY_VOICES = 3,  // Gates w2 (HR) + w3 (CH) only; dryBuf & w1Buf keep attack
  POST_MIXDOWN     = 4,  // Post-Mixdown VCA (post-limiter default, or pre-limiter via CC 33)
  ALL_WET_BUSES    = 5,  // Gates all wet/ambient buses (w1..w3, PD, FZ, FB, SY Par); dry immediate
  AMBIENT_DUCK     = 6,  // Sidechain auto-ducking: (1 - swellGain) on PD, FZ & FB tails
  SECONDARY_DUCK   = 7,  // Sidechain auto-ducking: (1 - swellGain) on w2 (HR) + w3 (CH) backing
  ALL_WET_DUCK     = 8,  // Sidechain auto-ducking: (1 - swellGain) on all wet buses; dry immediate
  AMBIENT_ONLY     = 9,  // Upward swellGain gate strictly on PD, FZ & FB; dry & pitch voices immediate
  DRY_WET_XFADE    = 10  // Opposing crossfade: Dry * swellGain vs. All Wet Buses * (1 - swellGain)
};

enum class FreezeRouteMode : uint8_t {
  POST_SYNTH_SERIAL    = 0,  // Default: Serial after Synth, crossfades live out into Pitch Hub
  PRE_SYNTH_SERIAL     = 1,  // Serial before Synth, feeds Pitch Hub
  PARALLEL_DRONE       = 2,  // Pre-Hub unshifted capture; plays direct to SUM/MIX
  POST_HUB_DRONE       = 3,  // Post-Hub shifted capture (w1+w2); plays direct to SUM/MIX
  FULL_MIX_DRONE       = 4,  // Full-Mix post-Pad/Diffuser capture -> SUM/MIX (opt. Wet-Only via CC 36)
  ADDITIVE_PRE_HUB     = 5,  // Additive pre-hub layer: blends live guitar + frozen chord into Hub
  SHIMMER_SUBMIX_DRONE = 6,  // Post-Hub shimmer capture (w2+w3 only; primary WH stays unfrozen)
  FEEDBACK_DRONE       = 7,  // Isolated Feedback resonator capture (fbOutBuf) -> SUM/MIX
  PAR_SYNTH_DRONE      = 8,  // Isolated Parallel Synth bus capture (synthParBuf) -> SUM/MIX
  PAD_DRONE            = 9,  // Isolated Diffused Pad capture (padFilterBuf) -> SUM/MIX
  WHAMMY_W1_DRONE      = 10  // Isolated Primary Whammy/Mono capture (w1Buf only) -> SUM/MIX
};

enum class SynthPosition : uint8_t {
  PRE_FREEZE          = 0,  // Default: First pre-hub serial audio FX on inBuf
  POST_FREEZE         = 1,  // Pre-Hub after Freeze on delayIn
  POST_WHAMMY_VOICE   = 2,  // Post-Whammy voice tap (in-place w1Buf; opt. >250Hz MB via CC 35)
  POST_HARMONY_VOICE  = 3,  // Post-Harmony voice tap (in-place w2Buf; opt. >250Hz MB via CC 35)
  POST_CHORUS_VOICE   = 4,  // Post-Chorus voice tap (in-place w3Buf)
  POST_FREEZE_DRONE   = 5,  // Post-Freeze / Drone tap (in-place fzOutBuf)
  PARALLEL_DRY        = 6,  // Parallel dry-tapped Synth bus -> SUM/MIX
  POST_MIX_MASTER     = 7,  // Master waveshaper / envelope filter after bus sum
  PARALLEL_WHAMMY     = 8,  // Parallel Whammy-tapped Synth bus (keeps clean w1Buf intact)
  PARALLEL_HARMONY    = 9,  // Parallel Harmony-tapped Synth bus (keeps clean w2Buf intact)
  POST_FEEDBACK       = 10, // Inline Synth waveshaper/SVF on Feedback (fbOutBuf)
  POST_PAD            = 11, // Inline Synth waveshaper/SVF on Pad (padFilterBuf)
  PARALLEL_CHORUS     = 12, // Parallel Chorus-tapped Synth bus (keeps clean w3Buf intact)
  PARALLEL_DRONE      = 13, // Parallel Freeze/Drone-tapped Synth bus (keeps clean fzOutBuf intact)
  PARALLEL_FEEDBACK   = 14, // Parallel Feedback-tapped Synth bus (keeps clean fbOutBuf intact)
  PARALLEL_PAD        = 15, // Parallel Pad-tapped Synth bus (keeps clean padFilterBuf intact)
  PARALLEL_HUB_SUBMIX = 16  // Parallel Pitch-Hub Sub-Mix (w1+w2+w3) Synth bus -> SUM/MIX
};

enum class PadSourceTap : uint8_t {
  WHAMMY_W1      = 0,  // Default: Filters w1Buf (Primary Pitch voice)
  CLEAN_DRY      = 1,  // Filters latency-aligned dryBuf
  HARMONY_W2     = 2,  // Filters w2Buf (Harmony voice)
  FREEZE_DRONE   = 3,  // Filters fzOutBuf (Freeze / Drone loop)
  CHORUS_W3      = 4,  // Filters w3Buf (Chorus tap into Pad SIMD biquad LPF)
  FEEDBACK_FB    = 5,  // Filters fbOutBuf (Feedback resonator into Pad LPF)
  POST_MIX       = 6,  // Filters summed pre-Pad mix into ambient wash (opt. Wet-Only via CC 36)
  PARALLEL_SYNTH = 7   // Filters synthParBuf directly into Pad LPF & diffuser
};

enum class PadEnvScope : uint8_t {
  GLOBAL_INBUF    = 0,  // Default: Gates inBuf pre-Freeze
  PAD_BRANCH_ONLY = 1   // Gates (or self-ducks via CC 37) Pad branch only
};

enum class ChorusOutputMode : uint8_t {
  SHARED_DIFFUSER = 0,  // Default: Shares 1024-smp all-pass diffuser with Pad
  DIRECT_MIXDOWN  = 1   // Routes w3Buf directly to mixdown, bypassing shared diffuser
};

enum class FeedbackSourceTap : uint8_t {
  PITCH_HUB        = 0,  // Default: Pitch Hub taps w4/w5 (auto-uses serial Freeze when active)
  CLEAN_DRY        = 1,  // Unshifted latency-aligned clean dry guitar (dryBuf)
  FREEZE_DRONE     = 2,  // Sustained Freeze / Drone loop (fzOutBuf)
  WHAMMY_W1        = 3,  // Primary Whammy / MonoPoly voice (w1Buf)
  HARMONY_W2       = 4,  // Harmony voice (w2Buf)
  CHORUS_W3        = 5,  // Chorus voice (w3Buf)
  PARALLEL_SYNTH   = 6,  // Parallel Synth bus (synthParBuf)
  PITCH_HUB_SUBMIX = 7   // Active Pitch-Hub Sub-Mix (w1+w2+w3) into Feedback resonator
};

// Band selector for single-band-default voices (Chorus & Feedback on CC 34)
enum class VoiceBandMode : uint8_t {
  HIGH_BAND = 0,  // Default: Reads sramPitchHigh (>= 250 Hz)
  LOW_BAND  = 1,  // Reads sramPitchLow (< 250 Hz) for warm bass-register tracking
  FULL_BAND = 2   // Reads sramPitchLow + sramPitchHigh (full-range dual-band)
};

// Band selector for dual-band-default buses (Harmony/Whammy on CC 35 & Dry on CC 31)
enum class DualBandMode : uint8_t {
  FULL_BAND = 0,  // Default: Full-range (<250 Hz + >=250 Hz)
  LOW_BAND  = 1,  // < 250 Hz Low Band Only
  HIGH_BAND = 2   // >= 250 Hz High Band Only
};

enum class CrossoverSplitMode : uint8_t {
  FULL_BAND     = 0,  // Default: All blocks receive full-band audio
  HIGH_SYNTH_FB = 1,  // Par Dry Synth & Dry Feedback tap >250 Hz highBand (bass stays tight)
  LOW_DRONE_PAD = 2,  // Pre-Hub Drone & Dry/WH Pad tap <250 Hz lowBand (warm bass bed under highs)
  DUAL_SPLIT    = 3   // Low (<250 Hz) -> Drone/Pad AND High (>250 Hz) -> Synth/Feedback
};

// Idle Diffuser Port Sharing when Chorus is bypassed or Direct (CC 37 bits 4..5)
enum class DiffuserShareMode : uint8_t {
  OFF       = 0,  // Default: Diffuser ch port reserved for Chorus only
  PAR_SYNTH = 1,  // Routes synthParBuf through idle Chorus diffuser port
  FEEDBACK  = 2   // Routes fbOutBuf through idle Chorus diffuser port
};

// 4-bit Voice Masks shared by Vibrato (CC 29) & Capo (CC 36 bits 0..3)
namespace VoiceMaskBits {
  static constexpr uint8_t WH  = 0x01u;
  static constexpr uint8_t HR  = 0x02u;
  static constexpr uint8_t CH  = 0x04u;
  static constexpr uint8_t FB  = 0x08u;
  static constexpr uint8_t ALL = 0x0Fu;
}

// 7-bit Pitch Hub, Dry Band & Expression Wah mask stored in FxRoutingState::hubFlags (CC 31)
namespace HubCouplingFlags {
  static constexpr uint8_t WH_LOCK_BENDER   = 0x01u; // bit 0: Lock w1Buf bend (pedal bends HR)
  static constexpr uint8_t HR_DECOUPLE_BEND = 0x02u; // bit 1: Harmony ignores Whammy bends
  static constexpr uint8_t CH_DECOUPLE_BEND = 0x04u; // bit 2: Chorus ignores Whammy bends
  static constexpr uint8_t FB_DECOUPLE_BEND = 0x08u; // bit 3: Feedback ignores Whammy bends
  static constexpr uint8_t DRY_BAND_SHIFT   = 4u;    // bits 4..5: Latency-aligned Dry DualBandMode (0..2)
  static constexpr uint8_t DRY_BAND_MASK    = 0x30u;
  static constexpr uint8_t EXP_WAH_FILTER   = 0x40u; // bit 6: Expression treadle modulates Synth SVF & Pad LPF
  static constexpr uint8_t VALID_MASK       = 0x7Fu;
}

// 7-bit Extended Zero-Latency Mode Flags stored in FxRoutingState::extFlags (CC 33)
namespace ExtRoutingFlags {
  static constexpr uint8_t HR_CONTRARY_BEND      = 0x01u; // bit 0: Harmony bends opposite Whammy (1 / pureBend)
  static constexpr uint8_t CH_CONTRARY_BEND      = 0x02u; // bit 1: Chorus bends opposite Whammy (1 / pureBend)
  static constexpr uint8_t PAD_DIRECT_LPF        = 0x04u; // bit 2: Pad skips 1024-smp diffuser (tight analog LPF)
  static constexpr uint8_t PAD_CONTINUOUS_FILTER = 0x08u; // bit 3: Pad skips swell env (continuous tone filter)
  static constexpr uint8_t FB_CONTRARY_BEND      = 0x10u; // bit 4: Feedback bends opposite Whammy (1 / pureBend)
  static constexpr uint8_t SWELL_PRE_LIMITER     = 0x20u; // bit 5: Post-Mix Swell applies before C2 soft-limiter
  static constexpr uint8_t SECONDARY_PHASE_INV   = 0x40u; // bit 6: Polarity invert on backing/parallel buses (w2/w3/synPar)
  static constexpr uint8_t VALID_MASK            = 0x7Fu;
}

// 7-bit Signal-Path Flags stored in FxRoutingState::pathFlags (CC 34)
namespace SignalPathFlags {
  static constexpr uint8_t CH_BAND_SHIFT   = 0u;    // bits 0..1: Chorus VoiceBandMode (0..2)
  static constexpr uint8_t CH_BAND_MASK    = 0x03u;
  static constexpr uint8_t FB_BAND_SHIFT   = 2u;    // bits 2..3: Feedback VoiceBandMode (0..2)
  static constexpr uint8_t FB_BAND_MASK    = 0x0Cu;
  static constexpr uint8_t SPLIT_SHIFT     = 4u;    // bits 4..5: CrossoverSplitMode (0..3)
  static constexpr uint8_t SPLIT_MASK      = 0x30u;
  static constexpr uint8_t ENV_POST_FREEZE = 0x40u; // bit 6: Sidechain envBuf tracks post-Freeze delayIn
  static constexpr uint8_t VALID_MASK      = 0x7Fu;
}

// 7-bit Band & Envelope Flags stored in FxRoutingState::bandEnvFlags (CC 35)
namespace BandEnvFlags {
  static constexpr uint8_t HR_BAND_SHIFT        = 0u;    // bits 0..1: Harmony DualBandMode (0=Full, 1=Low, 2=High)
  static constexpr uint8_t HR_BAND_MASK         = 0x03u;
  static constexpr uint8_t WH_BAND_SHIFT        = 2u;    // bits 2..3: Whammy DualBandMode (0=Full, 1=Low, 2=High)
  static constexpr uint8_t WH_BAND_MASK         = 0x0Cu;
  static constexpr uint8_t SYNTH_MULTIBAND_HIGH = 0x10u; // bit 4: Serial & Post-WH/HR Synth shapes >250 Hz highBand only
  static constexpr uint8_t ENV_INCLUDE_DRONE    = 0x20u; // bit 5: Sidechain env tracks max(|in/delayIn|, |fzOutBuf|)
  static constexpr uint8_t SYNTH_INV_ENV        = 0x40u; // bit 6: Reverse auto-wah (1 - activeEnv) into Synth SVF
  static constexpr uint8_t VALID_MASK           = 0x7Fu;
}

// 7-bit Advanced Voice Mask, Polarity & Capture Flags stored in FxRoutingState::advFlags (CC 36)
// Note: CAPO_MASK bits 0..3 encode 0 (or 15) as ALL (0x0F) so factory default CC 36 == 0!
namespace AdvRoutingFlags {
  static constexpr uint8_t CAPO_MASK_BITS    = 0x0Fu; // bits 0..3: 4-bit Capo voice mask (0 or 15 = ALL)
  static constexpr uint8_t AMBIENT_PHASE_INV = 0x10u; // bit 4: Polarity invert on ambient buses (PD / FZ / FB)
  static constexpr uint8_t WH_CONTRARY_BEND  = 0x20u; // bit 5: Whammy w1Buf bends opposite (1 / pureBend)
  static constexpr uint8_t WET_ONLY_CAPTURE  = 0x40u; // bit 6: Exclude dryBuf from FULL_MIX_DRONE & POST_MIX Pad
  static constexpr uint8_t VALID_MASK        = 0x7Fu;
}

// 7-bit Modulation, Sidechain, Diffuser Share & Dry Phase Flags in FxRoutingState::modFlags (CC 37)
namespace ModRoutingFlags {
  static constexpr uint8_t ENV_HIGH_BAND_ONLY = 0x01u; // bit 0: Sidechain env tracks >250 Hz highBand only
  static constexpr uint8_t VIB_FILTER_MOD     = 0x02u; // bit 1: Vibrato LFO modulates Synth SVF & Pad LPF
  static constexpr uint8_t VIB_ANTI_PHASE     = 0x04u; // bit 2: Anti-phase Vibrato (2 - vibFactor) on HR & CH
  static constexpr uint8_t PAD_SELF_DUCK      = 0x08u; // bit 3: Self-ducking Pad branch (1 - padEnv) when Local
  static constexpr uint8_t DIFF_SHARE_SHIFT   = 4u;    // bits 4..5: DiffuserShareMode (0=Off, 1=ParSY, 2=FB)
  static constexpr uint8_t DIFF_SHARE_MASK    = 0x30u;
  static constexpr uint8_t DRY_PHASE_INV      = 0x40u; // bit 6: Polarity invert on latency-aligned dryBuf (-g_dry)
  static constexpr uint8_t VALID_MASK         = 0x7Fu;
}

// BLE-MIDI & USB-MIDI CC numbers reserved for Modular FX Routing (13 CCs)
namespace RoutingMidiCC {
  static constexpr uint8_t SWELL_POS      = 20;
  static constexpr uint8_t FREEZE_MODE    = 21;
  static constexpr uint8_t SYNTH_POS      = 22;
  static constexpr uint8_t PAD_ROUTE      = 23;
  static constexpr uint8_t VIB_TARGET     = 29;
  static constexpr uint8_t CHORUS_OUT     = 30;
  static constexpr uint8_t HUB_FLAGS      = 31;
  static constexpr uint8_t FEEDBACK_SRC   = 32;
  static constexpr uint8_t EXT_FLAGS      = 33;
  static constexpr uint8_t PATH_FLAGS     = 34;
  static constexpr uint8_t BAND_ENV_FLAGS = 35;
  static constexpr uint8_t ADV_FLAGS      = 36;
  static constexpr uint8_t MOD_FLAGS      = 37;
}

// Fixed 16-byte POD struct embedded inside DSPCoreState
struct FxRoutingState {
  uint8_t swellPos;      // SwellPosition (0..10)
  uint8_t freezeMode;    // FreezeRouteMode (0..10)
  uint8_t synthPos;      // SynthPosition (0..16)
  uint8_t padSource;     // PadSourceTap (0..7)
  uint8_t padEnvScope;   // PadEnvScope (0..1)
  uint8_t vibMask;       // VoiceMaskBits (1..15; 0 treated as WH=0x01)
  uint8_t chorusOut;     // ChorusOutputMode (0..1)
  uint8_t fbSource;      // FeedbackSourceTap (0..7)
  uint8_t hubFlags;      // HubCouplingFlags 7-bit mask (CC 31)
  uint8_t extFlags;      // ExtRoutingFlags 7-bit mask (CC 33)
  uint8_t pathFlags;     // SignalPathFlags 7-bit mask (CC 34)
  uint8_t bandEnvFlags;  // BandEnvFlags 7-bit mask (CC 35)
  uint8_t advFlags;      // AdvRoutingFlags 7-bit mask (CC 36; bits 0..3 == 0 means ALL)
  uint8_t modFlags;      // ModRoutingFlags 7-bit mask (CC 37; uses former reserved[0])
  uint8_t reserved[2];   // Must be 0
};

static_assert(sizeof(FxRoutingState) == 16,
              "FxRoutingState must be exactly 16 bytes to preserve DSPCoreState 64-byte alignment");
static_assert(std::is_trivially_copyable<FxRoutingState>::value,
              "FxRoutingState must be trivially copyable for double-buffered DSPCoreState");

inline FxRoutingState makeDefaultFxRouting() {
  FxRoutingState r = {0, 0, 0, 0, 0, VoiceMaskBits::WH, 0, 0, 0, 0, 0, 0, 0, 0, {0, 0}};
  return r;
}

inline uint8_t sanitizeVibratoMask(uint8_t raw) {
  const uint8_t m = static_cast<uint8_t>(raw & VoiceMaskBits::ALL);
  return (m == 0u) ? VoiceMaskBits::WH : m;
}

inline uint8_t sanitizeHubFlags(uint8_t flags) {
  uint8_t f = static_cast<uint8_t>(flags & HubCouplingFlags::VALID_MASK);
  if (((f & HubCouplingFlags::DRY_BAND_MASK) >> HubCouplingFlags::DRY_BAND_SHIFT) == 0x03u) {
    f = static_cast<uint8_t>(f & ~HubCouplingFlags::DRY_BAND_MASK);
  }
  return f;
}

inline uint8_t sanitizeExtFlags(uint8_t flags) {
  return static_cast<uint8_t>(flags & ExtRoutingFlags::VALID_MASK);
}

inline uint8_t sanitizePathFlags(uint8_t flags) {
  uint8_t f = static_cast<uint8_t>(flags & SignalPathFlags::VALID_MASK);
  if ((f & SignalPathFlags::CH_BAND_MASK) == 0x03u) {
    f = static_cast<uint8_t>(f & ~SignalPathFlags::CH_BAND_MASK);
  }
  if (((f & SignalPathFlags::FB_BAND_MASK) >> SignalPathFlags::FB_BAND_SHIFT) == 0x03u) {
    f = static_cast<uint8_t>(f & ~SignalPathFlags::FB_BAND_MASK);
  }
  return f;
}

inline uint8_t sanitizeBandEnvFlags(uint8_t flags) {
  uint8_t f = static_cast<uint8_t>(flags & BandEnvFlags::VALID_MASK);
  if ((f & BandEnvFlags::HR_BAND_MASK) == 0x03u) {
    f = static_cast<uint8_t>(f & ~BandEnvFlags::HR_BAND_MASK);
  }
  if (((f & BandEnvFlags::WH_BAND_MASK) >> BandEnvFlags::WH_BAND_SHIFT) == 0x03u) {
    f = static_cast<uint8_t>(f & ~BandEnvFlags::WH_BAND_MASK);
  }
  return f;
}

inline uint8_t sanitizeAdvFlags(uint8_t flags) {
  uint8_t f = static_cast<uint8_t>(flags & AdvRoutingFlags::VALID_MASK);
  if ((f & AdvRoutingFlags::CAPO_MASK_BITS) == VoiceMaskBits::ALL) {
    f = static_cast<uint8_t>(f & ~AdvRoutingFlags::CAPO_MASK_BITS);
  }
  return f;
}

inline uint8_t sanitizeModFlags(uint8_t flags) {
  uint8_t f = static_cast<uint8_t>(flags & ModRoutingFlags::VALID_MASK);
  if (((f & ModRoutingFlags::DIFF_SHARE_MASK) >> ModRoutingFlags::DIFF_SHARE_SHIFT) == 0x03u) {
    f = static_cast<uint8_t>(f & ~ModRoutingFlags::DIFF_SHARE_MASK);
  }
  return f;
}

inline DualBandMode getDryBandMode(uint8_t hubFlags) {
  return static_cast<DualBandMode>(
      (sanitizeHubFlags(hubFlags) & HubCouplingFlags::DRY_BAND_MASK) >> HubCouplingFlags::DRY_BAND_SHIFT);
}

inline uint8_t withDryBandMode(uint8_t hubFlags, DualBandMode mode) {
  const uint8_t m = (static_cast<uint8_t>(mode) <= 2u) ? static_cast<uint8_t>(mode) : 0u;
  return sanitizeHubFlags(static_cast<uint8_t>(
      (hubFlags & ~HubCouplingFlags::DRY_BAND_MASK) | (m << HubCouplingFlags::DRY_BAND_SHIFT)));
}

inline DiffuserShareMode getDiffuserShareMode(uint8_t modFlags) {
  return static_cast<DiffuserShareMode>(
      (sanitizeModFlags(modFlags) & ModRoutingFlags::DIFF_SHARE_MASK) >> ModRoutingFlags::DIFF_SHARE_SHIFT);
}

inline uint8_t withDiffuserShareMode(uint8_t modFlags, DiffuserShareMode mode) {
  const uint8_t m = (static_cast<uint8_t>(mode) <= 2u) ? static_cast<uint8_t>(mode) : 0u;
  return sanitizeModFlags(static_cast<uint8_t>(
      (modFlags & ~ModRoutingFlags::DIFF_SHARE_MASK) | (m << ModRoutingFlags::DIFF_SHARE_SHIFT)));
}

inline uint8_t getCapoMask(uint8_t advFlags) {
  const uint8_t raw = static_cast<uint8_t>(advFlags & AdvRoutingFlags::CAPO_MASK_BITS);
  return (raw == 0u) ? VoiceMaskBits::ALL : raw;
}

inline uint8_t withCapoMask(uint8_t advFlags, uint8_t mask) {
  uint8_t m = static_cast<uint8_t>(mask & VoiceMaskBits::ALL);
  if (m == 0u || m == VoiceMaskBits::ALL) m = 0u;
  const uint8_t base = static_cast<uint8_t>(sanitizeAdvFlags(advFlags) & ~AdvRoutingFlags::CAPO_MASK_BITS);
  return sanitizeAdvFlags(static_cast<uint8_t>(base | m));
}

inline VoiceBandMode getChorusBandMode(uint8_t pathFlags) {
  return static_cast<VoiceBandMode>(sanitizePathFlags(pathFlags) & SignalPathFlags::CH_BAND_MASK);
}

inline VoiceBandMode getFeedbackBandMode(uint8_t pathFlags) {
  return static_cast<VoiceBandMode>(
      (sanitizePathFlags(pathFlags) & SignalPathFlags::FB_BAND_MASK) >> SignalPathFlags::FB_BAND_SHIFT);
}

inline CrossoverSplitMode getCrossoverSplitMode(uint8_t pathFlags) {
  return static_cast<CrossoverSplitMode>(
      (sanitizePathFlags(pathFlags) & SignalPathFlags::SPLIT_MASK) >> SignalPathFlags::SPLIT_SHIFT);
}

inline DualBandMode getHarmonyBandMode(uint8_t bandEnvFlags) {
  return static_cast<DualBandMode>(sanitizeBandEnvFlags(bandEnvFlags) & BandEnvFlags::HR_BAND_MASK);
}

inline DualBandMode getWhammyBandMode(uint8_t bandEnvFlags) {
  return static_cast<DualBandMode>(
      (sanitizeBandEnvFlags(bandEnvFlags) & BandEnvFlags::WH_BAND_MASK) >> BandEnvFlags::WH_BAND_SHIFT);
}

inline uint8_t withChorusBandMode(uint8_t pathFlags, VoiceBandMode mode) {
  const uint8_t m = (static_cast<uint8_t>(mode) <= 2u) ? static_cast<uint8_t>(mode) : 0u;
  return sanitizePathFlags(static_cast<uint8_t>((pathFlags & ~SignalPathFlags::CH_BAND_MASK) | m));
}

inline uint8_t withFeedbackBandMode(uint8_t pathFlags, VoiceBandMode mode) {
  const uint8_t m = (static_cast<uint8_t>(mode) <= 2u) ? static_cast<uint8_t>(mode) : 0u;
  return sanitizePathFlags(static_cast<uint8_t>(
      (pathFlags & ~SignalPathFlags::FB_BAND_MASK) | (m << SignalPathFlags::FB_BAND_SHIFT)));
}

inline uint8_t withCrossoverSplitMode(uint8_t pathFlags, CrossoverSplitMode mode) {
  const uint8_t m = static_cast<uint8_t>(mode) & 0x03u;
  return sanitizePathFlags(static_cast<uint8_t>(
      (pathFlags & ~SignalPathFlags::SPLIT_MASK) | (m << SignalPathFlags::SPLIT_SHIFT)));
}

inline uint8_t withHarmonyBandMode(uint8_t bandEnvFlags, DualBandMode mode) {
  const uint8_t m = (static_cast<uint8_t>(mode) <= 2u) ? static_cast<uint8_t>(mode) : 0u;
  return sanitizeBandEnvFlags(static_cast<uint8_t>((bandEnvFlags & ~BandEnvFlags::HR_BAND_MASK) | m));
}

inline uint8_t withWhammyBandMode(uint8_t bandEnvFlags, DualBandMode mode) {
  const uint8_t m = (static_cast<uint8_t>(mode) <= 2u) ? static_cast<uint8_t>(mode) : 0u;
  return sanitizeBandEnvFlags(static_cast<uint8_t>(
      (bandEnvFlags & ~BandEnvFlags::WH_BAND_MASK) | (m << BandEnvFlags::WH_BAND_SHIFT)));
}

inline void sanitizeFxRouting(FxRoutingState& r) {
  if (r.swellPos > static_cast<uint8_t>(SwellPosition::DRY_WET_XFADE)) {
    r.swellPos = static_cast<uint8_t>(SwellPosition::PRE_FX_INPUT);
  }
  if (r.freezeMode > static_cast<uint8_t>(FreezeRouteMode::WHAMMY_W1_DRONE)) {
    r.freezeMode = static_cast<uint8_t>(FreezeRouteMode::POST_SYNTH_SERIAL);
  }
  if (r.synthPos > static_cast<uint8_t>(SynthPosition::PARALLEL_HUB_SUBMIX)) {
    r.synthPos = static_cast<uint8_t>(SynthPosition::PRE_FREEZE);
  }
  if (r.padSource > static_cast<uint8_t>(PadSourceTap::PARALLEL_SYNTH)) {
    r.padSource = static_cast<uint8_t>(PadSourceTap::WHAMMY_W1);
  }
  if (r.padEnvScope > static_cast<uint8_t>(PadEnvScope::PAD_BRANCH_ONLY)) {
    r.padEnvScope = static_cast<uint8_t>(PadEnvScope::GLOBAL_INBUF);
  }
  r.vibMask = sanitizeVibratoMask(r.vibMask);
  if (r.chorusOut > static_cast<uint8_t>(ChorusOutputMode::DIRECT_MIXDOWN)) {
    r.chorusOut = static_cast<uint8_t>(ChorusOutputMode::SHARED_DIFFUSER);
  }
  if (r.fbSource > static_cast<uint8_t>(FeedbackSourceTap::PITCH_HUB_SUBMIX)) {
    r.fbSource = static_cast<uint8_t>(FeedbackSourceTap::PITCH_HUB);
  }
  r.hubFlags = sanitizeHubFlags(r.hubFlags);
  r.extFlags = sanitizeExtFlags(r.extFlags);
  r.pathFlags = sanitizePathFlags(r.pathFlags);
  r.bandEnvFlags = sanitizeBandEnvFlags(r.bandEnvFlags);
  r.advFlags = sanitizeAdvFlags(r.advFlags);
  r.modFlags = sanitizeModFlags(r.modFlags);
  r.reserved[0] = 0;
  r.reserved[1] = 0;
}

inline bool fxRoutingEquals(const FxRoutingState& a, const FxRoutingState& b) {
  return a.swellPos == b.swellPos &&
         a.freezeMode == b.freezeMode &&
         a.synthPos == b.synthPos &&
         a.padSource == b.padSource &&
         a.padEnvScope == b.padEnvScope &&
         sanitizeVibratoMask(a.vibMask) == sanitizeVibratoMask(b.vibMask) &&
         a.chorusOut == b.chorusOut &&
         a.fbSource == b.fbSource &&
         sanitizeHubFlags(a.hubFlags) == sanitizeHubFlags(b.hubFlags) &&
         sanitizeExtFlags(a.extFlags) == sanitizeExtFlags(b.extFlags) &&
         sanitizePathFlags(a.pathFlags) == sanitizePathFlags(b.pathFlags) &&
         sanitizeBandEnvFlags(a.bandEnvFlags) == sanitizeBandEnvFlags(b.bandEnvFlags) &&
         sanitizeAdvFlags(a.advFlags) == sanitizeAdvFlags(b.advFlags) &&
         sanitizeModFlags(a.modFlags) == sanitizeModFlags(b.modFlags);
}

// ----------------------------------------------------------------------------
// 7-bit BLE-MIDI CC Codecs (matches MultiFX Companion 13-CC protocol contract)
// ----------------------------------------------------------------------------

// CC 20 (11 uniform zones): 0=PRE_FX..10=DRY_WET_XFADE
inline SwellPosition decodeSwellPositionCC(uint8_t ccVal) {
  const uint8_t v = ccVal & 0x7Fu;
  uint8_t zone = static_cast<uint8_t>((static_cast<uint16_t>(v) * 11u) / 128u);
  if (zone > 10u) zone = 10u;
  return static_cast<SwellPosition>(zone);
}

inline uint8_t encodeSwellPositionCC(uint8_t pos) {
  static constexpr uint8_t kCenters[11] = {0, 17, 29, 40, 52, 64, 75, 87, 99, 110, 127};
  return kCenters[(pos <= 10u) ? pos : 0u];
}

// CC 21 (11 uniform zones): pot order PSY, SER(def), ADD, DRN, PHD, SHM, FBD, SYD, PDD, W1D, FMX
inline FreezeRouteMode decodeFreezeRouteCC(uint8_t ccVal) {
  static constexpr FreezeRouteMode kPotMap[11] = {
      FreezeRouteMode::PRE_SYNTH_SERIAL,
      FreezeRouteMode::POST_SYNTH_SERIAL,
      FreezeRouteMode::ADDITIVE_PRE_HUB,
      FreezeRouteMode::PARALLEL_DRONE,
      FreezeRouteMode::POST_HUB_DRONE,
      FreezeRouteMode::SHIMMER_SUBMIX_DRONE,
      FreezeRouteMode::FEEDBACK_DRONE,
      FreezeRouteMode::PAR_SYNTH_DRONE,
      FreezeRouteMode::PAD_DRONE,
      FreezeRouteMode::WHAMMY_W1_DRONE,
      FreezeRouteMode::FULL_MIX_DRONE};
  const uint8_t v = ccVal & 0x7Fu;
  uint8_t zone = static_cast<uint8_t>((static_cast<uint16_t>(v) * 11u) / 128u);
  if (zone > 10u) zone = 10u;
  return kPotMap[zone];
}

inline uint8_t encodeFreezeRouteCC(uint8_t mode) {
  static constexpr uint8_t kCenters[11] = {17, 0, 40, 52, 127, 29, 64, 75, 87, 99, 110};
  return kCenters[(mode <= 10u) ? mode : 0u];
}

// CC 22 (17 uniform zones): 0=PRE_FZ..16=PARALLEL_HUB_SUBMIX
inline SynthPosition decodeSynthPositionCC(uint8_t ccVal) {
  const uint8_t v = ccVal & 0x7Fu;
  uint8_t zone = static_cast<uint8_t>((static_cast<uint16_t>(v) * 17u) / 128u);
  if (zone > 16u) zone = 16u;
  return static_cast<SynthPosition>(zone);
}

inline uint8_t encodeSynthPositionCC(uint8_t pos) {
  static constexpr uint8_t kCenters[17] = {
      0, 11, 18, 26, 33, 41, 48, 56, 64, 71, 79, 86, 94, 101, 109, 116, 127};
  return kCenters[(pos <= 16u) ? pos : 0u];
}

// CC 23 (16 exact zones = 8 PadSourceTap x 2 PadEnvScope: v >> 3)
inline void decodePadRouteCC(uint8_t ccVal, uint8_t& outTap, uint8_t& outEnvScope) {
  const uint8_t zone = static_cast<uint8_t>((ccVal & 0x7Fu) >> 3);
  outTap = static_cast<uint8_t>(zone & 0x07u);
  outEnvScope = static_cast<uint8_t>((zone >> 3) & 0x01u);
}

inline uint8_t encodePadRouteCC(uint8_t tap, uint8_t envScope) {
  static constexpr uint8_t kCenters[16] = {
      0, 12, 20, 28, 36, 44, 52, 60, 68, 76, 84, 92, 100, 108, 116, 127};
  const uint8_t safeTap = (tap <= 7u) ? tap : 0u;
  const uint8_t safeEnv = (envScope == 1u) ? 1u : 0u;
  return kCenters[(safeEnv << 3) | safeTap];
}

// CC 29 (4-bit Vibrato Voice Mask: 0 or 1 = WH default, 2..15 = exact bitmask)
inline uint8_t decodeVibratoMaskCC(uint8_t ccVal) {
  return sanitizeVibratoMask(ccVal);
}

inline uint8_t encodeVibratoMaskCC(uint8_t mask) {
  const uint8_t m = sanitizeVibratoMask(mask);
  return (m == VoiceMaskBits::WH) ? 0u : m;
}

// CC 30 (2 zones): 0..63=SHARED_DIFFUSER, 64..127=DIRECT_MIXDOWN
inline ChorusOutputMode decodeChorusOutputCC(uint8_t ccVal) {
  return ((ccVal & 0x7Fu) >= 64u) ? ChorusOutputMode::DIRECT_MIXDOWN
                                  : ChorusOutputMode::SHARED_DIFFUSER;
}

inline uint8_t encodeChorusOutputCC(uint8_t mode) {
  return (mode == static_cast<uint8_t>(ChorusOutputMode::DIRECT_MIXDOWN)) ? 127 : 0;
}

// CC 31 (7-bit Pitch Hub Bend Coupling, Dry 250 Hz Band & Exp Wah flags)
inline uint8_t decodeHubFlagsCC(uint8_t ccVal) {
  return sanitizeHubFlags(ccVal);
}

inline uint8_t encodeHubFlagsCC(uint8_t flags) {
  return sanitizeHubFlags(flags);
}

// CC 32 (8 exact zones, 16 counts/zone: v >> 4): 0=HUB..7=PITCH_HUB_SUBMIX
inline FeedbackSourceTap decodeFeedbackSourceCC(uint8_t ccVal) {
  return static_cast<FeedbackSourceTap>((ccVal & 0x7Fu) >> 4);
}

inline uint8_t encodeFeedbackSourceCC(uint8_t src) {
  static constexpr uint8_t kCenters[8] = {0, 24, 40, 56, 72, 88, 104, 127};
  return kCenters[(src <= 7u) ? src : 0u];
}

// CC 33 (7-bit Extended Zero-Latency Mode flags)
inline uint8_t decodeExtFlagsCC(uint8_t ccVal) {
  return sanitizeExtFlags(ccVal);
}

inline uint8_t encodeExtFlagsCC(uint8_t flags) {
  return sanitizeExtFlags(flags);
}

// CC 34 (7-bit Signal-Path Band, Crossover Split & Envelope Sidechain flags)
inline uint8_t decodePathFlagsCC(uint8_t ccVal) {
  return sanitizePathFlags(ccVal);
}

inline uint8_t encodePathFlagsCC(uint8_t flags) {
  return sanitizePathFlags(flags);
}

// CC 35 (7-bit HR/WH Band, Multiband Synth, Drone Env & Inv Synth Env flags)
inline uint8_t decodeBandEnvFlagsCC(uint8_t ccVal) {
  return sanitizeBandEnvFlags(ccVal);
}

inline uint8_t encodeBandEnvFlagsCC(uint8_t flags) {
  return sanitizeBandEnvFlags(flags);
}

// CC 36 (7-bit 4-Bit Capo Mask, Ambient Phase Invert, WH Contrary Bend & Wet-Only Capture)
inline uint8_t decodeAdvFlagsCC(uint8_t ccVal) {
  return sanitizeAdvFlags(ccVal);
}

inline uint8_t encodeAdvFlagsCC(uint8_t flags) {
  return sanitizeAdvFlags(flags);
}

// CC 37 (7-bit High-Band Env, Vib Filter LFO, Anti-Phase Vib, Pad Self-Duck, Diffuser Share & Dry Phase)
inline uint8_t decodeModFlagsCC(uint8_t ccVal) {
  return sanitizeModFlags(ccVal);
}

inline uint8_t encodeModFlagsCC(uint8_t flags) {
  return sanitizeModFlags(flags);
}

// ----------------------------------------------------------------------------
// Linearized 10-Effect Chain Order & Hardware CHAIN EDIT Helpers
// ----------------------------------------------------------------------------

inline int buildLinearChainOrder(const FxRoutingState& raw, int outOrder[10]) {
  FxRoutingState r = raw;
  sanitizeFxRouting(r);
  const bool syPreHub =
      (r.synthPos == static_cast<uint8_t>(SynthPosition::PRE_FREEZE)) ||
      (r.synthPos == static_cast<uint8_t>(SynthPosition::POST_FREEZE));
  const bool fzIsDrone =
      (r.freezeMode == static_cast<uint8_t>(FreezeRouteMode::PARALLEL_DRONE)) ||
      (r.freezeMode == static_cast<uint8_t>(FreezeRouteMode::POST_HUB_DRONE)) ||
      (r.freezeMode == static_cast<uint8_t>(FreezeRouteMode::FULL_MIX_DRONE)) ||
      (r.freezeMode == static_cast<uint8_t>(FreezeRouteMode::SHIMMER_SUBMIX_DRONE)) ||
      (r.freezeMode == static_cast<uint8_t>(FreezeRouteMode::FEEDBACK_DRONE)) ||
      (r.freezeMode == static_cast<uint8_t>(FreezeRouteMode::PAR_SYNTH_DRONE)) ||
      (r.freezeMode == static_cast<uint8_t>(FreezeRouteMode::PAD_DRONE)) ||
      (r.freezeMode == static_cast<uint8_t>(FreezeRouteMode::WHAMMY_W1_DRONE));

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
    if (r.freezeMode == static_cast<uint8_t>(FreezeRouteMode::POST_SYNTH_SERIAL) ||
        r.freezeMode == static_cast<uint8_t>(FreezeRouteMode::ADDITIVE_PRE_HUB)) {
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
  if (r.synthPos == static_cast<uint8_t>(SynthPosition::POST_WHAMMY_VOICE) ||
      r.synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_WHAMMY)) {
    outOrder[co++] = 5;
  }
  if (r.fbSource == static_cast<uint8_t>(FeedbackSourceTap::WHAMMY_W1)) {
    outOrder[co++] = 2;
  }
  if (r.swellPos == static_cast<uint8_t>(SwellPosition::SECONDARY_VOICES) ||
      r.swellPos == static_cast<uint8_t>(SwellPosition::SECONDARY_DUCK)) {
    outOrder[co++] = 8;
  }

  // Parallel Hub Voices
  outOrder[co++] = 7; // CH
  if (r.synthPos == static_cast<uint8_t>(SynthPosition::POST_CHORUS_VOICE) ||
      r.synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_CHORUS)) {
    outOrder[co++] = 5;
  }
  if (r.fbSource == static_cast<uint8_t>(FeedbackSourceTap::CHORUS_W3)) {
    outOrder[co++] = 2;
  }
  outOrder[co++] = 3; // HR
  if (r.synthPos == static_cast<uint8_t>(SynthPosition::POST_HARMONY_VOICE) ||
      r.synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_HARMONY)) {
    outOrder[co++] = 5;
  }
  if (r.fbSource == static_cast<uint8_t>(FeedbackSourceTap::PITCH_HUB) ||
      r.fbSource == static_cast<uint8_t>(FeedbackSourceTap::HARMONY_W2) ||
      r.fbSource == static_cast<uint8_t>(FeedbackSourceTap::PITCH_HUB_SUBMIX)) {
    outOrder[co++] = 2;
  }
  if (r.synthPos == static_cast<uint8_t>(SynthPosition::POST_FEEDBACK) ||
      r.synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_FEEDBACK) ||
      r.synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_HUB_SUBMIX)) {
    outOrder[co++] = 5;
  }

  // Post-Hub / Bypass / Drone / Parallel / Master
  if (r.synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_DRY)) {
    outOrder[co++] = 5;
  }
  if (r.fbSource == static_cast<uint8_t>(FeedbackSourceTap::PARALLEL_SYNTH)) {
    outOrder[co++] = 2;
  }
  const bool pdPostDroneOrMix =
      (r.padSource == static_cast<uint8_t>(PadSourceTap::FREEZE_DRONE)) ||
      (r.padSource == static_cast<uint8_t>(PadSourceTap::POST_MIX)) ||
      (r.padSource == static_cast<uint8_t>(PadSourceTap::PARALLEL_SYNTH));
  if (!pdPostDroneOrMix) {
    outOrder[co++] = 6;
  }
  if (fzIsDrone) {
    outOrder[co++] = 1;
  }
  if (r.synthPos == static_cast<uint8_t>(SynthPosition::POST_FREEZE_DRONE) ||
      r.synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_DRONE)) {
    outOrder[co++] = 5;
  }
  if (pdPostDroneOrMix) {
    outOrder[co++] = 6;
  }
  if (r.synthPos == static_cast<uint8_t>(SynthPosition::POST_PAD) ||
      r.synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_PAD)) {
    outOrder[co++] = 5;
  }
  if (r.fbSource == static_cast<uint8_t>(FeedbackSourceTap::CLEAN_DRY) ||
      r.fbSource == static_cast<uint8_t>(FeedbackSourceTap::FREEZE_DRONE)) {
    outOrder[co++] = 2;
  }
  if (r.synthPos == static_cast<uint8_t>(SynthPosition::POST_MIX_MASTER)) {
    outOrder[co++] = 5;
  }
  if (r.swellPos == static_cast<uint8_t>(SwellPosition::POST_MIXDOWN) ||
      r.swellPos == static_cast<uint8_t>(SwellPosition::ALL_WET_BUSES) ||
      r.swellPos == static_cast<uint8_t>(SwellPosition::AMBIENT_DUCK) ||
      r.swellPos == static_cast<uint8_t>(SwellPosition::ALL_WET_DUCK) ||
      r.swellPos == static_cast<uint8_t>(SwellPosition::AMBIENT_ONLY) ||
      r.swellPos == static_cast<uint8_t>(SwellPosition::DRY_WET_XFADE)) {
    outOrder[co++] = 8;
  }
  return co;
}

static constexpr uint8_t kChainEditSlotCount = 10;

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

inline void formatVoiceMaskCode(uint8_t mask, char outBuf[8]) {
  static constexpr const char* kMaskNames[16] = {
      "ALL", "WH", "HR", "W+H", "CH", "W+C", "H+C", "WHC",
      "FB",  "W+F", "H+F", "WHF", "C+F", "WCF", "SEC", "ALL"};
  snprintf(outBuf, 8, "%s", kMaskNames[mask & 0x0Fu]);
}

inline void formatChainSlotValue(int slot, const FxRoutingState& raw, char outBuf[8]) {
  FxRoutingState r = raw;
  sanitizeFxRouting(r);
  const int s = (slot % 10 + 10) % 10;
  switch (s) {
    case 0: {
      static constexpr const char* kSw[11] = {
          "PRE", "PFZ", "PIT", "SEC", "MIX", "WET", "DCK", "HDK", "WDK", "AMB", "XFD"};
      snprintf(outBuf, 8, "%s", kSw[r.swellPos]);
      break;
    }
    case 1: {
      static constexpr const char* kSy[17] = {
          "PFZ", "AFZ", "PWH", "PHR", "PCH", "PDR",
          "DRY", "MIX", "WPR", "HPR", "PFB", "PPD",
          "CPR", "DPR", "FPR", "PPR", "HBM"};
      snprintf(outBuf, 8, "%s", kSy[r.synthPos]);
      break;
    }
    case 2: {
      static constexpr const char* kFz[11] = {
          "SER", "PSY", "DRN", "PHD", "FMX", "ADD", "SHM", "FBD", "SYD", "PDD", "W1D"};
      snprintf(outBuf, 8, "%s", kFz[r.freezeMode]);
      break;
    }
    case 3: {
      static constexpr const char* kTap[8] = {"W1", "DR", "H2", "FZ", "C3", "FB", "MX", "SY"};
      const bool cont = (r.extFlags & ExtRoutingFlags::PAD_CONTINUOUS_FILTER) != 0;
      const bool dir  = (r.extFlags & ExtRoutingFlags::PAD_DIRECT_LPF) != 0;
      const char sc = cont ? 'F' : (dir ? 'D' : ((r.padEnvScope == 1u) ? 'L' : 'G'));
      snprintf(outBuf, 8, "%s%c", kTap[r.padSource], sc);
      break;
    }
    case 4: {
      const bool fix = (r.hubFlags & HubCouplingFlags::FB_DECOUPLE_BEND) != 0;
      const bool inv = (r.extFlags & ExtRoutingFlags::FB_CONTRARY_BEND) != 0;
      static constexpr const char* kFbTap[8] = {"HB", "DR", "FZ", "WH", "HR", "CH", "SY", "SM"};
      const char m = fix ? 'F' : (inv ? 'I' : 'B');
      snprintf(outBuf, 8, "%s%c", kFbTap[r.fbSource], m);
      break;
    }
    case 5: {
      formatVoiceMaskCode(sanitizeVibratoMask(r.vibMask), outBuf);
      break;
    }
    case 6: {
      const bool dir = (r.chorusOut == 1u);
      const bool fix = (r.hubFlags & HubCouplingFlags::CH_DECOUPLE_BEND) != 0;
      const bool inv = (r.extFlags & ExtRoutingFlags::CH_CONTRARY_BEND) != 0;
      const char m = fix ? 'F' : (inv ? 'I' : 'B');
      snprintf(outBuf, 8, "%s%c", dir ? "DR" : "DF", m);
      break;
    }
    case 7: {
      const bool lck = (r.hubFlags & HubCouplingFlags::WH_LOCK_BENDER) != 0;
      const bool inv = (r.advFlags & AdvRoutingFlags::WH_CONTRARY_BEND) != 0;
      snprintf(outBuf, 8, "%s", lck ? "LCK" : (inv ? "INV" : "BND"));
      break;
    }
    case 8: {
      const bool fix = (r.hubFlags & HubCouplingFlags::HR_DECOUPLE_BEND) != 0;
      const bool inv = (r.extFlags & ExtRoutingFlags::HR_CONTRARY_BEND) != 0;
      snprintf(outBuf, 8, "%s", fix ? "FIX" : (inv ? "INV" : "BND"));
      break;
    }
    case 9:
    default: {
      formatVoiceMaskCode(getCapoMask(r.advFlags), outBuf);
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
      return static_cast<float>(r.swellPos) / 10.0f;
    case 1:
      return static_cast<float>(r.synthPos) / 16.0f;
    case 2: {
      static constexpr float kFzNorm[11] = {
          1.0f / 10.0f, 0.0f, 3.0f / 10.0f, 4.0f / 10.0f, 1.0f,
          2.0f / 10.0f, 5.0f / 10.0f, 6.0f / 10.0f, 7.0f / 10.0f, 8.0f / 10.0f, 9.0f / 10.0f};
      return kFzNorm[r.freezeMode];
    }
    case 3:
      return static_cast<float>((r.padEnvScope << 3) | r.padSource) / 15.0f;
    case 4: {
      const uint8_t fix = (r.hubFlags & HubCouplingFlags::FB_DECOUPLE_BEND) ? 8u : 0u;
      return static_cast<float>(fix + r.fbSource) / 15.0f;
    }
    case 5: {
      const uint8_t m = sanitizeVibratoMask(r.vibMask);
      return static_cast<float>(m - 1u) / 14.0f;
    }
    case 6: {
      const uint8_t dir = (r.chorusOut == 1u) ? 1u : 0u;
      const uint8_t bendMode = (r.hubFlags & HubCouplingFlags::CH_DECOUPLE_BEND)
          ? 2u
          : ((r.extFlags & ExtRoutingFlags::CH_CONTRARY_BEND) ? 1u : 0u);
      return static_cast<float>(bendMode * 2u + dir) / 5.0f;
    }
    case 7: {
      const uint8_t whMode = (r.hubFlags & HubCouplingFlags::WH_LOCK_BENDER)
          ? 2u
          : ((r.advFlags & AdvRoutingFlags::WH_CONTRARY_BEND) ? 1u : 0u);
      return static_cast<float>(whMode) / 2.0f;
    }
    case 8: {
      const uint8_t hrMode = (r.hubFlags & HubCouplingFlags::HR_DECOUPLE_BEND)
          ? 2u
          : ((r.extFlags & ExtRoutingFlags::HR_CONTRARY_BEND) ? 1u : 0u);
      return static_cast<float>(hrMode) / 2.0f;
    }
    case 9:
    default: {
      const uint8_t m = getCapoMask(r.advFlags);
      const uint8_t idx = (m == VoiceMaskBits::ALL) ? 0u : m;
      return static_cast<float>(idx) / 14.0f;
    }
  }
}

inline bool isChainSlotModified(int slot, const FxRoutingState& liveRaw, const FxRoutingState& draftRaw) {
  char liveStr[8] = {};
  char draftStr[8] = {};
  formatChainSlotValue(slot, liveRaw, liveStr);
  formatChainSlotValue(slot, draftRaw, draftStr);
  return strcmp(liveStr, draftStr) != 0;
}
