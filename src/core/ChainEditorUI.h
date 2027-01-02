#pragma once

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "RoutingConfig.h"

// ============================================================================
// ChainEditorUI.h — Full-Screen 320x170 Blueprint CHAIN EDIT State, Exact DSP-
// Matched Context-Aware Sub-Tab & Zone Filtering, Soft-Takeover Pickup Guard
// & 2D Layout Engine.
// ============================================================================

static constexpr uint8_t kMaxChainSubTabs = 8;
static constexpr uint8_t kMaxSubTabZones  = 18;

enum class PickupStatus : uint8_t {
  CAPTURED          = 0,
  LOCKED_TURN_LEFT  = 1,
  LOCKED_TURN_RIGHT = 2
};

struct PotPickupGuard {
  bool captured = false;
  bool hasBaseline = false;
  float targetNorm = 0.0f;
  float baselineNorm = 0.0f;
  float lastRawNorm = 0.0f;

  static constexpr float kCaptureWindow = 0.045f;

  inline void arm(float currentTargetNorm, float currentPotNorm = -1.0f) {
    targetNorm = (currentTargetNorm < 0.0f) ? 0.0f
               : (currentTargetNorm > 1.0f) ? 1.0f : currentTargetNorm;
    captured = false;
    if (currentPotNorm >= 0.0f && currentPotNorm <= 1.0f) {
      hasBaseline = true;
      baselineNorm = currentPotNorm;
      lastRawNorm = currentPotNorm;
      if (fabsf(currentPotNorm - targetNorm) <= kCaptureWindow) {
        captured = true;
      }
    } else {
      hasBaseline = false;
    }
  }

  inline bool update(float rawNorm) {
    const float clamped = (rawNorm < 0.0f) ? 0.0f : (rawNorm > 1.0f) ? 1.0f : rawNorm;
    if (!hasBaseline) {
      hasBaseline = true;
      baselineNorm = clamped;
      lastRawNorm = clamped;
      if (fabsf(clamped - targetNorm) <= kCaptureWindow) {
        captured = true;
      }
      return captured;
    }

    if (!captured) {
      const float prevDelta = lastRawNorm - targetNorm;
      const float currDelta = clamped - targetNorm;
      if (fabsf(currDelta) <= kCaptureWindow ||
          (prevDelta * currDelta <= 0.0f && fabsf(clamped - baselineNorm) > 0.01f)) {
        captured = true;
      }
    }

    lastRawNorm = clamped;
    if (captured) {
      targetNorm = clamped;
    }
    return captured;
  }

  inline PickupStatus status() const {
    if (captured) return PickupStatus::CAPTURED;
    if (!hasBaseline) return PickupStatus::LOCKED_TURN_RIGHT;
    return (lastRawNorm > targetNorm) ? PickupStatus::LOCKED_TURN_LEFT
                                      : PickupStatus::LOCKED_TURN_RIGHT;
  }
};

static constexpr uint8_t kAddTrayOrder[9] = {8, 5, 1, 4, 9, 3, 7, 2, 6};

enum class ChainSubTabKind : uint8_t {
  STATE = 0,
  SW_POS,
  SW_LIM,
  ENV_SRC,
  SY_POS,
  SY_PATH,
  EXP_WAH,
  FZ_POS,
  WET_CAP,
  PD_TAP,
  PD_MODE,
  PD_DUCK,
  FB_TAP,
  FB_BEND,
  FB_BAND,
  DIFF_SHARE,
  HR_BEND,
  HR_BAND,
  CH_OUT,
  CH_BEND,
  CH_BAND,
  CP_MASK,
  VB_MASK,
  VB_MOD,
  WH_BEND,
  WH_BAND,
  DRY_WAH,
  WH_SPLIT,
  WH_PHASE,
  EXIT_TARGET
};

struct ChainEditorSession {
  FxRoutingState liveRouting = makeDefaultFxRouting();
  FxRoutingState draftRouting = makeDefaultFxRouting();
  bool liveFxEnabled[10] = {true, false, false, false, false, false, false, false, false, false};
  bool draftFxEnabled[10] = {true, false, false, false, false, false, false, false, false, false};
  bool liveMonoPoly = false;
  bool draftMonoPoly = false;
  bool liveVolumeMode = false;
  float livePolyDry = 1.0f;
  float liveMonoDry = 1.0f;
  int liveMonoAlgo = 0;

  uint8_t cursorMode = 8;
  uint8_t subTabIdx = 1;
  bool exitToBle = false;
  PotPickupGuard pickup = {};

  inline void begin(const FxRoutingState& currentRouting,
                    const bool currentFx[10],
                    bool currentMonoPoly,
                    bool currentVolMode,
                    int initialMode,
                    float initialPotNorm = -1.0f,
                    float polyDryLevel = 1.0f,
                    float monoDryLevel = 1.0f,
                    int currentMonoAlgo = 0) {
    liveRouting = currentRouting;
    sanitizeFxRouting(liveRouting);
    draftRouting = liveRouting;
    for (int i = 0; i < 10; ++i) {
      liveFxEnabled[i] = currentFx[i];
      draftFxEnabled[i] = currentFx[i];
    }
    liveMonoPoly = currentMonoPoly;
    draftMonoPoly = currentMonoPoly;
    liveVolumeMode = currentVolMode;
    livePolyDry = polyDryLevel;
    liveMonoDry = monoDryLevel;
    liveMonoAlgo = currentMonoAlgo;
    exitToBle = false;
    const uint8_t m = static_cast<uint8_t>((initialMode >= 0 && initialMode < 10) ? initialMode : 0);
    selectEffect(m, initialPotNorm);
  }

  inline bool isEffectVisibleInDraft(int mode) const {
    if (mode < 0 || mode >= 10) return false;
    if (mode == 0) return draftFxEnabled[0] || draftMonoPoly;
    return draftFxEnabled[mode];
  }

  inline bool isEffectVisibleInLive(int mode) const {
    if (mode < 0 || mode >= 10) return false;
    if (mode == 0) return liveFxEnabled[0] || liveMonoPoly;
    return liveFxEnabled[mode];
  }

  inline bool isDryActiveInDraft() const {
    if (!isEffectVisibleInDraft(0)) return true;
    const float lvl = draftMonoPoly ? liveMonoDry : livePolyDry;
    return lvl > 0.005f;
  }

  static inline bool isFreezeDroneWire(uint8_t wireMode) {
    return wireMode == static_cast<uint8_t>(FreezeRouteMode::PARALLEL_DRONE) ||
           wireMode == static_cast<uint8_t>(FreezeRouteMode::POST_HUB_DRONE) ||
           wireMode == static_cast<uint8_t>(FreezeRouteMode::FULL_MIX_DRONE) ||
           wireMode == static_cast<uint8_t>(FreezeRouteMode::SHIMMER_SUBMIX_DRONE) ||
           wireMode == static_cast<uint8_t>(FreezeRouteMode::FEEDBACK_DRONE) ||
           wireMode == static_cast<uint8_t>(FreezeRouteMode::PAR_SYNTH_DRONE) ||
           wireMode == static_cast<uint8_t>(FreezeRouteMode::PAD_DRONE) ||
           wireMode == static_cast<uint8_t>(FreezeRouteMode::WHAMMY_W1_DRONE);
  }

  static inline bool isSynthParallelWire(uint8_t synthPos) {
    return synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_DRY) ||
           synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_WHAMMY) ||
           synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_HARMONY) ||
           synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_CHORUS) ||
           synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_DRONE) ||
           synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_FEEDBACK) ||
           synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_PAD) ||
           synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_HUB_SUBMIX);
  }

  inline bool draftFzIsDrone() const {
    return isEffectVisibleInDraft(1) && isFreezeDroneWire(draftRouting.freezeMode);
  }

  inline bool draftFzIsSerial() const {
    return isEffectVisibleInDraft(1) && !isFreezeDroneWire(draftRouting.freezeMode);
  }

  inline bool draftSyIsParallel() const {
    return isEffectVisibleInDraft(5) && isSynthParallelWire(draftRouting.synthPos);
  }

  // Feedback runs before synthParallelFb & synthParallelPad populate synthParBuf
  inline bool draftSyFeedsFeedback() const {
    return draftSyIsParallel() &&
           draftRouting.synthPos != static_cast<uint8_t>(SynthPosition::PARALLEL_FEEDBACK) &&
           draftRouting.synthPos != static_cast<uint8_t>(SynthPosition::PARALLEL_PAD);
  }

  // Pad & Idle Diffuser run before synthParallelPad populates synthParBuf
  inline bool draftSyFeedsPad() const {
    return draftSyIsParallel() &&
           draftRouting.synthPos != static_cast<uint8_t>(SynthPosition::PARALLEL_PAD);
  }

  inline bool draftSyCanUseIdleDiffuser() const {
    return draftSyIsParallel() &&
           draftRouting.synthPos != static_cast<uint8_t>(SynthPosition::PARALLEL_PAD);
  }

  inline bool draftSyIsPreHub() const {
    return isEffectVisibleInDraft(5) &&
           (draftRouting.synthPos == static_cast<uint8_t>(SynthPosition::PRE_FREEZE) ||
            draftRouting.synthPos == static_cast<uint8_t>(SynthPosition::POST_FREEZE));
  }

  inline bool draftSyReadsCustomEnv() const {
    if (!isEffectVisibleInDraft(5)) return false;
    const bool syPreFz =
        (draftRouting.synthPos == static_cast<uint8_t>(SynthPosition::PRE_FREEZE)) &&
        (draftRouting.freezeMode != static_cast<uint8_t>(FreezeRouteMode::PRE_SYNTH_SERIAL));
    const bool syMbHigh = (draftRouting.bandEnvFlags & BandEnvFlags::SYNTH_MULTIBAND_HIGH) != 0;
    return !(syPreFz && !syMbHigh);
  }

  inline bool draftHasSecondaryVoices() const {
    return isEffectVisibleInDraft(3) || isEffectVisibleInDraft(7);
  }

  // Only Drone Freeze feeds g_frz directly to mixdown (Serial Freeze enters Pitch Hub)
  inline bool draftHasAmbientBuses() const {
    return isEffectVisibleInDraft(6) || draftFzIsDrone() || isEffectVisibleInDraft(2);
  }

  // Feedback pitch/bend/Capo/Vibrato (fbPitchIn -> spd5 -> w5) is only consumed
  // when Feedback taps PITCH_HUB in Poly mode (!draftMonoPoly).
  inline bool draftShowFeedbackHubPitch() const {
    return (draftRouting.fbSource == static_cast<uint8_t>(FeedbackSourceTap::PITCH_HUB)) &&
           !draftMonoPoly;
  }

  inline bool draftFbUsesHubPitchTaps() const {
    return isEffectVisibleInDraft(2) && draftShowFeedbackHubPitch();
  }

  inline bool draftHasAnyHubCompanion() const {
    return isEffectVisibleInDraft(3) || isEffectVisibleInDraft(7) || draftFbUsesHubPitchTaps();
  }

  inline bool draftShowExpWah() const {
    return isEffectVisibleInDraft(5) || isEffectVisibleInDraft(6);
  }

  inline bool draftShowVibFilterMod() const {
    return isEffectVisibleInDraft(5) || isEffectVisibleInDraft(6);
  }

  inline bool draftShowWhLockBender() const {
    const bool expWahOn = (draftRouting.hubFlags & HubCouplingFlags::EXP_WAH_FILTER) != 0;
    return draftHasAnyHubCompanion() || (expWahOn && draftShowExpWah());
  }

  // Exact active postEnvBuf consumers in AudioPipeline.h
  inline bool draftHasEnvConsumer() const {
    const bool swReads = isEffectVisibleInDraft(8) &&
                         draftRouting.swellPos != static_cast<uint8_t>(SwellPosition::PRE_FX_INPUT);
    const bool syReads = draftSyReadsCustomEnv();
    const bool fbReads = isEffectVisibleInDraft(2);
    const bool pdReads = isEffectVisibleInDraft(6) &&
                         draftRouting.padEnvScope == 1u &&
                         ((draftRouting.extFlags & ExtRoutingFlags::PAD_CONTINUOUS_FILTER) == 0);
    return swReads || syReads || fbReads || pdReads;
  }

  inline bool draftChorusDiffuserIdle() const {
    return !isEffectVisibleInDraft(7) ||
           draftRouting.chorusOut == static_cast<uint8_t>(ChorusOutputMode::DIRECT_MIXDOWN);
  }

  // Exact 250 Hz Crossover Split consumers in AudioPipeline.h
  inline bool draftHasSplitHighConsumer() const {
    return (isEffectVisibleInDraft(5) &&
            draftRouting.synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_DRY)) ||
           (isEffectVisibleInDraft(2) &&
            draftRouting.fbSource == static_cast<uint8_t>(FeedbackSourceTap::CLEAN_DRY));
  }

  inline bool draftHasSplitLowConsumer() const {
    return (isEffectVisibleInDraft(1) &&
            draftRouting.freezeMode == static_cast<uint8_t>(FreezeRouteMode::PARALLEL_DRONE)) ||
           (isEffectVisibleInDraft(6) &&
            (draftRouting.padSource == static_cast<uint8_t>(PadSourceTap::CLEAN_DRY) ||
             draftRouting.padSource == static_cast<uint8_t>(PadSourceTap::WHAMMY_W1)));
  }

  inline bool draftShowDryBand() const {
    const CrossoverSplitMode sp = getCrossoverSplitMode(draftRouting.pathFlags);
    const bool splitHigh = (sp == CrossoverSplitMode::HIGH_SYNTH_FB || sp == CrossoverSplitMode::DUAL_SPLIT);
    const bool splitLow  = (sp == CrossoverSplitMode::LOW_DRONE_PAD || sp == CrossoverSplitMode::DUAL_SPLIT);
    return isDryActiveInDraft() ||
           (isEffectVisibleInDraft(6) &&
            draftRouting.padSource == static_cast<uint8_t>(PadSourceTap::CLEAN_DRY) &&
            !splitLow) ||
           (isEffectVisibleInDraft(2) &&
            draftRouting.fbSource == static_cast<uint8_t>(FeedbackSourceTap::CLEAN_DRY) &&
            !splitHigh) ||
           (isEffectVisibleInDraft(5) &&
            draftRouting.synthPos == static_cast<uint8_t>(SynthPosition::PARALLEL_DRY) &&
            !splitHigh);
  }

  inline bool draftShowVibAntiPhase() const {
    const uint8_t vm = sanitizeVibratoMask(draftRouting.vibMask);
    return (isEffectVisibleInDraft(3) && (vm & VoiceMaskBits::HR) != 0) ||
           (isEffectVisibleInDraft(7) && (vm & VoiceMaskBits::CH) != 0);
  }

  inline bool hasFxStateChanges() const {
    if (draftMonoPoly != liveMonoPoly) return true;
    for (int i = 0; i < 10; ++i) {
      if (draftFxEnabled[i] != liveFxEnabled[i]) return true;
    }
    return false;
  }

  inline bool isDirty() const {
    return !fxRoutingEquals(liveRouting, draftRouting) || hasFxStateChanges();
  }

  inline uint8_t stagedChangeCount() const {
    uint8_t cnt = 0;
    for (uint8_t m = 0; m < 10u; ++m) {
      if (isModeModified(m)) ++cnt;
    }
    return cnt;
  }

  // Raw full protocol catalog of sub-tabs for a mode (max 7 tabs per mode)
  static inline uint8_t getSubTabsForMode(uint8_t mode, ChainSubTabKind outTabs[kMaxChainSubTabs]) {
    uint8_t n = 0;
    outTabs[n++] = ChainSubTabKind::STATE;
    switch (mode % 10) {
      case 0: // 7 tabs
        outTabs[n++] = ChainSubTabKind::WH_BEND;
        outTabs[n++] = ChainSubTabKind::WH_BAND;
        outTabs[n++] = ChainSubTabKind::DRY_WAH;
        outTabs[n++] = ChainSubTabKind::WH_SPLIT;
        outTabs[n++] = ChainSubTabKind::WH_PHASE;
        break;
      case 1: // 5 tabs
        outTabs[n++] = ChainSubTabKind::FZ_POS;
        outTabs[n++] = ChainSubTabKind::WET_CAP;
        outTabs[n++] = ChainSubTabKind::ENV_SRC;
        break;
      case 2: // 6 tabs
        outTabs[n++] = ChainSubTabKind::FB_TAP;
        outTabs[n++] = ChainSubTabKind::FB_BEND;
        outTabs[n++] = ChainSubTabKind::FB_BAND;
        outTabs[n++] = ChainSubTabKind::DIFF_SHARE;
        break;
      case 3: // 4 tabs
        outTabs[n++] = ChainSubTabKind::HR_BEND;
        outTabs[n++] = ChainSubTabKind::HR_BAND;
        break;
      case 4: // 3 tabs
        outTabs[n++] = ChainSubTabKind::CP_MASK;
        break;
      case 5: // 7 tabs (includes conditional DIF for Par SY)
        outTabs[n++] = ChainSubTabKind::SY_POS;
        outTabs[n++] = ChainSubTabKind::SY_PATH;
        outTabs[n++] = ChainSubTabKind::EXP_WAH;
        outTabs[n++] = ChainSubTabKind::DIFF_SHARE;
        outTabs[n++] = ChainSubTabKind::ENV_SRC;
        break;
      case 6: // 6 tabs (includes WAH for Pad LPF)
        outTabs[n++] = ChainSubTabKind::PD_TAP;
        outTabs[n++] = ChainSubTabKind::PD_MODE;
        outTabs[n++] = ChainSubTabKind::PD_DUCK;
        outTabs[n++] = ChainSubTabKind::EXP_WAH;
        break;
      case 7: // 6 tabs (includes conditional DIF when Chorus is Direct)
        outTabs[n++] = ChainSubTabKind::CH_OUT;
        outTabs[n++] = ChainSubTabKind::DIFF_SHARE;
        outTabs[n++] = ChainSubTabKind::CH_BEND;
        outTabs[n++] = ChainSubTabKind::CH_BAND;
        break;
      case 8: // 5 tabs
        outTabs[n++] = ChainSubTabKind::SW_POS;
        outTabs[n++] = ChainSubTabKind::SW_LIM;
        outTabs[n++] = ChainSubTabKind::ENV_SRC;
        break;
      case 9: // 4 tabs
      default:
        outTabs[n++] = ChainSubTabKind::VB_MASK;
        outTabs[n++] = ChainSubTabKind::VB_MOD;
        break;
    }
    outTabs[n++] = ChainSubTabKind::EXIT_TARGET;
    return n;
  }

  inline bool isSubTabNonDefaultInDraft(ChainSubTabKind kind) const {
    if (kind == ChainSubTabKind::STATE || kind == ChainSubTabKind::EXIT_TARGET) return false;
    static const FxRoutingState kDef = makeDefaultFxRouting();
    static const bool kDefFx[10] = {true, false, false, false, false, false, false, false, false, false};
    return getZoneIndexForState(kind, draftRouting, draftFxEnabled, draftMonoPoly) !=
           getZoneIndexForState(kind, kDef, kDefFx, false);
  }

  inline bool isSubTabRelevantInDraft(uint8_t mode, ChainSubTabKind kind) const {
    if (kind == ChainSubTabKind::STATE || kind == ChainSubTabKind::EXIT_TARGET) {
      return true;
    }
    if (isSubTabModified(kind) || isSubTabNonDefaultInDraft(kind)) {
      return true;
    }

    const bool fbOn = isEffectVisibleInDraft(2);
    const uint8_t m = static_cast<uint8_t>(mode % 10);

    switch (kind) {
      case ChainSubTabKind::WH_BAND:
        return !draftMonoPoly;
      case ChainSubTabKind::DRY_WAH:
        return draftShowDryBand() || draftShowExpWah();
      case ChainSubTabKind::WH_SPLIT:
        return draftHasSplitHighConsumer() || draftHasSplitLowConsumer();
      case ChainSubTabKind::WH_PHASE:
        return draftHasSecondaryVoices() || draftSyIsParallel() ||
               draftHasAmbientBuses() || isDryActiveInDraft();
      case ChainSubTabKind::WET_CAP:
        return (draftRouting.freezeMode == static_cast<uint8_t>(FreezeRouteMode::FULL_MIX_DRONE)) &&
               isDryActiveInDraft();
      case ChainSubTabKind::ENV_SRC:
        if (m == 8u) {
          return draftRouting.swellPos != static_cast<uint8_t>(SwellPosition::PRE_FX_INPUT);
        }
        if (m == 5u) {
          return draftSyReadsCustomEnv();
        }
        if (m == 1u) {
          return draftHasEnvConsumer();
        }
        return true;
      case ChainSubTabKind::FB_BEND:
      case ChainSubTabKind::FB_BAND:
        return draftShowFeedbackHubPitch();
      case ChainSubTabKind::DIFF_SHARE:
        if (m == 5u) {
          return draftChorusDiffuserIdle() && draftSyCanUseIdleDiffuser();
        }
        return draftChorusDiffuserIdle() && (fbOn || draftSyCanUseIdleDiffuser());
      case ChainSubTabKind::CP_MASK:
      case ChainSubTabKind::VB_MASK:
        return draftHasAnyHubCompanion();
      case ChainSubTabKind::PD_DUCK: {
        const bool showSelfDuck =
            (draftRouting.padEnvScope == 1u) &&
            ((draftRouting.extFlags & ExtRoutingFlags::PAD_CONTINUOUS_FILTER) == 0);
        const bool showWetCap =
            (draftRouting.padSource == static_cast<uint8_t>(PadSourceTap::POST_MIX)) &&
            isDryActiveInDraft();
        return showSelfDuck || showWetCap;
      }
      case ChainSubTabKind::SW_LIM:
        return draftRouting.swellPos == static_cast<uint8_t>(SwellPosition::POST_MIXDOWN);
      case ChainSubTabKind::VB_MOD:
        return draftShowVibFilterMod() || draftShowVibAntiPhase();
      default:
        return true;
    }
  }

  inline uint8_t getVisibleSubTabsForMode(uint8_t mode, ChainSubTabKind outTabs[kMaxChainSubTabs]) const {
    ChainSubTabKind rawTabs[kMaxChainSubTabs] = {};
    const uint8_t rawCount = getSubTabsForMode(mode, rawTabs);
    uint8_t n = 0;
    for (uint8_t i = 0; i < rawCount; ++i) {
      if (isSubTabRelevantInDraft(mode, rawTabs[i])) {
        outTabs[n++] = rawTabs[i];
      }
    }
    return n;
  }

  inline bool isRawZoneAvailableInDraft(ChainSubTabKind kind, uint8_t rawZone) const {
    const bool fzOn = isEffectVisibleInDraft(1);
    const bool fbOn = isEffectVisibleInDraft(2);
    const bool hrOn = isEffectVisibleInDraft(3);
    const bool pdOn = isEffectVisibleInDraft(6);
    const bool chOn = isEffectVisibleInDraft(7);

    switch (kind) {
      case ChainSubTabKind::WH_BEND:
        if (rawZone == 2u) return draftShowWhLockBender();
        return true;
      case ChainSubTabKind::DRY_WAH: {
        const bool hasDry = draftShowDryBand();
        const bool hasWah = draftShowExpWah();
        const uint8_t db = static_cast<uint8_t>(rawZone % 3u);
        const bool wahOn = (rawZone >= 3u);
        if (db != 0u && !hasDry) return false;
        if (wahOn && !hasWah) return false;
        return hasDry || hasWah || rawZone == 0u;
      }
      case ChainSubTabKind::WH_SPLIT:
        if (rawZone == 1u) return draftHasSplitHighConsumer();
        if (rawZone == 2u) return draftHasSplitLowConsumer();
        if (rawZone == 3u) return draftHasSplitHighConsumer() && draftHasSplitLowConsumer();
        return true;
      case ChainSubTabKind::WH_PHASE: {
        const bool hasSec = draftHasSecondaryVoices() || draftSyIsParallel();
        const bool hasAmb = draftHasAmbientBuses();
        const bool hasDry = isDryActiveInDraft();
        if ((rawZone & 1u) && !hasSec) return false;
        if ((rawZone & 2u) && !hasAmb) return false;
        if ((rawZone & 4u) && !hasDry) return false;
        return true;
      }
      case ChainSubTabKind::FZ_POS: {
        const FreezeRouteMode m = static_cast<FreezeRouteMode>(potZoneToFreezeMode(rawZone));
        switch (m) {
          case FreezeRouteMode::PRE_SYNTH_SERIAL:     return draftSyIsPreHub();
          case FreezeRouteMode::POST_HUB_DRONE:       return hrOn;
          case FreezeRouteMode::SHIMMER_SUBMIX_DRONE: return draftHasSecondaryVoices();
          case FreezeRouteMode::FEEDBACK_DRONE:       return fbOn;
          case FreezeRouteMode::PAR_SYNTH_DRONE:      return draftSyIsParallel();
          case FreezeRouteMode::PAD_DRONE:            return pdOn;
          default:                                    return true;
        }
      }
      case ChainSubTabKind::ENV_SRC:
        if ((rawZone & 1u) && !draftFzIsSerial()) return false;
        if ((rawZone & 2u) && !draftFzIsDrone()) return false;
        return true;
      case ChainSubTabKind::FB_TAP: {
        const FeedbackSourceTap tap = static_cast<FeedbackSourceTap>(rawZone);
        switch (tap) {
          case FeedbackSourceTap::FREEZE_DRONE:     return fzOn;
          case FeedbackSourceTap::HARMONY_W2:       return hrOn;
          case FeedbackSourceTap::CHORUS_W3:        return chOn;
          case FeedbackSourceTap::PARALLEL_SYNTH:   return draftSyFeedsFeedback();
          case FeedbackSourceTap::PITCH_HUB_SUBMIX: return draftHasSecondaryVoices();
          default:                                  return true;
        }
      }
      case ChainSubTabKind::DIFF_SHARE:
        if (rawZone == 1u) return draftSyCanUseIdleDiffuser();
        if (rawZone == 2u) return fbOn;
        return true;
      case ChainSubTabKind::CP_MASK: {
        const bool fbPitchOn = draftFbUsesHubPitchTaps();
        if (rawZone == 0u) return true;
        if ((rawZone & VoiceMaskBits::HR) && !hrOn) return false;
        if ((rawZone & VoiceMaskBits::CH) && !chOn) return false;
        if ((rawZone & VoiceMaskBits::FB) && !fbPitchOn) return false;
        return true;
      }
      case ChainSubTabKind::VB_MASK: {
        const bool fbPitchOn = draftFbUsesHubPitchTaps();
        const uint8_t mask = static_cast<uint8_t>(rawZone + 1u);
        if ((mask & VoiceMaskBits::HR) && !hrOn) return false;
        if ((mask & VoiceMaskBits::CH) && !chOn) return false;
        if ((mask & VoiceMaskBits::FB) && !fbPitchOn) return false;
        return true;
      }
      case ChainSubTabKind::VB_MOD:
        if ((rawZone & 1u) && !draftShowVibFilterMod()) return false;
        if ((rawZone & 2u) && !draftShowVibAntiPhase()) return false;
        return true;
      case ChainSubTabKind::SY_POS: {
        const SynthPosition pos = static_cast<SynthPosition>(rawZone);
        switch (pos) {
          case SynthPosition::POST_FREEZE:         return draftFzIsSerial();
          case SynthPosition::POST_HARMONY_VOICE:
          case SynthPosition::PARALLEL_HARMONY:    return hrOn;
          case SynthPosition::POST_CHORUS_VOICE:
          case SynthPosition::PARALLEL_CHORUS:     return chOn;
          case SynthPosition::POST_FREEZE_DRONE:
          case SynthPosition::PARALLEL_DRONE:      return draftFzIsDrone();
          case SynthPosition::POST_FEEDBACK:
          case SynthPosition::PARALLEL_FEEDBACK:   return fbOn;
          case SynthPosition::POST_PAD:
          case SynthPosition::PARALLEL_PAD:        return pdOn;
          case SynthPosition::PARALLEL_HUB_SUBMIX: return draftHasSecondaryVoices();
          default:                                 return true;
        }
      }
      case ChainSubTabKind::SY_PATH: {
        const uint8_t sy = draftRouting.synthPos;
        const bool showMb =
            sy == static_cast<uint8_t>(SynthPosition::PRE_FREEZE) ||
            sy == static_cast<uint8_t>(SynthPosition::POST_FREEZE) ||
            (sy == static_cast<uint8_t>(SynthPosition::POST_WHAMMY_VOICE) && !draftMonoPoly) ||
            (sy == static_cast<uint8_t>(SynthPosition::POST_HARMONY_VOICE) && hrOn);
        if ((rawZone & 1u) && !showMb) return false;
        return true;
      }
      case ChainSubTabKind::PD_TAP: {
        const PadSourceTap tap = static_cast<PadSourceTap>(rawZone);
        switch (tap) {
          case PadSourceTap::HARMONY_W2:     return hrOn;
          case PadSourceTap::FREEZE_DRONE:   return fzOn;
          case PadSourceTap::CHORUS_W3:      return chOn;
          case PadSourceTap::FEEDBACK_FB:    return fbOn;
          case PadSourceTap::PARALLEL_SYNTH: return draftSyFeedsPad();
          default:                           return true;
        }
      }
      case ChainSubTabKind::PD_MODE:
        if ((rawZone & 4u) && (rawZone & 1u)) return false;
        return true;
      case ChainSubTabKind::PD_DUCK: {
        const bool showSelfDuck =
            (draftRouting.padEnvScope == 1u) &&
            ((draftRouting.extFlags & ExtRoutingFlags::PAD_CONTINUOUS_FILTER) == 0);
        const bool showWetCap =
            (draftRouting.padSource == static_cast<uint8_t>(PadSourceTap::POST_MIX)) &&
            isDryActiveInDraft();
        if ((rawZone & 1u) && !showSelfDuck) return false;
        if ((rawZone & 2u) && !showWetCap) return false;
        return true;
      }
      case ChainSubTabKind::SW_POS: {
        const SwellPosition pos = static_cast<SwellPosition>(rawZone);
        switch (pos) {
          case SwellPosition::POST_FREEZE:      return draftFzIsSerial();
          case SwellPosition::SECONDARY_VOICES:
          case SwellPosition::SECONDARY_DUCK:   return draftHasSecondaryVoices();
          case SwellPosition::AMBIENT_DUCK:
          case SwellPosition::AMBIENT_ONLY:     return draftHasAmbientBuses();
          case SwellPosition::DRY_WET_XFADE:    return isDryActiveInDraft();
          default:                              return true;
        }
      }
      default:
        return true;
    }
  }

  inline uint8_t buildVisibleZones(ChainSubTabKind kind, uint8_t outRawZones[kMaxSubTabZones]) const {
    const uint8_t total = subTabZoneCount(kind);
    const uint8_t curDraft = getZoneIndexForState(kind, draftRouting, draftFxEnabled, draftMonoPoly);
    uint8_t n = 0;
    for (uint8_t z = 0; z < total && n < kMaxSubTabZones; ++z) {
      if (isRawZoneAvailableInDraft(kind, z) || z == curDraft) {
        outRawZones[n++] = z;
      }
    }
    if (n == 0u) {
      outRawZones[n++] = curDraft;
    }
    return n;
  }

  static inline const char* subTabShortLabel(ChainSubTabKind kind) {
    switch (kind) {
      case ChainSubTabKind::STATE:       return "ON";
      case ChainSubTabKind::SW_POS:
      case ChainSubTabKind::SY_POS:
      case ChainSubTabKind::FZ_POS:      return "POS";
      case ChainSubTabKind::SW_LIM:      return "LIM";
      case ChainSubTabKind::ENV_SRC:     return "ENV";
      case ChainSubTabKind::SY_PATH:     return "PTH";
      case ChainSubTabKind::EXP_WAH:     return "WAH";
      case ChainSubTabKind::WET_CAP:     return "CAP";
      case ChainSubTabKind::PD_TAP:
      case ChainSubTabKind::FB_TAP:      return "TAP";
      case ChainSubTabKind::PD_MODE:     return "MOD";
      case ChainSubTabKind::PD_DUCK:     return "DCK";
      case ChainSubTabKind::FB_BEND:
      case ChainSubTabKind::HR_BEND:
      case ChainSubTabKind::CH_BEND:
      case ChainSubTabKind::WH_BEND:     return "BND";
      case ChainSubTabKind::FB_BAND:
      case ChainSubTabKind::HR_BAND:
      case ChainSubTabKind::CH_BAND:
      case ChainSubTabKind::WH_BAND:     return "FRQ";
      case ChainSubTabKind::DIFF_SHARE:  return "DIF";
      case ChainSubTabKind::CH_OUT:      return "OUT";
      case ChainSubTabKind::CP_MASK:
      case ChainSubTabKind::VB_MASK:     return "MSK";
      case ChainSubTabKind::VB_MOD:      return "LFO";
      case ChainSubTabKind::DRY_WAH:     return "DRY";
      case ChainSubTabKind::WH_SPLIT:    return "SPL";
      case ChainSubTabKind::WH_PHASE:    return "PHS";
      case ChainSubTabKind::EXIT_TARGET: return "EXT";
      default:                           return "TAB";
    }
  }

  inline ChainSubTabKind activeSubTabKind() const {
    ChainSubTabKind tabs[kMaxChainSubTabs] = {};
    const uint8_t n = getVisibleSubTabsForMode(cursorMode, tabs);
    return tabs[(subTabIdx < n) ? subTabIdx : 0];
  }

  inline uint8_t subTabZoneCount(ChainSubTabKind kind) const {
    switch (kind) {
      case ChainSubTabKind::STATE:       return (cursorMode == 0) ? 3u : 2u;
      case ChainSubTabKind::SW_POS:      return 11u;
      case ChainSubTabKind::SW_LIM:      return 2u;
      case ChainSubTabKind::ENV_SRC:     return 8u;
      case ChainSubTabKind::SY_POS:      return 17u;
      case ChainSubTabKind::SY_PATH:     return 4u;
      case ChainSubTabKind::EXP_WAH:     return 2u;
      case ChainSubTabKind::FZ_POS:      return 11u;
      case ChainSubTabKind::WET_CAP:     return 2u;
      case ChainSubTabKind::PD_TAP:      return 8u;
      case ChainSubTabKind::PD_MODE:     return 8u;
      case ChainSubTabKind::PD_DUCK:     return 4u;
      case ChainSubTabKind::FB_TAP:      return 8u;
      case ChainSubTabKind::FB_BEND:     return 3u;
      case ChainSubTabKind::FB_BAND:     return 3u;
      case ChainSubTabKind::DIFF_SHARE:  return 3u;
      case ChainSubTabKind::HR_BEND:     return 3u;
      case ChainSubTabKind::HR_BAND:     return 3u;
      case ChainSubTabKind::CH_OUT:      return 2u;
      case ChainSubTabKind::CH_BEND:     return 3u;
      case ChainSubTabKind::CH_BAND:     return 3u;
      case ChainSubTabKind::CP_MASK:     return 15u;
      case ChainSubTabKind::VB_MASK:     return 15u;
      case ChainSubTabKind::VB_MOD:      return 4u;
      case ChainSubTabKind::WH_BEND:     return 3u;
      case ChainSubTabKind::WH_BAND:     return 3u;
      case ChainSubTabKind::DRY_WAH:     return 6u;
      case ChainSubTabKind::WH_SPLIT:    return 4u;
      case ChainSubTabKind::WH_PHASE:    return 8u;
      case ChainSubTabKind::EXIT_TARGET: return 2u;
      default:                           return 2u;
    }
  }

  static inline uint8_t freezeModeToPotZone(uint8_t wireMode) {
    static constexpr uint8_t kWireToZone[11] = {1, 0, 3, 4, 10, 2, 5, 6, 7, 8, 9};
    return (wireMode <= 10u) ? kWireToZone[wireMode] : 1u;
  }

  static inline uint8_t potZoneToFreezeMode(uint8_t zone) {
    static constexpr uint8_t kZoneToWire[11] = {1, 0, 5, 2, 3, 6, 7, 8, 9, 10, 4};
    return (zone <= 10u) ? kZoneToWire[zone] : 0u;
  }

  inline uint8_t getZoneIndexForState(ChainSubTabKind kind,
                                      const FxRoutingState& rRaw,
                                      const bool fxArr[10],
                                      bool monoFlag) const {
    FxRoutingState r = rRaw;
    sanitizeFxRouting(r);
    switch (kind) {
      case ChainSubTabKind::STATE:
        if (cursorMode == 0) {
          if (!fxArr[0] && !monoFlag) return 0u;
          return monoFlag ? 2u : 1u;
        }
        return fxArr[cursorMode % 10] ? 1u : 0u;
      case ChainSubTabKind::SW_POS:
        return r.swellPos;
      case ChainSubTabKind::SW_LIM:
        return (r.extFlags & ExtRoutingFlags::SWELL_PRE_LIMITER) ? 1u : 0u;
      case ChainSubTabKind::ENV_SRC: {
        const uint8_t pf = (r.pathFlags & SignalPathFlags::ENV_POST_FREEZE) ? 1u : 0u;
        const uint8_t dr = (r.bandEnvFlags & BandEnvFlags::ENV_INCLUDE_DRONE) ? 2u : 0u;
        const uint8_t hb = (r.modFlags & ModRoutingFlags::ENV_HIGH_BAND_ONLY) ? 4u : 0u;
        return static_cast<uint8_t>(pf | dr | hb);
      }
      case ChainSubTabKind::SY_POS:
        return r.synthPos;
      case ChainSubTabKind::SY_PATH: {
        const uint8_t mb = (r.bandEnvFlags & BandEnvFlags::SYNTH_MULTIBAND_HIGH) ? 1u : 0u;
        const uint8_t iv = (r.bandEnvFlags & BandEnvFlags::SYNTH_INV_ENV) ? 2u : 0u;
        return static_cast<uint8_t>(mb | iv);
      }
      case ChainSubTabKind::EXP_WAH:
        return (r.hubFlags & HubCouplingFlags::EXP_WAH_FILTER) ? 1u : 0u;
      case ChainSubTabKind::FZ_POS:
        return freezeModeToPotZone(r.freezeMode);
      case ChainSubTabKind::WET_CAP:
        return (r.advFlags & AdvRoutingFlags::WET_ONLY_CAPTURE) ? 1u : 0u;
      case ChainSubTabKind::PD_TAP:
        return r.padSource;
      case ChainSubTabKind::PD_MODE: {
        const uint8_t loc = (r.padEnvScope == 1u) ? 1u : 0u;
        const uint8_t dir = (r.extFlags & ExtRoutingFlags::PAD_DIRECT_LPF) ? 2u : 0u;
        const uint8_t cnt = (r.extFlags & ExtRoutingFlags::PAD_CONTINUOUS_FILTER) ? 4u : 0u;
        return static_cast<uint8_t>(loc | dir | cnt);
      }
      case ChainSubTabKind::PD_DUCK: {
        const uint8_t sd = (r.modFlags & ModRoutingFlags::PAD_SELF_DUCK) ? 1u : 0u;
        const uint8_t wo = (r.advFlags & AdvRoutingFlags::WET_ONLY_CAPTURE) ? 2u : 0u;
        return static_cast<uint8_t>(sd | wo);
      }
      case ChainSubTabKind::FB_TAP:
        return r.fbSource;
      case ChainSubTabKind::FB_BEND:
        if (r.hubFlags & HubCouplingFlags::FB_DECOUPLE_BEND) return 2u;
        if (r.extFlags & ExtRoutingFlags::FB_CONTRARY_BEND) return 1u;
        return 0u;
      case ChainSubTabKind::FB_BAND:
        return static_cast<uint8_t>(getFeedbackBandMode(r.pathFlags));
      case ChainSubTabKind::DIFF_SHARE:
        return static_cast<uint8_t>(getDiffuserShareMode(r.modFlags));
      case ChainSubTabKind::HR_BEND:
        if (r.hubFlags & HubCouplingFlags::HR_DECOUPLE_BEND) return 2u;
        if (r.extFlags & ExtRoutingFlags::HR_CONTRARY_BEND) return 1u;
        return 0u;
      case ChainSubTabKind::HR_BAND:
        return static_cast<uint8_t>(getHarmonyBandMode(r.bandEnvFlags));
      case ChainSubTabKind::CH_OUT:
        return (r.chorusOut == 1u) ? 1u : 0u;
      case ChainSubTabKind::CH_BEND:
        if (r.hubFlags & HubCouplingFlags::CH_DECOUPLE_BEND) return 2u;
        if (r.extFlags & ExtRoutingFlags::CH_CONTRARY_BEND) return 1u;
        return 0u;
      case ChainSubTabKind::CH_BAND:
        return static_cast<uint8_t>(getChorusBandMode(r.pathFlags));
      case ChainSubTabKind::CP_MASK: {
        const uint8_t m = getCapoMask(r.advFlags);
        return (m == VoiceMaskBits::ALL) ? 0u : m;
      }
      case ChainSubTabKind::VB_MASK:
        return static_cast<uint8_t>(sanitizeVibratoMask(r.vibMask) - 1u);
      case ChainSubTabKind::VB_MOD: {
        const uint8_t fm = (r.modFlags & ModRoutingFlags::VIB_FILTER_MOD) ? 1u : 0u;
        const uint8_t ap = (r.modFlags & ModRoutingFlags::VIB_ANTI_PHASE) ? 2u : 0u;
        return static_cast<uint8_t>(fm | ap);
      }
      case ChainSubTabKind::WH_BEND:
        if (r.hubFlags & HubCouplingFlags::WH_LOCK_BENDER) return 2u;
        if (r.advFlags & AdvRoutingFlags::WH_CONTRARY_BEND) return 1u;
        return 0u;
      case ChainSubTabKind::WH_BAND:
        return static_cast<uint8_t>(getWhammyBandMode(r.bandEnvFlags));
      case ChainSubTabKind::DRY_WAH: {
        const uint8_t db = static_cast<uint8_t>(getDryBandMode(r.hubFlags));
        const uint8_t ew = (r.hubFlags & HubCouplingFlags::EXP_WAH_FILTER) ? 3u : 0u;
        return static_cast<uint8_t>(db + ew);
      }
      case ChainSubTabKind::WH_SPLIT:
        return static_cast<uint8_t>(getCrossoverSplitMode(r.pathFlags));
      case ChainSubTabKind::WH_PHASE: {
        const uint8_t sec = (r.extFlags & ExtRoutingFlags::SECONDARY_PHASE_INV) ? 1u : 0u;
        const uint8_t amb = (r.advFlags & AdvRoutingFlags::AMBIENT_PHASE_INV) ? 2u : 0u;
        const uint8_t dry = (r.modFlags & ModRoutingFlags::DRY_PHASE_INV) ? 4u : 0u;
        return static_cast<uint8_t>(sec | amb | dry);
      }
      case ChainSubTabKind::EXIT_TARGET:
      default:
        return exitToBle ? 1u : 0u;
    }
  }

  inline float activeTabDraftNorm() const {
    const ChainSubTabKind kind = activeSubTabKind();
    uint8_t visZones[kMaxSubTabZones] = {};
    const uint8_t visCount = buildVisibleZones(kind, visZones);
    if (visCount <= 1u) return 0.0f;
    const uint8_t rawIdx = getZoneIndexForState(kind, draftRouting, draftFxEnabled, draftMonoPoly);
    uint8_t pos = 0;
    for (uint8_t i = 0; i < visCount; ++i) {
      if (visZones[i] == rawIdx) { pos = i; break; }
    }
    return static_cast<float>(pos) / static_cast<float>(visCount - 1u);
  }

  inline float activeTabLiveNorm() const {
    const ChainSubTabKind kind = activeSubTabKind();
    if (kind == ChainSubTabKind::EXIT_TARGET) return 0.0f;
    uint8_t visZones[kMaxSubTabZones] = {};
    const uint8_t visCount = buildVisibleZones(kind, visZones);
    if (visCount <= 1u) return 0.0f;
    const uint8_t rawLive = getZoneIndexForState(kind, liveRouting, liveFxEnabled, liveMonoPoly);
    uint8_t bestPos = 0;
    uint8_t bestDist = 255u;
    for (uint8_t i = 0; i < visCount; ++i) {
      const uint8_t dist = (visZones[i] >= rawLive)
          ? static_cast<uint8_t>(visZones[i] - rawLive)
          : static_cast<uint8_t>(rawLive - visZones[i]);
      if (dist < bestDist) {
        bestDist = dist;
        bestPos = i;
      }
    }
    return static_cast<float>(bestPos) / static_cast<float>(visCount - 1u);
  }

  inline bool isSubTabModified(ChainSubTabKind kind) const {
    if (kind == ChainSubTabKind::EXIT_TARGET) return exitToBle;
    return getZoneIndexForState(kind, liveRouting, liveFxEnabled, liveMonoPoly) !=
           getZoneIndexForState(kind, draftRouting, draftFxEnabled, draftMonoPoly);
  }

  inline bool isModeModified(uint8_t mode) const {
    ChainEditorSession tmp = *this;
    tmp.cursorMode = static_cast<uint8_t>(mode % 10);
    ChainSubTabKind tabs[kMaxChainSubTabs] = {};
    const uint8_t n = getSubTabsForMode(tmp.cursorMode, tabs);
    for (uint8_t i = 0; i < n; ++i) {
      if (tabs[i] == ChainSubTabKind::EXIT_TARGET) continue;
      if (tmp.isSubTabModified(tabs[i])) return true;
    }
    return false;
  }

  inline void clampSubTabIdx() {
    ChainSubTabKind tabs[kMaxChainSubTabs] = {};
    const uint8_t n = getVisibleSubTabsForMode(cursorMode, tabs);
    if (subTabIdx >= n) {
      subTabIdx = 0;
    }
  }

  inline void rearmPickup(float currentPotNorm = -1.0f) {
    clampSubTabIdx();
    pickup.arm(activeTabDraftNorm(), currentPotNorm);
  }

  inline void selectEffect(uint8_t mode, float currentPotNorm = -1.0f) {
    cursorMode = static_cast<uint8_t>(mode % 10);
    ChainSubTabKind tabs[kMaxChainSubTabs] = {};
    const uint8_t n = getVisibleSubTabsForMode(cursorMode, tabs);
    subTabIdx = (isEffectVisibleInDraft(cursorMode) && n > 2u) ? 1u : 0u;
    rearmPickup(currentPotNorm);
  }

  inline uint8_t buildNavigationOrder(uint8_t outModes[10]) const {
    int chainOrder[10] = {};
    const int co = buildLinearChainOrder(draftRouting, chainOrder);
    uint8_t n = 0;
    bool seen[10] = {};
    for (int i = 0; i < co; ++i) {
      const int m = chainOrder[i];
      if (m >= 0 && m < 10 && isEffectVisibleInDraft(m) && !seen[m]) {
        outModes[n++] = static_cast<uint8_t>(m);
        seen[m] = true;
      }
    }
    if (!seen[0]) {
      outModes[n++] = 0;
      seen[0] = true;
    }
    for (int i = 0; i < 9; ++i) {
      const uint8_t m = kAddTrayOrder[i];
      if (!seen[m]) {
        outModes[n++] = m;
        seen[m] = true;
      }
    }
    return n;
  }

  inline void stepCursor(int delta, float currentPotNorm = -1.0f) {
    uint8_t nav[10] = {};
    const uint8_t n = buildNavigationOrder(nav);
    int curPos = 0;
    for (uint8_t i = 0; i < n; ++i) {
      if (nav[i] == cursorMode) {
        curPos = static_cast<int>(i);
        break;
      }
    }
    const int nextPos = ((curPos + delta) % static_cast<int>(n) + static_cast<int>(n)) % static_cast<int>(n);
    selectEffect(nav[nextPos], currentPotNorm);
  }

  inline void stepSubTab(int delta = 1, float currentPotNorm = -1.0f) {
    ChainSubTabKind tabs[kMaxChainSubTabs] = {};
    const uint8_t n = getVisibleSubTabsForMode(cursorMode, tabs);
    const int safeCur = (subTabIdx < n) ? static_cast<int>(subTabIdx) : 0;
    const int next = ((safeCur + delta) % static_cast<int>(n) + static_cast<int>(n)) % static_cast<int>(n);
    subTabIdx = static_cast<uint8_t>(next);
    rearmPickup(currentPotNorm);
  }

  inline void toggleFocusedFxEnabled(float currentPotNorm = -1.0f) {
    if (cursorMode == 0) {
      draftMonoPoly = !draftMonoPoly;
      draftFxEnabled[0] = !draftMonoPoly;
    } else {
      const bool nowOn = !draftFxEnabled[cursorMode];
      draftFxEnabled[cursorMode] = nowOn;
      ChainSubTabKind tabs[kMaxChainSubTabs] = {};
      const uint8_t n = getVisibleSubTabsForMode(cursorMode, tabs);
      subTabIdx = (nowOn && n > 2u) ? 1u : 0u;
    }
    rearmPickup(currentPotNorm);
  }

  inline void toggleExitTarget(float currentPotNorm = -1.0f) {
    exitToBle = !exitToBle;
    if (activeSubTabKind() == ChainSubTabKind::EXIT_TARGET) {
      rearmPickup(currentPotNorm);
    }
  }

  inline void applyZoneIndex(ChainSubTabKind kind, uint8_t zone) {
    const uint8_t maxZ = subTabZoneCount(kind);
    if (zone >= maxZ) zone = static_cast<uint8_t>(maxZ - 1u);

    uint8_t h = sanitizeHubFlags(draftRouting.hubFlags);
    uint8_t e = sanitizeExtFlags(draftRouting.extFlags);
    uint8_t p = sanitizePathFlags(draftRouting.pathFlags);
    uint8_t b = sanitizeBandEnvFlags(draftRouting.bandEnvFlags);
    uint8_t a = sanitizeAdvFlags(draftRouting.advFlags);
    uint8_t m = sanitizeModFlags(draftRouting.modFlags);

    switch (kind) {
      case ChainSubTabKind::STATE:
        if (cursorMode == 0) {
          if (zone == 0u)      { draftFxEnabled[0] = false; draftMonoPoly = false; }
          else if (zone == 1u) { draftFxEnabled[0] = true;  draftMonoPoly = false; }
          else                 { draftFxEnabled[0] = false; draftMonoPoly = true;  }
        } else {
          draftFxEnabled[cursorMode % 10] = (zone > 0u);
        }
        break;
      case ChainSubTabKind::SW_POS:
        draftRouting.swellPos = zone;
        break;
      case ChainSubTabKind::SW_LIM:
        if (zone > 0u) e |= ExtRoutingFlags::SWELL_PRE_LIMITER;
        else           e = static_cast<uint8_t>(e & ~ExtRoutingFlags::SWELL_PRE_LIMITER);
        draftRouting.extFlags = sanitizeExtFlags(e);
        break;
      case ChainSubTabKind::ENV_SRC:
        if (zone & 1u) p |= SignalPathFlags::ENV_POST_FREEZE;
        else           p = static_cast<uint8_t>(p & ~SignalPathFlags::ENV_POST_FREEZE);
        if (zone & 2u) b |= BandEnvFlags::ENV_INCLUDE_DRONE;
        else           b = static_cast<uint8_t>(b & ~BandEnvFlags::ENV_INCLUDE_DRONE);
        if (zone & 4u) m |= ModRoutingFlags::ENV_HIGH_BAND_ONLY;
        else           m = static_cast<uint8_t>(m & ~ModRoutingFlags::ENV_HIGH_BAND_ONLY);
        draftRouting.pathFlags = sanitizePathFlags(p);
        draftRouting.bandEnvFlags = sanitizeBandEnvFlags(b);
        draftRouting.modFlags = sanitizeModFlags(m);
        break;
      case ChainSubTabKind::SY_POS:
        draftRouting.synthPos = zone;
        break;
      case ChainSubTabKind::SY_PATH:
        if (zone & 1u) b |= BandEnvFlags::SYNTH_MULTIBAND_HIGH;
        else           b = static_cast<uint8_t>(b & ~BandEnvFlags::SYNTH_MULTIBAND_HIGH);
        if (zone & 2u) b |= BandEnvFlags::SYNTH_INV_ENV;
        else           b = static_cast<uint8_t>(b & ~BandEnvFlags::SYNTH_INV_ENV);
        draftRouting.bandEnvFlags = sanitizeBandEnvFlags(b);
        break;
      case ChainSubTabKind::EXP_WAH:
        if (zone > 0u) h |= HubCouplingFlags::EXP_WAH_FILTER;
        else           h = static_cast<uint8_t>(h & ~HubCouplingFlags::EXP_WAH_FILTER);
        draftRouting.hubFlags = sanitizeHubFlags(h);
        break;
      case ChainSubTabKind::FZ_POS:
        draftRouting.freezeMode = potZoneToFreezeMode(zone);
        break;
      case ChainSubTabKind::WET_CAP:
        if (zone > 0u) a |= AdvRoutingFlags::WET_ONLY_CAPTURE;
        else           a = static_cast<uint8_t>(a & ~AdvRoutingFlags::WET_ONLY_CAPTURE);
        draftRouting.advFlags = sanitizeAdvFlags(a);
        break;
      case ChainSubTabKind::PD_TAP:
        draftRouting.padSource = zone;
        break;
      case ChainSubTabKind::PD_MODE:
        draftRouting.padEnvScope = static_cast<uint8_t>(zone & 1u);
        if (zone & 2u) e |= ExtRoutingFlags::PAD_DIRECT_LPF;
        else           e = static_cast<uint8_t>(e & ~ExtRoutingFlags::PAD_DIRECT_LPF);
        if (zone & 4u) e |= ExtRoutingFlags::PAD_CONTINUOUS_FILTER;
        else           e = static_cast<uint8_t>(e & ~ExtRoutingFlags::PAD_CONTINUOUS_FILTER);
        draftRouting.extFlags = sanitizeExtFlags(e);
        break;
      case ChainSubTabKind::PD_DUCK:
        if (zone & 1u) m |= ModRoutingFlags::PAD_SELF_DUCK;
        else           m = static_cast<uint8_t>(m & ~ModRoutingFlags::PAD_SELF_DUCK);
        if (zone & 2u) a |= AdvRoutingFlags::WET_ONLY_CAPTURE;
        else           a = static_cast<uint8_t>(a & ~AdvRoutingFlags::WET_ONLY_CAPTURE);
        draftRouting.modFlags = sanitizeModFlags(m);
        draftRouting.advFlags = sanitizeAdvFlags(a);
        break;
      case ChainSubTabKind::FB_TAP:
        draftRouting.fbSource = zone;
        break;
      case ChainSubTabKind::FB_BEND:
        h = static_cast<uint8_t>(h & ~HubCouplingFlags::FB_DECOUPLE_BEND);
        e = static_cast<uint8_t>(e & ~ExtRoutingFlags::FB_CONTRARY_BEND);
        if (zone == 1u)      e |= ExtRoutingFlags::FB_CONTRARY_BEND;
        else if (zone == 2u) h |= HubCouplingFlags::FB_DECOUPLE_BEND;
        draftRouting.hubFlags = sanitizeHubFlags(h);
        draftRouting.extFlags = sanitizeExtFlags(e);
        break;
      case ChainSubTabKind::FB_BAND:
        draftRouting.pathFlags = withFeedbackBandMode(p, static_cast<VoiceBandMode>(zone));
        break;
      case ChainSubTabKind::DIFF_SHARE:
        draftRouting.modFlags = withDiffuserShareMode(m, static_cast<DiffuserShareMode>(zone));
        break;
      case ChainSubTabKind::HR_BEND:
        h = static_cast<uint8_t>(h & ~HubCouplingFlags::HR_DECOUPLE_BEND);
        e = static_cast<uint8_t>(e & ~ExtRoutingFlags::HR_CONTRARY_BEND);
        if (zone == 1u)      e |= ExtRoutingFlags::HR_CONTRARY_BEND;
        else if (zone == 2u) h |= HubCouplingFlags::HR_DECOUPLE_BEND;
        draftRouting.hubFlags = sanitizeHubFlags(h);
        draftRouting.extFlags = sanitizeExtFlags(e);
        break;
      case ChainSubTabKind::HR_BAND:
        draftRouting.bandEnvFlags = withHarmonyBandMode(b, static_cast<DualBandMode>(zone));
        break;
      case ChainSubTabKind::CH_OUT:
        draftRouting.chorusOut = static_cast<uint8_t>(zone > 0u ? 1u : 0u);
        break;
      case ChainSubTabKind::CH_BEND:
        h = static_cast<uint8_t>(h & ~HubCouplingFlags::CH_DECOUPLE_BEND);
        e = static_cast<uint8_t>(e & ~ExtRoutingFlags::CH_CONTRARY_BEND);
        if (zone == 1u)      e |= ExtRoutingFlags::CH_CONTRARY_BEND;
        else if (zone == 2u) h |= HubCouplingFlags::CH_DECOUPLE_BEND;
        draftRouting.hubFlags = sanitizeHubFlags(h);
        draftRouting.extFlags = sanitizeExtFlags(e);
        break;
      case ChainSubTabKind::CH_BAND:
        draftRouting.pathFlags = withChorusBandMode(p, static_cast<VoiceBandMode>(zone));
        break;
      case ChainSubTabKind::CP_MASK:
        draftRouting.advFlags = withCapoMask(a, (zone == 0u) ? VoiceMaskBits::ALL : zone);
        break;
      case ChainSubTabKind::VB_MASK:
        draftRouting.vibMask = sanitizeVibratoMask(static_cast<uint8_t>(zone + 1u));
        break;
      case ChainSubTabKind::VB_MOD:
        if (zone & 1u) m |= ModRoutingFlags::VIB_FILTER_MOD;
        else           m = static_cast<uint8_t>(m & ~ModRoutingFlags::VIB_FILTER_MOD);
        if (zone & 2u) m |= ModRoutingFlags::VIB_ANTI_PHASE;
        else           m = static_cast<uint8_t>(m & ~ModRoutingFlags::VIB_ANTI_PHASE);
        draftRouting.modFlags = sanitizeModFlags(m);
        break;
      case ChainSubTabKind::WH_BEND:
        h = static_cast<uint8_t>(h & ~HubCouplingFlags::WH_LOCK_BENDER);
        a = static_cast<uint8_t>(a & ~AdvRoutingFlags::WH_CONTRARY_BEND);
        if (zone == 1u)      a |= AdvRoutingFlags::WH_CONTRARY_BEND;
        else if (zone == 2u) h |= HubCouplingFlags::WH_LOCK_BENDER;
        draftRouting.hubFlags = sanitizeHubFlags(h);
        draftRouting.advFlags = sanitizeAdvFlags(a);
        break;
      case ChainSubTabKind::WH_BAND:
        draftRouting.bandEnvFlags = withWhammyBandMode(b, static_cast<DualBandMode>(zone));
        break;
      case ChainSubTabKind::DRY_WAH: {
        const DualBandMode db = static_cast<DualBandMode>(zone % 3u);
        h = withDryBandMode(h, db);
        if (zone >= 3u) h |= HubCouplingFlags::EXP_WAH_FILTER;
        else            h = static_cast<uint8_t>(h & ~HubCouplingFlags::EXP_WAH_FILTER);
        draftRouting.hubFlags = sanitizeHubFlags(h);
        break;
      }
      case ChainSubTabKind::WH_SPLIT:
        draftRouting.pathFlags = withCrossoverSplitMode(p, static_cast<CrossoverSplitMode>(zone));
        break;
      case ChainSubTabKind::WH_PHASE:
        if (zone & 1u) e |= ExtRoutingFlags::SECONDARY_PHASE_INV;
        else           e = static_cast<uint8_t>(e & ~ExtRoutingFlags::SECONDARY_PHASE_INV);
        if (zone & 2u) a |= AdvRoutingFlags::AMBIENT_PHASE_INV;
        else           a = static_cast<uint8_t>(a & ~AdvRoutingFlags::AMBIENT_PHASE_INV);
        if (zone & 4u) m |= ModRoutingFlags::DRY_PHASE_INV;
        else           m = static_cast<uint8_t>(m & ~ModRoutingFlags::DRY_PHASE_INV);
        draftRouting.extFlags = sanitizeExtFlags(e);
        draftRouting.advFlags = sanitizeAdvFlags(a);
        draftRouting.modFlags = sanitizeModFlags(m);
        break;
      case ChainSubTabKind::EXIT_TARGET:
      default:
        exitToBle = (zone > 0u);
        break;
    }
    sanitizeFxRouting(draftRouting);
  }

  inline bool applyPot7Bit(uint8_t val7) {
    const float rawNorm = static_cast<float>(val7 & 0x7Fu) / 127.0f;
    if (!pickup.update(rawNorm)) {
      return false;
    }
    const ChainSubTabKind kind = activeSubTabKind();
    uint8_t visZones[kMaxSubTabZones] = {};
    const uint8_t visCount = buildVisibleZones(kind, visZones);
    uint8_t visIdx = static_cast<uint8_t>((static_cast<uint16_t>(val7 & 0x7Fu) * visCount) / 128u);
    if (visIdx >= visCount) visIdx = static_cast<uint8_t>(visCount - 1u);

    applyZoneIndex(kind, visZones[visIdx]);
    ChainSubTabKind tabs[kMaxChainSubTabs] = {};
    const uint8_t nTabs = getVisibleSubTabsForMode(cursorMode, tabs);
    for (uint8_t i = 0; i < nTabs; ++i) {
      if (tabs[i] == kind) { subTabIdx = i; break; }
    }
    clampSubTabIdx();
    pickup.targetNorm = activeTabDraftNorm();
    return true;
  }

  inline bool focusFromMidiCc(uint8_t cc, float currentPotNorm = -1.0f) {
    int targetMode = -1;
    ChainSubTabKind targetKind = ChainSubTabKind::STATE;
    switch (cc) {
      case RoutingMidiCC::SWELL_POS:      targetMode = 8; targetKind = ChainSubTabKind::SW_POS; break;
      case RoutingMidiCC::FREEZE_MODE:    targetMode = 1; targetKind = ChainSubTabKind::FZ_POS; break;
      case RoutingMidiCC::SYNTH_POS:      targetMode = 5; targetKind = ChainSubTabKind::SY_POS; break;
      case RoutingMidiCC::PAD_ROUTE:      targetMode = 6; targetKind = ChainSubTabKind::PD_TAP; break;
      case RoutingMidiCC::VIB_TARGET:     targetMode = 9; targetKind = ChainSubTabKind::VB_MASK; break;
      case RoutingMidiCC::CHORUS_OUT:     targetMode = 7; targetKind = ChainSubTabKind::CH_OUT; break;
      case RoutingMidiCC::HUB_FLAGS:      targetMode = 0; targetKind = ChainSubTabKind::DRY_WAH; break;
      case RoutingMidiCC::FEEDBACK_SRC:   targetMode = 2; targetKind = ChainSubTabKind::FB_TAP; break;
      case RoutingMidiCC::EXT_FLAGS:      targetMode = 3; targetKind = ChainSubTabKind::HR_BEND; break;
      case RoutingMidiCC::PATH_FLAGS:     targetMode = 0; targetKind = ChainSubTabKind::WH_SPLIT; break;
      case RoutingMidiCC::BAND_ENV_FLAGS: targetMode = 5; targetKind = ChainSubTabKind::SY_PATH; break;
      case RoutingMidiCC::ADV_FLAGS:      targetMode = 4; targetKind = ChainSubTabKind::CP_MASK; break;
      case RoutingMidiCC::MOD_FLAGS:      targetMode = 9; targetKind = ChainSubTabKind::VB_MOD; break;
      default: return false;
    }
    cursorMode = static_cast<uint8_t>(targetMode);
    ChainSubTabKind tabs[kMaxChainSubTabs] = {};
    const uint8_t n = getVisibleSubTabsForMode(cursorMode, tabs);
    subTabIdx = (n > 2u) ? 1u : 0u;
    for (uint8_t i = 0; i < n; ++i) {
      if (tabs[i] == targetKind) { subTabIdx = i; break; }
    }
    rearmPickup(currentPotNorm);
    return true;
  }

  inline void toggleEffectFromMidiTarget(int targetEffect, float currentPotNorm = -1.0f) {
    if (targetEffect == 99) {
      cursorMode = 0;
      draftMonoPoly = !draftMonoPoly;
      draftFxEnabled[0] = !draftMonoPoly;
      subTabIdx = 0;
      rearmPickup(currentPotNorm);
      return;
    }
    if (targetEffect >= 0 && targetEffect < 10) {
      cursorMode = static_cast<uint8_t>(targetEffect);
      if (targetEffect == 0) {
        draftFxEnabled[0] = !draftFxEnabled[0];
        if (!draftFxEnabled[0]) draftMonoPoly = false;
      } else {
        draftFxEnabled[targetEffect] = !draftFxEnabled[targetEffect];
      }
      ChainSubTabKind tabs[kMaxChainSubTabs] = {};
      const uint8_t n = getVisibleSubTabsForMode(cursorMode, tabs);
      subTabIdx = (isEffectVisibleInDraft(cursorMode) && n > 2u) ? 1u : 0u;
      rearmPickup(currentPotNorm);
    }
  }

  inline bool applyRoutingMidiCc(uint8_t cc, uint8_t val7, float currentPotNorm = -1.0f) {
    val7 &= 0x7Fu;
    switch (cc) {
      case RoutingMidiCC::SWELL_POS:
        draftRouting.swellPos = static_cast<uint8_t>(decodeSwellPositionCC(val7));
        break;
      case RoutingMidiCC::FREEZE_MODE:
        draftRouting.freezeMode = static_cast<uint8_t>(decodeFreezeRouteCC(val7));
        break;
      case RoutingMidiCC::SYNTH_POS:
        draftRouting.synthPos = static_cast<uint8_t>(decodeSynthPositionCC(val7));
        break;
      case RoutingMidiCC::PAD_ROUTE:
        decodePadRouteCC(val7, draftRouting.padSource, draftRouting.padEnvScope);
        break;
      case RoutingMidiCC::VIB_TARGET:
        draftRouting.vibMask = decodeVibratoMaskCC(val7);
        break;
      case RoutingMidiCC::CHORUS_OUT:
        draftRouting.chorusOut = static_cast<uint8_t>(decodeChorusOutputCC(val7));
        break;
      case RoutingMidiCC::HUB_FLAGS:
        draftRouting.hubFlags = decodeHubFlagsCC(val7);
        break;
      case RoutingMidiCC::FEEDBACK_SRC:
        draftRouting.fbSource = static_cast<uint8_t>(decodeFeedbackSourceCC(val7));
        break;
      case RoutingMidiCC::EXT_FLAGS:
        draftRouting.extFlags = decodeExtFlagsCC(val7);
        break;
      case RoutingMidiCC::PATH_FLAGS:
        draftRouting.pathFlags = decodePathFlagsCC(val7);
        break;
      case RoutingMidiCC::BAND_ENV_FLAGS:
        draftRouting.bandEnvFlags = decodeBandEnvFlagsCC(val7);
        break;
      case RoutingMidiCC::ADV_FLAGS:
        draftRouting.advFlags = decodeAdvFlagsCC(val7);
        break;
      case RoutingMidiCC::MOD_FLAGS:
        draftRouting.modFlags = decodeModFlagsCC(val7);
        break;
      default:
        return false;
    }
    sanitizeFxRouting(draftRouting);
    focusFromMidiCc(cc, currentPotNorm);
    return true;
  }

  inline const char* formatContextZoneLabel(ChainSubTabKind kind, uint8_t rawZone) const {
    if (kind == ChainSubTabKind::SY_POS && rawZone == 0u && !isEffectVisibleInDraft(1)) {
      return "Pre-Hub In";
    }
    if (kind == ChainSubTabKind::FZ_POS && rawZone == 1u && !draftSyIsPreHub()) {
      return "Serial PreHub";
    }
    if (kind == ChainSubTabKind::WH_BEND && rawZone == 2u && !draftHasAnyHubCompanion()) {
      return "Lock(PureWah)";
    }
    return formatZoneLabel(kind, rawZone);
  }

  inline void formatStatusLine(char outBuf[64]) const {
    static constexpr const char* kFxNames[10] = {
        "WH", "FZ", "FB", "HR", "CP", "SY", "PD", "CH", "SW", "VB"};
    const char* fxBadge = (cursorMode == 0 && draftMonoPoly) ? "MW" : kFxNames[cursorMode % 10];
    const ChainSubTabKind kind = activeSubTabKind();
    const char* tabLbl = subTabShortLabel(kind);
    const uint8_t z = getZoneIndexForState(kind, draftRouting, draftFxEnabled, draftMonoPoly);
    const char* zLbl = formatContextZoneLabel(kind, z);
    const bool avail = isRawZoneAvailableInDraft(kind, z);
    const bool mod = isSubTabModified(kind);
    const PickupStatus pk = pickup.status();
    const char* pkHint = (pk == PickupStatus::LOCKED_TURN_LEFT)  ? " <PK"
                       : (pk == PickupStatus::LOCKED_TURN_RIGHT) ? " PK>"
                                                                 : "";
    snprintf(outBuf, 64, "%s.%s:%s%s%s%s",
             fxBadge, tabLbl, zLbl, avail ? "" : "[OFF]", mod ? "*" : "", pkHint);
  }

  static inline const char* formatZoneLabel(ChainSubTabKind kind, uint8_t zone) {
    switch (kind) {
      case ChainSubTabKind::STATE: {
        static constexpr const char* kOnOff[3] = {"BYP (IN TRAY)", "ACTIVE (ON)", "MONO (MW ON)"};
        return kOnOff[(zone <= 2u) ? zone : 0u];
      }
      case ChainSubTabKind::SW_POS: {
        static constexpr const char* kSw[11] = {
            "Pre-FX Input", "Post-Freeze", "Pitch Voices", "HR+CH Voices",
            "Post-Mix VCA", "All-Wet Gate", "Ambient Duck", "HR+CH Duck",
            "All-Wet Duck", "Ambient Only", "Dry<->Wet XF"};
        return kSw[(zone <= 10u) ? zone : 0u];
      }
      case ChainSubTabKind::SW_LIM:
        return (zone > 0u) ? "Pre-Limiter" : "Post-Limiter";
      case ChainSubTabKind::ENV_SRC: {
        static constexpr const char* kEnv[8] = {
            "Raw Input Env", "Post-FZ Env", "Drone Env", "FZ+Drone Env",
            "Hi>250Hz Env", "Hi+Post-FZ", "Hi+Drone Env", "Hi+FZ+Drone"};
        return kEnv[zone & 7u];
      }
      case ChainSubTabKind::SY_POS: {
        static constexpr const char* kSy[17] = {
            "Pre-Freeze", "Post-Freeze", "Post-Whammy", "Post-Harmony",
            "Post-Chorus", "Post-Drone", "Par Dry Bus", "Post-Mix Mst",
            "Par Whammy", "Par Harmony", "Post-Feedback", "Post-Pad Out",
            "Par Chorus", "Par Drone", "Par Feedback", "Par Pad Bus",
            "Par Hub SubMx"};
        return kSy[(zone <= 16u) ? zone : 0u];
      }
      case ChainSubTabKind::SY_PATH: {
        static constexpr const char* kSyP[4] = {
            "Full / Norm", ">250Hz High", "Rev Auto-Wah", ">250Hz + Rev"};
        return kSyP[zone & 3u];
      }
      case ChainSubTabKind::EXP_WAH:
        return (zone > 0u) ? "Exp->Filter ON" : "Exp->Filter OFF";
      case ChainSubTabKind::FZ_POS: {
        static constexpr const char* kFzPot[11] = {
            "Pre-SY Serial", "Post-SY Ser", "Additive Pre", "Pre-Hub Drn",
            "Post-Hub Shm", "Shimmer H+C", "FB Iso Drone", "Par SY Drone",
            "Pad Iso Drone", "WH1 Iso Drone", "Full-Mix Drn"};
        return kFzPot[(zone <= 10u) ? zone : 0u];
      }
      case ChainSubTabKind::WET_CAP:
        return (zone > 0u) ? "Wet-Only Cap" : "Full Mix Cap";
      case ChainSubTabKind::PD_TAP: {
        static constexpr const char* kPdTap[8] = {
            "Tap: Whammy", "Tap: CleanDry", "Tap: Harmony", "Tap: Drone",
            "Tap: Chorus", "Tap: Feedback", "Tap: Post-Mix", "Tap: Par SY"};
        return kPdTap[zone & 7u];
      }
      case ChainSubTabKind::PD_MODE: {
        static constexpr const char* kPdM[8] = {
            "Diff + Global", "Diff + Local", "Direct + Glb", "Direct + Loc",
            "Diff + ContEQ", "Diff + ContLc", "Direct + EQ", "Dir + ContLc"};
        return kPdM[zone & 7u];
      }
      case ChainSubTabKind::PD_DUCK: {
        static constexpr const char* kPdD[4] = {
            "Norm + FullMx", "Self-Duck Pad", "Norm + WetCap", "Duck + WetCap"};
        return kPdD[zone & 3u];
      }
      case ChainSubTabKind::FB_TAP: {
        static constexpr const char* kFbTap[8] = {
            "Tap: PitchHub", "Tap: CleanDry", "Tap: Drone", "Tap: Whammy",
            "Tap: Harmony", "Tap: Chorus", "Tap: Par SY", "Tap: HubSubMx"};
        return kFbTap[zone & 7u];
      }
      case ChainSubTabKind::FB_BEND:
      case ChainSubTabKind::HR_BEND:
      case ChainSubTabKind::CH_BEND: {
        static constexpr const char* kBnd[3] = {"Track Whammy", "Contrary 1/B", "Decouple Fix"};
        return kBnd[(zone <= 2u) ? zone : 0u];
      }
      case ChainSubTabKind::FB_BAND:
      case ChainSubTabKind::CH_BAND: {
        static constexpr const char* kVBnd[3] = {"High >=250Hz", "Low <250Hz", "Full Band"};
        return kVBnd[(zone <= 2u) ? zone : 0u];
      }
      case ChainSubTabKind::DIFF_SHARE: {
        static constexpr const char* kDif[3] = {"Diff: CH Only", "Diff: Par SY", "Diff: FB Bus"};
        return kDif[(zone <= 2u) ? zone : 0u];
      }
      case ChainSubTabKind::HR_BAND:
      case ChainSubTabKind::WH_BAND: {
        static constexpr const char* kDBnd[3] = {"Full Band", "Low <250Hz", "High >=250Hz"};
        return kDBnd[(zone <= 2u) ? zone : 0u];
      }
      case ChainSubTabKind::CH_OUT:
        return (zone > 0u) ? "Direct to Mix" : "Shared Diff";
      case ChainSubTabKind::CP_MASK: {
        static constexpr const char* kCpM[15] = {
            "All Hub (4)", "WH Only", "HR Only", "WH + HR",
            "CH Only", "WH + CH", "HR + CH", "WH+HR+CH",
            "FB Only", "WH + FB", "HR + FB", "WH+HR+FB",
            "CH + FB", "WH+CH+FB", "HR+CH+FB"};
        return kCpM[(zone <= 14u) ? zone : 0u];
      }
      case ChainSubTabKind::VB_MASK: {
        static constexpr const char* kVbM[15] = {
            "WH Only", "HR Only", "WH + HR", "CH Only",
            "WH + CH", "HR + CH", "WH+HR+CH", "FB Only",
            "WH + FB", "HR + FB", "WH+HR+FB", "CH + FB",
            "WH+CH+FB", "HR+CH+FB", "Global (All)"};
        return kVbM[(zone <= 14u) ? zone : 0u];
      }
      case ChainSubTabKind::VB_MOD: {
        static constexpr const char* kVbMod[4] = {
            "Pitch LFO", "+Filter LFO", "+Anti-Phase", "Flt+AntiPhs"};
        return kVbMod[zone & 3u];
      }
      case ChainSubTabKind::WH_BEND: {
        static constexpr const char* kWhB[3] = {"Bend Pri+Hub", "Contrary 1/B", "Lock->Hub Bnd"};
        return kWhB[(zone <= 2u) ? zone : 0u];
      }
      case ChainSubTabKind::DRY_WAH: {
        static constexpr const char* kDryW[6] = {
            "Dry Full", "Dry Lo <250Hz", "Dry Hi >=250",
            "Dry Full+Wah", "Dry Lo + Wah", "Dry Hi + Wah"};
        return kDryW[(zone <= 5u) ? zone : 0u];
      }
      case ChainSubTabKind::WH_SPLIT: {
        static constexpr const char* kSpl[4] = {"Full Band", "Hi SY / FB", "Lo Drn / Pad", "Dual 250Hz"};
        return kSpl[zone & 3u];
      }
      case ChainSubTabKind::WH_PHASE: {
        static constexpr const char* kPhs[8] = {
            "Normal Phase", "Inv Backing", "Inv Ambient", "Inv Back+Amb",
            "Inv Dry Bus", "Inv Dry+Back", "Inv Dry+Amb", "Invert All 3"};
        return kPhs[zone & 7u];
      }
      case ChainSubTabKind::EXIT_TARGET:
      default:
        return (zone > 0u) ? "Save -> BLE" : "Save -> PAR";
    }
  }
};

// ============================================================================
// 2D Mini-Blueprint Layout Model for 320 x 170 ST7789V TFT
// ============================================================================

enum class BlueprintZone : uint8_t {
  ENDPOINT = 0,
  PRE_HUB,
  HUB_DRIVER,
  HUB_SWELL,
  HUB_LANE_W1,
  HUB_LANE_W2,
  HUB_LANE_W3,
  HUB_LANE_FB,
  LOWER_BYPASS,
  PRE_SUM_WET,
  POST_MIX_MASTER,
  ADD_TRAY
};

struct BlueprintNodeBox {
  int16_t x;
  int16_t y;
  int16_t w;
  int16_t h;
  int8_t modeIndex;
  BlueprintZone zone;
  bool isGhost;
  bool isFocused;
  bool isModified;
  bool isEnabledInDraft;
  char label[5];
};

struct ChainBlueprintLayout {
  static constexpr int16_t kScreenW = 320;
  static constexpr int16_t kScreenH = 170;
  static constexpr int16_t kBlueprintTop = 19;
  static constexpr int16_t kBlueprintBottom = 92;
  static constexpr int16_t kTrayTop = 94;
  static constexpr int16_t kTrayBottom = 107;
  static constexpr int16_t kInspectorTop = 109;
  static constexpr int16_t kInspectorBottom = 153;
  static constexpr int16_t kFooterTop = 155;

  int16_t hubX = 91;
  int16_t hubY = 20;
  int16_t hubW = 136;
  int16_t hubH = 55;
  int16_t laneY[4] = {26, 39, 52, 65};
  int16_t lowerLaneY = 83;
  bool hasLowerLane = false;

  BlueprintNodeBox nodes[28] = {};
  uint8_t nodeCount = 0;

  BlueprintNodeBox trayNodes[10] = {};
  uint8_t trayCount = 0;
};

namespace ChainBlueprintBuilder {

  inline const char* shortBadgeForMode(int mode, bool monoPoly) {
    static constexpr const char* kBadges[10] = {
        "WH", "FZ", "FB", "HR", "CP", "SY", "PD", "CH", "SW", "VB"};
    if (mode == 0 && monoPoly) return "MW";
    return (mode >= 0 && mode < 10) ? kBadges[mode] : "FX";
  }

  inline BlueprintZone classifySpatialZone(int mode, const FxRoutingState& rRaw) {
    FxRoutingState r = rRaw;
    sanitizeFxRouting(r);
    switch (mode) {
      case 4:
      case 0:
      case 9:
        return BlueprintZone::HUB_DRIVER;
      case 3:
        return BlueprintZone::HUB_LANE_W2;
      case 7:
        return BlueprintZone::HUB_LANE_W3;
      case 8: {
        const SwellPosition sw = static_cast<SwellPosition>(r.swellPos);
        if (sw == SwellPosition::PRE_FX_INPUT || sw == SwellPosition::POST_FREEZE) {
          return BlueprintZone::PRE_HUB;
        }
        if (sw == SwellPosition::PITCH_VOICES ||
            sw == SwellPosition::SECONDARY_VOICES ||
            sw == SwellPosition::SECONDARY_DUCK) {
          return BlueprintZone::HUB_SWELL;
        }
        if (sw == SwellPosition::ALL_WET_BUSES ||
            sw == SwellPosition::AMBIENT_DUCK ||
            sw == SwellPosition::ALL_WET_DUCK ||
            sw == SwellPosition::AMBIENT_ONLY ||
            sw == SwellPosition::DRY_WET_XFADE) {
          return BlueprintZone::PRE_SUM_WET;
        }
        return BlueprintZone::POST_MIX_MASTER;
      }
      case 1: {
        const FreezeRouteMode fz = static_cast<FreezeRouteMode>(r.freezeMode);
        if (fz == FreezeRouteMode::PRE_SYNTH_SERIAL ||
            fz == FreezeRouteMode::POST_SYNTH_SERIAL ||
            fz == FreezeRouteMode::ADDITIVE_PRE_HUB) {
          return BlueprintZone::PRE_HUB;
        }
        return BlueprintZone::LOWER_BYPASS;
      }
      case 5: {
        const SynthPosition sy = static_cast<SynthPosition>(r.synthPos);
        if (sy == SynthPosition::PRE_FREEZE || sy == SynthPosition::POST_FREEZE) {
          return BlueprintZone::PRE_HUB;
        }
        if (sy == SynthPosition::POST_WHAMMY_VOICE || sy == SynthPosition::PARALLEL_WHAMMY) {
          return BlueprintZone::HUB_LANE_W1;
        }
        if (sy == SynthPosition::POST_HARMONY_VOICE || sy == SynthPosition::PARALLEL_HARMONY) {
          return BlueprintZone::HUB_LANE_W2;
        }
        if (sy == SynthPosition::POST_CHORUS_VOICE || sy == SynthPosition::PARALLEL_CHORUS) {
          return BlueprintZone::HUB_LANE_W3;
        }
        if (sy == SynthPosition::POST_FEEDBACK || sy == SynthPosition::PARALLEL_FEEDBACK) {
          return BlueprintZone::HUB_LANE_FB;
        }
        if (sy == SynthPosition::POST_MIX_MASTER) {
          return BlueprintZone::POST_MIX_MASTER;
        }
        return BlueprintZone::LOWER_BYPASS;
      }
      case 6: {
        const PadSourceTap pd = static_cast<PadSourceTap>(r.padSource);
        if (pd == PadSourceTap::WHAMMY_W1) return BlueprintZone::HUB_LANE_W1;
        if (pd == PadSourceTap::HARMONY_W2) return BlueprintZone::HUB_LANE_W2;
        if (pd == PadSourceTap::CHORUS_W3) return BlueprintZone::HUB_LANE_W3;
        if (pd == PadSourceTap::FEEDBACK_FB) return BlueprintZone::HUB_LANE_FB;
        return BlueprintZone::LOWER_BYPASS;
      }
      case 2:
      default: {
        const FeedbackSourceTap fb = static_cast<FeedbackSourceTap>(r.fbSource);
        if (fb == FeedbackSourceTap::WHAMMY_W1) return BlueprintZone::HUB_LANE_W1;
        if (fb == FeedbackSourceTap::HARMONY_W2) return BlueprintZone::HUB_LANE_W2;
        if (fb == FeedbackSourceTap::CHORUS_W3) return BlueprintZone::HUB_LANE_W3;
        if (fb == FeedbackSourceTap::PITCH_HUB || fb == FeedbackSourceTap::PITCH_HUB_SUBMIX) {
          return BlueprintZone::HUB_LANE_FB;
        }
        return BlueprintZone::LOWER_BYPASS;
      }
    }
  }

  struct PendingSlotItem {
    int8_t mode;
    bool isGhost;
    const char* label;
  };

  inline void placeHorizontalRow(ChainBlueprintLayout& out,
                                 const ChainEditorSession& sess,
                                 BlueprintZone zone,
                                 int16_t x0,
                                 int16_t x1,
                                 int16_t centerY,
                                 int16_t boxH,
                                 int16_t prefW,
                                 int16_t minW,
                                 const PendingSlotItem* items,
                                 uint8_t count,
                                 bool isTray = false) {
    if (count == 0) return;
    const int16_t avail = static_cast<int16_t>(x1 - x0);
    const int16_t gap = (count <= 4u) ? 2 : 1;
    int16_t w = static_cast<int16_t>((avail - gap * static_cast<int16_t>(count - 1u)) / static_cast<int16_t>(count));
    if (w > prefW) w = prefW;
    if (w < minW) w = minW;
    int16_t total = static_cast<int16_t>(static_cast<int16_t>(count) * w + static_cast<int16_t>(count - 1u) * gap);
    if (total > avail && count > 1u) {
      w = static_cast<int16_t>((avail - static_cast<int16_t>(count - 1u)) / static_cast<int16_t>(count));
      total = static_cast<int16_t>(static_cast<int16_t>(count) * w + static_cast<int16_t>(count - 1u));
    }
    const int16_t startX = static_cast<int16_t>(x0 + ((avail > total) ? ((avail - total) / 2) : 0));
    const int16_t topY = static_cast<int16_t>(centerY - (boxH / 2));

    for (uint8_t i = 0; i < count; ++i) {
      BlueprintNodeBox box = {};
      const int16_t actualGap = (static_cast<int16_t>(count) * w + static_cast<int16_t>(count - 1u) * gap <= avail) ? gap : 1;
      box.x = static_cast<int16_t>(startX + static_cast<int16_t>(i) * (w + actualGap));
      box.y = topY;
      box.w = w;
      box.h = boxH;
      box.modeIndex = items[i].mode;
      box.zone = zone;
      box.isGhost = items[i].isGhost;
      box.isFocused = (items[i].mode >= 0 && static_cast<uint8_t>(items[i].mode) == sess.cursorMode && !items[i].isGhost);
      box.isModified = (items[i].mode >= 0) ? sess.isModeModified(static_cast<uint8_t>(items[i].mode)) : false;
      box.isEnabledInDraft = (items[i].mode >= 0) ? sess.isEffectVisibleInDraft(items[i].mode) : true;
      snprintf(box.label, sizeof(box.label), "%s", items[i].label);

      if (isTray) {
        if (out.trayCount < 10u) out.trayNodes[out.trayCount++] = box;
      } else {
        if (out.nodeCount < 28u) out.nodes[out.nodeCount++] = box;
      }
    }
  }

  inline void buildChainBlueprintLayout(const ChainEditorSession& sess, ChainBlueprintLayout& out) {
    out = ChainBlueprintLayout{};

    {
      BlueprintNodeBox inBox = {2, 34, 16, 11, -1, BlueprintZone::ENDPOINT, false, false, false, true, "IN"};
      out.nodes[out.nodeCount++] = inBox;
    }

    PendingSlotItem preItems[5] = {};      uint8_t nPre = 0;
    PendingSlotItem hubSwItems[2] = {};    uint8_t nHubSw = 0;
    PendingSlotItem laneItems[4][5] = {};  uint8_t nLane[4] = {0, 0, 0, 0};
    PendingSlotItem lowerItems[6] = {};    uint8_t nLower = 0;
    PendingSlotItem postPreSum[2] = {};    uint8_t nPostPreSum = 0;
    PendingSlotItem postAfterSum[4] = {};  uint8_t nPostAfterSum = 0;

    auto pushZoneItem = [&](BlueprintZone z, int8_t m, bool ghost, const char* lbl) {
      switch (z) {
        case BlueprintZone::PRE_HUB:
          if (nPre < 5u) preItems[nPre++] = {m, ghost, lbl};
          break;
        case BlueprintZone::HUB_SWELL:
          if (nHubSw < 2u) hubSwItems[nHubSw++] = {m, ghost, lbl};
          break;
        case BlueprintZone::HUB_LANE_W1:
          if (nLane[0] < 5u) laneItems[0][nLane[0]++] = {m, ghost, lbl};
          break;
        case BlueprintZone::HUB_LANE_W2:
          if (nLane[1] < 5u) laneItems[1][nLane[1]++] = {m, ghost, lbl};
          break;
        case BlueprintZone::HUB_LANE_W3:
          if (nLane[2] < 5u) laneItems[2][nLane[2]++] = {m, ghost, lbl};
          break;
        case BlueprintZone::HUB_LANE_FB:
          if (nLane[3] < 5u) laneItems[3][nLane[3]++] = {m, ghost, lbl};
          break;
        case BlueprintZone::LOWER_BYPASS:
          if (nLower < 6u) lowerItems[nLower++] = {m, ghost, lbl};
          break;
        case BlueprintZone::PRE_SUM_WET:
          if (nPostPreSum < 2u) postPreSum[nPostPreSum++] = {m, ghost, lbl};
          break;
        case BlueprintZone::POST_MIX_MASTER:
          if (nPostAfterSum < 4u) postAfterSum[nPostAfterSum++] = {m, ghost, lbl};
          break;
        default:
          break;
      }
    };

    int liveOrder[10] = {};
    int draftOrder[10] = {};
    const int liveCo = buildLinearChainOrder(sess.liveRouting, liveOrder);
    const int co = buildLinearChainOrder(sess.draftRouting, draftOrder);

    const int focusM = sess.cursorMode;
    const BlueprintZone liveFocusZ = classifySpatialZone(focusM, sess.liveRouting);
    const BlueprintZone draftFocusZ = classifySpatialZone(focusM, sess.draftRouting);
    const bool bothVis = sess.isEffectVisibleInLive(focusM) && sess.isEffectVisibleInDraft(focusM);
    const bool focusMovedZone = bothVis && (liveFocusZ != draftFocusZ);

    int livePreRank = -1, draftPreRank = -1, rnk = 0;
    if (bothVis && liveFocusZ == BlueprintZone::PRE_HUB && draftFocusZ == BlueprintZone::PRE_HUB) {
      for (int i = 0; i < liveCo; ++i) {
        const int m = liveOrder[i];
        if (!sess.isEffectVisibleInLive(m)) continue;
        if (classifySpatialZone(m, sess.liveRouting) != BlueprintZone::PRE_HUB) continue;
        if (m == focusM) livePreRank = rnk;
        ++rnk;
      }
      rnk = 0;
      for (int i = 0; i < co; ++i) {
        const int m = draftOrder[i];
        if (!sess.isEffectVisibleInDraft(m)) continue;
        if (classifySpatialZone(m, sess.draftRouting) != BlueprintZone::PRE_HUB) continue;
        if (m == focusM) draftPreRank = rnk;
        ++rnk;
      }
    }
    const bool intraPreMoved = (livePreRank >= 0 && draftPreRank >= 0 && livePreRank != draftPreRank);

    if (focusMovedZone && liveFocusZ != BlueprintZone::HUB_DRIVER) {
      pushZoneItem(liveFocusZ, static_cast<int8_t>(focusM), true,
                   shortBadgeForMode(focusM, sess.liveMonoPoly));
    }

    int curPreIdx = 0;
    for (int i = 0; i < co; ++i) {
      const int m = draftOrder[i];
      if (!sess.isEffectVisibleInDraft(m)) continue;
      const BlueprintZone z = classifySpatialZone(m, sess.draftRouting);
      if (z == BlueprintZone::HUB_DRIVER) continue;
      if (intraPreMoved && z == BlueprintZone::PRE_HUB && curPreIdx == livePreRank && livePreRank < draftPreRank) {
        pushZoneItem(BlueprintZone::PRE_HUB, static_cast<int8_t>(focusM), true,
                     shortBadgeForMode(focusM, sess.liveMonoPoly));
      }
      pushZoneItem(z, static_cast<int8_t>(m), false,
                   shortBadgeForMode(m, sess.draftMonoPoly));
      if (intraPreMoved && z == BlueprintZone::PRE_HUB && curPreIdx == livePreRank && livePreRank > draftPreRank) {
        pushZoneItem(BlueprintZone::PRE_HUB, static_cast<int8_t>(focusM), true,
                     shortBadgeForMode(focusM, sess.liveMonoPoly));
      }
      if (z == BlueprintZone::PRE_HUB) ++curPreIdx;
    }

    placeHorizontalRow(out, sess, BlueprintZone::PRE_HUB, 20, 89, 39, 11, 20, 12, preItems, nPre);

    PendingSlotItem driverStack[3] = {};
    uint8_t nDrv = 0;
    if (sess.isEffectVisibleInDraft(4)) driverStack[nDrv++] = {4, false, "CP"};
    driverStack[nDrv++] = {0, false, shortBadgeForMode(0, sess.draftMonoPoly)};
    if (sess.isEffectVisibleInDraft(9)) driverStack[nDrv++] = {9, false, "VB"};

    const int16_t drvStartY = (nDrv == 1u) ? 42 : ((nDrv == 2u) ? 35 : 25);
    const int16_t drvStepY  = 16;
    for (uint8_t i = 0; i < nDrv && out.nodeCount < 28u; ++i) {
      BlueprintNodeBox b = {};
      b.x = 94;
      b.y = static_cast<int16_t>(drvStartY + static_cast<int16_t>(i) * drvStepY);
      b.w = 18;
      b.h = 11;
      b.modeIndex = driverStack[i].mode;
      b.zone = BlueprintZone::HUB_DRIVER;
      b.isGhost = false;
      b.isFocused = (static_cast<uint8_t>(b.modeIndex) == sess.cursorMode);
      b.isModified = sess.isModeModified(static_cast<uint8_t>(b.modeIndex));
      b.isEnabledInDraft = sess.isEffectVisibleInDraft(b.modeIndex);
      snprintf(b.label, sizeof(b.label), "%s", driverStack[i].label);
      out.nodes[out.nodeCount++] = b;
    }

    int16_t lanesX0 = 119;
    if (nHubSw > 0u) {
      placeHorizontalRow(out, sess, BlueprintZone::HUB_SWELL, 116, 132, 45, 11, 16, 12, hubSwItems, nHubSw);
      lanesX0 = 138;
    }
    static constexpr BlueprintZone kLaneZones[4] = {
        BlueprintZone::HUB_LANE_W1, BlueprintZone::HUB_LANE_W2,
        BlueprintZone::HUB_LANE_W3, BlueprintZone::HUB_LANE_FB};
    for (int ln = 0; ln < 4; ++ln) {
      placeHorizontalRow(out, sess, kLaneZones[ln], lanesX0, 223, out.laneY[ln], 10, 19, 12, laneItems[ln], nLane[ln]);
    }

    out.hasLowerLane = (nLower > 0u);
    if (out.hasLowerLane) {
      placeHorizontalRow(out, sess, BlueprintZone::LOWER_BYPASS, 91, 227, out.lowerLaneY, 11, 21, 13, lowerItems, nLower);
    }

    PendingSlotItem masterSeq[6] = {};
    uint8_t nMst = 0;
    for (uint8_t i = 0; i < nPostPreSum && nMst < 6u; ++i) masterSeq[nMst++] = postPreSum[i];
    if (nMst < 6u) masterSeq[nMst++] = {-1, false, "MX"};
    for (uint8_t i = 0; i < nPostAfterSum && nMst < 6u; ++i) masterSeq[nMst++] = postAfterSum[i];
    if (sess.liveVolumeMode && nMst < 6u) masterSeq[nMst++] = {-1, false, "VL"};

    placeHorizontalRow(out, sess, BlueprintZone::POST_MIX_MASTER, 229, 296, 39, 11, 19, 12, masterSeq, nMst);

    if (out.nodeCount < 28u) {
      BlueprintNodeBox outBox = {298, 34, 20, 11, -1, BlueprintZone::ENDPOINT, false, false, false, true, "OUT"};
      out.nodes[out.nodeCount++] = outBox;
    }

    PendingSlotItem trayItems[10] = {};
    uint8_t nTray = 0;
    if (!sess.isEffectVisibleInDraft(0)) {
      trayItems[nTray++] = {0, false, "WH"};
    }
    for (int i = 0; i < 9; ++i) {
      const uint8_t m = kAddTrayOrder[i];
      if (!sess.isEffectVisibleInDraft(m)) {
        trayItems[nTray++] = {static_cast<int8_t>(m), false, shortBadgeForMode(m, false)};
      }
    }
    placeHorizontalRow(out, sess, BlueprintZone::ADD_TRAY, 36, 316, 100, 11, 24, 18, trayItems, nTray, true);
  }

} // namespace ChainBlueprintBuilder
