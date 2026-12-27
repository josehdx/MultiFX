#pragma once

#include <stdint.h>

// ============================================================================
// ADC1 Continuous DMA + 14-Bit Bipolar Pitch Bend Pipeline Configuration
// ============================================================================

#if defined(TARGET_LILYGO) || defined(CONFIG_IDF_TARGET_ESP32S3)
  #define USE_ESP32S3_ADC_DMA          1
#else
  #define USE_ESP32S3_ADC_DMA          0
#endif

// Total sample rate across active ADC1 channels.
// Example: 5 channels -> 60,000 Hz total = 12,000 Hz/channel = ~60 samples per 5 ms update.
//          3 channels -> 60,000 Hz total = 20,000 Hz/channel = ~100 samples per 5 ms update.
static constexpr uint32_t ADC_DMA_SAMPLE_FREQ_HZ      = 60000;
static constexpr uint32_t ADC_DMA_CONV_FRAME_BYTES    = 240;
static constexpr uint32_t ADC_DMA_POOL_BYTES          = 4800;

// Update interval for PedalManager DSP loop (200 Hz = 5000 us)
static constexpr uint32_t PEDAL_DSP_INTERVAL_US       = 5000;

// Raw 12-bit boundary & center deadzone constants (float raw ADC counts, 0.0f..4095.0f)
// Note: TOCOS RVQ28YS already has an 8-degree hardware conductive center flat;
// PEDAL_CENTER_DEADZONE_F = 18.0f adds only ~0.17 deg of electrical noise guard around center.
static constexpr float    PEDAL_OUTER_DEADZONE_F      = 100.0f;
static constexpr float    PEDAL_CENTER_DEADZONE_F     = 18.0f;

// Adaptive asymmetric EMA smoothing coefficients (evaluated at 200 Hz / 5 ms tick)
// Stationary alpha = 0.06f -> heavy ripple rejection when parked or moving slowly
// Fast alpha       = 0.45f -> ~8-10 ms feel during fast pitch-bend throws
static constexpr float    PEDAL_EMA_ALPHA_SLOW        = 0.06f;
static constexpr float    PEDAL_EMA_ALPHA_FAST        = 0.45f;
static constexpr float    PEDAL_EMA_MOTION_LO_RAW     = 2.0f;   // raw counts delta below which alpha = SLOW
static constexpr float    PEDAL_EMA_MOTION_HI_RAW     = 28.0f;  // raw counts delta above which alpha = FAST

// 14-bit Pitch Bend output hysteresis (in 14-bit MIDI units, 0..16383, center = 8192)
// - Use 6 when +3V3_ADC has the 10R + 47uF RC supply filter (~2,730 clean bipolar steps)
// - Use 8 on unfiltered +3.3V rail with BLE/TFT active      (~2,048 clean bipolar steps)
static constexpr int32_t  MIDI_HYST_14BIT             = 8;
static constexpr int32_t  MIDI_HYST_14BIT_PARKED      = MIDI_HYST_14BIT; // 8: ripple lock when stationary
static constexpr int32_t  MIDI_HYST_14BIT_MOVING      = 3;               // 3: ~12-bit granularity while actively sweeping
static constexpr uint8_t  MIDI_HYST_RELOCK_TICKS      = 40;              // 40 * 5 ms = 200 ms idle -> re-lock to PARKED
static constexpr float    MIDI_HYST_HOLD_MOTION_RAW   = 1.5f;            // raw EMA velocity required to keep MOVING unlocked

// 7-bit MIDI CC hysteresis (in 7-bit CC units)
static constexpr int32_t  MIDI_HYST_7BIT_CC           = 1;

// Optional hardware unplug pull-up threshold (ONLY enable on jacks with a physical pull-up!)
// Disabled by default on J2/J3/J4 because ESP32.kicad_sch has no pull-up on PB1/PB2/PB3
// and direct 3.3V pots exceed 4050 near full toe-down.
static constexpr float    PEDAL_UNPLUG_RAW_THRESHOLD  = 4050.0f;
