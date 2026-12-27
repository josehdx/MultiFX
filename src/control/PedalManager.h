#pragma once

#include <Arduino.h>
#include <math.h>
#include "Config.h"
#if USE_ESP32S3_ADC_DMA
  #include "AdcDmaSampler.h"
#endif

// Legacy constants retained for compatibility with existing headers
const int TRS_UNPLUGGED_VOLTAGE = 4050;
const int TRS_PLUGGED_VOLTAGE   = 3900;
const int TRS_INSERTION_LOCKOUT = 300;
const int PEDAL_OUTER_DEADZONE  = static_cast<int>(PEDAL_OUTER_DEADZONE_F);

const int PB1_DEFAULT_MIN       = 0;
const int PB1_DEFAULT_MAX       = 3985;
const int PB2_DEFAULT_MIN       = 0;
const int PB2_DEFAULT_MAX       = 3985;
const int PB3_DEFAULT_MIN       = 0;
const int PB3_DEFAULT_MAX       = 3985;
const int PAR_DEFAULT_MIN       = 50;
const int PAR_DEFAULT_MAX       = 4000;

const int CENTER_MIDI_VAL       = 8192;
const int MAX_MIDI_VAL          = 16383;
const int MIN_MIDI_VAL          = 0;
const int DEADZONE_SIZE         = static_cast<int>(PEDAL_CENTER_DEADZONE_F);

struct PedalDspState {
  uint8_t  pin                = 0;
  bool     isBipolar          = true;   // true = spring-centered pitch bend (e.g. TOCOS RVQ28YS)
  bool     invertPolarity     = false;
  bool     hasUnplugPullup    = false;  // MUST remain false on J2/J3/J4 unless physical pull-up added

  // Calibration points in raw 12-bit float space (0.0f .. 4095.0f)
  // Defaults assume 470R top scaling resistor on 5k TOCOS RVQ28YS; override via NVS or startup auto-zero!
  float    rawMin             = 0.0f;
  float    rawCenter          = 1992.0f;
  float    rawMax             = 3985.0f;
  float    centerDeadzoneRaw  = PEDAL_CENTER_DEADZONE_F;
  float    outerDeadzoneRaw   = PEDAL_OUTER_DEADZONE_F;

  // Filter & output state
  bool     emaInitialized     = false;
  float    emaFast            = 1992.0f;
  float    emaOut             = 1992.0f;
  int32_t  stable14Bit        = 8192;   // 0..16383 (8192 = exact pitch-bend center)
  int32_t  stable7Bit         = 0;      // 0..127
  uint8_t  idleTicks          = MIDI_HYST_RELOCK_TICKS; // boots parked/locked
};

class PedalDspProcessor {
public:
  // Capture resting spring-return center at boot (average ~20-40 ms of DMA samples)
  // Call ONLY when user is not pressing the bipolar pedal at power-up, or from UI "Calibrate Center".
  static void captureCenter(PedalDspState& ch, float measuredRawCenter) {
    if (measuredRawCenter > 1200.0f && measuredRawCenter < 2900.0f) {
      ch.rawCenter      = measuredRawCenter;
      ch.emaFast        = measuredRawCenter;
      ch.emaOut         = measuredRawCenter;
      ch.emaInitialized = true;
      ch.stable14Bit    = 8192;
      ch.stable7Bit     = 64;
      ch.idleTicks      = MIDI_HYST_RELOCK_TICKS;
    }
  }

  // Feed one 5 ms DMA block-averaged float sample (0.0f .. 4095.0f).
  // Returns true if stable14Bit (for bipolar/14-bit) or stable7Bit (for 7-bit CC) changed cleanly.
  static bool updateChannel(PedalDspState& ch, float blockMeanRaw, bool& outChanged14Bit, bool& outChanged7Bit) {
    outChanged14Bit = false;
    outChanged7Bit  = false;

    // 1. Optional unplug safety reset (ONLY if jack has an actual pull-up resistor!)
    if (ch.hasUnplugPullup && blockMeanRaw >= PEDAL_UNPLUG_RAW_THRESHOLD) {
      int32_t safe14 = ch.isBipolar ? 8192 : 0;
      if (ch.stable14Bit != safe14) {
        ch.stable14Bit  = safe14;
        ch.stable7Bit   = safe14 >> 7;
        outChanged14Bit = true;
        outChanged7Bit  = true;
      }
      ch.idleTicks = MIDI_HYST_RELOCK_TICKS;
      return outChanged14Bit || outChanged7Bit;
    }

    // 2. Initialize dual-stage float EMA on first sample
    if (!ch.emaInitialized) {
      ch.emaFast        = blockMeanRaw;
      ch.emaOut         = blockMeanRaw;
      ch.emaInitialized = true;
    }

    // 3. Adaptive asymmetric float EMA:
    //    - Fast pre-filter tracks real foot velocity
    //    - Motion detector smoothly blends alpha between 0.06 (parked) and 0.45 (fast bend)
    ch.emaFast += 0.55f * (blockMeanRaw - ch.emaFast);
    float motion = fabsf(ch.emaFast - ch.emaOut);

    float t = (motion - PEDAL_EMA_MOTION_LO_RAW) /
              (PEDAL_EMA_MOTION_HI_RAW - PEDAL_EMA_MOTION_LO_RAW);
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;

    float alpha = PEDAL_EMA_ALPHA_SLOW + t * (PEDAL_EMA_ALPHA_FAST - PEDAL_EMA_ALPHA_SLOW);
    ch.emaOut += alpha * (blockMeanRaw - ch.emaOut);

    // 4. Map smoothed float raw value -> continuous 14-bit value (0..16383)
    int32_t target14 = ch.isBipolar ? mapBipolar14Bit(ch, ch.emaOut)
                                    : mapUnipolar14Bit(ch, ch.emaOut);

    // 5. Velocity-gated dynamic breakout hysteresis (8 parked / 3 moving)
    //    WITH exact snap-to-endpoints and snap-to-center (8192)
    bool snapPoint = (target14 == 0) || (target14 == 16383) ||
                     (ch.isBipolar && target14 == 8192);

    const bool    isParked   = (ch.idleTicks >= MIDI_HYST_RELOCK_TICKS);
    const int32_t activeHyst = isParked ? MIDI_HYST_14BIT_PARKED : MIDI_HYST_14BIT_MOVING;
    const int32_t diff14     = abs(target14 - ch.stable14Bit);

    if (snapPoint) {
      if (ch.stable14Bit != target14) {
        ch.stable14Bit  = target14;
        outChanged14Bit = true;
      }
      ch.idleTicks = MIDI_HYST_RELOCK_TICKS;
    } else if (diff14 >= activeHyst) {
      ch.stable14Bit  = target14;
      outChanged14Bit = true;
      if (diff14 >= MIDI_HYST_14BIT_PARKED || motion >= MIDI_HYST_HOLD_MOTION_RAW) {
        ch.idleTicks = 0;
      } else if (ch.idleTicks < MIDI_HYST_RELOCK_TICKS) {
        ch.idleTicks++;
      }
    } else {
      if (ch.idleTicks < MIDI_HYST_RELOCK_TICKS) {
        ch.idleTicks++;
      }
    }

    // 6. Derive flicker-free 7-bit CC (0..127) with ~0.75-LSB hysteresis in 14-bit space
    int32_t candidate7 = ch.stable14Bit >> 7; // 0..127
    if (candidate7 == 0 || candidate7 == 127) {
      if (ch.stable7Bit != candidate7) {
        ch.stable7Bit  = candidate7;
        outChanged7Bit = true;
      }
    } else {
      // Require ~0.75 of a 7-bit step (96 counts in 14-bit units) to flip 7-bit CC
      int32_t current7CenterIn14 = (ch.stable7Bit << 7) + 64;
      if (abs(target14 - current7CenterIn14) >= 96) {
        int32_t next7 = target14 >> 7;
        if (next7 < 0)   next7 = 0;
        if (next7 > 127) next7 = 127;
        if (next7 != ch.stable7Bit) {
          ch.stable7Bit  = next7;
          outChanged7Bit = true;
        }
      }
    }

    return outChanged14Bit || outChanged7Bit;
  }

  // Exact piecewise-linear bipolar 14-bit mapper for TOCOS RVQ28YS (0..8192..16383)
  static int32_t mapBipolar14Bit(const PedalDspState& ch, float raw) {
    const float loStop = ch.rawMin + ch.outerDeadzoneRaw;
    const float hiStop = ch.rawMax - ch.outerDeadzoneRaw;
    const float cLo    = ch.rawCenter - ch.centerDeadzoneRaw;
    const float cHi    = ch.rawCenter + ch.centerDeadzoneRaw;

    float norm = 0.0f; // -1.0f .. +1.0f

    if (raw >= cLo && raw <= cHi) {
      norm = 0.0f; // Locked inside center plateau -> exact 8192
    } else if (raw < cLo) {
      if (raw <= loStop || cLo <= loStop + 1.0f) {
        norm = -1.0f;
      } else {
        norm = -((cLo - raw) / (cLo - loStop)); // -1.0f .. 0.0f
      }
    } else { // raw > cHi
      if (raw >= hiStop || hiStop <= cHi + 1.0f) {
        norm = +1.0f;
      } else {
        norm = +((raw - cHi) / (hiStop - cHi)); // 0.0f .. +1.0f
      }
    }

    if (ch.invertPolarity) {
      norm = -norm;
    }

    int32_t out14;
    if (norm == 0.0f) {
      out14 = 8192;
    } else if (norm < 0.0f) {
      // -1.0f -> 0, 0.0f -> 8192 (span = 8192)
      out14 = static_cast<int32_t>(lroundf(8192.0f + norm * 8192.0f));
    } else {
      // 0.0f -> 8192, +1.0f -> 16383 (span = 8191)
      out14 = static_cast<int32_t>(lroundf(8192.0f + norm * 8191.0f));
    }

    if (out14 < 0)     out14 = 0;
    if (out14 > 16383) out14 = 16383;
    return out14;
  }

  // Unipolar 14-bit mapper for standard expression pedals / knobs (0..16383)
  static int32_t mapUnipolar14Bit(const PedalDspState& ch, float raw) {
    const float loStop = ch.rawMin + ch.outerDeadzoneRaw;
    const float hiStop = ch.rawMax - ch.outerDeadzoneRaw;

    float norm = 0.0f;
    if (hiStop > loStop + 1.0f) {
      norm = (raw - loStop) / (hiStop - loStop);
    }
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;

    if (ch.invertPolarity) {
      norm = 1.0f - norm;
    }

    int32_t out14 = static_cast<int32_t>(lroundf(norm * 16383.0f));
    if (out14 < 0)     out14 = 0;
    if (out14 > 16383) out14 = 16383;
    return out14;
  }
};

class PedalManager {
private:
#if USE_ESP32S3_ADC_DMA
    AdcDmaSampler _dmaSampler;
#endif
    uint32_t _lastDspUs = 0;

    PedalDspState _pb1;
    PedalDspState _pb2;
    PedalDspState _pb3;
    PedalDspState _par[5];

    bool _changedA = false;
    bool _changedB = false;
    bool _changedC = false;
    bool _changedPar[5] = {false, false, false, false, false};

    bool _unpluggedA = false;
    bool _unpluggedB = false;
    bool _unpluggedC = false;

    int _recoveryFrames = 0;

    int _calA = CENTER_MIDI_VAL;
    int _calB = CENTER_MIDI_VAL;
    int _calC = CENTER_MIDI_VAL;
    int _calPar[5] = {64, 64, 64, 64, 64};

    int _lastMidiA = CENTER_MIDI_VAL;
    int _lastMidiB = CENTER_MIDI_VAL;
    int _lastMidiC = CENTER_MIDI_VAL;
    int _lastMidiPar[5] = {64, 64, 64, 64, 64};

    bool _pb3WhammyLock = true;
    int  _pb3WhammyRef  = -1;
    int  _lockedOutWhammy = CENTER_MIDI_VAL;

    bool _pb3VolLock = true;
    int  _pb3VolRef  = -1;
    int  _lockedOutVol = MAX_MIDI_VAL;

    void initDefaultChannelStates() {
        _pb1.pin = 1;
        _pb1.isBipolar = true;
        _pb1.hasUnplugPullup = false;
        _pb1.rawMin = 0.0f;
        _pb1.rawCenter = 1992.0f;
        _pb1.rawMax = 3985.0f;
        _pb1.centerDeadzoneRaw = PEDAL_CENTER_DEADZONE_F;
        _pb1.outerDeadzoneRaw = PEDAL_OUTER_DEADZONE_F;

        _pb2.pin = 2;
        _pb2.isBipolar = true;
        _pb2.hasUnplugPullup = false;
        _pb2.rawMin = 0.0f;
        _pb2.rawCenter = 1992.0f;
        _pb2.rawMax = 3985.0f;
        _pb2.centerDeadzoneRaw = PEDAL_CENTER_DEADZONE_F;
        _pb2.outerDeadzoneRaw = PEDAL_OUTER_DEADZONE_F;

#if defined(TARGET_LILYGO)
        _pb3.pin = 10;
#else
        _pb3.pin = 5;
#endif
        _pb3.isBipolar = false;
        _pb3.hasUnplugPullup = false;
        _pb3.rawMin = 1000.0f;
        _pb3.rawCenter = 1992.0f;
        _pb3.rawMax = 3000.0f;
        _pb3.centerDeadzoneRaw = PEDAL_CENTER_DEADZONE_F;
        _pb3.outerDeadzoneRaw = PEDAL_OUTER_DEADZONE_F;
        _pb3.stable14Bit = CENTER_MIDI_VAL;
        _pb3.stable7Bit = 64;

#if defined(TARGET_LILYGO)
        // Only PAR1 (GPIO 3) is wired on LilyGO carrier; remaining slots unassigned (0)
        const uint8_t parPins[5] = {3, 0, 0, 0, 0};
#else
        const uint8_t parPins[5] = {3, 4, 6, 7, 11};
#endif
        for (int i = 0; i < 5; ++i) {
            _par[i].pin = parPins[i];
            _par[i].isBipolar = false;
            _par[i].hasUnplugPullup = false;
            _par[i].rawMin = static_cast<float>(PAR_DEFAULT_MIN);
            _par[i].rawCenter = 2048.0f;
            _par[i].rawMax = static_cast<float>(PAR_DEFAULT_MAX);
            _par[i].centerDeadzoneRaw = 0.0f;
            _par[i].outerDeadzoneRaw = 50.0f;
            _par[i].stable14Bit = CENTER_MIDI_VAL;
            _par[i].stable7Bit = 64;
        }
    }

    float readPinFloat(uint8_t pin) {
        if (pin == 0) return 0.0f;
#if USE_ESP32S3_ADC_DMA
        if (pin >= 1 && pin <= 10 && _dmaSampler.isStarted()) {
            return _dmaSampler.readChannelFloat(pin);
        }
#endif
        // Safe fallback for ADC2 onboard pot pins (GPIO 11, 12, 13, 16) or non-DMA targets
        return static_cast<float>(analogRead(pin));
    }

    void processFloat(float rawA, float rawB, float rawC, const float rawPars[5], bool isVolumeMode, bool invertPB3) {
        _changedA = false;
        _changedB = false;
        _changedC = false;
        for (int i = 0; i < 5; ++i) {
            _changedPar[i] = false;
        }

        _pb3.invertPolarity = invertPB3;

        // Track unplug status ONLY when physical pull-up unplug detection is explicitly enabled
        if (_pb1.hasUnplugPullup) {
            if (rawA >= PEDAL_UNPLUG_RAW_THRESHOLD) _unpluggedA = true;
            else if (rawA < static_cast<float>(TRS_PLUGGED_VOLTAGE)) _unpluggedA = false;
        } else {
            _unpluggedA = false;
        }

        if (_pb2.hasUnplugPullup) {
            if (rawB >= PEDAL_UNPLUG_RAW_THRESHOLD) _unpluggedB = true;
            else if (rawB < static_cast<float>(TRS_PLUGGED_VOLTAGE)) _unpluggedB = false;
        } else {
            _unpluggedB = false;
        }

        if (_pb3.hasUnplugPullup) {
            if (rawC >= PEDAL_UNPLUG_RAW_THRESHOLD) _unpluggedC = true;
            else if (rawC < static_cast<float>(TRS_PLUGGED_VOLTAGE)) _unpluggedC = false;
        } else {
            _unpluggedC = false;
        }

        if (_recoveryFrames > 0) {
            _recoveryFrames--;
        } else if (!_unpluggedC) {
            // Expanding-only min/max tracking for PB3 (NO leakTimer) so a linear expression
            // pedal with partial mechanical travel still maps cleanly from 0 to 16383.
            if (rawC >= 0.0f && rawC < _pb3.rawMin) {
                _pb3.rawMin = rawC;
            }
            if (rawC <= 4095.0f && rawC > _pb3.rawMax) {
                _pb3.rawMax = rawC;
            }
        }

        bool chA14 = false, chA7 = false;
        bool chB14 = false, chB7 = false;
        bool chC14 = false, chC7 = false;

        PedalDspProcessor::updateChannel(_pb1, rawA, chA14, chA7);
        PedalDspProcessor::updateChannel(_pb2, rawB, chB14, chB7);
        PedalDspProcessor::updateChannel(_pb3, rawC, chC14, chC7);

        _calA = _pb1.stable14Bit;
        _calB = _pb2.stable14Bit;
        _calC = _pb3.stable14Bit;
        _changedA = chA14;
        _changedB = chB14;
        _changedC = isVolumeMode ? chC7 : chC14;

        for (int i = 0; i < 5; ++i) {
            if (_par[i].pin != 0 || rawPars[i] > 0.0f) {
                bool chP14 = false, chP7 = false;
                PedalDspProcessor::updateChannel(_par[i], rawPars[i], chP14, chP7);
                _calPar[i] = _par[i].stable7Bit;
                _changedPar[i] = chP7;
            }
        }

        if (!isVolumeMode) {
            if (_pb3WhammyLock) {
                if (_pb3WhammyRef == -1) _pb3WhammyRef = _calC;
                if (abs(_calC - _pb3WhammyRef) > 400) {
                    _pb3WhammyLock = false;
                } else {
                    _calC = _lockedOutWhammy;
                    _changedC = false;
                }
            }
        } else {
            if (_pb3VolLock) {
                if (_pb3VolRef == -1) _pb3VolRef = _calC;
                if (abs(_calC - _pb3VolRef) > 400) {
                    _pb3VolLock = false;
                } else {
                    _calC = _lockedOutVol;
                    _changedC = false;
                }
            }
        }

        if (_unpluggedA || _recoveryFrames > 0) {
            _calA = CENTER_MIDI_VAL;
            _changedA = false;
        }
        if (_unpluggedB || _recoveryFrames > 0) {
            _calB = CENTER_MIDI_VAL;
            _changedB = false;
        }
        if (_unpluggedC || _recoveryFrames > 0) {
            _calC = isVolumeMode ? MAX_MIDI_VAL : CENTER_MIDI_VAL;
            _changedC = false;
        }
    }

public:
    PedalManager() {
        initDefaultChannelStates();
    }

    // Initialize ADC1 continuous DMA and optionally auto-zero bipolar centers at boot.
    // Only GPIO 1..10 (ADC1 on ESP32-S3) are ever enrolled into AdcDmaSampler.
    bool begin(const uint8_t* adc1Pins = nullptr, size_t adc1PinCount = 0, bool autoZeroCenter = true) {
        initDefaultChannelStates();
        _lastDspUs = micros();

#if USE_ESP32S3_ADC_DMA
  #if defined(TARGET_LILYGO)
        static const uint8_t kDefaultAdc1Pins[] = {1, 2, 3, 4, 10};
  #else
        static const uint8_t kDefaultAdc1Pins[] = {1, 2, 3, 4, 5, 6, 7};
  #endif
        const uint8_t* pinsToUse = adc1Pins ? adc1Pins : kDefaultAdc1Pins;
        size_t countToUse = adc1Pins ? adc1PinCount : (sizeof(kDefaultAdc1Pins) / sizeof(kDefaultAdc1Pins[0]));

        if (!_dmaSampler.begin(pinsToUse, countToUse)) {
            return false;
        }

        // Brief warm-up to fill the DMA accumulator with clean samples before auto-zero
        delay(20);
        _dmaSampler.poll();

        if (autoZeroCenter) {
            if (_pb1.pin >= 1 && _pb1.pin <= 10) {
                float c1 = _dmaSampler.readChannelFloat(_pb1.pin);
                PedalDspProcessor::captureCenter(_pb1, c1);
                _unpluggedA = _pb1.hasUnplugPullup && (c1 >= PEDAL_UNPLUG_RAW_THRESHOLD);
            }
            if (_pb2.pin >= 1 && _pb2.pin <= 10) {
                float c2 = _dmaSampler.readChannelFloat(_pb2.pin);
                PedalDspProcessor::captureCenter(_pb2, c2);
                _unpluggedB = _pb2.hasUnplugPullup && (c2 >= PEDAL_UNPLUG_RAW_THRESHOLD);
            }
        }
        return true;
#else
        (void)adc1Pins;
        (void)adc1PinCount;
        (void)autoZeroCenter;
        return false;
#endif
    }

    // Drain pending DMA frames without blocking; call unconditionally every loop() pass.
    void pollDma() {
#if USE_ESP32S3_ADC_DMA
        _dmaSampler.poll();
#endif
    }

    bool isDmaActive() const {
#if USE_ESP32S3_ADC_DMA
        return _dmaSampler.isStarted();
#else
        return false;
#endif
    }

    float peekDmaRaw(uint8_t gpio) const {
#if USE_ESP32S3_ADC_DMA
        return _dmaSampler.peekChannelFloat(gpio);
#else
        (void)gpio;
        return 0.0f;
#endif
    }

    float readDmaRaw(uint8_t gpio) {
#if USE_ESP32S3_ADC_DMA
        return _dmaSampler.readChannelFloat(gpio);
#else
        (void)gpio;
        return 0.0f;
#endif
    }

    // Drain current PAR knob positions and seed _calPar / _lastMidiPar without triggering
    // a MIDI/NVS overwrite on boot frame 1.
    void syncInitialPars() {
        pollDma();
        for (int i = 0; i < 5; ++i) {
            if (_par[i].pin != 0) {
                float raw = readPinFloat(_par[i].pin);
                bool chP14 = false, chP7 = false;
                PedalDspProcessor::updateChannel(_par[i], raw, chP14, chP7);
                _calPar[i]      = _par[i].stable7Bit;
                _lastMidiPar[i] = _par[i].stable7Bit;
                _changedPar[i]  = false;
            }
        }
    }

    void pauseDma() {
#if USE_ESP32S3_ADC_DMA
        _dmaSampler.pause();
#endif
    }

    void resumeDma() {
#if USE_ESP32S3_ADC_DMA
        _dmaSampler.resume();
#endif
    }

    // Non-blocking loop update: drains DMA every call, runs DSP at 200 Hz (PEDAL_DSP_INTERVAL_US).
    // Returns true if any pedal or parameter channel changed on this DSP tick.
    bool update(bool isVolumeMode, bool invertPB3) {
        pollDma();

        uint32_t nowUs = micros();
        if (static_cast<uint32_t>(nowUs - _lastDspUs) < PEDAL_DSP_INTERVAL_US) {
            return false;
        }
        _lastDspUs = nowUs;

        float rawA = readPinFloat(_pb1.pin);
        float rawB = readPinFloat(_pb2.pin);
        float rawC = readPinFloat(_pb3.pin);
        float rawPars[5] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
        for (int i = 0; i < 5; ++i) {
            if (_par[i].pin != 0) {
                rawPars[i] = readPinFloat(_par[i].pin);
            }
        }

        processFloat(rawA, rawB, rawC, rawPars, isVolumeMode, invertPB3);
        return hasAnyChange();
    }

    bool hasAnyChange() const {
        if (_changedA || _changedB || _changedC) return true;
        for (int i = 0; i < 5; ++i) {
            if (_changedPar[i]) return true;
        }
        return false;
    }

    void setUnplugPullup(bool pb1Pullup, bool pb2Pullup, bool pb3Pullup) {
        _pb1.hasUnplugPullup = pb1Pullup;
        _pb2.hasUnplugPullup = pb2Pullup;
        _pb3.hasUnplugPullup = pb3Pullup;
    }

    void lockPB3Whammy() {
        _pb3WhammyLock = true;
        _pb3WhammyRef = -1;
        _calC = CENTER_MIDI_VAL;
        _lastMidiC = _calC;
    }

    void lockPB3Volume() {
        _pb3VolLock = true;
        _pb3VolRef = -1;
        _calC = MAX_MIDI_VAL;
        _lastMidiC = _calC;
    }

    void setCenters(int cA, int cB, int cC) {
        PedalDspProcessor::captureCenter(_pb1, static_cast<float>(cA));
        PedalDspProcessor::captureCenter(_pb2, static_cast<float>(cB));

        _unpluggedA = _pb1.hasUnplugPullup && (cA >= static_cast<int>(PEDAL_UNPLUG_RAW_THRESHOLD));
        _unpluggedB = _pb2.hasUnplugPullup && (cB >= static_cast<int>(PEDAL_UNPLUG_RAW_THRESHOLD));
        _unpluggedC = _pb3.hasUnplugPullup && (cC >= static_cast<int>(PEDAL_UNPLUG_RAW_THRESHOLD));
    }

    void triggerSystemRecovery() {
        _recoveryFrames = 50;
    }

    void resetToCenter() {
        _calA = CENTER_MIDI_VAL;
        _calB = CENTER_MIDI_VAL;
        _calC = CENTER_MIDI_VAL;
        _pb1.stable14Bit = CENTER_MIDI_VAL;
        _pb2.stable14Bit = CENTER_MIDI_VAL;
        _pb3.stable14Bit = CENTER_MIDI_VAL;
        _pb1.idleTicks = MIDI_HYST_RELOCK_TICKS;
        _pb2.idleTicks = MIDI_HYST_RELOCK_TICKS;
        _pb3.idleTicks = MIDI_HYST_RELOCK_TICKS;
        _lastMidiA = CENTER_MIDI_VAL;
        _lastMidiB = CENTER_MIDI_VAL;
        _lastMidiC = CENTER_MIDI_VAL;
    }

    // Legacy compatibility wrapper routing integer samples through the float DSP pipeline
    void process(int rawA, int rawB, int rawC, int rPar1, int rPar2, int rPar3, int rPar4, int rPar5, bool isVolumeMode, bool invertPB3) {
        const float rawPars[5] = {
            static_cast<float>(rPar1),
            static_cast<float>(rPar2),
            static_cast<float>(rPar3),
            static_cast<float>(rPar4),
            static_cast<float>(rPar5)
        };
        processFloat(static_cast<float>(rawA), static_cast<float>(rawB), static_cast<float>(rawC), rawPars, isVolumeMode, invertPB3);
    }

    int getCalA() const { return _calA; }
    int getCalB() const { return _calB; }
    int getCalC() const { return _calC; }
    int getCalPar(int index) const { return (index >= 0 && index < 5) ? _calPar[index] : 0; }

    bool hasChangedA() const { return _changedA; }
    bool hasChangedB() const { return _changedB; }
    bool hasChangedC() const { return _changedC; }
    bool hasChangedPar(int index) const { return (index >= 0 && index < 5) ? _changedPar[index] : false; }

    bool isUnpluggedA() const { return _unpluggedA; }
    bool isUnpluggedB() const { return _unpluggedB; }
    bool isUnpluggedC() const { return _unpluggedC; }

    void updateLastMidiA() { _lastMidiA = _calA; }
    void updateLastMidiB() { _lastMidiB = _calB; }
    void updateLastMidiC() { _lastMidiC = _calC; }
    void updateLastMidiPar(int index) { if (index >= 0 && index < 5) _lastMidiPar[index] = _calPar[index]; }

    int getLastMidiA() const { return _lastMidiA; }
    int getLastMidiB() const { return _lastMidiB; }
    int getLastMidiC() const { return _lastMidiC; }
    int getLastMidiPar(int index) const { return (index >= 0 && index < 5) ? _lastMidiPar[index] : 0; }
};
