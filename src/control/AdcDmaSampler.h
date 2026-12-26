#pragma once

#include <Arduino.h>
#include <string.h>
#include "Config.h"

#if USE_ESP32S3_ADC_DMA

#include <esp_idf_version.h>

#if ESP_IDF_VERSION_MAJOR >= 5
  #include "esp_adc/adc_continuous.h"
  #include "hal/adc_types.h"
  #define ADC_DMA_IDF5 1
#else
  #include "driver/adc.h"
  #define ADC_DMA_IDF5 0
#endif

class AdcDmaSampler {
public:
  static constexpr size_t MAX_GPIO = 21; // ESP32-S3 ADC1 GPIOs are all <= GPIO 10

  bool begin(const uint8_t* gpios, size_t count) {
    if (_started) return true;
    if (!gpios || count == 0) return false;

    memset(_sum, 0, sizeof(_sum));
    memset(_cnt, 0, sizeof(_cnt));
    memset(_lastRaw, 0, sizeof(_lastRaw));
    memset(_lastAvg, 0, sizeof(_lastAvg));

#if ADC_DMA_IDF5
    adc_continuous_handle_cfg_t handle_cfg = {};
    handle_cfg.max_store_buf_size = ADC_DMA_POOL_BYTES;
    handle_cfg.conv_frame_size    = ADC_DMA_CONV_FRAME_BYTES;

    if (adc_continuous_new_handle(&handle_cfg, &_handle) != ESP_OK) {
      return false;
    }

    adc_digi_pattern_config_t patterns[10] = {};
    size_t validCount = 0;

    for (size_t i = 0; i < count && validCount < 10; ++i) {
      uint8_t pin = gpios[i];
      // Strict ADC1-only guard: on ESP32-S3, ADC1 is strictly GPIO 1..10.
      if (pin < 1 || pin > 10) {
        continue;
      }
      adc_unit_t unit = ADC_UNIT_1;
      adc_channel_t channel = ADC_CHANNEL_0;
      if (adc_continuous_io_to_channel(pin, &unit, &channel) == ESP_OK &&
          unit == ADC_UNIT_1 && static_cast<size_t>(channel) < 10) {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
        patterns[validCount].atten     = ADC_ATTEN_DB_12;
#else
        patterns[validCount].atten     = ADC_ATTEN_DB_11;
#endif
        patterns[validCount].channel   = channel;
        patterns[validCount].unit      = ADC_UNIT_1;
        patterns[validCount].bit_width = SOC_ADC_DIGI_MAX_BITWIDTH; // 12-bit on ESP32-S3
        _chanToGpio[channel]           = pin;
        validCount++;
      }
    }

    if (validCount == 0) {
      adc_continuous_deinit(_handle);
      _handle = nullptr;
      return false;
    }

    adc_continuous_config_t dig_cfg = {};
    dig_cfg.pattern_num    = static_cast<uint32_t>(validCount);
    dig_cfg.adc_pattern    = patterns;
    dig_cfg.sample_freq_hz = ADC_DMA_SAMPLE_FREQ_HZ;
    dig_cfg.conv_mode      = ADC_CONV_SINGLE_UNIT_1;
#if ESP_IDF_VERSION_MAJOR < 6
    dig_cfg.format         = ADC_DIGI_OUTPUT_FORMAT_TYPE2;
#endif

    if (adc_continuous_config(_handle, &dig_cfg) != ESP_OK) {
      adc_continuous_deinit(_handle);
      _handle = nullptr;
      return false;
    }

    if (adc_continuous_start(_handle) != ESP_OK) {
      adc_continuous_deinit(_handle);
      _handle = nullptr;
      return false;
    }

    _started = true;
    _paused  = false;
    return true;
#else
    // Fallback for older Arduino-ESP32 (IDF 4.4): configure ADC1 12-bit attenuation
    // and perform burst oversampling inside poll() if IDF5 continuous driver is unavailable.
    adc1_config_width(ADC_WIDTH_BIT_12);
    _fallbackCount = 0;
    for (size_t i = 0; i < count && _fallbackCount < 10; ++i) {
      int8_t ch = gpioToAdc1ChannelEsp32S3(gpios[i]);
      if (ch >= 0) {
        adc1_config_channel_atten(static_cast<adc1_channel_t>(ch), ADC_ATTEN_DB_12);
        _fallbackGpios[_fallbackCount] = gpios[i];
        _fallbackChans[_fallbackCount] = static_cast<uint8_t>(ch);
        _fallbackCount++;
      }
    }
    _started = (_fallbackCount > 0);
    _paused  = false;
    return _started;
#endif
  }

  bool isStarted() const { return _started; }
  bool isPaused() const { return _paused; }

#if ADC_DMA_IDF5
  adc_continuous_handle_t getHandle() const { return _handle; }
#endif

  void pause() {
    if (!_started || _paused) return;
#if ADC_DMA_IDF5
    if (_handle) {
      adc_continuous_stop(_handle);
    }
#endif
    _paused = true;
  }

  void resume() {
    if (!_started || !_paused) return;
#if ADC_DMA_IDF5
    if (_handle) {
      adc_continuous_start(_handle);
    }
#endif
    _paused = false;
  }

  // Drain all pending DMA frames without blocking; call every loop() or at start of DSP tick.
  void poll() {
    if (!_started || _paused) return;

#if ADC_DMA_IDF5
    alignas(4) uint8_t buf[ADC_DMA_CONV_FRAME_BYTES];
    uint32_t ret_num = 0;

    // Drain up to 24 frames per poll() to guarantee we never stall the main loop
    for (int iter = 0; iter < 24; ++iter) {
      esp_err_t err = adc_continuous_read(_handle, buf, sizeof(buf), &ret_num, 0);
      if (err == ESP_ERR_INVALID_STATE) {
        // Recover only if not explicitly paused by light sleep
        if (!_paused) {
          adc_continuous_stop(_handle);
          adc_continuous_start(_handle);
        }
        break;
      }
      if (err != ESP_OK || ret_num == 0) {
        break;
      }

      for (uint32_t i = 0; i + sizeof(adc_digi_output_data_t) <= ret_num;
           i += sizeof(adc_digi_output_data_t)) {
        const auto* p = reinterpret_cast<const adc_digi_output_data_t*>(&buf[i]);
        uint32_t chan = p->type2.channel;
        uint32_t data = p->type2.data;
        uint32_t unit = p->type2.unit;

        if (unit == 0 && chan < 10 && data <= 4095) {
          uint8_t gpio = _chanToGpio[chan];
          if (gpio < MAX_GPIO) {
            _sum[gpio] += data;
            _cnt[gpio] += 1;
            _lastRaw[gpio] = static_cast<uint16_t>(data);
          }
        }
      }
    }
#else
    // IDF 4.4 burst-oversampling fallback (16x per channel)
    for (size_t i = 0; i < _fallbackCount; ++i) {
      uint8_t gpio = _fallbackGpios[i];
      adc1_channel_t ch = static_cast<adc1_channel_t>(_fallbackChans[i]);
      uint32_t acc = 0;
      uint32_t last = 0;
      for (int s = 0; s < 16; ++s) {
        last = static_cast<uint32_t>(adc1_get_raw(ch));
        acc += last;
      }
      _sum[gpio] += acc;
      _cnt[gpio] += 16;
      _lastRaw[gpio] = static_cast<uint16_t>(last);
    }
#endif
  }

  // Returns exact floating-point block mean (0.0f .. 4095.0f) since last readChannelFloat()
  float readChannelFloat(uint8_t gpio, uint32_t* outSampleCount = nullptr) {
    if (gpio >= MAX_GPIO || !_started) {
      if (outSampleCount) *outSampleCount = 1;
      return static_cast<float>(analogRead(gpio));
    }

    uint32_t sum = _sum[gpio];
    uint32_t cnt = _cnt[gpio];
    _sum[gpio] = 0;
    _cnt[gpio] = 0;

    if (outSampleCount) {
      *outSampleCount = cnt;
    }

    if (cnt > 0) {
      _lastAvg[gpio] = static_cast<float>(sum) / static_cast<float>(cnt);
    }
    return _lastAvg[gpio];
  }

  // Non-destructive read of the current block mean (or last completed mean) for telemetry/battery.
  float peekChannelFloat(uint8_t gpio) const {
    if (gpio >= MAX_GPIO || !_started) {
      return 0.0f;
    }
    if (_cnt[gpio] > 0) {
      return static_cast<float>(_sum[gpio]) / static_cast<float>(_cnt[gpio]);
    }
    if (_lastAvg[gpio] > 0.0f) {
      return _lastAvg[gpio];
    }
    return static_cast<float>(_lastRaw[gpio]);
  }

private:
#if !ADC_DMA_IDF5
  static int8_t gpioToAdc1ChannelEsp32S3(uint8_t gpio) {
    // On ESP32-S3, GPIO 1..10 map linearly to ADC1_CH0..ADC1_CH9
    if (gpio >= 1 && gpio <= 10) {
      return static_cast<int8_t>(gpio - 1);
    }
    return -1;
  }
#endif

  bool _started = false;
  bool _paused  = false;
  uint32_t _sum[MAX_GPIO] = {};
  uint32_t _cnt[MAX_GPIO] = {};
  uint16_t _lastRaw[MAX_GPIO] = {};
  float    _lastAvg[MAX_GPIO] = {};

#if ADC_DMA_IDF5
  adc_continuous_handle_t _handle = nullptr;
  uint8_t _chanToGpio[10] = {255, 255, 255, 255, 255, 255, 255, 255, 255, 255};
#else
  uint8_t _fallbackGpios[10] = {};
  uint8_t _fallbackChans[10] = {};
  size_t  _fallbackCount = 0;
#endif
};

#endif // USE_ESP32S3_ADC_DMA
