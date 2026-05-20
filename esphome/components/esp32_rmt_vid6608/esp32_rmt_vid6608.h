#pragma once

#ifdef USE_ESP32

#include "esphome/components/number/number.h"
#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

#include <driver/gpio.h>
#include <driver/rmt_tx.h>
#include <esp_err.h>
#include <esp_idf_version.h>
#include <esp_rom_sys.h>

#include <algorithm>
#include <cstdlib>

#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 3, 0)
#error "esp32_rmt_vid6608 requires ESP-IDF >= 5.3.0 (rmt_simple_encoder)"
#endif

namespace esphome::esp32_rmt_vid6608 {

// Forward declaration needed for MotorPositionNumber.
class ESP32RMTVid6608;

// ---------------------------------------------------------------------------
// Number entity — exposes motor position as a read/write Zigbee/HA number.
// ---------------------------------------------------------------------------

class MotorPositionNumber : public number::Number, public Component {
 public:
  explicit MotorPositionNumber(ESP32RMTVid6608 *parent) : parent_(parent) {}

  void setup() override { this->publish_state(0.0f); }
  float get_setup_priority() const override { return setup_priority::DATA; }

 protected:
  void control(float value) override;  // defined after ESP32RMTVid6608 below

  ESP32RMTVid6608 *parent_;
};

// ---------------------------------------------------------------------------
// Main driver component
// ---------------------------------------------------------------------------

class ESP32RMTVid6608 : public Component {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::HARDWARE; }

  void set_f_pin(uint8_t f_pin) { this->f_pin_ = f_pin; }
  void set_cw_pin(uint8_t cw_pin) { this->cw_pin_ = cw_pin; }
  void set_max_steps(int32_t max_steps) { this->max_steps_ = max_steps; }
  void set_speed(uint32_t speed) { this->speed_ = speed; }
  void set_position_number(MotorPositionNumber *num) { this->position_number_ = num; }

  int32_t get_current_steps() const { return this->current_steps_; }

  // Actions
  void reset() {
    this->current_steps_ = this->max_steps_;
    this->move_to_(0);
  }
  void set_value(int32_t value) { this->move_to_(value); }

 protected:
  void move_to_(int32_t target);
  void start_movement_();

  static size_t IRAM_ATTR step_encoder_callback_(const void *data, size_t size, size_t symbols_written,
                                                 size_t symbols_free, rmt_symbol_word_t *symbols, bool *done,
                                                 void *arg);
  static bool IRAM_ATTR tx_done_callback_(rmt_channel_handle_t channel, const rmt_tx_done_event_data_t *edata,
                                          void *user_ctx);

  uint8_t f_pin_{0};
  uint8_t cw_pin_{0};
  int32_t max_steps_{1000};
  uint32_t speed_{400};

  int32_t current_steps_{0};
  int32_t target_steps_{0};
  int32_t steps_to_transmit_{0};
  int32_t last_published_steps_{INT32_MIN};
  volatile bool is_moving_{false};

  MotorPositionNumber *position_number_{nullptr};

  rmt_channel_handle_t channel_{nullptr};
  rmt_encoder_handle_t encoder_{nullptr};
  rmt_symbol_word_t step_symbol_{};
};

// Implemented here so ESP32RMTVid6608 is fully defined.
inline void MotorPositionNumber::control(float value) { this->parent_->set_value(static_cast<int32_t>(value)); }

// ---------------------------------------------------------------------------
// Actions
// ---------------------------------------------------------------------------

template<typename... Ts> class ResetAction : public Action<Ts...> {
 public:
  explicit ResetAction(ESP32RMTVid6608 *parent) : parent_(parent) {}
  void play(const Ts &...x) override { this->parent_->reset(); }

 protected:
  ESP32RMTVid6608 *parent_;
};

template<typename... Ts> class SetValueAction : public Action<Ts...> {
 public:
  explicit SetValueAction(ESP32RMTVid6608 *parent) : parent_(parent) {}
  TEMPLATABLE_VALUE(int32_t, value)
  void play(const Ts &...x) override { this->parent_->set_value(this->value_.value(x...)); }

 protected:
  ESP32RMTVid6608 *parent_;
};

}  // namespace esphome::esp32_rmt_vid6608

#endif  // USE_ESP32
