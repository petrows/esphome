#include "esp32_rmt_vid6608.h"

#ifdef USE_ESP32

#include "esphome/core/log.h"

namespace esphome::esp32_rmt_vid6608 {

static const char *const TAG = "esp32_rmt_vid6608";

// RMT clock resolution used by this driver (1 µs per tick).
static constexpr uint32_t RMT_RESOLUTION_HZ = 1000000;
// Step pulse HIGH duration in ticks (10 µs, satisfies VID6608 minimum pulse width).
static constexpr uint32_t STEP_HIGH_TICKS = 10;
// Direction-to-step setup time required by VID6608 (µs).
static constexpr uint32_t DIR_SETUP_US = 5;

// Encoder callback: streams identical step symbols until total_steps are written.
// Called from RMT ISR, so must be in IRAM and allocation-free.
size_t IRAM_ATTR ESP32RMTVid6608::step_encoder_callback_(const void *data, size_t /*size*/, size_t symbols_written,
                                                         size_t symbols_free, rmt_symbol_word_t *symbols, bool *done,
                                                         void *arg) {
  const int32_t total = *static_cast<const int32_t *>(data);
  const auto *step_sym = static_cast<const rmt_symbol_word_t *>(arg);

  size_t remaining = static_cast<size_t>(total) - symbols_written;
  size_t to_write = std::min(symbols_free, remaining);

  for (size_t i = 0; i < to_write; i++) {
    symbols[i] = *step_sym;
  }

  if (symbols_written + to_write >= static_cast<size_t>(total)) {
    *done = true;
  }

  return to_write;
}

// Called from RMT ISR when a transmission finishes.
bool IRAM_ATTR ESP32RMTVid6608::tx_done_callback_(rmt_channel_handle_t /*channel*/,
                                                  const rmt_tx_done_event_data_t * /*edata*/, void *user_ctx) {
  auto *self = static_cast<ESP32RMTVid6608 *>(user_ctx);
  self->current_steps_ = self->target_steps_;
  self->is_moving_ = false;
  return false;  // no high-priority task woken
}

void ESP32RMTVid6608::setup() {
  esp_err_t e;
  // Configure CW (direction) pin as GPIO output.
  gpio_config_t cw_cfg = {};
  cw_cfg.pin_bit_mask = 1ULL << this->cw_pin_;
  cw_cfg.mode = GPIO_MODE_OUTPUT;
  cw_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
  cw_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
  cw_cfg.intr_type = GPIO_INTR_DISABLE;
  if ((e = gpio_config(&cw_cfg)) != ESP_OK) {
    ESP_LOGE(TAG, "GPIO config failed for CW pin %u: 0x%x", this->cw_pin_, e);
    this->mark_failed();
    return;
  }
  gpio_set_level(gpio_num_t(this->cw_pin_), 1);  // default: clockwise

  // Create RMT TX channel at 1 MHz resolution.
  rmt_tx_channel_config_t chan_cfg = {};
  chan_cfg.clk_src = RMT_CLK_SRC_DEFAULT;
  chan_cfg.resolution_hz = RMT_RESOLUTION_HZ;
  chan_cfg.gpio_num = gpio_num_t(this->f_pin_);
  chan_cfg.mem_block_symbols = 48;  // minimum for ESP32-C6 (SOC_RMT_MEM_WORDS_PER_CHANNEL)
  chan_cfg.trans_queue_depth = 1;
  chan_cfg.intr_priority = 0;
  chan_cfg.flags.invert_out = false;
  chan_cfg.flags.with_dma = false;
  if ((e = rmt_new_tx_channel(&chan_cfg, &this->channel_)) != ESP_OK) {
    ESP_LOGE(TAG, "RMT channel creation failed (F pin %u): 0x%x", this->cw_pin_, e);
    this->mark_failed();
    return;
  }

  // Pre-compute the step symbol from configured speed.
  // period_ticks = RMT_RESOLUTION_HZ / speed_hz (both fit in 15-bit duration fields
  // for speed >= 31 steps/sec, enforced by Python validation).
  uint32_t period_ticks = RMT_RESOLUTION_HZ / this->speed_;
  this->step_symbol_.duration0 = STEP_HIGH_TICKS;
  this->step_symbol_.level0 = 1;
  this->step_symbol_.duration1 = period_ticks - STEP_HIGH_TICKS;
  this->step_symbol_.level1 = 0;

  // Create simple encoder: streams step_symbol_ N times via callback.
  rmt_simple_encoder_config_t enc_cfg = {};
  enc_cfg.callback = step_encoder_callback_;
  enc_cfg.arg = &this->step_symbol_;
  enc_cfg.min_chunk_size = 1;
  if ((e = rmt_new_simple_encoder(&enc_cfg, &this->encoder_)) != ESP_OK) {
    ESP_LOGE(TAG, "RMT encoder creation failed (F pin %u): 0x%x", this->cw_pin_, e);
    this->mark_failed();
    return;
  }

  // Register TX-done event callback (fires from ISR to clear is_moving_).
  rmt_tx_event_callbacks_t cbs = {};
  cbs.on_trans_done = tx_done_callback_;
  if ((e = rmt_tx_register_event_callbacks(this->channel_, &cbs, this)) != ESP_OK) {
    ESP_LOGE(TAG, "RMT event cb creation failed (F pin %u): 0x%x", this->cw_pin_, e);
    this->mark_failed();
    return;
  }

  if ((e = rmt_enable(this->channel_)) != ESP_OK) {
    ESP_LOGE(TAG, "RMT channel enable failed (F pin %u): 0x%x", this->cw_pin_, e);
    this->mark_failed();
    return;
  }
}

void ESP32RMTVid6608::loop() {
  if (this->is_moving_)
    return;

  if (this->current_steps_ != this->target_steps_) {
    this->start_movement_();
    return;
  }

  if (this->position_number_ != nullptr && this->current_steps_ != this->last_published_steps_) {
    this->position_number_->publish_state((float) this->current_steps_);
    this->last_published_steps_ = this->current_steps_;
  }
}

void ESP32RMTVid6608::move_to_(int32_t target) {
  target = std::max(int32_t(0), std::min(target, this->max_steps_));
  this->target_steps_ = target;
}

void ESP32RMTVid6608::start_movement_() {
  int32_t delta = this->target_steps_ - this->current_steps_;
  bool cw = delta > 0;

  gpio_set_level(gpio_num_t(this->cw_pin_), cw ? 0 : 1);
  esp_rom_delay_us(DIR_SETUP_US);

  this->steps_to_transmit_ = std::abs(delta);
  this->is_moving_ = true;

  rmt_transmit_config_t tx_cfg = {};
  esp_err_t err = rmt_transmit(this->channel_, this->encoder_, &this->steps_to_transmit_,
                               sizeof(this->steps_to_transmit_), &tx_cfg);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "rmt_transmit failed: %s", esp_err_to_name(err));
    this->is_moving_ = false;
    this->target_steps_ = this->current_steps_;
  }
}

void ESP32RMTVid6608::dump_config() {
  ESP_LOGCONFIG(TAG, "ESP32 RMT VID6608:");
  ESP_LOGCONFIG(TAG, "  F pin:     GPIO%u", this->f_pin_);
  ESP_LOGCONFIG(TAG, "  CW pin:    GPIO%u", this->cw_pin_);
  ESP_LOGCONFIG(TAG, "  Max steps: %" PRId32, this->max_steps_);
  ESP_LOGCONFIG(TAG, "  Speed:     %" PRIu32 " steps/s", this->speed_);
}

}  // namespace esphome::esp32_rmt_vid6608

#endif  // USE_ESP32
