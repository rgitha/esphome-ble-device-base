#include "multi_proxy.h"

#include "esphome/components/bluetooth_connection/bluetooth_connection_bluedroid.h"
#include "esphome/components/esp32_ble_tracker/esp32_ble_tracker.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#include <algorithm>
#include <cinttypes>

namespace esphome::multi_proxy {

static const char *const TAG = "multi_proxy";

static constexpr uint32_t SUMMARY_INTERVAL_MS = 5 * 60 * 1000;
static constexpr uint16_t MIN_INTERVAL = 6;  // BLE minimum, 7.5 ms
static constexpr uint16_t MAX_HOLD = 100;    // 125 ms
static constexpr uint16_t MIN_SCAN_WINDOW_MS = 10;
static constexpr uint16_t MAX_SCAN_WINDOW_MS = 320;  // the tracker's scan interval
static const char *const MODE_NAMES[] = {"Capacity", "Speed"};

MultiProxy *global_multi_proxy = nullptr;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

MultiProxy::MultiProxy() { global_multi_proxy = this; }

Settings MultiProxy::defaults_for_(uint8_t mode) {
  if (mode == MODE_SPEED) {
    // ESPHome's own intervals, fewer slots, a wider scan window.
    return Settings{MODE_SPEED, 3, 0, 160, true};
  }
  // Slow fixed hold (53 is prime, so nothing in 6-12 clashes with it).
  return Settings{MODE_CAPACITY, MAX_SLOTS_MULTIPLE_APPS, 53, 30, true};
}

void MultiProxy::setup() {
  this->pref_ = global_preferences->make_preference<Settings>(fnv1_hash("multi_proxy_settings_v1"), true);
  Settings loaded{};
  if (this->pref_.load(&loaded) && loaded.mode <= MODE_SPEED) {
    this->settings_ = loaded;
  } else {
    this->settings_ = defaults_for_(MODE_CAPACITY);
  }
  this->boot_mode_ = this->settings_.mode;
  this->active_slots_ = std::clamp<uint8_t>(this->settings_.slots, 1, MAX_SLOTS_MULTIPLE_APPS);
  if (this->active_slots_ != this->settings_.slots) {
    ESP_LOGW(TAG, "Slots %u capped to %u (one client app per slot)", this->settings_.slots, this->active_slots_);
  }
  this->apply_scan_window_();
  this->save_and_publish_();
}

void MultiProxy::loop() {
  const uint32_t now = millis();
  if (now - this->last_summary_ >= SUMMARY_INTERVAL_MS) {
    this->last_summary_ = now;
    this->log_summary_();
  }
}

void MultiProxy::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Multi-proxy:\n"
                "  Mode: %s\n"
                "  Slots: %u\n"
                "  Hold interval: %u%s\n"
                "  Adaptive opening interval: %s\n"
                "  Scan window while connected: %u ms",
                MODE_NAMES[this->boot_mode_], this->active_slots_, this->settings_.hold,
                this->settings_.hold == 0 ? " (ESPHome default)" : "", YESNO(this->settings_.adaptive),
                this->settings_.scan_window_ms);
}

void MultiProxy::log_summary_() {
  char links[160];
  uint8_t count = bluetooth_connection::BluedroidGattClient::describe_links(links, sizeof(links));
  ESP_LOGI(TAG, "%s, %u slots, %u connected (intervals: %s), refused opens %" PRIu32 ", retried %" PRIu32,
           MODE_NAMES[this->boot_mode_], this->active_slots_, count, count ? links : "-", this->open_refusals_,
           this->open_retries_);
}

void MultiProxy::save_and_publish_() {
  this->pref_.save(&this->settings_);
  if (this->mode_select_ != nullptr)
    this->mode_select_->publish_state(static_cast<size_t>(this->settings_.mode));
  if (this->slots_number_ != nullptr)
    this->slots_number_->publish_state(this->settings_.slots);
  if (this->hold_number_ != nullptr)
    this->hold_number_->publish_state(this->settings_.hold);
  if (this->scan_window_number_ != nullptr)
    this->scan_window_number_->publish_state(this->settings_.scan_window_ms);
  if (this->adaptive_switch_ != nullptr)
    this->adaptive_switch_->publish_state(this->settings_.adaptive);
}

void MultiProxy::apply_scan_window_() {
  if (esp32_ble_tracker::global_esp32_ble_tracker == nullptr)
    return;
  // The tracker counts in 0.625 ms units and picks the change up at its next scan restart.
  esp32_ble_tracker::global_esp32_ble_tracker->set_connection_scan_window(this->settings_.scan_window_ms * 8 / 5);
}

void MultiProxy::set_mode(uint8_t mode) {
  if (mode > MODE_SPEED)
    return;
  this->settings_ = defaults_for_(mode);
  ESP_LOGI(TAG, "Mode set to %s; slots change after a restart", MODE_NAMES[mode]);
  this->apply_scan_window_();
  this->save_and_publish_();
}

void MultiProxy::reset_to_mode_defaults() {
  ESP_LOGI(TAG, "Settings reset to %s defaults", MODE_NAMES[this->settings_.mode]);
  this->set_mode(this->settings_.mode);
}

void MultiProxy::set_slots(uint8_t slots) {
  this->settings_.slots = std::clamp<uint8_t>(slots, 1, MAX_SLOTS);
  ESP_LOGI(TAG, "Slots set to %u; applies after a restart", this->settings_.slots);
  this->save_and_publish_();
}

void MultiProxy::set_hold(uint16_t hold) {
  // 0 keeps ESPHome's own; anything else at least the BLE minimum.
  this->settings_.hold = hold == 0 ? 0 : std::clamp<uint16_t>(hold, MIN_INTERVAL, MAX_HOLD);
  ESP_LOGI(TAG, "Hold interval set to %u; applies to new connections", this->settings_.hold);
  this->save_and_publish_();
}

void MultiProxy::set_scan_window(uint16_t ms) {
  this->settings_.scan_window_ms = std::clamp<uint16_t>(ms, MIN_SCAN_WINDOW_MS, MAX_SCAN_WINDOW_MS);
  ESP_LOGI(TAG, "Scan window set to %u ms", this->settings_.scan_window_ms);
  this->apply_scan_window_();
  this->save_and_publish_();
}

void MultiProxy::set_adaptive(bool adaptive) {
  this->settings_.adaptive = adaptive;
  ESP_LOGI(TAG, "Adaptive opening interval %s; applies to new connections", adaptive ? "on" : "off");
  this->save_and_publish_();
}

void ModeSelect::control(size_t index) { this->parent_->set_mode(static_cast<uint8_t>(index)); }
void SlotsNumber::control(float value) { this->parent_->set_slots(static_cast<uint8_t>(value)); }
void HoldNumber::control(float value) { this->parent_->set_hold(static_cast<uint16_t>(value)); }
void ScanWindowNumber::control(float value) { this->parent_->set_scan_window(static_cast<uint16_t>(value)); }
void AdaptiveSwitch::write_state(bool state) { this->parent_->set_adaptive(state); }
void ResetButton::press_action() { this->parent_->reset_to_mode_defaults(); }

}  // namespace esphome::multi_proxy
