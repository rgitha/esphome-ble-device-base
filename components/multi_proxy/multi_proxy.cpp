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
static constexpr uint8_t ORIGINAL_SLOTS = 3;
static const char *const PRESET_NAMES[] = {"High capacity (9 slots)", "Compatible (6 slots)",
                                           "ESPHome original (3 slots)"};
static const char *const CUSTOM_NAME = "Custom";

MultiProxy *global_multi_proxy = nullptr;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

MultiProxy::MultiProxy() { global_multi_proxy = this; }

uint8_t MultiProxy::max_slots_for_(bool shared_app) { return shared_app ? MAX_SLOTS : MAX_SLOTS_SEPARATE_APPS; }

Settings MultiProxy::preset_values_(uint8_t preset) {
  switch (preset) {
    case PRESET_COMPATIBLE:
      return Settings{PRESET_COMPATIBLE, false, MAX_SLOTS_SEPARATE_APPS, 53, 160, true};
    case PRESET_ESPHOME_ORIGINAL:
      // Stock ESPHome: its own intervals and scan window.
      return Settings{PRESET_ESPHOME_ORIGINAL, false, ORIGINAL_SLOTS, 0, 30, false};
    default:
      // Slow fixed hold (53 is prime, so nothing in 6-12 clashes with it).
      return Settings{PRESET_HIGH_CAPACITY, true, MAX_SLOTS, 53, 160, true};
  }
}

const char *MultiProxy::current_config_name_() const {
  for (uint8_t preset = PRESET_HIGH_CAPACITY; preset <= PRESET_ESPHOME_ORIGINAL; preset++) {
    const Settings values = preset_values_(preset);
    // The GATT app and slots in use are the ones from boot; the rest apply straight away.
    if (values.shared_app == this->boot_shared_app_ && values.slots == this->active_slots_ &&
        values.hold == this->settings_.hold && values.adaptive == this->settings_.adaptive &&
        values.scan_window_ms == this->settings_.scan_window_ms)
      return PRESET_NAMES[preset];
  }
  return CUSTOM_NAME;
}

void MultiProxy::setup() {
  this->pref_ = global_preferences->make_preference<Settings>(fnv1_hash("multi_proxy_settings_v3"), true);
  Settings loaded{};
  if (this->pref_.load(&loaded) && loaded.preset <= PRESET_ESPHOME_ORIGINAL) {
    this->settings_ = loaded;
  } else {
    this->settings_ = preset_values_(PRESET_HIGH_CAPACITY);
  }
  this->boot_shared_app_ = this->settings_.shared_app;
  this->settings_.slots = std::clamp<uint8_t>(this->settings_.slots, 1, max_slots_for_(this->boot_shared_app_));
  this->active_slots_ = this->settings_.slots;
  if (this->slots_number_ != nullptr)
    this->slots_number_->traits.set_max_value(max_slots_for_(this->boot_shared_app_));
  this->apply_scan_window_();
  this->save_and_publish_();  // after the boot values above: Restart needed starts at No
  if (this->slots_in_effect_ != nullptr)
    this->slots_in_effect_->publish_state(this->active_slots_);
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
                "  Current BLE config: %s\n"
                "  GATT app: %s\n"
                "  Slots: %u\n"
                "  Hold interval: %u%s\n"
                "  Adaptive opening interval: %s\n"
                "  Scan window while connected: %u ms",
                this->current_config_name_(), this->boot_shared_app_ ? "shared" : "separate",
                this->active_slots_, this->settings_.hold, this->settings_.hold == 0 ? " (ESPHome stock)" : "",
                YESNO(this->settings_.adaptive), this->settings_.scan_window_ms);
}

void MultiProxy::log_summary_() {
  char links[160];
  uint8_t count = bluetooth_connection::BluedroidGattClient::describe_links(links, sizeof(links));
  ESP_LOGI(TAG, "%s, %s GATT app, %u slots, %u connected (intervals: %s), refused opens %" PRIu32 ", retried %" PRIu32,
           this->current_config_name_(), this->boot_shared_app_ ? "shared" : "separate", this->active_slots_,
           count, count ? links : "-", this->open_refusals_, this->open_retries_);
}

void MultiProxy::save_and_publish_() {
  this->pref_.save(&this->settings_);
  if (this->preset_select_ != nullptr)
    this->preset_select_->publish_state(static_cast<size_t>(this->settings_.preset));
  if (this->shared_app_switch_ != nullptr)
    this->shared_app_switch_->publish_state(this->settings_.shared_app);
  if (this->slots_number_ != nullptr)
    this->slots_number_->publish_state(this->settings_.slots);
  if (this->hold_number_ != nullptr)
    this->hold_number_->publish_state(this->settings_.hold);
  if (this->scan_window_number_ != nullptr)
    this->scan_window_number_->publish_state(this->settings_.scan_window_ms);
  if (this->adaptive_switch_ != nullptr)
    this->adaptive_switch_->publish_state(this->settings_.adaptive);
  if (this->preset_in_effect_ != nullptr)
    this->preset_in_effect_->publish_state(this->current_config_name_());
  if (this->restart_needed_ != nullptr) {
    // The GATT app and slots apply at boot: saved values that differ from what
    // this boot runs wait for a restart.
    const bool waiting = this->settings_.shared_app != this->boot_shared_app_ ||
                         this->settings_.slots != this->active_slots_;
    this->restart_needed_->publish_state(waiting ? "Yes" : "No");
  }
}

void MultiProxy::apply_scan_window_() {
  if (esp32_ble_tracker::global_esp32_ble_tracker == nullptr)
    return;
  // The tracker counts in 0.625 ms units and picks the change up at its next scan restart.
  esp32_ble_tracker::global_esp32_ble_tracker->set_connection_scan_window(this->settings_.scan_window_ms * 8 / 5);
}

void MultiProxy::set_preset(uint8_t preset) {
  if (preset > PRESET_ESPHOME_ORIGINAL)
    return;
  // A preset sets every value: earlier changes to single settings are dropped.
  this->settings_ = preset_values_(preset);
  ESP_LOGI(TAG, "Preset BLE Config set to %s; slots and GATT app change after a restart", PRESET_NAMES[preset]);
  this->apply_scan_window_();
  this->save_and_publish_();
}

void MultiProxy::set_shared_app(bool shared) {
  this->settings_.shared_app = shared;
  this->settings_.slots = std::min(this->settings_.slots, max_slots_for_(shared));
  ESP_LOGI(TAG, "High capacity GATT app %s; applies after a restart", shared ? "on" : "off");
  this->save_and_publish_();
}

void MultiProxy::set_slots(uint8_t slots) {
  this->settings_.slots = std::clamp<uint8_t>(slots, 1, max_slots_for_(this->settings_.shared_app));
  ESP_LOGI(TAG, "Slots set to %u; applies after a restart", this->settings_.slots);
  this->save_and_publish_();
}

void MultiProxy::set_hold(uint16_t hold) {
  // 0 keeps ESPHome's stock timing; any other value is at least the BLE minimum.
  this->settings_.hold = hold == 0 ? 0 : std::clamp<uint16_t>(hold, MIN_INTERVAL, MAX_HOLD);
  if (hold != 0 && hold < MIN_INTERVAL)
    ESP_LOGW(TAG, "Hold interval %u is below the Bluetooth minimum of %u; using %u", hold, MIN_INTERVAL,
             this->settings_.hold);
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

void PresetSelect::control(size_t index) { this->parent_->set_preset(static_cast<uint8_t>(index)); }
void SharedAppSwitch::write_state(bool state) { this->parent_->set_shared_app(state); }
void SlotsNumber::control(float value) { this->parent_->set_slots(static_cast<uint8_t>(value)); }
void HoldNumber::control(float value) { this->parent_->set_hold(static_cast<uint16_t>(value)); }
void ScanWindowNumber::control(float value) { this->parent_->set_scan_window(static_cast<uint16_t>(value)); }
void AdaptiveSwitch::write_state(bool state) { this->parent_->set_adaptive(state); }

}  // namespace esphome::multi_proxy
