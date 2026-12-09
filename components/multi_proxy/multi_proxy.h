#pragma once

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/number/number.h"
#include "esphome/components/select/select.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/switch/switch.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "esphome/core/preferences.h"

namespace esphome::multi_proxy {

/// Bluetooth proxy tuned for many simultaneous connections.
///
/// Holds the settings (stored on the proxy) that the patched
/// bluetooth_connection and bluetooth_proxy read. A preset sets them all; the
/// hidden settings change single values for debugging and experiments, until a
/// preset is selected again. Intervals are in 1.25 ms units.

enum Preset : uint8_t { PRESET_HIGH_CAPACITY = 0, PRESET_COMPATIBLE = 1, PRESET_ESPHOME_ORIGINAL = 2 };

struct Settings {
  uint8_t preset;
  bool shared_app;  // all slots share one GATT client app
  uint8_t slots;
  uint16_t hold;  // 0 = ESPHome's own (7-9)
  uint16_t scan_window_ms;
  bool adaptive;
};

class MultiProxy;

class PresetSelect : public select::Select, public Parented<MultiProxy> {
 protected:
  void control(size_t index) override;
};
class SharedAppSwitch : public switch_::Switch, public Parented<MultiProxy> {
 protected:
  void write_state(bool state) override;
};
class SlotsNumber : public number::Number, public Parented<MultiProxy> {
 protected:
  void control(float value) override;
};
class HoldNumber : public number::Number, public Parented<MultiProxy> {
 protected:
  void control(float value) override;
};
class ScanWindowNumber : public number::Number, public Parented<MultiProxy> {
 protected:
  void control(float value) override;
};
class AdaptiveSwitch : public switch_::Switch, public Parented<MultiProxy> {
 protected:
  void write_state(bool state) override;
};

class MultiProxy : public Component {
 public:
  static constexpr uint8_t MAX_SLOTS = 9;
  // One GATT client app per slot: the Bluetooth host has room for 6.
  static constexpr uint8_t MAX_SLOTS_SEPARATE_APPS = 6;

  MultiProxy();
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::HARDWARE; }

  void set_preset_select(PresetSelect *s) { this->preset_select_ = s; }
  void set_shared_app_switch(SharedAppSwitch *s) { this->shared_app_switch_ = s; }
  void set_slots_number(SlotsNumber *n) { this->slots_number_ = n; }
  void set_hold_number(HoldNumber *n) { this->hold_number_ = n; }
  void set_scan_window_number(ScanWindowNumber *n) { this->scan_window_number_ = n; }
  void set_adaptive_switch(AdaptiveSwitch *s) { this->adaptive_switch_ = s; }
  void set_preset_in_effect_sensor(text_sensor::TextSensor *s) { this->preset_in_effect_ = s; }
  void set_slots_in_effect_sensor(sensor::Sensor *s) { this->slots_in_effect_ = s; }
  void set_restart_needed_sensor(binary_sensor::BinarySensor *s) { this->restart_needed_ = s; }

  // ---- read by the patched components ----
  /// Slots usable this boot (the setting as it was at boot, capped).
  uint8_t active_slots() const { return this->active_slots_; }
  /// Whether all slots share one GATT client app this boot.
  bool single_app() const { return this->boot_shared_app_; }
  /// Interval to hold established connections at; 0 = ESPHome's own.
  uint16_t hold_interval() const { return this->settings_.hold; }
  /// Whether to open each connection at a value that clashes with no open one.
  bool adaptive_open() const { return this->settings_.adaptive; }
  void note_open_retry() { this->open_retries_++; }
  void note_open_refused() { this->open_refusals_++; }

  // ---- settings, from the entities ----
  void set_preset(uint8_t preset);
  void set_shared_app(bool shared);
  void set_slots(uint8_t slots);
  void set_hold(uint16_t hold);
  void set_scan_window(uint16_t ms);
  void set_adaptive(bool adaptive);

 protected:
  static Settings preset_values_(uint8_t preset);
  static uint8_t max_slots_for_(bool shared_app);
  void save_and_publish_();
  void apply_scan_window_();
  void log_summary_();

  Settings settings_{};
  ESPPreferenceObject pref_;
  PresetSelect *preset_select_{nullptr};
  SharedAppSwitch *shared_app_switch_{nullptr};
  SlotsNumber *slots_number_{nullptr};
  HoldNumber *hold_number_{nullptr};
  ScanWindowNumber *scan_window_number_{nullptr};
  AdaptiveSwitch *adaptive_switch_{nullptr};
  text_sensor::TextSensor *preset_in_effect_{nullptr};
  sensor::Sensor *slots_in_effect_{nullptr};
  binary_sensor::BinarySensor *restart_needed_{nullptr};
  uint32_t last_summary_{0};
  uint32_t open_retries_{0};
  uint32_t open_refusals_{0};
  uint8_t active_slots_{MAX_SLOTS_SEPARATE_APPS};
  uint8_t boot_preset_{PRESET_HIGH_CAPACITY};
  bool boot_shared_app_{false};
};

extern MultiProxy *global_multi_proxy;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

}  // namespace esphome::multi_proxy
