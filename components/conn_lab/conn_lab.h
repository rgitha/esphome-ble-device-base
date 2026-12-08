#pragma once

// conn_lab: a debug-only test of which connection intervals the ESP32
// Bluetooth controller accepts with several links open. It runs a fixed
// matrix by itself from boot and ends with a summary table in the log.
//
// Each fan gets a slot that is a tracker client, as a proxy connection is, so
// the tracker stops scanning and promotes a connect exactly as it does for
// bluetooth_proxy. Intervals are in 1.25 ms units.

#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/optional.h"
#include "esphome/components/esp32_ble_tracker/esp32_ble_tracker.h"

#include <string>
#include <vector>

#ifdef USE_ESP32

namespace esphome::conn_lab {

using ble_device_base::ClientState;
using esp32_ble_tracker::ESPBTDevice;

enum class Outcome : uint8_t { NONE, OK, REFUSED, FAILED, TIMEOUT };

class LabSlot : public esp32_ble_tracker::ESPBTClient {
 public:
  LabSlot(uint8_t index, uint64_t address);

  bool wants_parsed_advertisements() override { return false; }
  bool parse_device(const ESPBTDevice &device) override { return false; }
  bool gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                           esp_ble_gattc_cb_param_t *param) override;
  void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) override;
  void connect() override;
  void disconnect() override;

  /// Register the Bluetooth client app that all slots share (called on one slot).
  void register_app();
  bool registered() const { return this->gattc_if_ != ESP_GATT_IF_NONE; }
  bool register_failed() const { return this->register_failed_; }
  esp_gatt_if_t gattc_if() const { return this->gattc_if_; }
  /// Use the shared app registered by another slot.
  void use_app(esp_gatt_if_t gattc_if) {
    this->gattc_if_ = gattc_if;
    this->set_state(ClientState::IDLE);
  }
  /// Ask the tracker to connect with this interval range.
  void request_connect(uint16_t min_interval, uint16_t max_interval, uint8_t address_type);
  /// Ask an open link to change to this interval range.
  void request_update(uint16_t min_interval, uint16_t max_interval);
  /// The link's interval as the stack has it now, 0 if not known.
  uint16_t read_interval();
  /// Whether the link's interval is now in the range last asked for.
  bool update_applied() { uint16_t i = this->read_interval(); return i >= this->want_min_ && i <= this->want_max_; }

  uint8_t index() const { return this->index_; }
  uint64_t address() const { return this->address_; }
  const char *address_str() const { return this->address_str_; }

  // Results of the last open and update, read by ConnLab.
  Outcome open_outcome{Outcome::NONE};
  uint32_t open_ms{0};
  int open_status{0};
  int connect_reason{-1};  // disconnect reason seen while connecting, -1 if none
  uint16_t interval{0};    // current interval, 0 if not linked
  bool lost{false};
  int lost_reason{0};
  uint32_t closed_at{0};  // when the link last closed (or 0)

 protected:
  bool matches_(const uint8_t *bda) const { return memcmp(bda, this->bda_, sizeof(esp_bd_addr_t)) == 0; }

  uint8_t index_;
  uint64_t address_;
  esp_bd_addr_t bda_;
  char address_str_[18];
  esp_gatt_if_t gattc_if_{ESP_GATT_IF_NONE};
  bool register_failed_{false};
  uint16_t conn_id_{0xFFFF};
  uint8_t address_type_{BLE_ADDR_TYPE_PUBLIC};
  uint16_t min_interval_{6};
  uint16_t max_interval_{6};
  uint32_t open_started_{0};
  uint16_t want_min_{0};
  uint16_t want_max_{0};
};

struct Range {
  uint16_t min;
  uint16_t max;
};

struct Case {
  uint8_t section;  // 1 same interval, 2 new link next to held links, 3 change an open link, 4 proxy fixes
  Range open;       // interval range for each new link; section 4 with hold 0, or
                    // spread set: the first value in it that doesn't clash with an open link
  uint16_t hold;    // interval each link is changed to once open, 0 to leave it
  Range change;     // section 3: the change asked of the last link
  uint8_t max_links;
  bool spread{false};  // open at the first unclashing value in open, then change to hold
};

struct Row {
  uint8_t number{0};  // index of the case in the full list
  uint8_t free{0};
  uint8_t links{0};
  char stopped[36]{};
  uint8_t retries{0};  // refusals a later attempt got past
  uint8_t updates_applied{0};
  uint8_t updates_not_applied{0};
  char change[28]{};
  uint8_t lost{0};
  char intervals[32]{};
};

class ConnLab : public Component, public esp32_ble_tracker::ESPBTDeviceListener {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::AFTER_BLUETOOTH; }
  bool parse_device(const ESPBTDevice &device) override;

  void add_slot(LabSlot *slot) { this->slots_.push_back(slot); }
  void set_start_delay(uint32_t ms) { this->start_delay_ = ms; }
  /// Which rows to run: "all" (or empty), or numbers and ranges such as "59-63,89".
  /// Read when a run starts.
  void set_selection(const std::string &text) { this->selection_ = text; }
  /// Start the selected rows now, ending a run in progress.
  void run() { this->run_requested_ = true; }
  /// One line on where the run is, for a text sensor: empty while it's the
  /// same as last time, so the sensor publishes (and logs) only changes.
  optional<std::string> progress();

 protected:
  enum class Step : uint8_t {
    WAIT_START,
    RESTARTING,
    CASE_BEGIN,
    PICK,
    OPENING,
    RETRY,
    UPDATING,
    SETTLE,
    CHANGE,
    CHANGING,
    HOLD,
    CLOSE,
    CLOSING,
    PRINTING,
    DONE
  };

  void build_cases_();
  /// Whether the shared app is registered and every slot uses it.
  bool ready_();
  void parse_selection_();
  void start_run_();
  std::string progress_text_() const;
  void begin_case_();
  LabSlot *next_free_slot_(bool &waiting);
  void finish_building_(const char *reason);
  /// Whether the case picks a non-clashing interval for each new link.
  bool spreads_(const Case &c) const { return c.spread || (c.section == 4 && c.hold == 0); }
  /// The first interval in the range that is neither a divisor nor a multiple
  /// of any open link's interval, 0 if none.
  uint16_t spread_interval_(const Range &range);
  void record_row_();
  /// Print one line of the summary; false once all are printed.
  bool print_summary_line_(size_t line);
  void go_(Step step) {
    this->step_ = step;
    this->step_at_ = millis();
    this->pick_adverts_ = 0;
    this->pick_fan_adverts_ = 0;
  }
  uint32_t in_step_() const { return millis() - this->step_at_; }
  void describe_case_(const Case &c, char *out, size_t len) const;

  std::vector<LabSlot *> slots_;
  std::vector<uint32_t> last_seen_;
  std::vector<uint8_t> address_types_;
  std::vector<Case> cases_;
  std::vector<Row> rows_;
  std::vector<bool> tried_;  // per slot, in the current case
  uint32_t start_delay_{20000};
  bool app_requested_{false};
  bool app_failed_{false};
  Step step_{Step::WAIT_START};
  uint32_t step_at_{0};
  size_t case_index_{0};  // the current case, in cases_
  std::string selection_{"all"};
  std::string run_selection_;  // the selection the last run started with
  std::string last_progress_;
  bool run_requested_{false};
  std::vector<uint8_t> run_list_;  // cases to run, in order
  size_t run_pos_{0};              // position of the current case in run_list_
  uint32_t run_started_{0};
  size_t print_line_{0};
  LabSlot *current_{nullptr};
  uint8_t attempts_{0};  // open attempts for the current fan
  Range open_{0, 0};     // range the current fan is opened at
  // Section 4 spread: the open links' intervals, and since when they've been so.
  uint32_t intervals_sig_{0};
  uint32_t intervals_since_{0};
  // Adverts heard while picking the next fan: from any device, and from the fans.
  uint32_t pick_adverts_{0};
  uint32_t pick_fan_adverts_{0};
  Row row_;
};

}  // namespace esphome::conn_lab

#endif  // USE_ESP32
