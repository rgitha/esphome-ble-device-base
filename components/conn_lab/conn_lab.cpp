#include "conn_lab.h"

#ifdef USE_ESP32

#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "esphome/core/version.h"

#include <esp_system.h>

#include <algorithm>
#include <cctype>
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <esp_idf_version.h>

// cancel_open exists from ESP-IDF 5.5.5 and 6.0.1 (as in bluetooth_connection).
#if (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 5) && ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(6, 0, 0)) || \
    ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 1)
#define CONN_LAB_HAS_CANCEL_OPEN
#endif

namespace esphome::conn_lab {

static const char *const TAG = "conn_lab";

// Connection supervision timeouts (10 ms units), as the proxy uses them.
static constexpr uint16_t OPEN_TIMEOUT = 1000;
static constexpr uint16_t UPDATE_TIMEOUT = 800;
// An open that fails sooner than this was refused by the controller; a fan
// that doesn't answer takes far longer.
static constexpr uint32_t REFUSED_WITHIN_MS = 1000;
static constexpr uint32_t OPEN_GIVE_UP_MS = 40000;
// A change applies within about 1 s even at 100 ms.
static constexpr uint32_t UPDATE_WAIT_MS = 2000;
static constexpr uint32_t SETTLE_MS = 200;
static constexpr uint32_t HOLD_MS = 1000;
static constexpr uint32_t CLOSE_WAIT_MS = 15000;
// A fan counts as free if it advertised this recently (and since we last
// closed a link to it).
static constexpr uint32_t FRESH_MS = 10000;
// After closing a link, wait this long for the fan to advertise again.
static constexpr uint32_t READVERTISE_WAIT_MS = 20000;
// With no fan free, keep scanning this long for one before stopping (the fans
// advertise every 63 ms, the Aers every 200 ms).
static constexpr uint32_t HEAR_WAIT_MS = 1000;
// A fan we closed a link to this recently is known to be free.
static constexpr uint32_t RECENTLY_CLOSED_MS = 30000;
static constexpr uint32_t REPRINT_MS = 120000;
// One summary line this often, so the log connection keeps up.
static constexpr uint32_t PRINT_GAP_MS = 50;
static constexpr uint8_t SECTION3_LINKS = 3;
// A refused open is tried this many times in all, this far apart.
static constexpr uint8_t OPEN_ATTEMPTS = 4;
static constexpr uint32_t RETRY_GAP_MS = 1000;
// Section 4 spread: before picking a value, wait until the open links'
// intervals have stayed the same this long (a peripheral may change its own),
// but no longer than the cap.
static constexpr uint32_t SPREAD_STABLE_MS = 3000;
static constexpr uint32_t SPREAD_WAIT_CAP_MS = 15000;

static const char *scanner_state_str() {
  if (esp32_ble_tracker::global_esp32_ble_tracker == nullptr)
    return "unknown";
  switch (esp32_ble_tracker::global_esp32_ble_tracker->get_scanner_state()) {
    case esp32_ble_tracker::ScannerState::IDLE:
      return "IDLE";
    case esp32_ble_tracker::ScannerState::STARTING:
      return "STARTING";
    case esp32_ble_tracker::ScannerState::RUNNING:
      return "RUNNING";
    case esp32_ble_tracker::ScannerState::FAILED:
      return "FAILED";
    case esp32_ble_tracker::ScannerState::STOPPING:
      return "STOPPING";
    case esp32_ble_tracker::ScannerState::STOPPED:
      return "STOPPED";
  }
  return "unknown";
}

static const char *outcome_str(Outcome outcome) {
  switch (outcome) {
    case Outcome::OK:
      return "OK";
    case Outcome::REFUSED:
      return "REFUSED";
    case Outcome::FAILED:
      return "FAILED";
    case Outcome::TIMEOUT:
      return "TIMEOUT";
    default:
      return "NONE";
  }
}

// ---- LabSlot ----

LabSlot::LabSlot(uint8_t index, uint64_t address) : index_(index), address_(address) {
  for (uint8_t i = 0; i < 6; i++)
    this->bda_[i] = (address >> (40 - 8 * i)) & 0xFF;
  format_mac_addr_upper(this->bda_, this->address_str_);
  this->set_state(ClientState::INIT);
}

void LabSlot::register_app() {
  esp_err_t err = esp_ble_gattc_app_register(this->app_id);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Bluetooth client app register failed: %d", err);
    this->register_failed_ = true;
  }
}

void LabSlot::request_connect(uint16_t min_interval, uint16_t max_interval, uint8_t address_type) {
  this->min_interval_ = min_interval;
  this->max_interval_ = max_interval;
  this->address_type_ = address_type;
  this->open_outcome = Outcome::NONE;
  this->open_ms = 0;
  this->open_status = 0;
  this->connect_reason = -1;
  this->interval = 0;
  this->want_min_ = 0;
  this->want_max_ = 0;
  // The tracker stops the scan and calls connect(), as for a proxy connection.
  this->set_state(ClientState::DISCOVERED);
}

void LabSlot::connect() {
  this->set_state(ClientState::CONNECTING);
  this->open_started_ = millis();
  esp_ble_gap_set_prefer_conn_params(this->bda_, this->min_interval_, this->max_interval_, 0, OPEN_TIMEOUT);
  esp_err_t err = esp_ble_gattc_open(this->gattc_if_, this->bda_, static_cast<esp_ble_addr_type_t>(this->address_type_),
                                     true);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "fan%u: esp_ble_gattc_open failed: %d", this->index_ + 1, err);
    this->open_status = err;
    this->open_outcome = Outcome::FAILED;
    this->set_state(ClientState::IDLE);
  }
}

void LabSlot::disconnect() {
  switch (this->state()) {
    case ClientState::CONNECTED:
    case ClientState::ESTABLISHED:
      this->set_state(ClientState::DISCONNECTING);
      esp_ble_gattc_close(this->gattc_if_, this->conn_id_);
      break;
    case ClientState::CONNECTING:
      // Close it when OPEN_EVT comes, or cancel the pending open.
      this->want_disconnect_ = true;
#ifdef CONN_LAB_HAS_CANCEL_OPEN
      {
        esp_ble_gattc_cancel_open_params_t params{};
        params.gattc_if = this->gattc_if_;
        memcpy(params.remote_bda, this->bda_, sizeof(esp_bd_addr_t));
        esp_ble_gattc_cancel_open(&params);
      }
#endif
      break;
    case ClientState::DISCOVERED:
      this->set_state(ClientState::IDLE);
      break;
    default:
      break;
  }
}

void LabSlot::request_update(uint16_t min_interval, uint16_t max_interval) {
  esp_ble_conn_update_params_t params = {};
  memcpy(params.bda, this->bda_, sizeof(esp_bd_addr_t));
  params.min_int = min_interval;
  params.max_int = max_interval;
  params.latency = 0;
  params.timeout = UPDATE_TIMEOUT;
  this->want_min_ = min_interval;
  this->want_max_ = max_interval;
  esp_err_t err = esp_ble_gap_update_conn_params(&params);
  if (err != ESP_OK)
    ESP_LOGW(TAG, "fan%u: esp_ble_gap_update_conn_params failed: %d", this->index_ + 1, err);
}

uint16_t LabSlot::read_interval() {
  esp_gap_conn_params_t params{};
  if (esp_ble_get_current_conn_params(this->bda_, &params) != ESP_OK)
    return 0;
  this->interval = params.interval;
  return params.interval;
}

bool LabSlot::gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                                  esp_ble_gattc_cb_param_t *param) {
  if (event == ESP_GATTC_REG_EVT) {
    if (param->reg.app_id != this->app_id)
      return false;
    if (param->reg.status == ESP_GATT_OK) {
      this->gattc_if_ = gattc_if;
      this->set_state(ClientState::IDLE);
    } else {
      ESP_LOGE(TAG, "Bluetooth client app registration failed, status=%d", param->reg.status);
      this->register_failed_ = true;
    }
    return true;
  }
  if (gattc_if != ESP_GATT_IF_NONE && gattc_if != this->gattc_if_)
    return false;

  switch (event) {
    case ESP_GATTC_CONNECT_EVT: {
      if (!this->matches_(param->connect.remote_bda) || this->state() != ClientState::CONNECTING)
        return false;
      this->conn_id_ = param->connect.conn_id;
      this->interval = param->connect.conn_params.interval;
      // As the proxy does.
      esp_ble_gattc_send_mtu_req(this->gattc_if_, param->connect.conn_id);
      break;
    }
    case ESP_GATTC_OPEN_EVT: {
      if (!this->matches_(param->open.remote_bda))
        return false;
      this->open_ms = millis() - this->open_started_;
      if (param->open.status == ESP_GATT_OK) {
        this->conn_id_ = param->open.conn_id;
        if (this->want_disconnect_) {
          this->set_state(ClientState::DISCONNECTING);
          esp_ble_gattc_close(this->gattc_if_, this->conn_id_);
          this->open_outcome = Outcome::TIMEOUT;
          break;
        }
        this->set_state(ClientState::ESTABLISHED);
        this->read_interval();
        this->open_outcome = Outcome::OK;
      } else {
        this->open_status = param->open.status;
        this->interval = 0;
        this->open_outcome = this->open_ms < REFUSED_WITHIN_MS ? Outcome::REFUSED : Outcome::FAILED;
        this->set_state(ClientState::IDLE);
      }
      break;
    }
    case ESP_GATTC_DISCONNECT_EVT: {
      if (!this->matches_(param->disconnect.remote_bda))
        return false;
      if (this->state() == ClientState::CONNECTING) {
        this->connect_reason = param->disconnect.reason;
      } else if (this->state() == ClientState::ESTABLISHED) {
        this->lost = true;
        this->lost_reason = param->disconnect.reason;
        ESP_LOGW(TAG, "fan%u: link lost, reason=0x%02x", this->index_ + 1, param->disconnect.reason);
        this->set_state(ClientState::DISCONNECTING);
      }
      this->interval = 0;
      break;
    }
    case ESP_GATTC_CLOSE_EVT: {
      if (!this->matches_(param->close.remote_bda))
        return false;
      if (this->state() == ClientState::DISCONNECTING || this->state() == ClientState::ESTABLISHED) {
        this->interval = 0;
        this->closed_at = millis();
        this->set_state(ClientState::IDLE);
      }
      break;
    }
#ifdef CONN_LAB_HAS_CANCEL_OPEN
    case ESP_GATTC_CANCEL_OPEN_EVT: {
      if (!this->matches_(param->cancel_open.remote_bda))
        return false;
      if (param->cancel_open.status == ESP_GATT_OK && this->state() == ClientState::CONNECTING) {
        this->open_outcome = Outcome::TIMEOUT;
        this->set_state(ClientState::IDLE);
      }
      break;
    }
#endif
    default:
      break;
  }
  return true;
}

void LabSlot::gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
  // esp32_ble doesn't pass on ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT (it only
  // logs it), so updates are checked with read_interval() instead.
}

// ---- ConnLab ----

void ConnLab::setup() {
  this->last_seen_.assign(this->slots_.size(), 0);
  this->address_types_.assign(this->slots_.size(), BLE_ADDR_TYPE_PUBLIC);
  this->tried_.assign(this->slots_.size(), false);
  this->build_cases_();
  this->go_(Step::WAIT_START);
}

void ConnLab::build_cases_() {
  const uint8_t fans = this->slots_.size();
  // 1: every link at the same interval, connected one at a time until refused.
  for (uint16_t x : {6, 9, 12, 24, 60, 72})
    this->cases_.push_back({1, {x, x}, 0, {0, 0}, fans});
  // 2: links held at A; each new link opens at B, then changes to A.
  const Range opens2[] = {{6, 6}, {7, 9}, {6, 9}, {12, 12}};
  for (uint16_t a : {6, 9, 11, 13, 17, 23, 24, 30, 50, 55, 60, 72, 80})
    for (const auto &b : opens2)
      this->cases_.push_back({2, b, a, {0, 0}, fans});
  // 3: up to three links at A (each opened at 6, then changed to A); then
  // the last one is asked to change to B.
  const Range changes3[] = {{6, 6}, {7, 9}, {9, 9}, {12, 12}, {60, 60}};
  for (uint16_t a : {6, 9, 55, 60, 72, 80})
    for (const auto &b : changes3)
      this->cases_.push_back({3, {6, 6}, a, b, std::min<uint8_t>(fans, SECTION3_LINKS)});
  // 4: possible proxy fixes. Each new link opens at a fixed value from 6-9
  // that doesn't clash with an open link; then links opened as the proxy
  // does (6 or 7-9) and stepped down to 11 or 13.
  this->cases_.push_back({4, {6, 9}, 0, {0, 0}, fans});
  for (uint16_t a : {11, 13})
    for (const Range &b : {Range{6, 6}, Range{7, 9}})
      this->cases_.push_back({4, b, a, {0, 0}, fans});
  // The same spread over 6-12 (added last, so earlier rows keep their numbers).
  this->cases_.push_back({4, {6, 12}, 0, {0, 0}, fans});
  // Hold 53 (prime, so no value in 6-12 clashes with it), added last so earlier
  // rows keep their numbers: as section 2, then the proposed proxy default (open
  // at the first unclashing value in 6-12, then hold) at 53 and at 55.
  for (const auto &b : opens2)
    this->cases_.push_back({2, b, 53, {0, 0}, fans});
  for (uint16_t a : {53, 55})
    this->cases_.push_back({4, {6, 12}, a, {0, 0}, fans, true});
}

uint16_t ConnLab::spread_interval_(const Range &range) {
  for (uint16_t candidate = range.min; candidate <= range.max; candidate++) {
    bool clash = false;
    for (auto *slot : this->slots_) {
      if (slot->state() != ClientState::ESTABLISHED)
        continue;
      const uint16_t held = slot->read_interval();
      if (held != 0 && (held % candidate == 0 || candidate % held == 0)) {
        clash = true;
        break;
      }
    }
    if (!clash)
      return candidate;
  }
  return 0;
}

bool ConnLab::parse_device(const ESPBTDevice &device) {
  const uint64_t address = device.address_uint64();
  const bool picking = this->step_ == Step::PICK;
  if (picking)
    this->pick_adverts_++;
  for (size_t i = 0; i < this->slots_.size(); i++) {
    if (this->slots_[i]->address() == address) {
      if (picking)
        this->pick_fan_adverts_++;
      this->last_seen_[i] = millis();
      this->address_types_[i] = device.get_address_type();
      return false;
    }
  }
  return false;
}

void ConnLab::describe_case_(const Case &c, char *out, size_t len) const {
  int n = this->spreads_(c) ? snprintf(out, len, "S4 open unclashing %u-%u", c.open.min, c.open.max)
                            : snprintf(out, len, "S%u open %u-%u", c.section, c.open.min, c.open.max);
  if (c.hold != 0 && n > 0 && (size_t) n < len)
    n += snprintf(out + n, len - n, " hold %u", c.hold);
  if (c.section == 3 && n > 0 && (size_t) n < len)
    snprintf(out + n, len - n, " change %u-%u", c.change.min, c.change.max);
}

void ConnLab::begin_case_() {
  const Case &c = this->cases_[this->case_index_];
  this->row_ = Row{};
  std::fill(this->tried_.begin(), this->tried_.end(), false);
  for (auto *slot : this->slots_)
    slot->lost = false;
  this->current_ = nullptr;
  const unsigned done = this->run_pos_, total = this->run_list_.size();
  const uint32_t elapsed_min = (millis() - this->run_started_) / 60000;
  if (done == 0) {
    ESP_LOGI(TAG, "CONN_LAB progress 0/%u (0%%)", total);
  } else {
    const uint32_t left_min = (uint32_t) ((uint64_t) (millis() - this->run_started_) * (total - done) / done / 60000);
    ESP_LOGI(TAG, "CONN_LAB progress %u/%u (%u%%), %" PRIu32 " min elapsed, about %" PRIu32 " min left", done, total,
             done * 100 / total, elapsed_min, left_min);
  }
  char desc[48];
  this->describe_case_(c, desc, sizeof(desc));
  ESP_LOGI(TAG, "=== case %u (%u/%u): %s ===", (unsigned) this->case_index_ + 1, done + 1, total, desc);
  this->go_(Step::PICK);
}

bool ConnLab::ready_() {
  if (!this->app_requested_ || this->app_failed_)
    return false;
  LabSlot *owner = this->slots_[0];
  if (owner->register_failed()) {
    this->app_failed_ = true;
    ESP_LOGE(TAG, "No Bluetooth client app: conn_lab can't run");
    return false;
  }
  if (!owner->registered())
    return false;
  // One app for every slot: events are matched to a slot by address.
  for (auto *slot : this->slots_) {
    if (!slot->registered())
      slot->use_app(owner->gattc_if());
  }
  return true;
}

void ConnLab::dump_config() {
  ESP_LOGCONFIG(TAG,
                "conn_lab:\n"
                "  Cases: %u\n"
                "  Tests: %s\n"
                "  Start delay: %" PRIu32 " s",
                (unsigned) this->cases_.size(), this->selection_.c_str(), this->start_delay_ / 1000);
  const LabSlot *owner = this->slots_.empty() ? nullptr : this->slots_[0];
  const char *app = this->app_failed_ || (owner != nullptr && owner->register_failed()) ? "registration failed"
                    : owner != nullptr && owner->registered()                          ? "registered"
                                                                                       : "not registered yet";
  ESP_LOGCONFIG(TAG, "  Bluetooth client app (shared): %s", app);
  for (const auto *slot : this->slots_)
    ESP_LOGCONFIG(TAG, "  fan%u: %s", slot->index() + 1, slot->address_str());
}

// Reads a decimal number at p and moves p past it.
static bool read_number(const char *&p, unsigned &out) {
  if (*p < '0' || *p > '9')
    return false;
  char *end;
  out = strtoul(p, &end, 10);
  p = end;
  return true;
}

void ConnLab::parse_selection_() {
  const unsigned total = this->cases_.size();
  std::vector<bool> chosen(total, false);
  std::string text;
  for (char ch : this->selection_) {
    if (ch != ' ' && ch != '\t')
      text += (char) tolower((unsigned char) ch);
  }
  if (text.empty() || text == "all") {
    chosen.assign(total, true);
  } else {
    size_t start = 0;
    while (start <= text.size()) {
      size_t end = text.find(',', start);
      if (end == std::string::npos)
        end = text.size();
      const std::string token = text.substr(start, end - start);
      start = end + 1;
      if (token.empty())
        continue;
      const char *p = token.c_str();
      unsigned first, last;
      bool ok = read_number(p, first);
      last = first;
      if (ok && *p == '-') {
        p++;
        ok = read_number(p, last);
      }
      if (!ok || *p != '\0' || first < 1 || last < first || last > total) {
        ESP_LOGW(TAG, "Tests: skipping '%s' (rows are 1-%u)", token.c_str(), total);
        continue;
      }
      for (unsigned k = first; k <= last; k++)
        chosen[k - 1] = true;
    }
  }
  this->run_list_.clear();
  for (unsigned i = 0; i < total; i++) {
    if (chosen[i])
      this->run_list_.push_back(i);
  }
}

void ConnLab::start_run_() {
  this->run_requested_ = false;
  this->run_selection_ = this->selection_;
  this->parse_selection_();
  this->rows_.clear();
  this->run_pos_ = 0;
  this->run_started_ = millis();
  ESP_LOGI(TAG, "Starting %u of %u cases (tests: %s) with %u fans", (unsigned) this->run_list_.size(),
           (unsigned) this->cases_.size(), this->selection_.c_str(), (unsigned) this->slots_.size());
  for (size_t i = 0; i < this->slots_.size(); i++) {
    const uint32_t seen = this->last_seen_[i];
    if (seen == 0) {
      ESP_LOGI(TAG, "fan%u %s: not heard", (unsigned) i + 1, this->slots_[i]->address_str());
    } else {
      ESP_LOGI(TAG, "fan%u %s: heard %" PRIu32 " ms ago", (unsigned) i + 1, this->slots_[i]->address_str(),
               millis() - seen);
    }
  }
  if (this->run_list_.empty()) {
    ESP_LOGW(TAG, "No tests to run");
    this->print_line_ = 0;
    this->go_(Step::PRINTING);
    return;
  }
  this->case_index_ = this->run_list_[0];
  this->go_(Step::CASE_BEGIN);
}

optional<std::string> ConnLab::progress() {
  std::string text = this->progress_text_();
  if (text == this->last_progress_)
    return {};
  this->last_progress_ = text;
  return text;
}

std::string ConnLab::progress_text_() const {
  char buf[64];
  switch (this->step_) {
    case Step::WAIT_START:
      return this->app_failed_ ? "failed: no Bluetooth client app" : "waiting to start";
    case Step::RESTARTING:
      return "starting";
    case Step::PRINTING:
    case Step::DONE:
      snprintf(buf, sizeof(buf), "done, %u rows", (unsigned) this->rows_.size());
      return buf;
    default:
      break;
  }
  const unsigned done = this->run_pos_, total = this->run_list_.size();
  if (done == 0) {
    snprintf(buf, sizeof(buf), "case %u (1/%u)", (unsigned) this->case_index_ + 1, total);
  } else {
    const uint32_t left_min = (uint32_t) ((uint64_t) (millis() - this->run_started_) * (total - done) / done / 60000);
    snprintf(buf, sizeof(buf), "case %u (%u/%u), about %" PRIu32 " min left", (unsigned) this->case_index_ + 1,
             done + 1, total, left_min);
  }
  return buf;
}

LabSlot *ConnLab::next_free_slot_(bool &waiting) {
  const uint32_t now = millis();
  waiting = false;
  for (size_t i = 0; i < this->slots_.size(); i++) {
    LabSlot *slot = this->slots_[i];
    if (this->tried_[i] || slot->state() != ClientState::IDLE)
      continue;
    const uint32_t seen = this->last_seen_[i];
    const bool recently_closed = slot->closed_at != 0 && now - slot->closed_at < RECENTLY_CLOSED_MS;
    const bool fresh = recently_closed || (seen != 0 && now - seen < FRESH_MS &&
                                           (slot->closed_at == 0 || (int32_t) (seen - slot->closed_at) > 0));
    if (fresh) {
      this->tried_[i] = true;
      return slot;
    }
    // Closed by us a moment ago: it should advertise again soon.
    if (slot->closed_at != 0 && now - slot->closed_at < READVERTISE_WAIT_MS)
      waiting = true;
  }
  return nullptr;
}

void ConnLab::finish_building_(const char *reason) {
  snprintf(this->row_.stopped, sizeof(this->row_.stopped), "%s", reason);
  ESP_LOGI(TAG, "links: %u, stopped by: %s", this->row_.links, reason);
  this->go_(this->cases_[this->case_index_].section == 3 ? Step::CHANGE : Step::HOLD);
}

void ConnLab::record_row_() {
  this->row_.number = this->case_index_;
  this->rows_.push_back(this->row_);
}

void ConnLab::loop() {
  if (this->run_requested_ && this->step_ != Step::RESTARTING && this->ready_()) {
    this->run_requested_ = false;
    ESP_LOGI(TAG, "Run requested: closing links, then starting");
    for (auto *slot : this->slots_)
      slot->disconnect();
    this->go_(Step::RESTARTING);
  }

  switch (this->step_) {
    case Step::WAIT_START: {
      if (!this->app_requested_) {
        if (esp32_ble::global_ble == nullptr || !esp32_ble::global_ble->is_active())
          return;
        this->slots_[0]->register_app();
        this->app_requested_ = true;
      }
      if (millis() < this->start_delay_ || !this->ready_())
        return;
      this->start_run_();
      break;
    }

    case Step::RESTARTING: {
      bool idle = true;
      for (auto *slot : this->slots_) {
        if (slot->state() != ClientState::IDLE)
          idle = false;
      }
      if (!idle && this->in_step_() < CLOSE_WAIT_MS)
        return;
      if (!idle)
        ESP_LOGW(TAG, "Not every link closed in time");
      this->start_run_();
      break;
    }

    case Step::CASE_BEGIN:
      this->begin_case_();
      break;

    case Step::PICK: {
      const Case &c = this->cases_[this->case_index_];
      if (this->row_.links >= c.max_links) {
        this->finish_building_(c.max_links == this->slots_.size() ? "all fans linked" : "test limit");
        return;
      }
      this->open_ = c.open;
      if (this->spreads_(c)) {
        uint32_t sig = 0;
        for (auto *s : this->slots_)
          sig = sig * 31 + (s->state() == ClientState::ESTABLISHED ? s->read_interval() : 0);
        const uint32_t now = millis();
        // Restart the count on a change, or on the first look in this step.
        if (sig != this->intervals_sig_ || (int32_t) (this->intervals_since_ - this->step_at_) < 0) {
          this->intervals_sig_ = sig;
          this->intervals_since_ = now;
        }
        if (now - this->intervals_since_ < SPREAD_STABLE_MS && this->in_step_() < SPREAD_WAIT_CAP_MS)
          return;
        const uint16_t x = this->spread_interval_(c.open);
        if (x == 0) {
          char reason[36];
          snprintf(reason, sizeof(reason), "no unclashing value in %u-%u", c.open.min, c.open.max);
          this->finish_building_(reason);
          return;
        }
        this->open_ = {x, x};
      }
      bool waiting;
      LabSlot *slot = this->next_free_slot_(waiting);
      if (slot == nullptr) {
        if (this->in_step_() < HEAR_WAIT_MS || (waiting && this->in_step_() < READVERTISE_WAIT_MS))
          return;
        // The fans not linked or tried in this row, and when each was last heard.
        const uint32_t now = millis();
        for (size_t i = 0; i < this->slots_.size(); i++) {
          LabSlot *s = this->slots_[i];
          if (this->tried_[i] || s->state() != ClientState::IDLE)
            continue;
          const uint32_t seen = this->last_seen_[i];
          if (seen == 0) {
            ESP_LOGI(TAG, "fan%u %s: not heard", (unsigned) i + 1, s->address_str());
          } else {
            ESP_LOGI(TAG, "fan%u %s: last heard %" PRIu32 " ms ago", (unsigned) i + 1, s->address_str(),
                     now - seen);
          }
        }
        ESP_LOGI(TAG, "during %" PRIu32 " ms wait: %" PRIu32 " adverts (%" PRIu32 " from fans), scanner %s",
                 this->in_step_(), this->pick_adverts_, this->pick_fan_adverts_, scanner_state_str());
        this->finish_building_(this->row_.free == 0 ? "no fan free" : "no more free fans");
        return;
      }
      this->row_.free++;
      this->current_ = slot;
      this->attempts_ = 1;
      ESP_LOGI(TAG, "fan%u: opening at %u-%u with %u link(s) open", slot->index() + 1, this->open_.min,
               this->open_.max, this->row_.links);
      slot->request_connect(this->open_.min, this->open_.max, this->address_types_[slot->index()]);
      this->go_(Step::OPENING);
      break;
    }

    case Step::OPENING: {
      LabSlot *slot = this->current_;
      if (slot->open_outcome == Outcome::NONE) {
        if (this->in_step_() > OPEN_GIVE_UP_MS && slot->state() == ClientState::CONNECTING) {
          slot->disconnect();
          slot->open_outcome = Outcome::TIMEOUT;
        } else {
          return;
        }
      }
      ESP_LOGI(TAG, "fan%u: open %s in %" PRIu32 " ms, status=%d, reason=0x%02x, interval=%u", slot->index() + 1,
               outcome_str(slot->open_outcome), slot->open_ms, slot->open_status,
               slot->connect_reason < 0 ? 0 : slot->connect_reason, slot->interval);
      const Case &c = this->cases_[this->case_index_];
      switch (slot->open_outcome) {
        case Outcome::OK:
          this->row_.links++;
          this->row_.retries += this->attempts_ - 1;
          if (c.hold != 0) {
            slot->request_update(c.hold, c.hold);
            this->go_(Step::UPDATING);
          } else {
            this->go_(Step::SETTLE);
          }
          break;
        case Outcome::REFUSED: {
          if (this->attempts_ < OPEN_ATTEMPTS) {
            ESP_LOGI(TAG, "fan%u: refused, trying again (%u/%u)", slot->index() + 1, this->attempts_ + 1,
                     OPEN_ATTEMPTS);
            this->attempts_++;
            this->go_(Step::RETRY);
            break;
          }
          char reason[36];
          snprintf(reason, sizeof(reason), "refused %u/%u at link %u (0x%02x)", OPEN_ATTEMPTS, OPEN_ATTEMPTS,
                   this->row_.links + 1, slot->connect_reason < 0 ? slot->open_status : slot->connect_reason);
          this->finish_building_(reason);
          break;
        }
        default:
          // The fan didn't answer: not free after all; try the next one.
          this->row_.free--;
          this->go_(Step::SETTLE);
          break;
      }
      break;
    }

    case Step::RETRY: {
      if (this->in_step_() < RETRY_GAP_MS)
        return;
      LabSlot *slot = this->current_;
      slot->request_connect(this->open_.min, this->open_.max, this->address_types_[slot->index()]);
      this->go_(Step::OPENING);
      break;
    }

    case Step::UPDATING: {
      LabSlot *slot = this->current_;
      const bool applied = slot->update_applied();
      if (!applied && this->in_step_() < UPDATE_WAIT_MS)
        return;
      if (applied) {
        this->row_.updates_applied++;
      } else {
        this->row_.updates_not_applied++;
      }
      ESP_LOGI(TAG, "fan%u: change to %u %s, interval=%u", slot->index() + 1, this->cases_[this->case_index_].hold,
               applied ? "applied" : "not applied", slot->interval);
      this->go_(Step::SETTLE);
      break;
    }

    case Step::SETTLE:
      if (this->in_step_() >= SETTLE_MS)
        this->go_(Step::PICK);
      break;

    case Step::CHANGE: {
      const Case &c = this->cases_[this->case_index_];
      LabSlot *target = nullptr;
      for (auto *slot : this->slots_) {
        if (slot->state() == ClientState::ESTABLISHED)
          target = slot;  // the last one opened that is still up
      }
      if (this->current_ != nullptr && this->current_->state() == ClientState::ESTABLISHED)
        target = this->current_;
      if (target == nullptr) {
        snprintf(this->row_.change, sizeof(this->row_.change), "no link");
        this->go_(Step::HOLD);
        return;
      }
      ESP_LOGI(TAG, "fan%u: changing to %u-%u", target->index() + 1, c.change.min, c.change.max);
      target->request_update(c.change.min, c.change.max);
      this->current_ = target;
      this->go_(Step::CHANGING);
      break;
    }

    case Step::CHANGING: {
      LabSlot *slot = this->current_;
      const bool applied = slot->update_applied();
      if (!applied && this->in_step_() < UPDATE_WAIT_MS)
        return;
      snprintf(this->row_.change, sizeof(this->row_.change), "%s, now %u", applied ? "applied" : "not applied",
               slot->interval);
      ESP_LOGI(TAG, "fan%u: change %s", slot->index() + 1, this->row_.change);
      this->go_(Step::HOLD);
      break;
    }

    case Step::HOLD: {
      if (this->in_step_() < HOLD_MS)
        return;
      size_t n = 0;
      this->row_.intervals[0] = '\0';
      for (auto *slot : this->slots_) {
        if (slot->lost)
          this->row_.lost++;
        if (slot->state() == ClientState::ESTABLISHED && n < sizeof(this->row_.intervals) - 1) {
          int w = snprintf(this->row_.intervals + n, sizeof(this->row_.intervals) - n, "%s%u", n ? "," : "",
                           slot->read_interval());
          if (w > 0)
            n += w;
        }
      }
      if (n == 0)
        snprintf(this->row_.intervals, sizeof(this->row_.intervals), "-");
      this->go_(Step::CLOSE);
      break;
    }

    case Step::CLOSE:
      for (auto *slot : this->slots_)
        slot->disconnect();
      this->go_(Step::CLOSING);
      break;

    case Step::CLOSING: {
      bool idle = true;
      for (auto *slot : this->slots_) {
        if (slot->state() != ClientState::IDLE)
          idle = false;
      }
      if (!idle && this->in_step_() < CLOSE_WAIT_MS)
        return;
      if (!idle)
        ESP_LOGW(TAG, "Not every link closed in time");
      this->record_row_();
      this->run_pos_++;
      if (this->run_pos_ < this->run_list_.size()) {
        this->case_index_ = this->run_list_[this->run_pos_];
        this->go_(Step::CASE_BEGIN);
      } else {
        this->print_line_ = 0;
        this->go_(Step::PRINTING);
      }
      break;
    }

    case Step::PRINTING:
      if (this->in_step_() < PRINT_GAP_MS)
        return;
      if (this->print_summary_line_(this->print_line_++)) {
        this->go_(Step::PRINTING);
      } else {
        this->go_(Step::DONE);
      }
      break;

    case Step::DONE:
      if (this->in_step_() >= REPRINT_MS) {
        this->print_line_ = 0;
        this->go_(Step::PRINTING);
      }
      break;
  }
}

bool ConnLab::print_summary_line_(size_t line) {
  if (line == 0) {
    ESP_LOGI(TAG, "CONN_LAB| %s, ESPHome %s, ESP-IDF %s. Intervals in 1.25 ms units. %u fans configured. Tests: %s.",
             CONFIG_IDF_TARGET, ESPHOME_VERSION, esp_get_idf_version(), (unsigned) this->slots_.size(),
             this->run_selection_.c_str());
    return true;
  }
  if (line == 1) {
    ESP_LOGI(TAG, "CONN_LAB| %-2s | %-32s | %-4s | %-5s | %-35s | %-7s | %-11s | %-20s | %-4s | %s", "#", "test",
             "free", "links", "stopped by", "retries", "upd ok/no", "change", "lost", "intervals");
    return true;
  }
  const size_t i = line - 2;
  if (i < this->rows_.size()) {
    const Row &r = this->rows_[i];
    char desc[48];
    this->describe_case_(this->cases_[r.number], desc, sizeof(desc));
    char updates[16];
    snprintf(updates, sizeof(updates), "%u/%u", r.updates_applied, r.updates_not_applied);
    ESP_LOGI(TAG, "CONN_LAB| %-2u | %-32s | %-4u | %-5u | %-35s | %-7u | %-11s | %-20s | %-4u | %s", (unsigned) r.number + 1,
             desc, r.free, r.links, r.stopped, r.retries, updates, r.change[0] ? r.change : "-", r.lost,
             r.intervals);
    return true;
  }
  ESP_LOGI(TAG, "CONN_LAB| end. Press Run tests or reboot to run again.");
  return false;
}

}  // namespace esphome::conn_lab

#endif  // USE_ESP32
