#include "bluetooth_connection_bluedroid.h"

#if defined(USE_ESP32_BLE) && defined(USE_BLE_GATT_CLIENT)

// The in-place streamer serves the proxy's service-discovery API; backend-only
// builds compile without the proxy headers or the streamer.
#ifdef USE_BLUETOOTH_PROXY_CONNECTIONS
#include "bluetooth_connection.h"
#include "bluetooth_connection_hub.h"

#include "esphome/components/bluetooth_proxy/bluetooth_proxy.h"
#endif

#include "esphome/components/ble_device_base/ble_client_state.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

#include <cstring>
#include <esp_idf_version.h>

#ifdef USE_MULTI_PROXY
#include "esphome/components/multi_proxy/multi_proxy.h"
#endif

// cancel_open exists from ESP-IDF 5.5.5 and 6.0.1.
#if (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 5) && ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(6, 0, 0)) || \
    ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 1)
#define BLUEDROID_HAS_CANCEL_OPEN
#endif

namespace esphome::bluetooth_connection {

ESPHOME_LOG_TAG(TAG, "bluetooth_connection");

using ble_device_base::FAST_CONN_TIMEOUT;
using ble_device_base::FAST_MAX_CONN_INTERVAL;
using ble_device_base::FAST_MIN_CONN_INTERVAL;
using ble_device_base::MEDIUM_CONN_TIMEOUT;
using ble_device_base::MEDIUM_MAX_CONN_INTERVAL;
using ble_device_base::MEDIUM_MIN_CONN_INTERVAL;
using esp32_ble_tracker::ClientState;
using esp32_ble_tracker::ConnectionType;

#ifdef USE_MULTI_PROXY
// multi_proxy: every client, so a new connection can see the others' intervals.
static constexpr uint8_t MAX_CLIENTS = 9;
static BluedroidGattClient *clients[MAX_CLIENTS];  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)
static uint8_t client_count = 0;                   // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)
// Highest interval an open may use (15 ms): discovery stays fast.
static constexpr uint16_t ADAPTIVE_MAX_INTERVAL = 12;
// An S3/C3 controller refuses a clashing open within milliseconds, before CONNECT_EVT.
static constexpr uint32_t REFUSED_WITHIN_MS = 1000;
static constexpr uint32_t REOPEN_DELAY_MS = 100;
static constexpr uint8_t MAX_OPEN_RETRIES = 6;

struct PendingNotify {
  BluedroidGattClient *client;
  uint16_t handle;
  bool enable;
};
static constexpr uint8_t MAX_PENDING_NOTIFY = 16;
static PendingNotify pending_notify[MAX_PENDING_NOTIFY];  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)
static uint8_t pending_notify_count = 0;                  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)
#endif

// ---- tracker surface ----

void BluedroidGattClient::connect() { this->tracker_connect_(); }
void BluedroidGattClient::disconnect() {
  // OTA calls this and then blocks the loop, so a still-pending open must not keep BLE priority.
  this->release_coex_priority_();
  this->gatt_disconnect();
}

// ---- component ----

void BluedroidGattClient::setup() {
  static uint8_t connection_index = 0;
  this->connection_index_ = connection_index++;
#ifdef USE_MULTI_PROXY
  if (client_count < MAX_CLIENTS)
    clients[client_count++] = this;
#endif
}

void BluedroidGattClient::loop() {
  if (!esp32_ble::global_ble->is_active()) {
    // ble_before_disabled_event_handler() settles the slot.
    return;
  }
  auto st = this->state();
  if (st == ClientState::INIT) {
#ifdef USE_MULTI_PROXY
    if (multi_proxy::global_multi_proxy != nullptr &&
        this->connection_index_ >= multi_proxy::global_multi_proxy->active_slots()) {
      // Not offered this boot: leave it unregistered, so it uses no client app.
      this->set_idle_();
      return;
    }
    if (shared_app_() && this->connection_index_ != 0) {
      // Takes the first slot's app when it registers; connect() refuses until then.
      this->set_idle_();
      return;
    }
#endif
    // Parity with BLEClientBase: a failed registration marks the slot
    // failed and idles it without retry.
    auto ret = esp_ble_gattc_app_register(this->app_id);
    if (ret) {
      ESP_LOGE(TAG, "gattc app register failed: app_id=%d code=%d", this->app_id, ret);
      this->mark_failed(
          LOG_STR("Registration failed; if the error was ESP_GATT_NO_RESOURCES, reduce the connection slots"));
    }
    // Do not wait for REG_EVT; connect() rejects until it lands.
    this->set_idle_();
  } else if (st == ClientState::DISCONNECTING || this->disconnect_pending()) {
    // The one teardown safety net: a lost CLOSE_EVT, or a scheduled
    // teardown whose OPEN_EVT never arrives.
    if (millis() - this->disconnecting_started_ > ble_device_base::GATT_DISCONNECT_TIMEOUT_MS) {
      if (this->conn_id_ == UNSET_CONN_ID) {
        this->cancel_pending_open_();
      } else if (st == ClientState::CONNECTING) {
        // CONNECT_EVT came but OPEN_EVT was lost, so our open still holds the ACL link.
        this->check_and_log_error_("esp_ble_gap_disconnect", esp_ble_gap_disconnect(this->remote_bda_));
      }
      ESP_LOGE(TAG, "[%d] Timeout waiting for teardown, forcing IDLE", this->connection_index_);
      // Release before idling: a lost completion must not leak the cache.
      this->release_services();
      this->set_idle_();  // also clears want_disconnect_
      this->listener_->on_connection_state(false, 0, ESP_GATT_CONN_TIMEOUT);
    }
  } else {
    // The loop stays on while a link exists (pre-started search flush); it
    // settles only back at IDLE.
    this->deliver_pending_search_();
    if (this->state() == ClientState::IDLE) {
      this->disable_loop();
    }
  }
}

// Stack down: no CLOSE_EVT will come. Settle a live link so the consumer
// frees its slot, then register the app again on the next enable.
void BluedroidGattClient::ble_before_disabled_event_handler() {
  auto st = this->state();
  if (st != ClientState::IDLE && st != ClientState::INIT) {
    this->release_services();
    this->set_idle_();
    this->listener_->on_connection_state(false, 0, ble_device_base::GATT_ERR_NOT_CONNECTED);
  }
  // The interface belongs to the torn-down stack.
  this->gattc_if_ = ESP_GATT_IF_NONE;
  this->set_state(ClientState::INIT);
  // An idle slot runs no loop; the INIT branch must run to register again.
  this->enable_loop();
}

void BluedroidGattClient::dump_config() { ESP_LOGCONFIG(TAG, "Bluedroid GATT client %d", this->connection_index_); }

// ---- contract ops ----

int BluedroidGattClient::connect(uint64_t address, uint8_t addr_type) {
  if (this->gattc_if_ == ESP_GATT_IF_NONE) {
    // Bluedroid drops an open on an unknown interface without any event.
    ESP_LOGW(TAG, "[%d] Connect rejected, GATT app not registered", this->connection_index_);
    return ble_device_base::GATT_ERR_NOT_CONNECTED;
  }
  // Only from idle: clobbering DISCONNECTING would open a new link the
  // stale CLOSE_EVT then tears down.
  if (this->state() != ClientState::IDLE) {
    ESP_LOGW(TAG, "[%d] Connect rejected, slot busy", this->connection_index_);
    return ESP_GATT_BUSY;
  }
  ble_device_base::uint64_to_mac_msb_first(address, this->remote_bda_);
  this->remote_addr_type_ = addr_type;
  // Hand the request to the tracker's promote loop: it stops the scan and
  // calls tracker_connect_() - the tracker owns connect timing here.
  this->set_state(ClientState::DISCOVERED);
  return 0;
}

void BluedroidGattClient::tracker_connect_() {
  auto st = this->state();
  if (st == ClientState::CONNECTING || st == ClientState::CONNECTED || st == ClientState::ESTABLISHED) {
    ESP_LOGW(TAG, "[%d] Connection already in progress", this->connection_index_);
    return;
  }
  if (st == ClientState::DISCONNECTING) {
    ESP_LOGW(TAG, "[%d] Cannot connect, still waiting for CLOSE_EVT", this->connection_index_);
    return;
  }
  ESP_LOGI(TAG, "[%d] 0x%02x Connecting", this->connection_index_, this->remote_addr_type_);
  // Per-attempt latches; the search machine is reset by set_idle_(), the
  // one door back to IDLE.
  this->services_released_ = false;
  this->seen_mtu_ = false;
  this->mtu_failed_ = false;
  this->cancel_open_sent_ = false;
  this->conn_id_ = UNSET_CONN_ID;
  this->enable_loop();
  this->set_state(ClientState::CONNECTING);
  uint16_t min_interval = MEDIUM_MIN_CONN_INTERVAL;
  uint16_t max_interval = MEDIUM_MAX_CONN_INTERVAL;
  uint16_t timeout = MEDIUM_CONN_TIMEOUT;
  if (this->connection_type_ == ConnectionType::V3_WITHOUT_CACHE) {
#ifdef USE_ESP32_BLE_SOFTWARE_COEXISTENCE
    if (!this->coex_held_) {
      this->coex_held_ = true;
      esp32_ble_tracker::coex_ble_priority_acquire();
    }
#endif
    // FAST for discovery, stepped down at SEARCH_CMPL; MEDIUM when the hub relaxed this peripheral
    if (!this->relaxed_open_) {
      min_interval = FAST_MIN_CONN_INTERVAL;
      max_interval = FAST_MAX_CONN_INTERVAL;
      timeout = FAST_CONN_TIMEOUT;
    }
  }
#ifdef USE_MULTI_PROXY
  this->open_retries_ = 0;
  this->open_interval_ = 0;
  this->open_timeout_ = timeout;
  if (multi_proxy::global_multi_proxy != nullptr && multi_proxy::global_multi_proxy->adaptive_open()) {
    // One fixed value that clashes with no open connection: given a range, an
    // S3/C3 controller picks a clashing value and refuses the open.
    uint16_t x = pick_open_interval_(this->relaxed_open_ ? MEDIUM_MIN_CONN_INTERVAL : FAST_MIN_CONN_INTERVAL, this);
    if (x != 0) {
      min_interval = x;
      max_interval = x;
      this->open_interval_ = x;
    }
  }
#endif
  this->issue_open_(min_interval, max_interval, timeout);
}

void BluedroidGattClient::issue_open_(uint16_t min_interval, uint16_t max_interval, uint16_t timeout) {
  this->check_and_log_error_(
      "esp_ble_gap_set_prefer_conn_params",
      esp_ble_gap_set_prefer_conn_params(this->remote_bda_, min_interval, max_interval, 0, timeout));
#ifdef USE_MULTI_PROXY
  this->open_started_ = millis();
#endif
  auto ret = esp_ble_gattc_open(this->gattc_if_, this->remote_bda_,
                                static_cast<esp_ble_addr_type_t>(this->remote_addr_type_), true);
  if (ret) {
    this->log_gattc_warning_("esp_ble_gattc_open", ret);
    // CONNECT_EVT never fired; nothing to close.
    this->set_idle_();
    this->listener_->on_connection_state(false, 0, ret);
  }
}

#ifdef USE_MULTI_PROXY
bool BluedroidGattClient::current_interval_(uint16_t &out) const {
  auto st = this->state();
  if ((st != ClientState::CONNECTED && st != ClientState::ESTABLISHED) || this->conn_id_ == UNSET_CONN_ID)
    return false;
  esp_gap_conn_params_t params{};
  // const_cast: the IDF signature takes a non-const address it only reads.
  if (esp_ble_get_current_conn_params(const_cast<uint8_t *>(this->remote_bda_), &params) != ESP_OK ||
      params.interval == 0)
    return false;
  out = params.interval;
  return true;
}

uint16_t BluedroidGattClient::pick_open_interval_(uint16_t from, const BluedroidGattClient *self) {
  for (uint16_t candidate = from; candidate <= ADAPTIVE_MAX_INTERVAL; candidate++) {
    bool clash = false;
    for (uint8_t i = 0; i < client_count && !clash; i++) {
      uint16_t other;
      if (clients[i] != self && clients[i]->current_interval_(other))
        clash = other % candidate == 0 || candidate % other == 0;
    }
    if (!clash)
      return candidate;
  }
  return 0;
}

bool BluedroidGattClient::retry_refused_open_() {
  auto *mp = multi_proxy::global_multi_proxy;
  // A refusal comes back at once without CONNECT_EVT; a failed establish
  // (0x3e) or a timeout takes longer and stays with the hub's own handling.
  if (mp == nullptr || this->conn_id_ != UNSET_CONN_ID || millis() - this->open_started_ > REFUSED_WITHIN_MS ||
      this->disconnect_pending())
    return false;
  mp->note_open_refused();
  if (this->open_interval_ == 0 || this->open_retries_ >= MAX_OPEN_RETRIES)
    return false;
  const uint16_t next = pick_open_interval_(this->open_interval_ + 1, this);
  if (next == 0)
    return false;
  ESP_LOGI(TAG, "[%d] Open at %u refused, retrying at %u", this->connection_index_, this->open_interval_, next);
  this->open_retries_++;
  this->open_interval_ = next;
  mp->note_open_retry();
  this->set_timeout("mp_reopen", REOPEN_DELAY_MS, [this, next]() {
    if (this->state() != ClientState::CONNECTING)
      return;
    if (this->disconnect_pending()) {
      this->set_idle_();
      this->listener_->on_connection_state(false, 0, ESP_GATT_CONN_CONN_CANCEL);
      return;
    }
    this->issue_open_(next, next, this->open_timeout_);
  });
  return true;
}

bool BluedroidGattClient::shared_app_() {
  return multi_proxy::global_multi_proxy != nullptr && multi_proxy::global_multi_proxy->single_app();
}

bool BluedroidGattClient::owns_address_(const esp_bd_addr_t &addr) {
  for (uint8_t i = 0; i < client_count; i++) {
    if (clients[i]->state() != ClientState::IDLE && clients[i]->check_addr_(addr))
      return true;
  }
  return false;
}

void BluedroidGattClient::queue_notify_(BluedroidGattClient *client, uint16_t handle, bool enable) {
  if (pending_notify_count >= MAX_PENDING_NOTIFY) {
    ESP_LOGW(TAG, "[%d] Too many notify registrations in flight; result not tracked", client->connection_index_);
    return;
  }
  pending_notify[pending_notify_count++] = PendingNotify{client, handle, enable};
}

void BluedroidGattClient::route_notify_result_(uint16_t handle, bool enable, esp_gatt_status_t status) {
  // The host answers in request order: take the oldest matching request.
  for (uint8_t i = 0; i < pending_notify_count; i++) {
    if (pending_notify[i].handle != handle || pending_notify[i].enable != enable)
      continue;
    auto *client = pending_notify[i].client;
    for (uint8_t j = i + 1; j < pending_notify_count; j++)
      pending_notify[j - 1] = pending_notify[j];
    pending_notify_count--;
    client->listener_->on_notify_state(handle, enable, status == ESP_GATT_OK ? 0 : status);
    return;
  }
  ESP_LOGD(TAG, "Notify %s result for handle 0x%04X has no waiting slot", enable ? "register" : "unregister", handle);
}

uint16_t BluedroidGattClient::hold_interval_() const {
  return multi_proxy::global_multi_proxy != nullptr ? multi_proxy::global_multi_proxy->hold_interval() : 0;
}

uint8_t BluedroidGattClient::describe_links(char *buf, size_t len) {
  uint8_t count = 0;
  size_t pos = 0;
  if (len > 0)
    buf[0] = '\0';
  for (uint8_t i = 0; i < client_count; i++) {
    uint16_t interval;
    if (!clients[i]->current_interval_(interval))
      continue;
    if (pos < len) {
      int n = snprintf(buf + pos, len - pos, "%s%u", count ? "," : "", interval);
      if (n > 0)
        pos += n;
    }
    count++;
  }
  return count;
}
#endif

int BluedroidGattClient::gatt_disconnect() {
  auto st = this->state();
  if (st == ClientState::DISCONNECTING) {
    return 0;
  }
  // Nothing was opened, so no completion event will follow: report
  // not-connected and the hub frees the slot at once (rp2 convention).
  if (st == ClientState::IDLE) {
    return ble_device_base::GATT_ERR_NOT_CONNECTED;
  }
  if (st == ClientState::DISCOVERED) {
    // Parked for the tracker promote loop, never opened.
    this->set_idle_();
    return ble_device_base::GATT_ERR_NOT_CONNECTED;
  }
  if (st == ClientState::CONNECTING || this->conn_id_ == UNSET_CONN_ID) {
    ESP_LOGD(TAG, "[%d] Disconnect scheduled", this->connection_index_);
    this->want_disconnect_ = true;
    // Arm the safety window: a lost OPEN_EVT must not leak the teardown.
    this->disconnecting_started_ = millis();
    this->enable_loop();
    if (this->conn_id_ == UNSET_CONN_ID) {
      // CANCEL_OPEN_EVT or a racing OPEN_EVT settles the slot.
      this->cancel_pending_open_();
    }
    return 0;
  }
  this->unconditional_disconnect_();
  return 0;
}

void BluedroidGattClient::cancel_pending_open_() {
#ifdef BLUEDROID_HAS_CANCEL_OPEN
  esp_ble_gattc_cancel_open_params_t params{};
  params.gattc_if = this->gattc_if_;
  memcpy(params.remote_bda, this->remote_bda_, sizeof(esp_bd_addr_t));
  // A refused cancel schedules no CANCEL_OPEN_EVT, so the teardown stays cancellable.
  if (this->check_and_log_error_("esp_ble_gattc_cancel_open", esp_ble_gattc_cancel_open(&params)) == ESP_OK) {
    this->cancel_open_sent_ = true;
  }
#endif
}

void BluedroidGattClient::unconditional_disconnect_() {
  ESP_LOGI(TAG, "[%d] Disconnecting (conn_id: %d)", this->connection_index_, this->conn_id_);
  if (this->conn_id_ == UNSET_CONN_ID) {
    // Terminal state now rather than leaning on the scheduled-teardown timer.
    ESP_LOGE(TAG, "[%d] conn id unset, cannot disconnect", this->connection_index_);
    this->release_services();
    this->set_idle_();
    this->listener_->on_connection_state(false, 0, ble_device_base::GATT_ERR_NOT_CONNECTED);
    return;
  }
  auto err = esp_ble_gattc_close(this->gattc_if_, this->conn_id_);
  if (err != ESP_OK) {
    // The stack is now in an indeterminate state for this link.
    ESP_LOGE(TAG, "[%d] esp_ble_gattc_close error: %d", this->connection_index_, err);
  }
  this->set_disconnecting_();
}

bool BluedroidGattClient::cancel_gatt_disconnect() {
  // Only a scheduled teardown (want_disconnect_ latched while the open is
  // still in flight) is cancellable; once closing started the terminal
  // report settles the race.
  if (this->state() != ClientState::CONNECTING || !this->disconnect_pending()) {
    return false;
  }
  if (this->cancel_open_sent_) {
    // The cancel already went out, so CANCEL_OPEN_EVT ends it.
    return false;
  }
  this->want_disconnect_ = false;
  return true;
}

int BluedroidGattClient::discover_services() {
  if (this->conn_id_ == UNSET_CONN_ID) {
    return ble_device_base::GATT_ERR_NOT_CONNECTED;
  }
  switch (this->search_state_) {
    case SearchState::PRESTARTED:
      // The pending SEARCH_CMPL reports once it lands.
      this->search_state_ = SearchState::CLAIMED;
      return 0;
    case SearchState::PRESTART_DONE:
      // Already landed: the flush after the connected report delivers
      // (loop() covers a claim made outside that event drain).
      this->search_state_ = SearchState::REPORT_PENDING;
      this->enable_loop();
      return 0;
    case SearchState::CLAIMED:
    case SearchState::REPORT_PENDING:
      return 0;  // One completion is already owed to this claimant.
    case SearchState::NONE:
    default:
      break;
  }
  int err = this->check_and_log_error_("esp_ble_gattc_search_service",
                                       esp_ble_gattc_search_service(this->gattc_if_, this->conn_id_, nullptr));
  if (err == 0) {
    this->search_state_ = SearchState::CLAIMED;
  }
  return err;
}

int BluedroidGattClient::read_characteristic(uint16_t handle) {
  if (this->conn_id_ == UNSET_CONN_ID) {
    return ble_device_base::GATT_ERR_NOT_CONNECTED;
  }
  return this->check_and_log_error_("esp_ble_gattc_read_char", esp_ble_gattc_read_char(this->gattc_if_, this->conn_id_,
                                                                                       handle, ESP_GATT_AUTH_REQ_NONE));
}

int BluedroidGattClient::write_characteristic(uint16_t handle, const uint8_t *data, uint16_t len, bool response) {
  if (this->conn_id_ == UNSET_CONN_ID) {
    return ble_device_base::GATT_ERR_NOT_CONNECTED;
  }
  // The BTC layer copies the payload immediately, so the const_cast is safe.
  return this->check_and_log_error_(
      "esp_ble_gattc_write_char",
      esp_ble_gattc_write_char(this->gattc_if_, this->conn_id_, handle, len, const_cast<uint8_t *>(data),
                               response ? ESP_GATT_WRITE_TYPE_RSP : ESP_GATT_WRITE_TYPE_NO_RSP,
                               ESP_GATT_AUTH_REQ_NONE));
}

int BluedroidGattClient::read_descriptor(uint16_t handle) {
  if (this->conn_id_ == UNSET_CONN_ID) {
    return ble_device_base::GATT_ERR_NOT_CONNECTED;
  }
  return this->check_and_log_error_(
      "esp_ble_gattc_read_char_descr",
      esp_ble_gattc_read_char_descr(this->gattc_if_, this->conn_id_, handle, ESP_GATT_AUTH_REQ_NONE));
}

int BluedroidGattClient::write_descriptor(uint16_t handle, const uint8_t *data, uint16_t len) {
  if (this->conn_id_ == UNSET_CONN_ID) {
    return ble_device_base::GATT_ERR_NOT_CONNECTED;
  }
  return this->check_and_log_error_(
      "esp_ble_gattc_write_char_descr",
      esp_ble_gattc_write_char_descr(this->gattc_if_, this->conn_id_, handle, len, const_cast<uint8_t *>(data),
                                     ESP_GATT_WRITE_TYPE_RSP, ESP_GATT_AUTH_REQ_NONE));
}

int BluedroidGattClient::notify_characteristic(uint16_t handle, bool enable) {
  if (this->conn_id_ == UNSET_CONN_ID) {
    return ble_device_base::GATT_ERR_NOT_CONNECTED;
  }
  // Local registration only; the CCCD write is the API client's responsibility.
  int ret;
  if (enable) {
    ret = this->check_and_log_error_("esp_ble_gattc_register_for_notify",
                                     esp_ble_gattc_register_for_notify(this->gattc_if_, this->remote_bda_, handle));
  } else {
    ret = this->check_and_log_error_("esp_ble_gattc_unregister_for_notify",
                                     esp_ble_gattc_unregister_for_notify(this->gattc_if_, this->remote_bda_, handle));
  }
#ifdef USE_MULTI_PROXY
  if (ret == 0 && shared_app_())
    queue_notify_(this, handle, enable);
#endif
  return ret;
}

int BluedroidGattClient::pair() {
  if (this->conn_id_ == UNSET_CONN_ID) {
    return ble_device_base::GATT_ERR_NOT_CONNECTED;
  }
  return esp_ble_set_encryption(this->remote_bda_, ESP_BLE_SEC_ENCRYPT);
}

int BluedroidGattClient::update_connection_params(uint16_t min_interval, uint16_t max_interval, uint16_t latency,
                                                  uint16_t timeout) {
  return this->update_conn_params_(min_interval, max_interval, latency, timeout, "custom");
}

void BluedroidGattClient::release_services() {
  this->service_total_ = 0;
  // Always set: terminates any in-flight stream on every cache config.
  this->services_released_ = true;
#ifndef CONFIG_BT_GATTC_CACHE_NVS_FLASH
  // A failed clean leaves a stale database the next connection could serve
  // as authoritative. A disabled stack invalidates its own cache; skip the
  // meaningless call instead of warning on every OTA/ble.disable teardown.
  if (esp32_ble::global_ble->is_active()) {
    this->check_and_log_error_("esp_ble_gattc_cache_clean", esp_ble_gattc_cache_clean(this->remote_bda_));
  }
#endif
}

// ---- internals ----

bool BluedroidGattClient::check_addr_(const esp_bd_addr_t &addr) const {
  return memcmp(addr, this->remote_bda_, sizeof(esp_bd_addr_t)) == 0;
}

void BluedroidGattClient::set_idle_() {
  this->release_coex_priority_();
  this->set_state(ClientState::IDLE);
  this->conn_id_ = UNSET_CONN_ID;
  this->search_state_ = SearchState::NONE;
  this->search_status_ = 0;
}

void BluedroidGattClient::release_coex_priority_() {
#ifdef USE_ESP32_BLE_SOFTWARE_COEXISTENCE
  if (this->coex_held_) {
    this->coex_held_ = false;
    esp32_ble_tracker::coex_ble_priority_release();
  }
#endif
}

void BluedroidGattClient::set_disconnecting_() {
  this->release_coex_priority_();
  this->disconnecting_started_ = millis();
  this->set_state(ClientState::DISCONNECTING);
  // The loop may be disabled while idle; the safety timeout needs it.
  this->enable_loop();
}

esp_err_t BluedroidGattClient::update_conn_params_(uint16_t min_interval, uint16_t max_interval, uint16_t latency,
                                                   uint16_t timeout, const char *param_type) {
  esp_ble_conn_update_params_t conn_params = {};
  memcpy(conn_params.bda, this->remote_bda_, sizeof(esp_bd_addr_t));
  conn_params.min_int = min_interval;
  conn_params.max_int = max_interval;
  conn_params.latency = latency;
  conn_params.timeout = timeout;
  ESP_LOGD(TAG, "[%d] %s conn params", this->connection_index_, param_type);
  return this->check_and_log_error_("esp_ble_gap_update_conn_params", esp_ble_gap_update_conn_params(&conn_params));
}

int BluedroidGattClient::check_and_log_error_(const char *operation, esp_err_t err) {
  if (err != ESP_OK) {
    this->log_gattc_warning_(operation, err);
  }
  return err;
}

void BluedroidGattClient::log_gattc_warning_(const char *operation, int code) {
  ESP_LOGW(TAG, "[%d] %s failed, status=%d", this->connection_index_, operation, code);
}

// ---- service streaming ----

int BluedroidGattClient::handle_search_cmpl_(esp_gatt_status_t status) {
  this->release_coex_priority_();
  // Step down from the fast discovery params.
#ifdef USE_MULTI_PROXY
  // multi_proxy: one fixed slow value; a range lets an S3/C3 controller pick a clashing one.
  if (this->hold_interval_() != 0) {
    this->update_conn_params_(this->hold_interval_(), this->hold_interval_(), 0, MEDIUM_CONN_TIMEOUT, "hold");
  } else
#endif
  this->update_conn_params_(MEDIUM_MIN_CONN_INTERVAL, MEDIUM_MAX_CONN_INTERVAL, 0, MEDIUM_CONN_TIMEOUT, "medium");
  if (status != ESP_GATT_OK) {
    // A failed discovery reads as a clean zero from the count calls below;
    // honoring the event status stops it becoming an authoritative empty
    // list.
    return status;
  }
  uint16_t primary = 0;
  uint16_t secondary = 0;
  auto primary_status = esp_ble_gattc_get_attr_count(this->gattc_if_, this->conn_id_, ESP_GATT_DB_PRIMARY_SERVICE,
                                                     0x0001, 0xFFFF, 0, &primary);
  auto secondary_status = esp_ble_gattc_get_attr_count(this->gattc_if_, this->conn_id_, ESP_GATT_DB_SECONDARY_SERVICE,
                                                       0x0001, 0xFFFF, 0, &secondary);
  if (primary_status != ESP_GATT_OK || secondary_status != ESP_GATT_OK) {
    // A failed count must not become an authoritative empty database.
    auto count_status = primary_status != ESP_GATT_OK ? primary_status : secondary_status;
    this->log_gattc_warning_("esp_ble_gattc_get_attr_count", count_status);
    return count_status;
  }
  this->service_total_ = primary + secondary;
  return 0;
}

// Reports a completed search once claimed; delivery consumes the state so
// a re-discovery issues a real search.
void BluedroidGattClient::deliver_pending_search_() {
  if (this->search_state_ != SearchState::REPORT_PENDING)
    return;
  this->search_state_ = SearchState::NONE;
  this->listener_->on_service_discovery_done(this->search_status_);
}

#ifdef USE_BLUETOOTH_PROXY_CONNECTIONS
// The wrapper's compile-time streamer detection must keep finding this
// method; a signature drift would silently fall back to the table streamer,
// which proxy builds compile without a materializer.
static_assert(requires(BluedroidGattClient c, BluetoothConnection &conn) { c.stream_service_batch(conn); });

// Bound by the SERVICE STREAMING HAZARD note at the top of
// bluetooth_connection_hub.cpp: never skip a batch, never send done early.
void BluedroidGattClient::stream_service_batch(BluetoothConnection &conn) {
  if (this->services_released_) {
    // Released under the stream: park without services-done so a partial
    // list is never cached as authoritative (the client retries after its
    // GetServices timeout).
    ESP_LOGW(TAG, "[%d] [%s] Services released mid-stream, parking", conn.connection_index_, conn.address_str_);
    conn.send_service_ = DONE_SENDING_SERVICES;
    return;
  }
  if (conn.send_service_ >= this->service_total_) {
    this->release_services();
    conn.send_services_done_();
    return;
  }

  // The subscriber vanished mid-stream.
  auto *api_conn = conn.proxy_->get_api_connection();
  if (api_conn == nullptr) {
    ESP_LOGW(TAG, "[%d] [%s] API connection lost while streaming services", conn.connection_index_, conn.address_str_);
    conn.park_service_stream_();
    return;
  }

  bool use_efficient_uuids = conn.proxy_->client_supports_efficient_uuids();
  api::BluetoothGATTGetServicesResponse resp;
  resp.address = conn.address_;
  size_t current_size = resp.calculate_size();
  int16_t batch_start = conn.send_service_;

  while (conn.send_service_ < this->service_total_) {
    esp_gattc_service_elem_t service_result;
    uint16_t svc_count = 1;
    esp_gatt_status_t svc_status = esp_ble_gattc_get_service(this->gattc_if_, this->conn_id_, nullptr, &service_result,
                                                             &svc_count, conn.send_service_);
    if (svc_status != ESP_GATT_OK || svc_count == 0) {
      ESP_LOGE(TAG, "[%d] [%s] Service walk failed (service %d), aborting stream", conn.connection_index_,
               conn.address_str_, conn.send_service_);
      conn.abort_service_stream(svc_status != ESP_GATT_OK ? svc_status : ESP_GATT_NOT_FOUND);
      return;
    }
    uint16_t total_char_count = 0;
    auto char_count_status =
        esp_ble_gattc_get_attr_count(this->gattc_if_, this->conn_id_, ESP_GATT_DB_CHARACTERISTIC,
                                     service_result.start_handle, service_result.end_handle, 0, &total_char_count);
    if (char_count_status != ESP_GATT_OK) {
      this->log_gattc_warning_("esp_ble_gattc_get_attr_count", char_count_status);
      conn.abort_service_stream(char_count_status);
      return;
    }

    // If this service likely won't fit, send the current batch first.
    size_t estimated_size = estimate_service_size(total_char_count, use_efficient_uuids);
    if (!resp.services.empty() && current_size + estimated_size > MAX_PACKET_SIZE) {
      break;
    }

    resp.services.emplace_back();
    auto &service_resp = resp.services.back();
    fill_gatt_uuid(service_resp.uuid, service_resp.short_uuid,
                   ble_device_base::ESPBTUUID::from_uuid(service_result.uuid), use_efficient_uuids);
    service_resp.handle = service_result.start_handle;

    if (total_char_count > 0) {
      service_resp.characteristics.init(total_char_count);
      uint16_t char_offset = 0;
      esp_gattc_char_elem_t char_result;
      // Bounded by the count query: a misbehaving peripheral can make the
      // enumeration return more entries than it reported.
      while (char_offset < total_char_count) {
        uint16_t cc = 1;
        auto char_status = esp_ble_gattc_get_all_char(this->gattc_if_, this->conn_id_, service_result.start_handle,
                                                      service_result.end_handle, &char_result, &cc, char_offset);
        if (char_status != ESP_GATT_OK || cc == 0) {
          // An early terminator contradicts the count from the same cache;
          // never stream a silently truncated list.
          this->log_gattc_warning_("esp_ble_gattc_get_all_char", char_status);
          conn.abort_service_stream(char_status != ESP_GATT_OK ? char_status : ESP_GATT_NOT_FOUND);
          return;
        }
        service_resp.characteristics.emplace_back();
        auto &characteristic_resp = service_resp.characteristics.back();
        fill_gatt_uuid(characteristic_resp.uuid, characteristic_resp.short_uuid,
                       ble_device_base::ESPBTUUID::from_uuid(char_result.uuid), use_efficient_uuids);
        characteristic_resp.handle = char_result.char_handle;
        characteristic_resp.properties = char_result.properties;

        uint16_t total_desc_count = 0;
        auto desc_count_status = esp_ble_gattc_get_attr_count(this->gattc_if_, this->conn_id_, ESP_GATT_DB_DESCRIPTOR,
                                                              0, 0, char_result.char_handle, &total_desc_count);
        if (desc_count_status != ESP_GATT_OK) {
          // Abort rather than stream the characteristic descriptor-less: a
          // missing CCCD in a cached database breaks notifications for good.
          this->log_gattc_warning_("esp_ble_gattc_get_attr_count", desc_count_status);
          conn.abort_service_stream(desc_count_status);
          return;
        }
        if (total_desc_count > 0) {
          characteristic_resp.descriptors.init(total_desc_count);
          uint16_t desc_offset = 0;
          esp_gattc_descr_elem_t desc_result;
          // Bluedroid files characteristics past CONFIG_BT_GATTC_MAX_CACHE_CHAR as descriptors of the last one kept
          uint16_t dropped = 0;
          while (desc_offset < total_desc_count) {
            uint16_t dc = 1;
            auto desc_status = esp_ble_gattc_get_all_descr(this->gattc_if_, this->conn_id_, char_result.char_handle,
                                                           &desc_result, &dc, desc_offset);
            if (desc_status != ESP_GATT_OK || dc == 0) {
              this->log_gattc_warning_("esp_ble_gattc_get_all_descr", desc_status);
              conn.abort_service_stream(desc_status != ESP_GATT_OK ? desc_status : ESP_GATT_NOT_FOUND);
              return;
            }
            characteristic_resp.descriptors.emplace_back();
            auto &descriptor_resp = characteristic_resp.descriptors.back();
            fill_gatt_uuid(descriptor_resp.uuid, descriptor_resp.short_uuid,
                           ble_device_base::ESPBTUUID::from_uuid(desc_result.uuid), use_efficient_uuids);
            descriptor_resp.handle = desc_result.handle;
            if (desc_result.uuid.len == ESP_UUID_LEN_16 && desc_result.uuid.uuid.uuid16 == ESP_GATT_UUID_CHAR_DECLARE)
              dropped++;
            desc_offset++;
          }
          if (dropped > 0) {
            ESP_LOGW(TAG,
                     "[%d] [%s] %u characteristics after handle 0x%x were dropped during discovery; raise esp32_ble "
                     "max_discovered_characteristics",
                     conn.connection_index_, conn.address_str_, dropped, char_result.char_handle);
          }
        }
        char_offset++;
      }
    }

    if (close_service_batch(resp, current_size, conn.send_service_, conn.connection_index_, conn.address_str_) !=
        BatchClose::CONTINUE) {
      break;
    }
  }

  // On a failed send, rewind the cursor so the batch is retried instead of
  // silently skipped.
  if (!api_conn->send_message(resp)) {
    conn.note_batch_stalled_();
    conn.send_service_ = batch_start;
    return;
  }
  conn.batch_stalled_ = false;
}
#endif  // USE_BLUETOOTH_PROXY_CONNECTIONS

// ---- events ----

void BluedroidGattClient::handle_open_evt_(esp_ble_gattc_cb_param_t *param) {
  auto st = this->state();
  if (st == ClientState::IDLE) {
    // Late OPEN_EVT after the slot went IDLE (open-error race, or the
    // teardown net gave up): close a won link, never resurrect the slot.
    ESP_LOGD(TAG, "[%d] OPEN_EVT in IDLE state (status=%d)", this->connection_index_, param->open.status);
    if (param->open.status == ESP_GATT_OK || param->open.status == ESP_GATT_ALREADY_OPEN) {
      // A failed close here leaks a live link nothing tracks; make it heard.
      this->check_and_log_error_("esp_ble_gattc_close", esp_ble_gattc_close(this->gattc_if_, param->open.conn_id));
    }
    return;
  }
  if (st != ClientState::CONNECTING) {
    ESP_LOGE(TAG, "[%d] OPEN_EVT in unexpected state", this->connection_index_);
  }
  if (param->open.status != ESP_GATT_OK && param->open.status != ESP_GATT_ALREADY_OPEN) {
#ifdef USE_MULTI_PROXY
    if (this->retry_refused_open_())
      return;
#endif
    this->log_gattc_warning_("Connection open", param->open.status);
    // Never established, CLOSE_EVT may not follow.
    this->set_idle_();
    this->listener_->on_connection_state(false, 0, param->open.status);
    return;
  }
  // ALREADY_OPEN on an existing link sends no CONNECT_EVT, so take the id here.
  this->conn_id_ = param->open.conn_id;
  // Reported before the teardown below: the link came up even if it closes right away
  this->listener_->on_link_open(true);
  if (this->disconnect_pending()) {
    // Open resolved with a teardown scheduled: close now (conn_id_ stays set
    // so CLOSE_EVT still matches).
    this->unconditional_disconnect_();
    return;
  }
  this->set_state(ClientState::CONNECTED);
  ESP_LOGI(TAG, "[%d] Connection open", this->connection_index_);
  if (this->connection_type_ == ConnectionType::V3_WITH_CACHE) {
    this->set_state(ClientState::ESTABLISHED);
#ifdef USE_MULTI_PROXY
    // No discovery to wait for: step straight down to the hold.
    if (this->hold_interval_() != 0) {
      this->update_conn_params_(this->hold_interval_(), this->hold_interval_(), 0, MEDIUM_CONN_TIMEOUT, "hold");
    }
#endif
    // No discovery phase: report immediately with the default MTU. The
    // cached path never waits for (or reports) the exchange - seen_mtu_
    // suppresses the CFG_MTU report, matching the previous esp32 behavior.
    this->seen_mtu_ = true;
    this->listener_->on_connection_state(true, ble_device_base::DEFAULT_ATT_MTU, 0);
  } else {
    // Discovery-bound connection: start the search now so it overlaps the
    // MTU exchange. On a refusal fall back to the serialized path - the
    // consumer's own discover_services() call retries the real search.
    if (this->check_and_log_error_("esp_ble_gattc_search_service",
                                   esp_ble_gattc_search_service(this->gattc_if_, param->open.conn_id, nullptr)) == 0) {
      this->search_state_ = SearchState::PRESTARTED;
    }
    if (this->mtu_failed_ && !this->seen_mtu_) {
      // Refused MTU request: report with the default so the consumer
      // proceeds.
      this->seen_mtu_ = true;
      this->listener_->on_connection_state(true, ble_device_base::DEFAULT_ATT_MTU, 0);
      this->deliver_pending_search_();
    }
  }
}

void BluedroidGattClient::handle_disconnect_evt_(esp_ble_gattc_cb_param_t *param) {
  if (param->disconnect.reason == ESP_GATT_CONN_TERMINATE_PEER_USER && this->state() == ClientState::CONNECTED) {
    ESP_LOGW(TAG, "[%d] Remote closed during discovery", this->connection_index_);
  } else {
    ESP_LOGD(TAG, "[%d] DISCONNECT_EVT reason=0x%02x", this->connection_index_, param->disconnect.reason);
  }
  // A failed establish arrives here as 0x3e before OPEN_EVT, whose status is only the generic 133
  if (this->state() == ClientState::CONNECTING && param->disconnect.reason == ESP_GATT_CONN_FAIL_ESTABLISH)
    this->listener_->on_link_open(false);
  if (this->state() == ClientState::IDLE) {
    // Active close delivers CLOSE_EVT first; never walk back to DISCONNECTING.
    return;
  }
  if (this->conn_id_ == UNSET_CONN_ID) {
    // No CONNECT_EVT for this attempt yet, so the event belongs to an earlier
    // link, such as one the teardown timeout forced down.
    return;
  }
  // Passive disconnect: wait for CLOSE_EVT before going IDLE (reconnecting
  // earlier makes the controller reject with 133 or assert) and before
  // reporting - the wrapper frees the slot on the report, and a freed slot
  // invites a reconnect into the still-closing link.
  this->release_services();
  this->set_disconnecting_();
}

bool BluedroidGattClient::gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t esp_gattc_if,
                                              esp_ble_gattc_cb_param_t *param) {
  if (event == ESP_GATTC_REG_EVT && this->app_id != param->reg.app_id)
    return false;
  if (event != ESP_GATTC_REG_EVT && esp_gattc_if != ESP_GATT_IF_NONE && esp_gattc_if != this->gattc_if_)
    return false;

  switch (event) {
    case ESP_GATTC_REG_EVT: {
      if (param->reg.status == ESP_GATT_OK) {
        this->gattc_if_ = esp_gattc_if;
#ifdef USE_MULTI_PROXY
        if (shared_app_()) {
          // Every slot uses this app; drop results owed to the old one.
          pending_notify_count = 0;
          for (uint8_t i = 0; i < client_count; i++)
            clients[i]->gattc_if_ = esp_gattc_if;
        }
#endif
      } else {
        ESP_LOGE(TAG, "[%d] gattc app registration failed, status=%d", this->connection_index_, param->reg.status);
        this->mark_failed(
            LOG_STR("Registration failed; if the error was ESP_GATT_NO_RESOURCES, reduce the connection slots"));
      }
      break;
    }
    case ESP_GATTC_CONNECT_EVT: {
      if (!this->check_addr_(param->connect.remote_bda))
        return false;
      // Every client interface gets CONNECT_EVT for every new link; only an
      // attempt in flight owns it. An idle slot must not adopt another slot's link.
      if (this->state() != ClientState::CONNECTING)
        break;
      this->conn_id_ = param->connect.conn_id;
      // MTU request here rather than OPEN_EVT, matching the IDF examples.
      auto ret = esp_ble_gattc_send_mtu_req(this->gattc_if_, param->connect.conn_id);
      if (ret) {
        this->log_gattc_warning_("esp_ble_gattc_send_mtu_req", ret);
        // No CFG_MTU_EVT will follow; OPEN_EVT reports with the default.
        this->mtu_failed_ = true;
      }
      break;
    }
    case ESP_GATTC_OPEN_EVT: {
      if (!this->check_addr_(param->open.remote_bda)) {
#ifdef USE_MULTI_PROXY
        // Shared app: the link is another slot's, or else the first slot cleans it up.
        if (shared_app_() && (this->connection_index_ != 0 || owns_address_(param->open.remote_bda)))
          return false;
#endif
        // Our interface (filtered above), stale address, so nobody tracks this link.
        if (param->open.status == ESP_GATT_OK || param->open.status == ESP_GATT_ALREADY_OPEN) {
          ESP_LOGW(TAG, "[%d] Closing link left by an abandoned open", this->connection_index_);
          this->check_and_log_error_("esp_ble_gattc_close", esp_ble_gattc_close(this->gattc_if_, param->open.conn_id));
          return true;
        }
        return false;
      }
#ifdef USE_MULTI_PROXY
      // Shared app: an idle slot that still remembers this address must not
      // close the link another slot just opened to it (the close would end
      // that slot's link, since all slots share one app).
      if (shared_app_() && this->state() == ClientState::IDLE && owns_address_(param->open.remote_bda))
        return false;
#endif
      this->handle_open_evt_(param);
      break;
    }
    case ESP_GATTC_CFG_MTU_EVT: {
      if (this->conn_id_ != param->cfg_mtu.conn_id)
        return false;
      if (param->cfg_mtu.status != ESP_GATT_OK) {
        // Warn only; a disconnect will follow if the link is dead.
        this->log_gattc_warning_("MTU exchange", param->cfg_mtu.status);
      }
      if (!this->seen_mtu_ && !this->disconnect_pending() && this->state() != ClientState::DISCONNECTING) {
        // Teardown owns the link: suppress the connected report here like
        // OPEN_EVT and SEARCH_CMPL do; the terminal report settles it.
        this->seen_mtu_ = true;
        // The connected report waited for the MTU; forwarded, not stored.
        this->listener_->on_connection_state(
            true, param->cfg_mtu.status == ESP_GATT_OK ? param->cfg_mtu.mtu : ble_device_base::DEFAULT_ATT_MTU, 0);
        // The consumer requests discovery from inside that report; when the
        // pre-started search already finished, complete it in the same drain.
        this->deliver_pending_search_();
      }
      break;
    }
    case ESP_GATTC_DISCONNECT_EVT: {
      if (!this->check_addr_(param->disconnect.remote_bda))
        return false;
      this->handle_disconnect_evt_(param);
      break;
    }
    case ESP_GATTC_CLOSE_EVT: {
      if (this->conn_id_ != param->close.conn_id)
        return false;
      this->release_services();
      this->set_idle_();
      // The one connected=false report: the wrapper frees the slot on it,
      // so it must not fire before the controller finished closing.
      this->listener_->on_connection_state(false, 0, param->close.reason);
      break;
    }
    case ESP_GATTC_SEARCH_CMPL_EVT: {
      if (this->conn_id_ != param->search_cmpl.conn_id)
        return false;
      ESP_LOGI(TAG, "[%d] Service discovery complete", this->connection_index_);
      if (this->state() == ClientState::DISCONNECTING) {
        // Teardown owns the link; the result is never delivered, skip the
        // work.
        break;
      }
      this->search_status_ = this->handle_search_cmpl_(static_cast<esp_gatt_status_t>(param->search_cmpl.status));
      this->search_state_ =
          this->search_state_ == SearchState::CLAIMED ? SearchState::REPORT_PENDING : SearchState::PRESTART_DONE;
      this->set_state(ClientState::ESTABLISHED);
      this->deliver_pending_search_();
      break;
    }
    case ESP_GATTC_READ_CHAR_EVT:
    case ESP_GATTC_READ_DESCR_EVT: {
      if (this->conn_id_ != param->read.conn_id)
        return false;
      bool ok = param->read.status == ESP_GATT_OK;
      this->listener_->on_read_result(param->read.handle, ok ? param->read.value : nullptr,
                                      ok ? param->read.value_len : 0, ok ? 0 : param->read.status);
      break;
    }
    case ESP_GATTC_WRITE_CHAR_EVT:
    case ESP_GATTC_WRITE_DESCR_EVT: {
      if (this->conn_id_ != param->write.conn_id)
        return false;
      this->listener_->on_write_result(param->write.handle,
                                       param->write.status == ESP_GATT_OK ? 0 : param->write.status);
      break;
    }
    case ESP_GATTC_REG_FOR_NOTIFY_EVT: {
#ifdef USE_MULTI_PROXY
      if (shared_app_()) {
        if (this->connection_index_ == 0)
          this->route_notify_result_(param->reg_for_notify.handle, true, param->reg_for_notify.status);
        return this->connection_index_ == 0;
      }
#endif
      this->listener_->on_notify_state(param->reg_for_notify.handle, true,
                                       param->reg_for_notify.status == ESP_GATT_OK ? 0 : param->reg_for_notify.status);
      break;
    }
    case ESP_GATTC_UNREG_FOR_NOTIFY_EVT: {
#ifdef USE_MULTI_PROXY
      if (shared_app_()) {
        if (this->connection_index_ == 0)
          this->route_notify_result_(param->unreg_for_notify.handle, false, param->unreg_for_notify.status);
        return this->connection_index_ == 0;
      }
#endif
      this->listener_->on_notify_state(
          param->unreg_for_notify.handle, false,
          param->unreg_for_notify.status == ESP_GATT_OK ? 0 : param->unreg_for_notify.status);
      break;
    }
    case ESP_GATTC_NOTIFY_EVT: {
      if (this->conn_id_ != param->notify.conn_id)
        return false;
      ESP_LOGV(TAG, "[%d] NOTIFY_EVT handle=0x%2X", this->connection_index_, param->notify.handle);
      this->listener_->on_notify_data(param->notify.handle, param->notify.value, param->notify.value_len);
      break;
    }
#ifdef BLUEDROID_HAS_CANCEL_OPEN
    case ESP_GATTC_CANCEL_OPEN_EVT: {
      if (!this->check_addr_(param->cancel_open.remote_bda))
        return false;
      if (param->cancel_open.status != ESP_GATT_OK) {
        // Too late to cancel: OPEN_EVT follows and settles the slot. The latch
        // stays set because the event cannot be tied to this attempt's cancel.
        break;
      }
      if (this->state() == ClientState::CONNECTING && this->disconnect_pending()) {
        ESP_LOGD(TAG, "[%d] Pending open cancelled", this->connection_index_);
        this->release_services();
        this->set_idle_();
        this->listener_->on_connection_state(false, 0, ESP_GATT_CONN_CONN_CANCEL);
      }
      break;
    }
#endif
    default:
      break;
  }
  return true;
}

void BluedroidGattClient::gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
  switch (event) {
    case ESP_GAP_BLE_SEC_REQ_EVT: {
      if (!this->check_addr_(param->ble_security.auth_cmpl.bd_addr))
        break;
      // Always accept; a refused response means no AUTH_CMPL, so answer the
      // pairing request with the failure.
      int sec_err = this->check_and_log_error_("esp_ble_gap_security_rsp",
                                               esp_ble_gap_security_rsp(param->ble_security.ble_req.bd_addr, true));
      if (sec_err != 0) {
        this->listener_->on_pairing_result(sec_err);
      }
      break;
    }
    case ESP_GAP_BLE_AUTH_CMPL_EVT: {
      if (!this->check_addr_(param->ble_security.auth_cmpl.bd_addr))
        break;
      this->listener_->on_pairing_result(
          param->ble_security.auth_cmpl.success ? 0 : param->ble_security.auth_cmpl.fail_reason);
      break;
    }
    default:
      break;
  }
}

}  // namespace esphome::bluetooth_connection

#endif  // USE_ESP32_BLE && USE_BLE_GATT_CLIENT
