#include "waterfurnace_aurora.h"
#include "esphome/core/log.h"
#include "esphome/core/helpers.h"

#include <cmath>
#include <cstring>
#include <algorithm>

namespace esphome {
namespace waterfurnace_aurora {

static const char *const TAG = "waterfurnace_aurora";

// ============================================================================
// Helper: current mode string
// ============================================================================

/// Derive the human-readable operating mode from system outputs and cache state.
/// Uses register_cache_ to check anti-short-cycle countdown (determines "Waiting"
/// vs "Standby"). Returns a string literal — no heap allocation.
const char *WaterFurnaceAurora::get_current_mode_string() {
  if (this->system_outputs_ & OUTPUT_LOCKOUT) return "Lockout";
  if (this->active_dehumidify_) return "Dehumidify";
  
  bool compressor = (this->system_outputs_ & (OUTPUT_CC | OUTPUT_CC2)) != 0;
  bool cooling = (this->system_outputs_ & OUTPUT_RV) != 0;
  bool aux_heat = (this->system_outputs_ & (OUTPUT_EH1 | OUTPUT_EH2)) != 0;
  bool blower = (this->system_outputs_ & OUTPUT_BLOWER) != 0;
  
  if (compressor) {
    if (cooling) return "Cooling";
    if (aux_heat) return "Heating + Aux";
    return "Heating";
  }
  if (aux_heat) return "Emergency Heat";
  if (blower) return "Fan Only";
  
  const uint16_t *asc = reg_find(this->register_cache_, registers::COMPRESSOR_ANTI_SHORT_CYCLE);
  if (asc != nullptr && *asc != 0) return "Waiting";
  
  return "Standby";
}

// ============================================================================
// State Machine Core
// ============================================================================

void WaterFurnaceAurora::transition_(State new_state) {
  if (this->state_ != new_state) {
    ESP_LOGV(TAG, "State: %d -> %d", static_cast<int>(this->state_), static_cast<int>(new_state));
    this->state_ = new_state;
  }
}

/// Common send logic — flushes bus, toggles RS-485 to TX, writes frame, sets timing.
/// Caller must set expected_addresses_/expected_addresses_len_ before calling this.
void WaterFurnaceAurora::send_request_common_(const uint8_t *frame, size_t frame_len, PendingRequest type) {
  // Clear any stale data on the bus (bounded to prevent spin if junk is streaming)
  for (int i = 0; i < 512 && this->available(); i++) {
    this->read();
  }
  this->rx_buffer_len_ = 0;
  
  // Enable TX mode for RS485
  if (this->flow_control_pin_ != nullptr) {
    this->flow_control_pin_->digital_write(true);
  }

  // Write then flush() so TX is physically complete before we release DE/RE.
  // On esp-idf, write_array() only queues into the UART ring buffer; without
  // flush()/uart_wait_tx_done() an estimated delay races the hardware and can
  // truncate our own frame. Flip the pin back to RX in this same call stack —
  // deferring to a later loop() tick misses the head of fast ABC responses
  // (device-ID 0x03 reads). Matches esphome/components/modbus. Aurora request
  // frames are small; flush blocks on the order of a few–tens of ms at 19200.
  this->write_array(frame, frame_len);
  this->flush();

  if (this->flow_control_pin_ != nullptr) {
    this->flow_control_pin_->digital_write(false);
  }

  this->pending_request_ = type;
  this->last_request_time_ = millis();
  // Response timeout is measured from TX-complete / start-of-listen.
  this->tx_complete_time_ = millis();
  this->transition_(State::WAITING_RESPONSE);
}

void WaterFurnaceAurora::send_request_(const uint8_t *frame, size_t frame_len, PendingRequest type,
                                        const uint16_t *expected_addrs, size_t expected_count) {
  size_t copy_count = std::min(expected_count, static_cast<size_t>(protocol::MAX_REGISTERS_PER_REQUEST));
  std::memcpy(this->expected_addresses_.data(), expected_addrs, copy_count * sizeof(uint16_t));
  this->expected_addresses_len_ = copy_count;
  this->send_request_common_(frame, frame_len, type);
}

void WaterFurnaceAurora::send_request_(const uint8_t *frame, size_t frame_len, PendingRequest type) {
  this->expected_addresses_len_ = 0;
  this->send_request_common_(frame, frame_len, type);
}

bool WaterFurnaceAurora::read_frame_() {
  // Drain available bytes into persistent rx_buffer_
  while (this->available() && this->rx_buffer_len_ < protocol::MAX_FRAME_SIZE) {
    this->rx_buffer_[this->rx_buffer_len_++] = this->read();
  }
  
  // Resync: drop leading noise/glitch bytes until the configured slave address
  // is at the front. expected_frame_size() trusts byte[0] as the address, so a
  // single stray prefix would desync the parser for the rest of the exchange.
  if (this->rx_buffer_len_ > 0 && this->rx_buffer_[0] != this->address_) {
    size_t start = 0;
    while (start < this->rx_buffer_len_ && this->rx_buffer_[start] != this->address_) {
      start++;
    }
    if (start >= this->rx_buffer_len_) {
      this->rx_buffer_len_ = 0;
    } else if (start > 0) {
      std::memmove(this->rx_buffer_.data(), this->rx_buffer_.data() + start,
                   this->rx_buffer_len_ - start);
      this->rx_buffer_len_ -= start;
    }
  }
  
  if (this->rx_buffer_len_ < 2) return false;
  
  // Determine expected frame size from bytes received so far
  size_t expected = protocol::expected_frame_size(this->rx_buffer_.data(), this->rx_buffer_len_);
  if (expected == 0) return false;  // Need more bytes
  if (this->rx_buffer_len_ < expected) return false;
  
  // We have enough bytes — extract the frame into response_frame_
  std::memcpy(this->response_frame_.data(), this->rx_buffer_.data(), expected);
  this->response_frame_len_ = expected;
  
  // Remove consumed bytes from rx_buffer_ (memmove for overlap-safe shift)
  size_t remaining = this->rx_buffer_len_ - expected;
  if (remaining > 0) {
    std::memmove(this->rx_buffer_.data(), this->rx_buffer_.data() + expected, remaining);
  }
  this->rx_buffer_len_ = remaining;
  
  // Validate CRC
  if (!protocol::validate_frame_crc(this->response_frame_.data(), this->response_frame_len_)) {
    ESP_LOGW(TAG, "CRC mismatch in response (%d bytes, func=0x%02X)",
             this->response_frame_len_,
             this->response_frame_len_ >= 2 ? this->response_frame_[1] : 0xFF);
    this->status_set_warning(LOG_STR("CRC mismatch in Modbus response"));
    return false;
  }
  
  return true;
}

void WaterFurnaceAurora::process_response_() {
  // Parse frame with expected addresses
  auto resp = protocol::parse_frame(this->response_frame_.data(), this->response_frame_len_,
                                    this->expected_addresses_.data(), this->expected_addresses_len_);
  
  if (resp.is_error) {
    ESP_LOGW(TAG, "Error response (func 0x%02X, code 0x%02X) for request type %d",
             resp.function_code, resp.error_code, static_cast<int>(this->pending_request_));
    if (this->pending_request_ == PendingRequest::POLL_FAULT_HISTORY) {
      // An explicit error frame (e.g. unsupported function) means the board did
      // answer: do not spend the retry budget on it, leave the slow tier to try
      // again later.
      this->fault_history_retries_ = 0;
    }
    // On error during setup, go to backoff
    if (this->pending_request_ == PendingRequest::SETUP_ID ||
        this->pending_request_ == PendingRequest::SETUP_DETECT ||
        this->pending_request_ == PendingRequest::SETUP_VS_PROBE) {
      this->error_backoff_until_ = millis() + ERROR_BACKOFF_MS;
      this->transition_(State::ERROR_BACKOFF);
    } else {
      this->transition_(State::IDLE);
    }
    this->pending_request_ = PendingRequest::NONE;
    return;
  }
  
  // Successful response — update connectivity
  this->last_successful_response_ = millis();
  this->update_connected_(true);
  this->status_clear_warning();
  this->status_clear_error();
  
  // Route to appropriate handler.
  // Handlers may chain to a new request (e.g. poll → fault history → dealer info).
  switch (this->pending_request_) {
    case PendingRequest::SETUP_ID:
      this->process_setup_id_response_(resp);
      break;
    case PendingRequest::SETUP_DETECT:
      this->process_setup_detect_response_(resp);
      break;
    case PendingRequest::SETUP_VS_PROBE:
      this->process_setup_vs_probe_response_(resp);
      break;
    case PendingRequest::POLL_REGISTERS:
      this->process_poll_response_(resp);
      break;
    case PendingRequest::POLL_REGISTERS_MEDIUM:
      this->process_medium_poll_response_(resp);
      break;
    case PendingRequest::POLL_FAULT_HISTORY:
      this->process_fault_history_response_(resp);
      break;
    case PendingRequest::POLL_DEALER_INFO:
      this->process_dealer_info_response_(resp);
      break;
    case PendingRequest::WRITE_SINGLE:
      ESP_LOGD(TAG, "Write acknowledged");
      this->transition_(State::IDLE);
      break;
    default:
      this->transition_(State::IDLE);
      break;
  }
  
  // Chained handlers call send_request_*() which leaves state_ as WAITING_RESPONSE
  // with pending_request_ already set to the new type — do not clobber it.
  // Non-chaining handlers leave IDLE / ERROR_BACKOFF / setup follow-on states.
  if (this->state_ != State::WAITING_RESPONSE) {
    this->pending_request_ = PendingRequest::NONE;
  }
}

void WaterFurnaceAurora::handle_timeout_() {
  // Log first 16 bytes of buffer as hex for remote diagnosis if present
  if (this->rx_buffer_len_ > 0) {
    char hex[49];  // 16 bytes * 3 chars + null
    size_t n = std::min(this->rx_buffer_len_, static_cast<size_t>(16));
    for (size_t i = 0; i < n; i++) {
      snprintf(hex + i * 3, 4, "%02X ", this->rx_buffer_[i]);
    }
    hex[n * 3 - 1] = '\0';  // trim trailing space
    
    size_t expected = protocol::expected_frame_size(this->rx_buffer_.data(), this->rx_buffer_len_);
    ESP_LOGW(TAG, "Response timeout for request type %d (rx_buf=%d bytes: %s)",
             static_cast<int>(this->pending_request_), this->rx_buffer_len_, hex);
    ESP_LOGW(TAG, "  expected_frame_size=%d", expected);
  } else {
    ESP_LOGW(TAG, "Response timeout for request type %d (rx_buf=0 bytes)",
             static_cast<int>(this->pending_request_));
  }

  this->rx_buffer_len_ = 0;
  
  // During setup, use retry/backoff
  if (this->pending_request_ == PendingRequest::SETUP_ID ||
      this->pending_request_ == PendingRequest::SETUP_DETECT) {
    this->setup_retry_count_++;
    if (this->setup_retry_count_ >= MAX_SETUP_RETRIES) {
      ESP_LOGW(TAG, "Setup failed after %d retries — will re-detect when heat pump responds", MAX_SETUP_RETRIES);
      this->needs_redetect_ = true;
      // Deliberately NOT calling mark_failed() here: the heat pump may come online
      // later, so we degrade gracefully with default config rather than permanently
      // disabling the component.  status_set_error() surfaces the issue in the UI.
      this->status_set_error(LOG_STR("No response from heat pump - check RS-485 wiring"));
      this->finish_setup_();
      return;
    }
    this->error_backoff_until_ = millis() + ERROR_BACKOFF_MS;
    this->transition_(State::ERROR_BACKOFF);
  } else if (this->pending_request_ == PendingRequest::POLL_FAULT_HISTORY) {
    // Fault history read failure — not critical, but retry promptly a few times
    // before falling back to the slow tier: a boot straight after an update, or
    // another tool on the bus, can miss the answer and leave the sensor Unknown.
    if (this->fault_history_retries_ < MAX_FAULT_HISTORY_RETRIES) {
      this->fault_history_retries_++;
      this->fault_history_refresh_ = true;
      ESP_LOGW(TAG, "Fault history read timed out (retry %d/%d)",
               this->fault_history_retries_, MAX_FAULT_HISTORY_RETRIES);
    } else {
      this->fault_history_retries_ = 0;
      ESP_LOGW(TAG, "Fault history read timed out (no response from ABC for func 0x41)");
    }
    // Chain to dealer info if needed, otherwise go idle
    if (!this->dealer_info_read_ && this->has_any_dealer_sensor_()) {
      this->start_dealer_info_read_();
      return;  // do not clobber the chained POLL_DEALER_INFO with the trailing NONE below
    }
    this->transition_(State::IDLE);
  } else if (this->pending_request_ == PendingRequest::POLL_DEALER_INFO) {
    // Dealer info read failure — not critical, skip
    ESP_LOGD(TAG, "Dealer info read timed out");
    this->dealer_info_read_ = true;  // Don't retry
    this->transition_(State::IDLE);
  } else if (this->pending_request_ == PendingRequest::SETUP_VS_PROBE) {
    // VS probe failure just means no VS drive — continue setup
    ESP_LOGD(TAG, "VS Drive probe timed out — no VS drive");
    this->finish_setup_();
  } else if (this->pending_request_ == PendingRequest::POLL_REGISTERS_MEDIUM) {
    // Medium poll batch timed out — still have the first batch cached.
    // Publish what we have and continue.
    ESP_LOGW(TAG, "Medium poll batch timed out — publishing partial data");
    this->finish_poll_cycle_();
  } else {
    // Normal polling timeout — retry up to read_retries_ before giving up on this cycle.
    this->poll_retry_count_++;
    if (this->poll_retry_count_ <= this->read_retries_) {
      ESP_LOGW(TAG, "Poll timeout (retry %d/%d)", this->poll_retry_count_, this->read_retries_);
      this->status_set_warning(LOG_STR("Communication timeout - retrying"));
      // Re-send the same poll request by going back to IDLE (update() will re-trigger)
      this->transition_(State::IDLE);
    } else {
      ESP_LOGW(TAG, "Poll timeout (exhausted %d retries)", this->read_retries_);
      this->status_set_warning(LOG_STR("Communication error - retries exhausted"));
      this->poll_retry_count_ = 0;
      this->transition_(State::IDLE);
    }
  }
  
  this->pending_request_ = PendingRequest::NONE;
}

void WaterFurnaceAurora::update_connected_(bool connected) {
  if (this->connected_ == connected) return;
  this->connected_ = connected;
  if (this->connected_sensor_ != nullptr) {
    this->connected_sensor_->publish_state(connected);
  }
  if (connected) {
    ESP_LOGI(TAG, "Heat pump connected");
  } else {
    ESP_LOGW(TAG, "Heat pump disconnected (no response for %lus)",
             static_cast<unsigned long>(this->connected_timeout_ / 1000));
  }
}

// ============================================================================
// setup() — Non-blocking, just initializes and sets initial state
// ============================================================================

void WaterFurnaceAurora::setup() {
  ESP_LOGCONFIG(TAG, "Setting up WaterFurnace Aurora (async)...");
  
  if (this->flow_control_pin_ != nullptr) {
    this->flow_control_pin_->setup();
    this->flow_control_pin_->digital_write(false);  // Start in RX mode
  }
  
  // rx_buffer_, response_frame_, listeners_, pending_writes_ are fixed-size arrays — no reserve needed.
  this->register_cache_.reserve(128);  // Typical poll cycle reads 60-100 registers
  this->cached_fault_history_.reserve(256);
  this->last_successful_response_ = millis();
  this->update_connected_(false);
  
  // State machine starts at SETUP_READ_ID — loop() will drive it
  this->transition_(State::SETUP_READ_ID);

#ifdef USE_API_CUSTOM_SERVICES
  register_service(&WaterFurnaceAurora::on_write_register_service_, "write_register",
                   {"address", "value"});
  ESP_LOGD(TAG, "Registered write_register API service");
#endif

  ESP_LOGD(TAG, "Setup initialized — state machine will handle hardware detection");
}

// ============================================================================
// on_shutdown() — Ensure RS-485 transceiver is in RX mode on shutdown
// ============================================================================

void WaterFurnaceAurora::on_shutdown() {
  if (this->flow_control_pin_ != nullptr) {
    this->flow_control_pin_->digital_write(false);
  }
}

// ============================================================================
// loop() — Drives the state machine, zero blocking
// ============================================================================

void WaterFurnaceAurora::loop() {
  uint32_t now = millis();
  
  // Connectivity timeout check
  if (this->connected_ && (now - this->last_successful_response_) > this->connected_timeout_) {
    this->update_connected_(false);
  }
  
  switch (this->state_) {
    case State::SETUP_READ_ID:
      this->start_setup_read_id_();
      return;
      
    case State::SETUP_DETECT_COMPONENTS:
      this->start_setup_detect_();
      return;
      
    case State::SETUP_DETECT_VS:
      this->start_setup_vs_probe_();
      return;
      
    case State::IDLE:
      // Writes take priority over reads
      if (this->pending_writes_len_ > 0) {
        this->process_pending_writes_();
        return;
      }
      // Otherwise just wait for update() to kick off a poll cycle
      return;
      
    case State::WAITING_RESPONSE: {
      // Timeout measured from TX-complete / start-of-listen (see send_request_common_).
      if ((now - this->tx_complete_time_) > RESPONSE_TIMEOUT_MS) {
        this->handle_timeout_();
        return;
      }
      
      // Try to read a complete frame (reuses pre-allocated member buffer)
      this->response_frame_len_ = 0;
      if (this->read_frame_()) {
        this->process_response_();
      }
      return;
    }
    
    case State::ERROR_BACKOFF:
      if (static_cast<int32_t>(now - this->error_backoff_until_) >= 0) {
        // Determine where to resume
        if (!this->setup_complete_) {
          // Retry setup — go back to whichever setup step we were on
          if (this->model_number_.empty()) {
            this->transition_(State::SETUP_READ_ID);
          } else {
            this->transition_(State::SETUP_DETECT_COMPONENTS);
          }
        } else {
          this->transition_(State::IDLE);
        }
      }
      return;
  }
}

// ============================================================================
// update() — Only kicks off a poll cycle if IDLE
// ============================================================================

void WaterFurnaceAurora::update() {
  if (!this->setup_complete_) return;  // Don't poll until setup finishes
  
  if (this->state_ == State::IDLE) {
    this->poll_tier_counter_++;
    ESP_LOGD(TAG, "Starting poll cycle %d", this->poll_tier_counter_);
    this->start_poll_cycle_();
  } else {
    ESP_LOGV(TAG, "Skipping update — state machine busy (state=%d)", static_cast<int>(this->state_));
  }
}

// ============================================================================
// dump_config()
// ============================================================================

void WaterFurnaceAurora::dump_config() {
  ESP_LOGCONFIG(TAG, "WaterFurnace Aurora:");
  ESP_LOGCONFIG(TAG, "  Address: 0x%02X", this->address_);
  ESP_LOGCONFIG(TAG, "  Flow Control Pin: %s", this->flow_control_pin_ != nullptr ? "configured" : "not configured");
  ESP_LOGCONFIG(TAG, "  Read Retries: %d", this->read_retries_);
  ESP_LOGCONFIG(TAG, "  Update Interval: %lums",
                static_cast<unsigned long>(this->get_update_interval()));
  ESP_LOGCONFIG(TAG, "  Connected Timeout: %lums",
                static_cast<unsigned long>(this->connected_timeout_));
  ESP_LOGCONFIG(TAG, "  Connected Sensor: %s", this->connected_sensor_ != nullptr ? "configured" : "not configured");
  ESP_LOGCONFIG(TAG, "  Thermostat Profile: %s",
                this->get_thermostat_profile_string());
  ESP_LOGCONFIG(TAG, "  Heating Setpoint Range: %.1f-%.1f °F",
                this->heating_setpoint_min_, this->heating_setpoint_max_);
  ESP_LOGCONFIG(TAG, "  Cooling Setpoint Range: %.1f-%.1f °F",
                this->cooling_setpoint_min_, this->cooling_setpoint_max_);
  if (this->water_temps_swapped_) {
    ESP_LOGCONFIG(TAG, "  Water Temps Swapped: yes (EWT/LWT labels, COP heat registers, approach temp corrected)");
  }
  // Hardware is detected asynchronously in loop(); printing it here would show
  // pre-detection defaults (AXB no, Tstat v0.00, Pump Other). finish_setup_()
  // logs the detected result instead.
  ESP_LOGCONFIG(TAG, "  Hardware: detected after startup, logged when setup completes");
}

// ============================================================================
// Zone helpers
// ============================================================================

const IZ2ZoneData& WaterFurnaceAurora::get_zone_data(uint8_t zone_number) const {
  if (zone_number < 1 || zone_number > MAX_IZ2_ZONES) {
    ESP_LOGW(TAG, "Invalid zone_number %d in get_zone_data (expected 1-%d)", zone_number, MAX_IZ2_ZONES);
    return this->iz2_zones_[0];
  }
  return this->iz2_zones_[zone_number - 1];
}

bool WaterFurnaceAurora::validate_zone_number(uint8_t zone_number) const {
  if (zone_number < 1 || zone_number > MAX_IZ2_ZONES) {
    ESP_LOGW(TAG, "Invalid zone number %d (1-%d)", zone_number, MAX_IZ2_ZONES);
    return false;
  }
  return true;
}

// ============================================================================
// Setup Steps (non-blocking, driven by state machine)
// ============================================================================

void WaterFurnaceAurora::start_setup_read_id_() {
  ESP_LOGD(TAG, "Setup: reading device ID (model/serial)...");
  
  // Read model number (regs 92-103) + serial (105-109) using func 0x03 holding
  // We'll read model first; serial comes as part of detect step
  auto frame = protocol::build_read_holding_request(this->address_, registers::MODEL_NUMBER, 18);
  
  // Expected: regs 92-109 (18 registers)
  uint16_t expected[18];
  for (uint16_t i = 0; i < 18; i++) {
    expected[i] = registers::MODEL_NUMBER + i;
  }
  
  this->send_request_(frame, PendingRequest::SETUP_ID, expected, 18);
}

void WaterFurnaceAurora::process_setup_id_response_(const protocol::ParsedResponse &resp) {
  // Extract model number (registers 92-103, 12 regs = 24 chars)
  // Stack-allocated array — no heap allocation needed.
  uint16_t model_buf[12];
  size_t model_count = 0;
  for (const auto &rv : resp.registers) {
    if (rv.address >= registers::MODEL_NUMBER && rv.address < registers::MODEL_NUMBER + 12) {
      if (model_count < 12) model_buf[model_count++] = rv.value;
    }
  }
  if (model_count > 0) {
    this->model_number_ = registers_to_string(model_buf, model_count);
    if (this->model_number_sensor_ != nullptr && !this->model_number_.empty()) {
      this->model_number_sensor_->publish_state(this->model_number_);
    }
    ESP_LOGD(TAG, "Model: '%s'", this->model_number_.c_str());
  }
  
  // Extract serial number (registers 105-109, 5 regs = 10 chars)
  uint16_t serial_buf[5];
  size_t serial_count = 0;
  for (const auto &rv : resp.registers) {
    if (rv.address >= registers::SERIAL_NUMBER && rv.address < registers::SERIAL_NUMBER + 5) {
      if (serial_count < 5) serial_buf[serial_count++] = rv.value;
    }
  }
  if (serial_count > 0) {
    this->serial_number_ = registers_to_string(serial_buf, serial_count);
    if (this->serial_number_sensor_ != nullptr && !this->serial_number_.empty()) {
      this->serial_number_sensor_->publish_state(this->serial_number_);
    }
    ESP_LOGD(TAG, "Serial: '%s'", this->serial_number_.c_str());
  }
  
  // Advance to component detection
  this->setup_retry_count_ = 0;
  this->transition_(State::SETUP_DETECT_COMPONENTS);
}

void WaterFurnaceAurora::start_setup_detect_() {
  ESP_LOGD(TAG, "Setup: detecting hardware components...");
  
  uint16_t addrs[20];
  size_t addrs_len = 0;
  
  if (!this->axb_override_.has_value()) addrs[addrs_len++] = registers::AXB_INSTALLED;
  addrs[addrs_len++] = registers::AXB_VERSION;
  addrs[addrs_len++] = registers::THERMOSTAT_INSTALLED;
  addrs[addrs_len++] = registers::THERMOSTAT_VERSION;
  if (!this->iz2_override_.has_value()) addrs[addrs_len++] = registers::IZ2_INSTALLED;
  addrs[addrs_len++] = registers::IZ2_VERSION;
  if (!this->iz2_zones_override_.has_value()) addrs[addrs_len++] = registers::IZ2_NUM_ZONES;
  addrs[addrs_len++] = registers::DIP_SWITCH_STATUS;
  addrs[addrs_len++] = registers::BLOWER_TYPE;
  addrs[addrs_len++] = registers::ENERGY_MONITOR;
  addrs[addrs_len++] = registers::PUMP_TYPE;
  addrs[addrs_len++] = registers::AXB_INPUTS;  // For AXB accessory relay 2 detection
  
  if (!this->vs_drive_override_.has_value()) {
    addrs[addrs_len++] = registers::ABC_PROGRAM;      // ABC program version (4 regs)
    addrs[addrs_len++] = registers::ABC_PROGRAM + 1;
    addrs[addrs_len++] = registers::ABC_PROGRAM + 2;
    addrs[addrs_len++] = registers::ABC_PROGRAM + 3;
  }
  
  auto frame = protocol::build_read_registers_request(this->address_, addrs, addrs_len);
  if (frame.empty()) {
    ESP_LOGE(TAG, "Failed to build detect request");
    this->finish_setup_();
    return;
  }
  
  this->send_request_(frame, PendingRequest::SETUP_DETECT, addrs, addrs_len);
}

bool WaterFurnaceAurora::detect_looks_unready_(const RegisterMap &result) const {
  // After a utility outage the ABC can answer before its configuration is
  // populated. Everything reads zero: an installed board reports version 0.00,
  // blower type 0 (PSC), pump type 0 (open loop), AXB inputs 0 (fake
  // dehumidifier). Zeros for blower/pump/energy are indistinguishable from real
  // defaults, so only "installed with version 0.00" is treated as not ready.
  // AXB keeps the existing quirk that 0xFFFF counts as present on some firmware.
  const auto version_is_zero = [&result](uint16_t version_reg) -> bool {
    const uint16_t *val = reg_find(result, version_reg);
    return val != nullptr && *val == 0;
  };

  if (!this->axb_override_.has_value()) {
    const uint16_t *axb = reg_find(result, registers::AXB_INSTALLED);
    if (axb != nullptr && *axb != COMPONENT_NOT_INSTALLED &&
        *axb != COMPONENT_UNSUPPORTED && version_is_zero(registers::AXB_VERSION))
      return true;
  } else if (*this->axb_override_ && version_is_zero(registers::AXB_VERSION)) {
    // Forced AXB still wants a real version read: AXB_VERSION is requested
    // even when AXB_INSTALLED is skipped, so a forced install can be caught
    // unready just like a detected one.
    return true;
  }

  // An explicit thermostat profile means the user already decided the
  // thermostat path; a v0.00 read is expected (HydroStat firmware) and must
  // not stall boot for the full retry budget.
  if (!this->thermostat_profile_forced()) {
    const uint16_t *tstat = reg_find(result, registers::THERMOSTAT_INSTALLED);
    if (tstat != nullptr && *tstat != COMPONENT_NOT_INSTALLED &&
        *tstat != COMPONENT_UNSUPPORTED &&
        version_is_zero(registers::THERMOSTAT_VERSION))
      return true;
  }

  if (!this->iz2_override_.has_value()) {
    const uint16_t *iz2 = reg_find(result, registers::IZ2_INSTALLED);
    if (iz2 != nullptr && *iz2 != COMPONENT_NOT_INSTALLED &&
        *iz2 != COMPONENT_UNSUPPORTED && version_is_zero(registers::IZ2_VERSION))
      return true;
  } else if (*this->iz2_override_ && version_is_zero(registers::IZ2_VERSION)) {
    return true;
  }

  return false;
}

void WaterFurnaceAurora::process_setup_detect_response_(const protocol::ParsedResponse &resp) {
  // A valid detect response ends the setup timeout retry streak; mirrors
  // process_setup_id_response_() so earlier timeouts cannot exhaust
  // MAX_SETUP_RETRIES across detect retries.
  this->setup_retry_count_ = 0;

  // Build a RegisterMap for easy lookup
  RegisterMap result;
  result.reserve(resp.registers.size());
  for (const auto &rv : resp.registers) {
    result.emplace_back(rv.address, rv.value);
  }
  std::sort(result.begin(), result.end(),
      [](const std::pair<uint16_t, uint16_t> &a, const std::pair<uint16_t, uint16_t> &b) {
        return a.first < b.first;
      });

  // ABC answered before it was ready (typically ESP and heat pump powering up
  // together): retry detection after a delay instead of locking in the zeroed
  // result, which leaves entities Unknown until the ESP restarts. Accept after
  // MAX_DETECT_RETRIES so a board that genuinely reports v0.00 cannot loop.
  if (this->detect_looks_unready_(result)) {
    if (this->detect_retry_count_ < MAX_DETECT_RETRIES) {
      this->detect_retry_count_++;
      ESP_LOGW(TAG,
               "Hardware detection looks incomplete (installed board reports v0.00) "
               "— retry %d/%d in %lus",
               this->detect_retry_count_, MAX_DETECT_RETRIES,
               static_cast<unsigned long>(DETECT_RETRY_DELAY_MS / 1000));
      this->error_backoff_until_ = millis() + DETECT_RETRY_DELAY_MS;
      this->transition_(State::ERROR_BACKOFF);
      return;
    }
    ESP_LOGW(TAG,
             "Hardware detection still reports v0.00 after %d retries — "
             "continuing with the detected values",
             MAX_DETECT_RETRIES);
  } else {
    this->detect_retry_count_ = 0;
  }

  // Detect AXB
  if (!this->axb_override_.has_value()) {
    const uint16_t *val = reg_find(result, registers::AXB_INSTALLED);
    if (val) {
      // Match upstream gem: only value 3 ("removed") means absent.
      // 0xFFFF ("missing" in COMPONENT_STATUS) is NOT excluded here because
      // some ABC firmware versions return 0xFFFF even when the AXB is physically
      // present.  Downstream code handles absent-DHW gracefully (sentinel values
      // in register 1114 map to NAN, and water_heater guards against NAN).
      this->has_axb_ = (*val != COMPONENT_NOT_INSTALLED);
      ESP_LOGD(TAG, "AXB reg %d = %d (0x%04X) -> %s", registers::AXB_INSTALLED, *val, *val,
               this->has_axb_ ? "present" : "absent");
    }
  } else {
    this->has_axb_ = *this->axb_override_;
    ESP_LOGD(TAG, "AXB forced %s", this->has_axb_ ? "present" : "absent");
  }
  
  // Detect IZ2
  if (!this->iz2_override_.has_value()) {
    const uint16_t *val = reg_find(result, registers::IZ2_INSTALLED);
    if (val) {
      this->has_iz2_ = (*val != COMPONENT_NOT_INSTALLED && *val != COMPONENT_UNSUPPORTED);
      ESP_LOGD(TAG, "IZ2 reg %d = %d -> %s", registers::IZ2_INSTALLED, *val,
               this->has_iz2_ ? "present" : "absent");
    }
  } else {
    this->has_iz2_ = *this->iz2_override_;
    ESP_LOGD(TAG, "IZ2 forced %s", this->has_iz2_ ? "present" : "absent");
  }
  
  // IZ2 zone count
  if (this->iz2_zones_override_.has_value()) {
    this->num_iz2_zones_ = *this->iz2_zones_override_;
    ESP_LOGD(TAG, "IZ2 zones forced: %d", this->num_iz2_zones_);
  } else if (this->has_iz2_) {
    const uint16_t *val = reg_find(result, registers::IZ2_NUM_ZONES);
    if (val) {
      this->num_iz2_zones_ = std::min(static_cast<uint8_t>(*val), static_cast<uint8_t>(MAX_IZ2_ZONES));
      ESP_LOGD(TAG, "IZ2 zones: %d", this->num_iz2_zones_);
    }
  } else {
    // A re-detect that finds no IZ2 must not keep zones from an earlier one.
    this->num_iz2_zones_ = 0;
  }
  
  // Thermostat installed — match gem thermostat? => reg 800 != 3
  {
    const uint16_t *val = reg_find(result, registers::THERMOSTAT_INSTALLED);
    if (val) {
      this->has_thermostat_ = (*val != COMPONENT_NOT_INSTALLED);
      ESP_LOGD(TAG, "Thermostat reg %d = %d -> %s", registers::THERMOSTAT_INSTALLED, *val,
               this->has_thermostat_ ? "present" : "absent");
    }
  }

  // AWL versions
  const uint16_t *val_tver = reg_find(result, registers::THERMOSTAT_VERSION);
  if (val_tver) this->thermostat_version_ = static_cast<float>(*val_tver) / 100.0f;
  
  const uint16_t *val_aver = reg_find(result, registers::AXB_VERSION);
  if (val_aver) this->axb_version_ = static_cast<float>(*val_aver) / 100.0f;
  
  const uint16_t *val_iver = reg_find(result, registers::IZ2_VERSION);
  if (val_iver) this->iz2_version_ = static_cast<float>(*val_iver) / 100.0f;
  
  // DIP Switch settings (register 33) — used for compressor stages, humidifier detection
  // Matches Ruby gem abc_client.rb:179 — @abc_dipswitches = registers[33]
  {
    const uint16_t *val_dip = reg_find(result, registers::DIP_SWITCH_STATUS);
    if (val_dip) {
      this->dip_switches_ = parse_dip_switches(*val_dip);
      ESP_LOGD(TAG, "DIP switches: fp1=%d, fp2=%d, rv=%s, acc=%d, comp_stages=%d, lockout=%s, dh_rh=%s%s",
               this->dip_switches_.fp1, this->dip_switches_.fp2,
               this->dip_switches_.reversing_valve == ReversingValveType::O_TYPE ? "O" : "B",
               static_cast<int>(this->dip_switches_.accessory_relay),
               this->dip_switches_.compressor_stages,
               this->dip_switches_.lockout == LockoutType::CONTINUOUS ? "continuous" : "pulse",
               this->dip_switches_.dehumidifier_reheat == DehumidifierReheat::DEHUMIDIFIER ? "dehumidifier" : "reheat",
               this->dip_switches_.manual ? " (MANUAL)" : "");
    }
  }

  // Blower type
  const uint16_t *val_blower = reg_find(result, registers::BLOWER_TYPE);
  if (val_blower) {
    uint16_t bval = *val_blower;
    if (bval == 1 || bval == 2) {
      this->blower_type_ = static_cast<BlowerType>(bval);
    } else if (bval == 3) {
      this->blower_type_ = BlowerType::FIVE_SPEED;
    } else {
      this->blower_type_ = BlowerType::PSC;
    }
  }
  
  // Energy monitor
  const uint16_t *val_energy = reg_find(result, registers::ENERGY_MONITOR);
  if (val_energy) {
    this->energy_monitor_level_ = std::min(static_cast<uint8_t>(*val_energy), static_cast<uint8_t>(2));
  }
  
  // Pump type
  const uint16_t *val_pump = reg_find(result, registers::PUMP_TYPE);
  if (val_pump) {
    uint16_t pval = *val_pump;
    this->pump_type_ = (pval <= 7) ? static_cast<PumpType>(pval) : PumpType::OTHER;
  }
  
  // Humidistat presence detection — matches Ruby gem abc_client.rb:201-204.
  // Humidifier: ABC DIP switch accessory_relay == HUMIDIFIER
  // Dehumidifier: AXB present AND AXB inputs accessory_relay2 == DEHUMIDIFIER
  this->has_humidifier_ = (this->dip_switches_.accessory_relay == AccessoryRelay::HUMIDIFIER);
  // Reset before re-reading: a re-detect without AXB must not keep a stale
  // dehumidifier from an earlier detect.
  this->has_dehumidifier_ = false;
  if (this->has_axb_) {
    const uint16_t *val_axb_in = reg_find(result, registers::AXB_INPUTS);
    if (val_axb_in) {
      this->has_dehumidifier_ = (axb_extract_accessory_relay2(*val_axb_in) == AxbAccessoryRelay2::DEHUMIDIFIER);
    }
  }
  ESP_LOGD(TAG, "Humidistat: humidifier=%s, dehumidifier=%s",
           this->has_humidifier_ ? "yes" : "no",
           this->has_dehumidifier_ ? "yes" : "no");

  // VS Drive detection via ABC program
  bool vs_detected_from_program = false;
  if (!this->vs_drive_override_.has_value()) {
    // Stack-allocated array — no heap allocation needed (setup runs once).
    uint16_t prog_buf[4];
    size_t prog_count = 0;
    for (uint16_t r = registers::ABC_PROGRAM; r <= registers::ABC_PROGRAM + 3; r++) {
      const uint16_t *val = reg_find(result, r);
      if (val && prog_count < 4) prog_buf[prog_count++] = *val;
    }
    if (prog_count > 0) {
      std::string program = registers_to_string(prog_buf, prog_count);
      ESP_LOGD(TAG, "ABC Program: '%s'", program.c_str());
      vs_detected_from_program = (program.find("VSP") != std::string::npos ||
                                   program.find("SPLVS") != std::string::npos);
      // Assign rather than only set: a re-detect that no longer reports a VS
      // program must not keep a stale has_vs_drive_ from an earlier detect.
      this->has_vs_drive_ = vs_detected_from_program;
      if (vs_detected_from_program) {
        ESP_LOGD(TAG, "VS drive detected from ABC program");
      }
    }
  }
  
  if (this->vs_drive_override_.has_value()) {
    this->has_vs_drive_ = *this->vs_drive_override_;
  }

  // If VS not detected from program and not overridden, probe VS registers
  if (!this->vs_drive_override_.has_value() && !this->has_vs_drive_) {
    this->transition_(State::SETUP_DETECT_VS);
    return;
  }
  
  this->finish_setup_();
}

void WaterFurnaceAurora::start_setup_vs_probe_() {
  ESP_LOGD(TAG, "Setup: probing VS drive registers...");
  
  static constexpr uint16_t addrs[] = {3001, 3322, 3325};
  auto frame = protocol::build_read_registers_request(this->address_, addrs, 3);
  if (frame.empty()) {
    this->finish_setup_();
    return;
  }
  
  this->send_request_(frame, PendingRequest::SETUP_VS_PROBE, addrs, 3);
}

void WaterFurnaceAurora::process_setup_vs_probe_response_(const protocol::ParsedResponse &resp) {
  bool has_data = false;
  for (const auto &rv : resp.registers) {
    if (rv.value != 0) {
      has_data = true;
      break;
    }
  }
  
  if (has_data) {
    this->has_vs_drive_ = true;
    ESP_LOGD(TAG, "VS Drive detected via register probe");
  } else {
    ESP_LOGD(TAG, "VS Drive not detected");
  }
  
  this->finish_setup_();
}

void WaterFurnaceAurora::finish_setup_() {
  this->setup_complete_ = true;

  // Hardware summary: never publish the zeroed defaults when the heat pump did
  // not answer at boot. The summary fills in after the re-detect pass.
  if (this->hardware_config_sensor_ != nullptr) {
    if (this->needs_redetect_) {
      this->publish_text_if_changed(this->hardware_config_sensor_,
                                    this->cached_hardware_summary_,
                                    std::string("Waiting for heat pump"));
    } else {
      HardwareSummary summary;
      summary.thermostat_installed = this->has_thermostat_;
      summary.thermostat_version = this->thermostat_version_;
      summary.thermostat_profile =
          this->thermostat_profile_forced() ? this->get_thermostat_profile_string() : nullptr;
      summary.axb = this->has_axb_;
      summary.axb_version = this->axb_version_;
      summary.axb_forced = this->axb_override_.has_value();
      summary.vs_drive = this->has_vs_drive_;
      summary.vs_forced = this->vs_drive_override_.has_value();
      summary.iz2 = this->has_iz2_;
      summary.iz2_version = this->iz2_version_;
      summary.iz2_zones = this->num_iz2_zones_;
      summary.iz2_forced = this->iz2_override_.has_value() || this->iz2_zones_override_.has_value();
      summary.blower_type = this->blower_type_;
      summary.pump_type = this->pump_type_;
      summary.energy_monitor_level = this->energy_monitor_level_;
      summary.humidifier = this->has_humidifier_;
      summary.dehumidifier = this->has_dehumidifier_;
      this->publish_text_if_changed(this->hardware_config_sensor_,
                                    this->cached_hardware_summary_,
                                    format_hardware_summary(summary));
    }
  }

  // Publish pump type (detected once, won't change)
  if (this->pump_type_sensor_ != nullptr) {
    this->pump_type_sensor_->publish_state(get_pump_type_string(this->pump_type_));
  }
  
  // Leaving air temperature requires AWL AXB (register 900).
  // No fallback register exists for non-AWL systems — publish NAN so HA shows "Unknown"
  // rather than silently never updating.
  if (!this->awl_axb() && this->leaving_air_temperature_sensor_ != nullptr) {
    ESP_LOGW(TAG, "Leaving air temperature sensor configured but AWL AXB not detected");
    ESP_LOGW(TAG, "  Register 900 requires AXB firmware >= v2.0; no fallback register exists");
    ESP_LOGW(TAG, "  Sensor will show 'Unknown' in Home Assistant");
    this->leaving_air_temperature_sensor_->publish_state(NAN);
  }
  
  ESP_LOGI(TAG, "Setup complete:");
  ESP_LOGI(TAG, "  AXB: %s%s (v%.2f)", this->has_axb_ ? "yes" : "no",
           this->axb_override_.has_value() ? " (forced)" : "", this->axb_version_);
  ESP_LOGI(TAG, "  VS Drive: %s%s", this->has_vs_drive_ ? "yes" : "no",
           this->vs_drive_override_.has_value() ? " (forced)" : "");
  ESP_LOGI(TAG, "  IZ2: %s%s (v%.2f, %d zones)", this->has_iz2_ ? "yes" : "no",
           this->iz2_override_.has_value() ? " (forced)" : "",
           this->iz2_version_, this->num_iz2_zones_);
  ESP_LOGI(TAG, "  Tstat: v%.2f installed=%s awl_thermostat=%s profile=%s",
           this->thermostat_version_,
           this->has_thermostat_ ? "yes" : "no",
           this->awl_thermostat() ? "yes" : "no",
           this->get_thermostat_profile_string());
  ESP_LOGI(TAG, "  AWL communicating: %s (thermostat=%s iz2=%s)",
           this->awl_communicating() ? "yes" : "no",
           this->awl_thermostat() ? "yes" : "no",
           this->awl_iz2() ? "yes" : "no");
  ESP_LOGI(TAG, "  Humidistat targets: %s (need AWL + humidifier/dehumidifier/VS)",
           this->has_humidistat_targets() ? "yes" : "no");
  ESP_LOGI(TAG, "  Blower: %s, Pump: %s, Energy: %d",
           this->blower_type_ == BlowerType::PSC ? "PSC" :
           this->blower_type_ == BlowerType::FIVE_SPEED ? "5-Speed" : "ECM",
           get_pump_type_string(this->pump_type_), this->energy_monitor_level_);
  ESP_LOGI(TAG, "  Humidifier: %s, Dehumidifier: %s",
           this->has_humidifier_ ? "yes" : "no",
           this->has_dehumidifier_ ? "yes" : "no");
  ESP_LOGI(TAG, "  DIP Switches: fp1=%d fp2=%d rv=%s acc=%d stages=%d lockout=%s dh_rh=%s%s",
           this->dip_switches_.fp1, this->dip_switches_.fp2,
           this->dip_switches_.reversing_valve == ReversingValveType::O_TYPE ? "O" : "B",
           static_cast<int>(this->dip_switches_.accessory_relay),
           this->dip_switches_.compressor_stages,
           this->dip_switches_.lockout == LockoutType::CONTINUOUS ? "continuous" : "pulse",
           this->dip_switches_.dehumidifier_reheat == DehumidifierReheat::DEHUMIDIFIER ? "dehumidifier" : "reheat",
           this->dip_switches_.manual ? " (MANUAL)" : "");
  if (this->cop_sensor_ != nullptr && this->energy_monitor_level_ < 2) {
    ESP_LOGW(TAG, "  COP sensor configured but unit reports energy_monitor_level=%d; "
                  "TOTAL_WATTS and heat registers will be polled but values may be "
                  "unreliable without a hardware energy monitor",
             this->energy_monitor_level_);
  }
  
  // Fire deferred setup callbacks
  for (size_t i = 0; i < this->setup_callbacks_len_; i++) {
    this->setup_callbacks_[i]();
  }
  // Release std::function captures — assign empty functions and reset count.
  for (size_t i = 0; i < this->setup_callbacks_len_; i++) {
    this->setup_callbacks_[i] = nullptr;
  }
  this->setup_callbacks_len_ = 0;
  
  this->transition_(State::IDLE);
}


float WaterFurnaceAurora::get_climate_current_temperature_f() const {
  if (this->awl_thermostat() && !std::isnan(this->ambient_temp_)) {
    return this->ambient_temp_;
  }
  if (!std::isnan(this->entering_air_temp_)) {
    return this->entering_air_temp_;
  }
  return NAN;
}

uint16_t WaterFurnaceAurora::humidistat_target_register_() const {
  return (this->has_iz2_ && this->awl_communicating()) ? registers::IZ2_HUMIDISTAT_TARGETS
                                                       : registers::HUMIDISTAT_TARGETS;
}

float WaterFurnaceAurora::get_humidification_target() const {
  if (!this->has_humidistat_targets())
    return NAN;
  const uint16_t *val = reg_find(this->register_cache_, this->humidistat_target_register_());
  if (val == nullptr)
    return NAN;
  uint8_t percent = static_cast<uint8_t>((*val >> 8) & 0xFF);
  return is_valid_humidification_target(percent) ? static_cast<float>(percent) : NAN;
}

float WaterFurnaceAurora::get_dehumidification_target() const {
  if (!this->has_humidistat_targets())
    return NAN;
  const uint16_t *val = reg_find(this->register_cache_, this->humidistat_target_register_());
  if (val == nullptr)
    return NAN;
  uint8_t percent = static_cast<uint8_t>(*val & 0xFF);
  return is_valid_dehumidification_target(percent) ? static_cast<float>(percent) : NAN;
}

// ============================================================================
// Polling (non-blocking)
// ============================================================================

void WaterFurnaceAurora::build_poll_addresses_() {
  bool medium_poll = (this->poll_tier_counter_ % 6) == 0;
  
  this->addresses_to_read_len_ = 0;
  
  // === TIER 0: Fast registers — every cycle (~5s) ===
  this->add_poll_addr_(registers::COMPRESSOR_ANTI_SHORT_CYCLE);
  this->add_poll_addr_(registers::LAST_FAULT);
  this->add_poll_addr_(registers::SYSTEM_OUTPUTS);
  this->add_poll_addr_(registers::SYSTEM_STATUS);
  
  this->add_poll_addr_(registers::FP1_TEMP);
  this->add_poll_addr_(registers::FP2_TEMP);

  // Thermostat ambient/setpoints/mode/fan — only meaningful with AWL thermostat
  // (gem Thermostat#registers_to_read gated on awl_thermostat?).
  if (this->awl_thermostat()) {
    this->add_poll_addr_(registers::AMBIENT_TEMP);
    // Writable from HA — poll frequently so write cooldown always has a fresh read-back.
    this->add_poll_addr_(registers::HEATING_SETPOINT);
    this->add_poll_addr_(registers::COOLING_SETPOINT);
    this->add_poll_addr_(registers::HEATING_MODE_READ);
    this->add_poll_addr_(registers::FAN_CONFIG);
  }
  
  if (this->awl_axb()) {
    this->add_poll_addr_(registers::ENTERING_AIR_AWL);
    this->add_poll_addr_(registers::LEAVING_AIR);
  } else {
    this->add_poll_addr_(registers::ENTERING_AIR);
  }
  if (this->awl_communicating()) {
    this->add_poll_addr_(registers::RELATIVE_HUMIDITY);
    this->add_poll_addr_(registers::OUTDOOR_TEMP);
  }
  if (this->has_axb_) {
    this->add_poll_addr_(registers::AXB_OUTPUTS);
    this->add_poll_addr_(registers::LEAVING_WATER);
    this->add_poll_addr_(registers::ENTERING_WATER);
    this->add_poll_addr_(registers::WATERFLOW);
  }
  
  if (this->refrigeration_monitoring()) {
    this->add_poll_addr_(registers::HEATING_LIQUID_LINE_TEMP);
    this->add_poll_addr_(registers::SATURATED_CONDENSER_TEMP);
    this->add_poll_addr_(registers::SUBCOOL_HEATING);
    this->add_poll_addr_(registers::SUBCOOL_COOLING);
    this->add_poll_addr_(registers::HEAT_OF_EXTRACTION);
    this->add_poll_addr_(registers::HEAT_OF_EXTRACTION + 1);
    this->add_poll_addr_(registers::HEAT_OF_REJECTION);
    this->add_poll_addr_(registers::HEAT_OF_REJECTION + 1);
  }
  
  if (this->energy_monitoring()) {
    this->add_poll_addr_(registers::LINE_VOLTAGE);
    this->add_poll_addr_(registers::COMPRESSOR_WATTS);
    this->add_poll_addr_(registers::COMPRESSOR_WATTS + 1);
    this->add_poll_addr_(registers::BLOWER_WATTS);
    this->add_poll_addr_(registers::BLOWER_WATTS + 1);
    this->add_poll_addr_(registers::AUX_WATTS);
    this->add_poll_addr_(registers::AUX_WATTS + 1);
    this->add_poll_addr_(registers::TOTAL_WATTS);
    this->add_poll_addr_(registers::TOTAL_WATTS + 1);
    this->add_poll_addr_(registers::PUMP_WATTS);
    this->add_poll_addr_(registers::PUMP_WATTS + 1);
  }
  
  // COP requires TOTAL_WATTS + heat registers regardless of energy_monitor_level.
  // When those blocks above didn't already add them, add just what COP needs.
  if (this->cop_sensor_ != nullptr) {
    if (!this->energy_monitoring()) {
      this->add_poll_addr_(registers::TOTAL_WATTS);
      this->add_poll_addr_(registers::TOTAL_WATTS + 1);
    }
    if (!this->refrigeration_monitoring()) {
      this->add_poll_addr_(registers::HEAT_OF_EXTRACTION);
      this->add_poll_addr_(registers::HEAT_OF_EXTRACTION + 1);
      this->add_poll_addr_(registers::HEAT_OF_REJECTION);
      this->add_poll_addr_(registers::HEAT_OF_REJECTION + 1);
    }
  }
  
  if (this->is_ecm_blower() || this->blower_type_ == BlowerType::FIVE_SPEED) {
    this->add_poll_addr_(registers::ECM_SPEED);
  }
  
  if (this->has_vs_drive_) {
    this->add_poll_addr_(registers::ACTIVE_DEHUMIDIFY);
    this->add_poll_addr_(registers::COMPRESSOR_SPEED_DESIRED);
    this->add_poll_addr_(registers::COMPRESSOR_SPEED_ACTUAL);
    this->add_poll_addr_(registers::VS_DISCHARGE_PRESSURE);
    this->add_poll_addr_(registers::VS_SUCTION_PRESSURE);
    this->add_poll_addr_(registers::VS_DISCHARGE_TEMP);
    this->add_poll_addr_(registers::VS_AMBIENT_TEMP);
    this->add_poll_addr_(registers::VS_DRIVE_TEMP);
    this->add_poll_addr_(registers::VS_INVERTER_TEMP);
    this->add_poll_addr_(registers::VS_COMPRESSOR_WATTS);
    this->add_poll_addr_(registers::VS_COMPRESSOR_WATTS + 1);
    this->add_poll_addr_(registers::VS_FAN_SPEED);
    this->add_poll_addr_(registers::VS_EEV_OPEN);
    this->add_poll_addr_(registers::VS_SUCTION_TEMP);
    this->add_poll_addr_(registers::VS_SAT_EVAP_DISCHARGE_TEMP);
    this->add_poll_addr_(registers::VS_SUPERHEAT_TEMP);
    // Compressor drive additional diagnostics — only poll if at least one sensor is configured
    if (this->compressor_entering_water_temperature_sensor_ || this->compressor_line_voltage_sensor_ ||
        this->compressor_thermo_power_sensor_ || this->compressor_supply_voltage_sensor_ ||
        this->compressor_udc_voltage_sensor_) {
      this->add_poll_addr_(registers::VS_ENTERING_WATER_TEMP);
      this->add_poll_addr_(registers::VS_LINE_VOLTAGE);
      this->add_poll_addr_(registers::VS_THERMO_POWER);
      this->add_poll_addr_(registers::VS_SUPPLY_VOLTAGE);
      this->add_poll_addr_(registers::VS_SUPPLY_VOLTAGE + 1);  // uint32 low word
      this->add_poll_addr_(registers::VS_UDC_VOLTAGE);
    }
  }
  
  // Modulating loop-output registers 321-325.
  // Ruby gem gates these on VSPump (types 3-5) only. We also poll for OPEN_LOOP:
  // the same 0-10V path drives control valves / VFDs on many open-loop installs
  // (GitHub issue #30). Actual speed readback (325) still requires awl_axb().
  if (this->has_modulating_loop_output()) {
    this->add_poll_addr_(registers::VS_PUMP_MANUAL);
    if (this->awl_axb()) {
      this->add_poll_addr_(registers::VS_PUMP_SPEED);
    }
  }
  
  // AXB current sensors (amps) — only poll if at least one current sensor is configured
  if (this->has_axb_ && (this->blower_amps_sensor_ || this->aux_amps_sensor_ ||
                         this->compressor_1_amps_sensor_ || this->compressor_2_amps_sensor_)) {
    this->add_poll_addr_(registers::AXB_BLOWER_AMPS);
    this->add_poll_addr_(registers::AXB_AUX_AMPS);
    this->add_poll_addr_(registers::AXB_COMPRESSOR1_AMPS);
    this->add_poll_addr_(registers::AXB_COMPRESSOR2_AMPS);
  }

  // DHW writable registers on fast tier — ensures the 7s write cooldown window
  // always contains at least one fresh read-back (same reason climate setpoints
  // were moved to fast tier).  DHW_TEMP stays on medium tier since it's read-only.
  if (this->has_axb_) {
    this->add_poll_addr_(registers::DHW_ENABLED);
    this->add_poll_addr_(registers::DHW_SETPOINT);
  }
  
  if (this->has_iz2_ && this->num_iz2_zones_ > 0) {
    this->add_poll_addr_(registers::IZ2_OUTDOOR_TEMP);
    this->add_poll_addr_(registers::IZ2_DEMAND);
    this->add_poll_addr_(registers::IZ2_COMPRESSOR_SPEED_DESIRED);
    this->add_poll_addr_(registers::IZ2_BLOWER_SPEED_DESIRED);
    
    for (uint8_t zone = 1; zone <= this->num_iz2_zones_; zone++) {
      this->add_poll_addr_(registers::IZ2_AMBIENT_BASE + ((zone - 1) * 3));
      this->add_poll_addr_(registers::IZ2_CONFIG1_BASE + ((zone - 1) * 3));
      this->add_poll_addr_(registers::IZ2_CONFIG2_BASE + ((zone - 1) * 3));
      this->add_poll_addr_(registers::IZ2_CONFIG3_BASE + ((zone - 1) * 3));
    }
  }
  
  // === TIER 1: Medium registers — every 6th cycle (~30s) ===
  // Note: HEATING_SETPOINT, COOLING_SETPOINT, HEATING_MODE_READ, and FAN_CONFIG
  // were moved to fast tier to ensure the write cooldown window always contains
  // at least one fresh read-back from the device.
  if (medium_poll) {
    this->add_poll_addr_(registers::LAST_LOCKOUT_FAULT);
    this->add_poll_addr_(registers::OUTPUTS_AT_LOCKOUT);
    this->add_poll_addr_(registers::INPUTS_AT_LOCKOUT);
    this->add_poll_addr_(registers::LINE_VOLTAGE_SETTING);
    
    if (this->has_axb_) {
      // Note: DHW_ENABLED and DHW_SETPOINT moved to fast tier (writable registers
      // need fresh read-back within the 7s cooldown window).
      this->add_poll_addr_(registers::DHW_TEMP);
      this->add_poll_addr_(registers::LOOP_PRESSURE);
      this->add_poll_addr_(registers::AXB_INPUTS);
    }
    
    if (this->is_ecm_blower()) {
      this->add_poll_addr_(registers::BLOWER_ONLY_SPEED);
      this->add_poll_addr_(registers::LO_COMPRESSOR_ECM_SPEED);
      this->add_poll_addr_(registers::HI_COMPRESSOR_ECM_SPEED);
      this->add_poll_addr_(registers::AUX_HEAT_ECM_SPEED);
    }
    
    if (this->has_modulating_loop_output()) {
      this->add_poll_addr_(registers::VS_PUMP_MIN);
      this->add_poll_addr_(registers::VS_PUMP_MAX);
    }
    
    if (this->has_vs_drive_) {
      this->add_poll_addr_(registers::VS_DERATE);
      this->add_poll_addr_(registers::VS_SAFE_MODE);
      this->add_poll_addr_(registers::VS_ALARM1);
      this->add_poll_addr_(registers::VS_ALARM2);
    }
    
    // Gem: humidistat target/settings regs only when awl_communicating && (hum/dehum/VS)
    if (this->has_humidistat_targets()) {
      if (this->has_iz2_ && this->awl_communicating()) {
        this->add_poll_addr_(registers::IZ2_HUMIDISTAT_SETTINGS);
        this->add_poll_addr_(registers::IZ2_HUMIDISTAT_MODE);
        this->add_poll_addr_(registers::IZ2_HUMIDISTAT_TARGETS);
      } else {
        this->add_poll_addr_(registers::HUMIDISTAT_SETTINGS);
        this->add_poll_addr_(registers::HUMIDISTAT_TARGETS);
      }
    }
    
    // AXB diagnostic sensors — only poll if at least one is configured
    if (this->has_axb_ && (this->axb_leaving_air_temperature_sensor_ || this->axb_suction_temperature_sensor_ ||
                           this->saturated_evaporator_temperature_sensor_ || this->axb_superheat_sensor_ ||
                           this->vapor_injector_open_sensor_)) {
      this->add_poll_addr_(registers::AXB_LEAVING_AIR_TEMP);
      this->add_poll_addr_(registers::AXB_SUCTION_TEMP);
      this->add_poll_addr_(registers::SATURATED_EVAPORATOR_TEMP);
      this->add_poll_addr_(registers::AXB_SUPERHEAT);
      this->add_poll_addr_(registers::VAPOR_INJECTOR_OPEN);
    }
    
    // Configuration/settings registers (gap 11) — only poll if at least one is configured
    if (this->brine_type_sensor_ || this->flow_meter_type_sensor_ || this->smartgrid_action_sensor_ ||
        this->ha_alarm_1_action_sensor_ || this->ha_alarm_2_action_sensor_ || this->energy_phase_type_sensor_ ||
        this->off_time_length_sensor_ || this->power_adj_factor_l_sensor_ || this->power_adj_factor_h_sensor_ ||
        this->smartgrid_trigger_sensor_ || this->ha_alarm_1_trigger_sensor_ || this->ha_alarm_2_trigger_sensor_) {
      this->add_poll_addr_(registers::BRINE_TYPE_REG);
      this->add_poll_addr_(registers::FLOW_METER_TYPE_REG);
      this->add_poll_addr_(registers::SMARTGRID_TRIGGER);
      this->add_poll_addr_(registers::SMARTGRID_ACTION_REG);
      this->add_poll_addr_(registers::OFF_TIME_LENGTH);
      this->add_poll_addr_(registers::HA_ALARM1_TRIGGER);
      this->add_poll_addr_(registers::HA_ALARM1_ACTION);
      this->add_poll_addr_(registers::HA_ALARM2_TRIGGER);
      this->add_poll_addr_(registers::HA_ALARM2_ACTION);
      this->add_poll_addr_(registers::ENERGY_PHASE_TYPE_REG);
      this->add_poll_addr_(registers::POWER_ADJ_FACTOR_L);
      this->add_poll_addr_(registers::POWER_ADJ_FACTOR_H);
    }

    // Loop pressure trip and cooling airflow adjustment — only poll when configured.
    // Number entities read from register_cache_ via get_cached_register*().
    if (this->loop_pressure_sensor_ != nullptr) {
      this->add_poll_addr_(registers::LOOP_PRESSURE_TRIP);
    }
    // COOLING_AIRFLOW_ADJUSTMENT is polled unconditionally on medium tier since
    // there's no dedicated sensor pointer — it's read-back-only for the number entity.
    // The cost is 1 register per medium cycle (~30s), acceptable.
    this->add_poll_addr_(registers::COOLING_AIRFLOW_ADJUSTMENT);

    // Condensate monitoring (gap 13)
    if (this->condensate_sensor_) {
      this->add_poll_addr_(registers::CONDENSATE);
    }

    // Compressor drive 3200-range duplicates (gap 14) — only poll if any alt sensor is configured
    if (this->has_vs_drive_ && (this->compressor_derate_alt_sensor_ || this->compressor_safe_mode_alt_sensor_ ||
                                 this->compressor_alarm_alt_sensor_)) {
      this->add_poll_addr_(registers::VS_DRIVE_DERATE_ALT);
      this->add_poll_addr_(registers::VS_DRIVE_SAFE_MODE_ALT);
      this->add_poll_addr_(registers::VS_DRIVE_ALARM1_ALT);
      this->add_poll_addr_(registers::VS_DRIVE_ALARM2_ALT);
    }

    // Compressor drive EEV2 Ctl (gap 15) — only poll if sensor is configured
    if (this->has_vs_drive_ && this->compressor_eev2_ctl_sensor_) {
      this->add_poll_addr_(registers::VS_DRIVE_EEV2_CTL);
    }

    // EEV2 diagnostic sensors — only poll if at least one is configured
    if (this->eev_superheat_sensor_ || this->eev_open_sensor_ || this->eev_suction_temperature_sensor_ ||
        this->eev_saturated_suction_temperature_sensor_ || this->eev2_ctl_sensor_) {
      this->add_poll_addr_(registers::EEV2_CTL);
      this->add_poll_addr_(registers::EEV_SUPERHEAT);
      this->add_poll_addr_(registers::EEV_OPEN);
      this->add_poll_addr_(registers::EEV_SUCTION_TEMP);
      this->add_poll_addr_(registers::EEV_SATURATED_SUCTION_TEMP);
    }
  }
}

void WaterFurnaceAurora::start_poll_cycle_() {
  // Build address list based on tier
  this->build_poll_addresses_();
  
  if (this->addresses_to_read_len_ == 0) {
    ESP_LOGD(TAG, "No registers to poll");
    return;
  }

  // Bounds check: if address list overflowed (should be caught by add_poll_addr_ but safe > sorry)
  if (this->addresses_to_read_len_ > MAX_POLL_ADDRESSES) {
    ESP_LOGW(TAG, "Poll address list overflow: %d > %d (truncating)",
             this->addresses_to_read_len_, MAX_POLL_ADDRESSES);
    this->addresses_to_read_len_ = MAX_POLL_ADDRESSES;
  }
  
  // The ABC board limits reads to 100 registers per request.
  // When the combined fast + medium tier exceeds this limit, we send only
  // the first batch here; the remainder is sent as a chained second request
  // after the first response arrives (POLL_REGISTERS_MEDIUM).
  size_t first_batch = std::min(this->addresses_to_read_len_,
                                static_cast<size_t>(protocol::MAX_REGISTERS_PER_REQUEST));
  
  auto frame = protocol::build_read_registers_request(
      this->address_, this->addresses_to_read_.data(), first_batch);
  if (frame.empty()) {
    ESP_LOGW(TAG, "Failed to build poll request (%d registers)", first_batch);
    return;
  }
  
  ESP_LOGD(TAG, "Poll: %d total addresses%s, sending batch 1 of %d",
           this->addresses_to_read_len_,
           (this->poll_tier_counter_ % 6 == 0) ? " (medium tier)" : "",
           first_batch);
  
  this->send_request_(frame, PendingRequest::POLL_REGISTERS,
                      this->addresses_to_read_.data(), first_batch);
}

void WaterFurnaceAurora::start_medium_poll_() {
  // Send the second batch of addresses that didn't fit in the first request.
  size_t offset = protocol::MAX_REGISTERS_PER_REQUEST;
  size_t remaining = this->addresses_to_read_len_ - offset;
  
  auto frame = protocol::build_read_registers_request(
      this->address_, this->addresses_to_read_.data() + offset, remaining);
  if (frame.empty()) {
    ESP_LOGW(TAG, "Failed to build medium poll request (%d registers)", remaining);
    this->transition_(State::IDLE);
    return;
  }
  
  ESP_LOGV(TAG, "Poll: sending batch 2 of %d", remaining);
  
  this->send_request_(frame, PendingRequest::POLL_REGISTERS_MEDIUM,
                      this->addresses_to_read_.data() + offset, remaining);
}

void WaterFurnaceAurora::process_poll_response_(const protocol::ParsedResponse &resp) {
  // Successful poll — reset retry counter.
  this->poll_retry_count_ = 0;
  
  // First successful poll after a failed setup — trigger hardware re-detection
  if (this->needs_redetect_) {
    this->needs_redetect_ = false;
    this->setup_complete_ = false;  // Temporarily allow setup states
    this->setup_retry_count_ = 0;
    this->detect_retry_count_ = 0;  // Fresh detection budget; the ABC is answering
    ESP_LOGI(TAG, "Heat pump responded — re-running hardware detection");

    // Merge what we got so far (may help with partial detection)
    for (const auto &rv : resp.registers) {
      reg_insert(this->register_cache_, rv.address, rv.value);
    }
    this->transition_(State::SETUP_READ_ID);
    return;
  }

  // Merge response directly into cache — no intermediate allocation.
  // reg_insert() handles insert-or-update in the sorted vector.
  for (const auto &rv : resp.registers) {
    reg_insert(this->register_cache_, rv.address, rv.value);
  }
  
  // If there are more addresses to read (medium tier overflow), chain a second
  // request before publishing sensors. This ensures the register cache is fully
  // populated before sensor publish runs.
  if (this->addresses_to_read_len_ > protocol::MAX_REGISTERS_PER_REQUEST) {
    this->start_medium_poll_();
    return;
  }
  
  this->finish_poll_cycle_();
}

void WaterFurnaceAurora::process_medium_poll_response_(const protocol::ParsedResponse &resp) {
  // Merge second batch into cache
  for (const auto &rv : resp.registers) {
    reg_insert(this->register_cache_, rv.address, rv.value);
  }
  
  this->finish_poll_cycle_();
}

void WaterFurnaceAurora::finish_poll_cycle_() {
  // Publish all sensors from the fully-populated cache
  this->publish_all_sensors_();
  
  // Fault history normally rides the slow tier (every 60 cycles, ~5 min). Read it
  // on the first cycle after setup and right after Clear Fault History, but only
  // once queued writes (e.g. the Clear itself) have drained.
  bool slow_poll = (this->poll_tier_counter_ % 60) == 0;
  bool refresh = this->fault_history_refresh_ && this->pending_writes_len_ == 0;
  if ((slow_poll || refresh) &&
      (this->fault_history_sensor_ != nullptr || this->has_any_fault_counter_sensor_)) {
    this->start_fault_history_read_();
    return;
  }
  
  // Dealer info one-shot — if no fault history sensor configured, chain here instead
  if (!this->dealer_info_read_ && this->has_any_dealer_sensor_()) {
    this->start_dealer_info_read_();
    return;
  }

  this->transition_(State::IDLE);
}

void WaterFurnaceAurora::start_fault_history_read_() {
  // One-shot: cleared here so an ABC that ignores func 0x41 is not re-polled
  // every cycle. Slow-tier polling still retries every ~5 min.
  this->fault_history_refresh_ = false;
  ESP_LOGD(TAG, "Starting fault history read (func 0x41, regs 601-699)");
  // Ruby gem reads 601..699 via func 0x41 (read contiguous ranges).
  // The ABC board does not respond to func 0x03 for this register range.
  auto frame = protocol::build_read_ranges_request(
      this->address_, {{registers::FAULT_HISTORY_START, 99}});
  
  // Build fault history address list once (static local, persists across calls).
  // Thread-safe: ESPHome main loop is single-threaded; no concurrent access.
  static uint16_t fault_history_addrs[99];
  static bool fault_history_addrs_init = false;
  if (!fault_history_addrs_init) {
    for (uint16_t i = 0; i < 99; i++) {
      fault_history_addrs[i] = registers::FAULT_HISTORY_START + i;
    }
    fault_history_addrs_init = true;
  }
  
  this->send_request_(frame, PendingRequest::POLL_FAULT_HISTORY, fault_history_addrs, 99);
}

void WaterFurnaceAurora::process_fault_history_response_(const protocol::ParsedResponse &resp) {
  ESP_LOGD(TAG, "Fault history response received (%d register values)", resp.registers.size());
  this->fault_history_retries_ = 0;  // a good read clears the retry budget
  // Publish individual fault counters (E1-E99)
  // Each register value is the count of how many times that fault occurred.
  // Register 601 = E1, 602 = E2, ..., 699 = E99.
  if (this->has_any_fault_counter_sensor_) {
    for (const auto &rv : resp.registers) {
      if (rv.address < registers::FAULT_HISTORY_START || rv.address > registers::FAULT_HISTORY_END)
        continue;
      uint8_t idx = static_cast<uint8_t>(rv.address - registers::FAULT_HISTORY_START);
      if (idx >= FAULT_COUNTER_COUNT) continue;
      sensor::Sensor *sens = this->fault_counter_sensors_[idx];
      if (sens == nullptr) continue;
      float fval = static_cast<float>(rv.value);
      if (sensor_value_changed_(sens, fval))
        sens->publish_state(fval);
    }
  }

  if (this->fault_history_sensor_ != nullptr) {
    // Register 601 is E1 and its value is the lifetime occurrence count, not the
    // code. The old code treated the count as the code (value % 100), which
    // mislabelled every entry and dropped counts of 100, 200, ...
    constexpr size_t FAULT_COUNT = registers::FAULT_HISTORY_END - registers::FAULT_HISTORY_START + 1;
    uint16_t counts[FAULT_COUNT] = {0};
    for (const auto &rv : resp.registers) {
      if (rv.address < registers::FAULT_HISTORY_START || rv.address > registers::FAULT_HISTORY_END)
        continue;
      counts[rv.address - registers::FAULT_HISTORY_START] = rv.value;
    }

    std::string history = format_fault_history(counts, FAULT_COUNT);
    this->publish_text_if_changed(this->fault_history_sensor_, this->cached_fault_history_, history);
  }
  
  // Chain dealer info read if any dealer sensor is configured and not yet read
  if (!this->dealer_info_read_ && this->has_any_dealer_sensor_()) {
    this->start_dealer_info_read_();
    return;
  }

  this->transition_(State::IDLE);
}

// ============================================================================
// Sensor Publishing (from cache)
// ============================================================================

void WaterFurnaceAurora::publish_all_sensors_() {
  const RegisterMap &regs = this->register_cache_;
  
  this->publish_fault_sensors_(regs);
  this->publish_system_status_sensors_(regs);
  this->publish_temperature_sensors_(regs);
  this->publish_mode_sensors_(regs);
  this->publish_power_loop_sensors_(regs);
  this->publish_compressor_drive_sensors_(regs);
  this->publish_equipment_sensors_(regs);
  this->publish_config_sensors_(regs);
  this->publish_humidity_control_sensors_(regs);
  this->publish_iz2_zone_sensors_(regs);
  
  // Derived sensors
  this->publish_derived_sensors(regs);
  
  // Notify listeners
  for (size_t i = 0; i < this->listeners_len_; i++) {
    this->listeners_[i]();
  }
}

void WaterFurnaceAurora::publish_fault_sensors_(const RegisterMap &regs) {
  // Fault status
  {
    const uint16_t *val = reg_find(regs, registers::LAST_FAULT);
    if (val) {
      this->current_fault_ = *val & 0x7FFF;
      this->locked_out_ = (*val & 0x8000) != 0;
      if (sensor_value_changed_(this->fault_code_sensor_, this->current_fault_))
        this->fault_code_sensor_->publish_state(this->current_fault_);
      this->publish_text_if_changed(this->fault_description_sensor_, this->cached_fault_description_,
                                     get_fault_description(this->current_fault_));
      publish_binary_if_changed_(this->locked_out_sensor_, this->locked_out_);
      // Derated: fault codes 41-46 (gem: abc_client.rb line 248)
      publish_binary_if_changed_(this->derated_sensor_,
                                 this->current_fault_ >= 41 && this->current_fault_ <= 46);
      // Safe mode: fault codes 47, 48, 49, 72, 74 (gem: abc_client.rb line 249)
      publish_binary_if_changed_(this->safe_mode_sensor_,
                                 this->current_fault_ == 47 || this->current_fault_ == 48 ||
                                 this->current_fault_ == 49 || this->current_fault_ == 72 ||
                                 this->current_fault_ == 74);
    }
  }
  
  // Lockout diagnostics (registers 26-28)
  {
    const uint16_t *val = reg_find(regs, registers::LAST_LOCKOUT_FAULT);
    if (val) {
      uint16_t lockout_code = *val & 0x7FFF;
      if (sensor_value_changed_(this->lockout_fault_code_sensor_, lockout_code))
        this->lockout_fault_code_sensor_->publish_state(lockout_code);
      this->publish_text_if_changed(this->lockout_fault_description_sensor_,
                                     this->cached_lockout_fault_description_,
                                     get_fault_description(lockout_code));
    }
  }
  {
    const uint16_t *val = reg_find(regs, registers::OUTPUTS_AT_LOCKOUT);
    if (val && *val != this->cached_outputs_at_lockout_raw_) {
      this->cached_outputs_at_lockout_raw_ = *val;
      this->publish_text_if_changed(this->outputs_at_lockout_sensor_,
                                      this->cached_outputs_at_lockout_,
                                      get_outputs_string(*val));
    }
  }
  {
    const uint16_t *val = reg_find(regs, registers::INPUTS_AT_LOCKOUT);
    if (val && *val != this->cached_inputs_at_lockout_raw_) {
      this->cached_inputs_at_lockout_raw_ = *val;
      this->publish_text_if_changed(this->inputs_at_lockout_sensor_,
                                      this->cached_inputs_at_lockout_,
                                      get_inputs_string(*val));
    }
  }
}

void WaterFurnaceAurora::publish_system_status_sensors_(const RegisterMap &regs) {
  // System outputs
  {
    const uint16_t *val = reg_find(regs, registers::SYSTEM_OUTPUTS);
    if (val) {
      this->system_outputs_ = *val;
      publish_binary_if_changed_(this->compressor_running_sensor_,
                                 (this->system_outputs_ & (OUTPUT_CC | OUTPUT_CC2)) != 0);
      publish_binary_if_changed_(this->blower_running_sensor_,
                                 (this->system_outputs_ & OUTPUT_BLOWER) != 0);
      publish_binary_if_changed_(this->aux_heat_running_sensor_,
                                 (this->system_outputs_ & (OUTPUT_EH1 | OUTPUT_EH2)) != 0);
      {
        float stage = static_cast<float>((this->system_outputs_ & OUTPUT_EH2) ? 2
                      : (this->system_outputs_ & OUTPUT_EH1) ? 1 : 0);
        if (sensor_value_changed_(this->aux_heat_stage_sensor_, stage))
          this->aux_heat_stage_sensor_->publish_state(stage);
      }
    }
  }
  
  // System status
  {
    const uint16_t *val = reg_find(regs, registers::SYSTEM_STATUS);
    if (val) {
      uint16_t status = *val;
      // Pressure switch bits: SET = closed (normal), CLEAR = open (fault).
      // Binary sensors use device_class PROBLEM, so true = problem = switch open.
      publish_binary_if_changed_(this->low_pressure_switch_sensor_, (status & STATUS_LPS) == 0);
      publish_binary_if_changed_(this->high_pressure_switch_sensor_, (status & STATUS_HPS) == 0);
      publish_binary_if_changed_(this->emergency_shutdown_sensor_,
                                 (status & STATUS_EMERGENCY_SHUTDOWN) != 0);
      publish_binary_if_changed_(this->load_shed_sensor_, (status & STATUS_LOAD_SHED) != 0);
      // Fan call (G signal) — thermostat is requesting fan operation.
      // On IZ2 systems, the zone damper_open state is more meaningful per-zone;
      // this reflects the system-wide G signal from the thermostat bus.
      publish_binary_if_changed_(this->fan_call_sensor_, (status & STATUS_G) != 0);
    }
  }
  
  // AXB
  {
    const uint16_t *val = reg_find(regs, registers::AXB_INPUTS);
    if (val && *val != this->cached_axb_inputs_raw_) {
      this->cached_axb_inputs_raw_ = *val;
      this->publish_text_if_changed(this->axb_inputs_sensor_, this->cached_axb_inputs_,
                                      get_axb_inputs_string(*val));
    }
  }
  {
    const uint16_t *val = reg_find(regs, registers::AXB_OUTPUTS);
    if (val) {
      this->axb_outputs_ = *val;
      publish_binary_if_changed_(this->dhw_running_sensor_,
                                 (this->axb_outputs_ & AXB_OUTPUT_DHW) != 0);
      publish_binary_if_changed_(this->loop_pump_running_sensor_,
                                 (this->axb_outputs_ & AXB_OUTPUT_LOOP_PUMP) != 0);
      publish_binary_if_changed_(this->diverting_valve_sensor_,
                                 (this->axb_outputs_ & AXB_OUTPUT_DIVERTING_VALVE) != 0);
    }
  }
  
  // Active dehumidify
  {
    const uint16_t *val = reg_find(regs, registers::ACTIVE_DEHUMIDIFY);
    if (val) this->active_dehumidify_ = (*val != 0);
  }
  
  // Current mode
  this->publish_text_if_changed(this->current_mode_sensor_, this->cached_mode_string_,
                                 this->get_current_mode_string());
}

void WaterFurnaceAurora::publish_temperature_sensors_(const RegisterMap &regs) {
  // Temperatures — ambient only valid with AWL thermostat (gem gates reg 502)
  if (this->awl_thermostat()) {
    const uint16_t *val_amb = reg_find(regs, registers::AMBIENT_TEMP);
    if (val_amb) {
      this->ambient_temp_ = to_signed_tenths(*val_amb);
      if (sensor_value_changed_(this->ambient_temperature_sensor_, this->ambient_temp_))
        this->ambient_temperature_sensor_->publish_state(this->ambient_temp_);
    }
  } else {
    this->ambient_temp_ = NAN;
  }

  // Entering air (return air) — suppress zero readings (register returns 0 when
  // the sensor is absent or the system is not AWL-communicating).  The Ruby gem
  // does: `unless entering_air_temperature.zero?`
  // Cache for climate current-temp fallback on dry-contact installs.
  {
    uint16_t entering_air_reg = this->awl_axb() ? registers::ENTERING_AIR_AWL : registers::ENTERING_AIR;
    const uint16_t *val = reg_find(regs, entering_air_reg);
    if (val && *val != 0) {
      float fval = to_signed_tenths(*val);
      this->entering_air_temp_ = fval;
      if (sensor_value_changed_(this->entering_air_temperature_sensor_, fval))
        this->entering_air_temperature_sensor_->publish_state(fval);
    }
  }
  this->publish_sensor_signed_tenths(regs, registers::LEAVING_AIR, this->leaving_air_temperature_sensor_);
  // Outdoor temperature — suppress zero readings (register returns 0 when the
  // system is not AWL-communicating).  The Ruby gem does:
  // `if awl_communicating? && !outdoor_temperature.zero?`
  {
    const uint16_t *val = reg_find(regs, registers::OUTDOOR_TEMP);
    if (val && *val != 0) {
      float fval = to_signed_tenths(*val);
      if (sensor_value_changed_(this->outdoor_temperature_sensor_, fval))
        this->outdoor_temperature_sensor_->publish_state(fval);
    }
  }
  // When water_temps_swapped_ is true, the physical thermistors are on the wrong pipes,
  // so the ABC board's "entering" register actually reads leaving water and vice versa.
  // Swap the register→sensor mapping so HA labels match the physical reality.
  {
    uint16_t ewt_reg = this->water_temps_swapped_ ? registers::LEAVING_WATER : registers::ENTERING_WATER;
    uint16_t lwt_reg = this->water_temps_swapped_ ? registers::ENTERING_WATER : registers::LEAVING_WATER;
    this->publish_sensor_signed_tenths(regs, ewt_reg, this->entering_water_temperature_sensor_);
    this->publish_sensor_signed_tenths(regs, lwt_reg, this->leaving_water_temperature_sensor_);
  }
  
  // Humidity — update cached value for climate entity current_humidity,
  // and publish to the standalone sensor if configured.
  {
    const uint16_t *val_rh = reg_find(regs, registers::RELATIVE_HUMIDITY);
    if (val_rh) {
      float rh = static_cast<float>(*val_rh);
      if (rh > 100.0f) {
        rh = NAN;  // includes 0xFF / 255 unpopulated
      }
      this->relative_humidity_ = rh;
      if (this->humidity_sensor_ != nullptr &&
          sensor_value_changed_(this->humidity_sensor_, this->relative_humidity_))
        this->humidity_sensor_->publish_state(this->relative_humidity_);
    }
  }

  // Setpoints — only with AWL thermostat; sanitize gem-valid ranges
  if (!this->awl_thermostat()) {
    this->heating_setpoint_ = NAN;
    this->cooling_setpoint_ = NAN;
  } else if ((millis() - this->last_setpoint_write_) > WRITE_COOLDOWN_MS) {
    const uint16_t *val_hsp = reg_find(regs, registers::HEATING_SETPOINT);
    if (val_hsp) {
      float v = to_tenths(*val_hsp);
      if (std::isnan(v) || v < this->heating_setpoint_min_ || v > this->heating_setpoint_max_) {
        this->heating_setpoint_ = NAN;
      } else {
        this->heating_setpoint_ = v;
      }
      if (sensor_value_changed_(this->heating_setpoint_sensor_, this->heating_setpoint_))
        this->heating_setpoint_sensor_->publish_state(this->heating_setpoint_);
    }
    const uint16_t *val_csp = reg_find(regs, registers::COOLING_SETPOINT);
    if (val_csp) {
      float v = to_tenths(*val_csp);
      if (std::isnan(v) || v < this->cooling_setpoint_min_ || v > this->cooling_setpoint_max_) {
        this->cooling_setpoint_ = NAN;
      } else {
        this->cooling_setpoint_ = v;
      }
      if (sensor_value_changed_(this->cooling_setpoint_sensor_, this->cooling_setpoint_))
        this->cooling_setpoint_sensor_->publish_state(this->cooling_setpoint_);
    }
  }
  
  // DHW (respect write cooldown — same pattern as climate setpoints)
  if (!this->dhw_cooldown_active()) {
    const uint16_t *val_dhw = reg_find(regs, registers::DHW_ENABLED);
    if (val_dhw) this->dhw_enabled_ = (*val_dhw != 0);

    const uint16_t *val_dhwsp = reg_find(regs, registers::DHW_SETPOINT);
    if (val_dhwsp) {
      this->dhw_setpoint_ = to_tenths(*val_dhwsp);
      if (sensor_value_changed_(this->dhw_setpoint_sensor_, this->dhw_setpoint_))
        this->dhw_setpoint_sensor_->publish_state(this->dhw_setpoint_);
    }
  }
  {
    const uint16_t *val_dhwt = reg_find(regs, registers::DHW_TEMP);
    if (val_dhwt) {
      this->dhw_temp_ = to_signed_tenths(*val_dhwt);
      if (sensor_value_changed_(this->dhw_temperature_sensor_, this->dhw_temp_))
        this->dhw_temperature_sensor_->publish_state(this->dhw_temp_);
    }
  }
}

void WaterFurnaceAurora::publish_mode_sensors_(const RegisterMap &regs) {
  // HVAC mode — only from AWL thermostat holding regs
  if (this->awl_thermostat() && (millis() - this->last_mode_write_) > WRITE_COOLDOWN_MS) {
    const uint16_t *val_mode = reg_find(regs, registers::HEATING_MODE_READ);
    if (val_mode) {
      uint8_t mode_val = (*val_mode >> 8) & 0x07;
      this->hvac_mode_ = static_cast<HeatingMode>(mode_val);
      this->publish_text_if_changed(this->hvac_mode_sensor_, this->cached_hvac_mode_,
                                     get_hvac_mode_string(this->hvac_mode_));
    }
  }
  
  // Fan mode — only from AWL thermostat holding regs
  if (this->awl_thermostat() && (millis() - this->last_fan_write_) > WRITE_COOLDOWN_MS) {
    const uint16_t *val_fan = reg_find(regs, registers::FAN_CONFIG);
    if (val_fan) {
      uint16_t config = *val_fan;
      if (config & 0x80)
        this->fan_mode_ = FanMode::CONTINUOUS;
      else if (config & 0x100)
        this->fan_mode_ = FanMode::INTERMITTENT;
      else
        this->fan_mode_ = FanMode::AUTO;
      this->publish_text_if_changed(this->fan_mode_sensor_, this->cached_fan_mode_,
                                     get_fan_mode_string(this->fan_mode_));
    }
  }
}

void WaterFurnaceAurora::publish_power_loop_sensors_(const RegisterMap &regs) {
  // Line voltage
  this->publish_sensor(regs, registers::LINE_VOLTAGE, this->line_voltage_sensor_);
  
  // Power
  this->publish_sensor_uint32(regs, registers::TOTAL_WATTS, this->total_watts_sensor_);
  this->publish_sensor_uint32(regs, registers::COMPRESSOR_WATTS, this->compressor_watts_sensor_);
  this->publish_sensor_uint32(regs, registers::BLOWER_WATTS, this->blower_watts_sensor_);
  this->publish_sensor_uint32(regs, registers::AUX_WATTS, this->aux_heat_watts_sensor_);
  this->publish_sensor_uint32(regs, registers::PUMP_WATTS, this->pump_watts_sensor_);
  
  // Loop
  this->publish_sensor_tenths(regs, registers::WATERFLOW, this->waterflow_sensor_);
  {
    const uint16_t *val_lp = reg_find(regs, registers::LOOP_PRESSURE);
    if (val_lp && *val_lp < 10000) {
      float fval = to_tenths(*val_lp);
      if (sensor_value_changed_(this->loop_pressure_sensor_, fval))
        this->loop_pressure_sensor_->publish_state(fval);
    }
  }
}

void WaterFurnaceAurora::publish_compressor_drive_sensors_(const RegisterMap &regs) {
  // Compressor speed — source depends on whether VS drive is present.
  // VS Drive: read directly from register 3001 (actual speed, 0-12 Hz).
  // Non-VS (Generic): derive from system outputs register 30, per Ruby gem
  // compressor.rb:36-44 — CC2 → 2, CC → 1, else 0.
  if (this->has_vs_drive_) {
    this->publish_sensor(regs, registers::COMPRESSOR_SPEED_ACTUAL, this->compressor_speed_sensor_);
  } else if (this->compressor_speed_sensor_ != nullptr) {
    float speed = 0.0f;
    if (this->system_outputs_ & OUTPUT_CC2) {
      speed = 2.0f;
    } else if (this->system_outputs_ & OUTPUT_CC) {
      speed = 1.0f;
    }
    if (sensor_value_changed_(this->compressor_speed_sensor_, speed))
      this->compressor_speed_sensor_->publish_state(speed);
  }
  this->publish_sensor_tenths(regs, registers::VS_DISCHARGE_PRESSURE, this->discharge_pressure_sensor_);
  this->publish_sensor_tenths(regs, registers::VS_SUCTION_PRESSURE, this->suction_pressure_sensor_);
  this->publish_sensor(regs, registers::VS_EEV_OPEN, this->eev_open_percentage_sensor_);
  this->publish_sensor_signed_tenths(regs, registers::VS_SUPERHEAT_TEMP, this->superheat_temperature_sensor_);
  this->publish_sensor(regs, registers::COMPRESSOR_SPEED_DESIRED, this->compressor_desired_speed_sensor_);
  this->publish_sensor_signed_tenths(regs, registers::VS_DISCHARGE_TEMP, this->discharge_temperature_sensor_);
  this->publish_sensor_signed_tenths(regs, registers::VS_SUCTION_TEMP, this->suction_temperature_sensor_);
  this->publish_sensor_signed_tenths(regs, registers::VS_DRIVE_TEMP, this->compressor_drive_temperature_sensor_);
  this->publish_sensor_signed_tenths(regs, registers::VS_INVERTER_TEMP, this->compressor_inverter_temperature_sensor_);
  this->publish_sensor(regs, registers::VS_FAN_SPEED, this->compressor_fan_speed_sensor_);
  this->publish_sensor_signed_tenths(regs, registers::VS_AMBIENT_TEMP, this->compressor_ambient_temperature_sensor_);
  this->publish_sensor_uint32(regs, registers::VS_COMPRESSOR_WATTS, this->compressor_drive_watts_sensor_);
  this->publish_sensor_signed_tenths(regs, registers::VS_SAT_EVAP_DISCHARGE_TEMP, this->saturated_evaporator_discharge_temperature_sensor_);
  
  // Compressor drive additional diagnostics
  this->publish_sensor_signed_tenths(regs, registers::VS_ENTERING_WATER_TEMP, this->compressor_entering_water_temperature_sensor_);
  this->publish_sensor(regs, registers::VS_LINE_VOLTAGE, this->compressor_line_voltage_sensor_);
  this->publish_sensor(regs, registers::VS_THERMO_POWER, this->compressor_thermo_power_sensor_);
  this->publish_sensor_uint32(regs, registers::VS_SUPPLY_VOLTAGE, this->compressor_supply_voltage_sensor_);
  this->publish_sensor(regs, registers::VS_UDC_VOLTAGE, this->compressor_udc_voltage_sensor_);
  
  // AXB current sensors (tenths of amps)
  this->publish_sensor_tenths(regs, registers::AXB_BLOWER_AMPS, this->blower_amps_sensor_);
  this->publish_sensor_tenths(regs, registers::AXB_AUX_AMPS, this->aux_amps_sensor_);
  this->publish_sensor_tenths(regs, registers::AXB_COMPRESSOR1_AMPS, this->compressor_1_amps_sensor_);
  this->publish_sensor_tenths(regs, registers::AXB_COMPRESSOR2_AMPS, this->compressor_2_amps_sensor_);
  
  // Compressor drive status strings — guard with raw register comparison to avoid
  // bitmask_to_string() heap allocation when the underlying register is unchanged.
  {
    const uint16_t *val = reg_find(regs, registers::VS_DERATE);
    if (val && *val != this->cached_compressor_derate_raw_) {
      this->cached_compressor_derate_raw_ = *val;
      this->publish_text_if_changed(this->compressor_derate_sensor_, this->cached_compressor_derate_,
                                      get_vs_derate_string(*val));
    }
  }
  {
    const uint16_t *val = reg_find(regs, registers::VS_SAFE_MODE);
    if (val && *val != this->cached_compressor_safe_mode_raw_) {
      this->cached_compressor_safe_mode_raw_ = *val;
      this->publish_text_if_changed(this->compressor_safe_mode_sensor_, this->cached_compressor_safe_mode_,
                                      get_vs_safe_mode_string(*val));
    }
  }
  {
    const uint16_t *val_a1 = reg_find(regs, registers::VS_ALARM1);
    const uint16_t *val_a2 = reg_find(regs, registers::VS_ALARM2);
    if (val_a1 && val_a2 &&
        (*val_a1 != this->cached_compressor_alarm1_raw_ || *val_a2 != this->cached_compressor_alarm2_raw_)) {
      this->cached_compressor_alarm1_raw_ = *val_a1;
      this->cached_compressor_alarm2_raw_ = *val_a2;
      this->publish_text_if_changed(this->compressor_alarm_sensor_, this->cached_compressor_alarm_,
                                      get_vs_alarm_string(*val_a1, *val_a2));
    }
  }

  // Compressor drive 3200-range duplicate status strings (gap 14)
  {
    const uint16_t *val = reg_find(regs, registers::VS_DRIVE_DERATE_ALT);
    if (val && *val != this->cached_compressor_derate_alt_raw_) {
      this->cached_compressor_derate_alt_raw_ = *val;
      this->publish_text_if_changed(this->compressor_derate_alt_sensor_, this->cached_compressor_derate_alt_,
                                      get_vs_derate_string(*val));
    }
  }
  {
    const uint16_t *val = reg_find(regs, registers::VS_DRIVE_SAFE_MODE_ALT);
    if (val && *val != this->cached_compressor_safe_mode_alt_raw_) {
      this->cached_compressor_safe_mode_alt_raw_ = *val;
      this->publish_text_if_changed(this->compressor_safe_mode_alt_sensor_, this->cached_compressor_safe_mode_alt_,
                                      get_vs_safe_mode_string(*val));
    }
  }
  {
    const uint16_t *val_a1 = reg_find(regs, registers::VS_DRIVE_ALARM1_ALT);
    const uint16_t *val_a2 = reg_find(regs, registers::VS_DRIVE_ALARM2_ALT);
    if (val_a1 && val_a2 &&
        (*val_a1 != this->cached_compressor_alarm1_alt_raw_ || *val_a2 != this->cached_compressor_alarm2_alt_raw_)) {
      this->cached_compressor_alarm1_alt_raw_ = *val_a1;
      this->cached_compressor_alarm2_alt_raw_ = *val_a2;
      this->publish_text_if_changed(this->compressor_alarm_alt_sensor_, this->cached_compressor_alarm_alt_,
                                      get_vs_alarm_string(*val_a1, *val_a2));
    }
  }
}

void WaterFurnaceAurora::publish_equipment_sensors_(const RegisterMap &regs) {
  // FP1/FP2
  this->publish_sensor_signed_tenths(regs, registers::FP1_TEMP, this->cooling_liquid_line_temperature_sensor_);
  this->publish_sensor_signed_tenths(regs, registers::FP2_TEMP, this->air_coil_temperature_sensor_);
  
  // Line voltage setting and anti-short-cycle
  this->publish_sensor(regs, registers::LINE_VOLTAGE_SETTING, this->line_voltage_setting_sensor_);
  this->publish_sensor(regs, registers::COMPRESSOR_ANTI_SHORT_CYCLE, this->anti_short_cycle_sensor_);
  
  // Blower speed — source depends on blower type.
  // ECM: read directly from register 344 (actual ECM speed, 0-12).
  // FiveSpeed: derive from system outputs register 30, per Ruby gem
  // blower.rb:37-50 — EH1/EH2 → 4, CC2 → 3, CC → 2, BLOWER → 1, else 0.
  // PSC: no speed register available.
  if (this->blower_type_ == BlowerType::FIVE_SPEED && this->blower_speed_sensor_ != nullptr) {
    float speed = 0.0f;
    if (this->system_outputs_ & (OUTPUT_EH1 | OUTPUT_EH2)) {
      speed = 4.0f;
    } else if (this->system_outputs_ & OUTPUT_CC2) {
      speed = 3.0f;
    } else if (this->system_outputs_ & OUTPUT_CC) {
      speed = 2.0f;
    } else if (this->system_outputs_ & OUTPUT_BLOWER) {
      speed = 1.0f;
    }
    if (sensor_value_changed_(this->blower_speed_sensor_, speed))
      this->blower_speed_sensor_->publish_state(speed);
  } else {
    this->publish_sensor(regs, registers::ECM_SPEED, this->blower_speed_sensor_);
  }
  this->publish_sensor(regs, registers::BLOWER_ONLY_SPEED, this->blower_only_speed_sensor_);
  this->publish_sensor(regs, registers::LO_COMPRESSOR_ECM_SPEED, this->low_compressor_speed_sensor_);
  this->publish_sensor(regs, registers::HI_COMPRESSOR_ECM_SPEED, this->high_compressor_speed_sensor_);
  this->publish_sensor(regs, registers::AUX_HEAT_ECM_SPEED, this->aux_heat_speed_sensor_);
  
  // Pump
  this->publish_sensor(regs, registers::VS_PUMP_SPEED, this->pump_speed_sensor_);
  this->publish_sensor(regs, registers::VS_PUMP_MIN, this->pump_min_speed_sensor_);
  this->publish_sensor(regs, registers::VS_PUMP_MAX, this->pump_max_speed_sensor_);
  {
    const uint16_t *val = reg_find(regs, registers::VS_PUMP_MANUAL);
    if (val) this->pump_manual_control_ = (*val != 0x7FFF);
  }
  
  // Refrigeration
  this->publish_sensor_signed_tenths(regs, registers::HEATING_LIQUID_LINE_TEMP, this->heating_liquid_line_temperature_sensor_);
  this->publish_sensor_signed_tenths(regs, registers::SATURATED_CONDENSER_TEMP, this->saturated_condenser_temperature_sensor_);
  
  bool is_cooling = (this->system_outputs_ & OUTPUT_RV) != 0;
  uint16_t subcool_reg = is_cooling ? registers::SUBCOOL_COOLING : registers::SUBCOOL_HEATING;
  {
    const uint16_t *val = reg_find(regs, subcool_reg);
    if (val) {
      // ABC stores subcool with sign; magnitude is what matters for diagnostics
      float fval = std::abs(to_signed_tenths(*val));
      if (sensor_value_changed_(this->subcool_temperature_sensor_, fval))
        this->subcool_temperature_sensor_->publish_state(fval);
    }
  }
  
  // When water_temps_swapped_, the ABC board's delta-T has the wrong sign, so its
  // heat values end up in the wrong register.  Swap sensor mapping to match reality.
  {
    uint16_t extraction_reg = this->water_temps_swapped_ ? registers::HEAT_OF_REJECTION : registers::HEAT_OF_EXTRACTION;
    uint16_t rejection_reg = this->water_temps_swapped_ ? registers::HEAT_OF_EXTRACTION : registers::HEAT_OF_REJECTION;
    this->publish_sensor_int32(regs, extraction_reg, this->heat_of_extraction_sensor_);
    this->publish_sensor_int32(regs, rejection_reg, this->heat_of_rejection_sensor_);
  }
  
  // AXB diagnostic sensors (medium tier)
  this->publish_sensor_signed_tenths(regs, registers::AXB_LEAVING_AIR_TEMP, this->axb_leaving_air_temperature_sensor_);
  this->publish_sensor_signed_tenths(regs, registers::AXB_SUCTION_TEMP, this->axb_suction_temperature_sensor_);
  this->publish_sensor_signed_tenths(regs, registers::SATURATED_EVAPORATOR_TEMP, this->saturated_evaporator_temperature_sensor_);
  this->publish_sensor_signed_tenths(regs, registers::AXB_SUPERHEAT, this->axb_superheat_sensor_);
  this->publish_sensor(regs, registers::VAPOR_INJECTOR_OPEN, this->vapor_injector_open_sensor_);
  
  // EEV2 sensors (medium tier)
  this->publish_sensor_signed_tenths(regs, registers::EEV_SUPERHEAT, this->eev_superheat_sensor_);
  this->publish_sensor(regs, registers::EEV_OPEN, this->eev_open_sensor_);
  this->publish_sensor_signed_tenths(regs, registers::EEV_SUCTION_TEMP, this->eev_suction_temperature_sensor_);
  this->publish_sensor_signed_tenths(regs, registers::EEV_SATURATED_SUCTION_TEMP, this->eev_saturated_suction_temperature_sensor_);
  {
    const uint16_t *val = reg_find(regs, registers::EEV2_CTL);
    if (val && *val != this->cached_eev2_ctl_raw_) {
      this->cached_eev2_ctl_raw_ = *val;
      this->publish_text_if_changed(this->eev2_ctl_sensor_, this->cached_eev2_ctl_,
                                      get_eev2_ctl_string(*val));
    }
  }

  // Compressor drive EEV2 Ctl (gap 15) — same bitmask as register 280
  {
    const uint16_t *val = reg_find(regs, registers::VS_DRIVE_EEV2_CTL);
    if (val && *val != this->cached_compressor_eev2_ctl_raw_) {
      this->cached_compressor_eev2_ctl_raw_ = *val;
      this->publish_text_if_changed(this->compressor_eev2_ctl_sensor_, this->cached_compressor_eev2_ctl_,
                                      get_eev2_ctl_string(*val));
    }
  }

  // Condensate monitoring (gap 13)
  this->publish_sensor(regs, registers::CONDENSATE, this->condensate_sensor_);
}

void WaterFurnaceAurora::publish_config_sensors_(const RegisterMap &regs) {
  // Configuration text sensors (gap 11) — look up each register once
  {
    const uint16_t *val = reg_find(regs, registers::BRINE_TYPE_REG);
    if (val) this->publish_text_if_changed(this->brine_type_sensor_, this->cached_brine_type_,
                                            get_brine_type_string(*val));
  }
  {
    const uint16_t *val = reg_find(regs, registers::FLOW_METER_TYPE_REG);
    if (val) this->publish_text_if_changed(this->flow_meter_type_sensor_, this->cached_flow_meter_type_,
                                            get_flow_meter_type_string(*val));
  }
  {
    const uint16_t *val = reg_find(regs, registers::SMARTGRID_ACTION_REG);
    if (val) this->publish_text_if_changed(this->smartgrid_action_sensor_, this->cached_smartgrid_action_,
                                            get_smartgrid_action_string(*val));
  }
  {
    const uint16_t *val = reg_find(regs, registers::HA_ALARM1_ACTION);
    if (val) this->publish_text_if_changed(this->ha_alarm_1_action_sensor_, this->cached_ha_alarm_1_action_,
                                            get_ha_alarm_action_string(*val));
  }
  {
    const uint16_t *val = reg_find(regs, registers::HA_ALARM2_ACTION);
    if (val) this->publish_text_if_changed(this->ha_alarm_2_action_sensor_, this->cached_ha_alarm_2_action_,
                                            get_ha_alarm_action_string(*val));
  }
  {
    const uint16_t *val = reg_find(regs, registers::ENERGY_PHASE_TYPE_REG);
    if (val) this->publish_text_if_changed(this->energy_phase_type_sensor_, this->cached_energy_phase_type_,
                                            get_energy_phase_type_string(*val));
  }

  // Configuration numeric sensors
  this->publish_sensor(regs, registers::OFF_TIME_LENGTH, this->off_time_length_sensor_);
  {
    const uint16_t *val = reg_find(regs, registers::POWER_ADJ_FACTOR_L);
    if (val && this->power_adj_factor_l_sensor_ != nullptr) {
      float fval = to_hundredths(*val);
      if (sensor_value_changed_(this->power_adj_factor_l_sensor_, fval))
        this->power_adj_factor_l_sensor_->publish_state(fval);
    }
  }
  {
    const uint16_t *val = reg_find(regs, registers::POWER_ADJ_FACTOR_H);
    if (val && this->power_adj_factor_h_sensor_ != nullptr) {
      float fval = to_hundredths(*val);
      if (sensor_value_changed_(this->power_adj_factor_h_sensor_, fval))
        this->power_adj_factor_h_sensor_->publish_state(fval);
    }
  }

  // Configuration binary sensors (open/closed triggers)
  {
    const uint16_t *val = reg_find(regs, registers::SMARTGRID_TRIGGER);
    if (val) publish_binary_if_changed_(this->smartgrid_trigger_sensor_, *val != 0);
  }
  {
    const uint16_t *val = reg_find(regs, registers::HA_ALARM1_TRIGGER);
    if (val) publish_binary_if_changed_(this->ha_alarm_1_trigger_sensor_, *val != 0);
  }
  {
    const uint16_t *val = reg_find(regs, registers::HA_ALARM2_TRIGGER);
    if (val) publish_binary_if_changed_(this->ha_alarm_2_trigger_sensor_, *val != 0);
  }
}

void WaterFurnaceAurora::publish_humidity_control_sensors_(const RegisterMap &regs) {
  // Humidifier running — OUTPUT_ACCESSORY (0x200) is the accessory relay on register 30.
  // Per Ruby gem abc_client.rb:201-202, this relay is a humidifier only when the ABC
  // DIP switch accessory_relay setting is HUMIDIFIER.  We gate on has_humidifier_ so
  // systems wired for compressor/blower/water valve don't show false humidifier runs.
  publish_binary_if_changed_(this->humidifier_running_sensor_,
                             this->has_humidifier_ && (this->system_outputs_ & OUTPUT_ACCESSORY) != 0);
  // Dehumidifier running — two independent sources:
  // 1. VS Drive active dehumidification (register 362, gated on reversing valve because
  //    register 362 can be non-zero during heating/idle — VS dehumidification only
  //    occurs during cooling when the reversing valve is energized).
  // 2. AXB dehumidifier relay (0x10 on register 1104) — physical relay output, always
  //    valid when AXB has dehumidifier installed per axb_extract_accessory_relay2().
  bool cooling_rv = (this->system_outputs_ & OUTPUT_RV) != 0;
  publish_binary_if_changed_(this->dehumidifier_running_sensor_,
                              (this->active_dehumidify_ && cooling_rv)
                              || (this->has_dehumidifier_ && (this->axb_outputs_ & AXB_OUTPUT_DEHUMIDIFIER) != 0));
  
  // Humidistat mode/targets — only when gem would refresh them
  if (this->has_humidistat_targets()) {
    uint16_t mode_reg = (this->has_iz2_ && this->awl_communicating())
                            ? registers::IZ2_HUMIDISTAT_MODE
                            : registers::HUMIDISTAT_SETTINGS;
    uint16_t target_reg = (this->has_iz2_ && this->awl_communicating())
                              ? registers::IZ2_HUMIDISTAT_TARGETS
                              : registers::HUMIDISTAT_TARGETS;

    const uint16_t *val_mode = reg_find(regs, mode_reg);
    if (val_mode) {
      this->humidifier_auto_ = (*val_mode & 0x8000) != 0;
      this->dehumidifier_auto_ = (*val_mode & 0x4000) != 0;
      this->publish_text_if_changed(this->humidifier_mode_sensor_, this->cached_humidifier_mode_,
                                     this->humidifier_auto_ ? "Auto" : "Manual");
      this->publish_text_if_changed(this->dehumidifier_mode_sensor_, this->cached_dehumidifier_mode_,
                                     this->dehumidifier_auto_ ? "Auto" : "Manual");
    }

    // Humidistat targets (respect write cooldown — same pattern as climate setpoints)
    if (!this->humidity_target_cooldown_active()) {
      const uint16_t *val_targets = reg_find(regs, target_reg);
      if (val_targets) {
        uint8_t hum_b = static_cast<uint8_t>((*val_targets >> 8) & 0xFF);
        uint8_t dehum_b = static_cast<uint8_t>(*val_targets & 0xFF);
        float hum_target =
            is_valid_humidification_target(hum_b) ? static_cast<float>(hum_b) : NAN;
        float dehum_target =
            is_valid_dehumidification_target(dehum_b) ? static_cast<float>(dehum_b) : NAN;
        if (!std::isnan(hum_target) &&
            sensor_value_changed_(this->humidification_target_sensor_, hum_target))
          this->humidification_target_sensor_->publish_state(hum_target);
        if (!std::isnan(dehum_target) &&
            sensor_value_changed_(this->dehumidification_target_sensor_, dehum_target))
          this->dehumidification_target_sensor_->publish_state(dehum_target);
      }
    }
  }
}

void WaterFurnaceAurora::publish_iz2_zone_sensors_(const RegisterMap &regs) {
  if (!this->has_iz2_ || this->num_iz2_zones_ == 0) return;
  
  for (uint8_t zone = 1; zone <= this->num_iz2_zones_; zone++) {
    IZ2ZoneData &zone_data = this->iz2_zones_[zone - 1];
    
    const uint16_t *val_amb = reg_find(regs, registers::IZ2_AMBIENT_BASE + ((zone - 1) * 3));
    if (val_amb) zone_data.ambient_temperature = to_signed_tenths(*val_amb);
    
    const uint16_t *val_c1 = reg_find(regs, registers::IZ2_CONFIG1_BASE + ((zone - 1) * 3));
    if (val_c1) {
      uint16_t config1 = *val_c1;
      zone_data.target_fan_mode = iz2_extract_fan_mode(config1);
      zone_data.fan_on_time = iz2_extract_fan_on_time(config1);
      zone_data.fan_off_time = iz2_extract_fan_off_time(config1);
      zone_data.cooling_setpoint = iz2_extract_cooling_setpoint(config1);
    }
    
    const uint16_t *val_c2 = reg_find(regs, registers::IZ2_CONFIG2_BASE + ((zone - 1) * 3));
    if (val_c2 && val_c1) {
      uint16_t config2 = *val_c2;
      uint16_t config1 = *val_c1;
      zone_data.current_call = iz2_extract_current_call(config2);
      zone_data.target_mode = iz2_extract_mode(config2);
      zone_data.damper_open = iz2_extract_damper_open(config2);
      zone_data.heating_setpoint = iz2_extract_heating_setpoint(config1, config2);
    }
    
    const uint16_t *val_c3 = reg_find(regs, registers::IZ2_CONFIG3_BASE + ((zone - 1) * 3));
    if (val_c3) {
      uint16_t config3 = *val_c3;
      zone_data.priority = iz2_extract_priority(config3);
      zone_data.size = iz2_extract_size(config3);
      zone_data.normalized_size = iz2_extract_normalized_size(config3);
    }
  }
  
  this->publish_sensor(regs, registers::IZ2_COMPRESSOR_SPEED_DESIRED, this->iz2_compressor_speed_sensor_);
  {
    const uint16_t *val = reg_find(regs, registers::IZ2_BLOWER_SPEED_DESIRED);
    if (val && this->iz2_blower_speed_sensor_ != nullptr)
      this->iz2_blower_speed_sensor_->publish_state(iz2_fan_desired(*val));
  }
  
  // IZ2 demand — high byte is fan demand, low byte is unit demand
  {
    const uint16_t *val = reg_find(regs, registers::IZ2_DEMAND);
    if (val) {
      float fan_demand = static_cast<float>((*val >> 8) & 0xFF);
      float unit_demand = static_cast<float>(*val & 0xFF);
      if (sensor_value_changed_(this->iz2_fan_demand_sensor_, fan_demand))
        this->iz2_fan_demand_sensor_->publish_state(fan_demand);
      if (sensor_value_changed_(this->iz2_unit_demand_sensor_, unit_demand))
        this->iz2_unit_demand_sensor_->publish_state(unit_demand);
    }
  }
}

// ============================================================================
// Write Queue
// ============================================================================

void WaterFurnaceAurora::write_register(uint16_t addr, uint16_t value) {
  // Check if there's already a pending write for this address and update it
  for (size_t i = 0; i < this->pending_writes_len_; i++) {
    if (this->pending_writes_[i].first == addr) {
      this->pending_writes_[i].second = value;
      return;
    }
  }
  if (this->pending_writes_len_ >= MAX_PENDING_WRITES) {
    ESP_LOGW(TAG, "Write queue full (%d), dropping write to reg %d", MAX_PENDING_WRITES, addr);
    return;
  }
  this->pending_writes_[this->pending_writes_len_++] = {addr, value};
}

void WaterFurnaceAurora::process_pending_writes_() {
  if (this->pending_writes_len_ == 0) return;
  
  // Always write one register at a time using func 0x06.
  // The Aurora firmware rejects batch writes (func 0x43) with error 0x02
  // "Illegal Data Address" when multiple registers are written together.
  // Pop the first pending write and send it; remaining writes will be
  // dispatched in subsequent loop() iterations.
  auto w = this->pending_writes_[0];
  // O(n) shift, but n <= MAX_PENDING_WRITES (16) — at most 15 x 4-byte moves.
  this->pending_writes_len_--;
  for (size_t i = 0; i < this->pending_writes_len_; i++) {
    this->pending_writes_[i] = this->pending_writes_[i + 1];
  }
  ESP_LOGD(TAG, "Writing register %d = %d (%d remaining)", w.first, w.second,
           this->pending_writes_len_);
  auto frame = protocol::build_write_single_request(this->address_, w.first, w.second);
  this->send_request_(frame, PendingRequest::WRITE_SINGLE);
}

// ============================================================================
// Control Methods (queue writes, return true for success)
// ============================================================================

/// Encode a Fahrenheit setpoint for the AWL thermostat, which stores whole
/// degrees F and truncates any tenths sent to it. Rounding first keeps Celsius
/// requests on the nearest whole degree instead of always the one below
/// (e.g. 21.5 C = 70.7 F -> 71 F rather than 70 F).
static uint16_t setpoint_tenths_whole_f(float temp_f) {
  return static_cast<uint16_t>(std::lround(temp_f) * 10);
}

/// Whole-degree hardware with a 0.5 °F request from Home Assistant: a request
/// half a degree from the current setpoint moves one degree in that direction,
/// so a single tap is not rounded back to the value it started from. Requests
/// nearer a whole degree (a °C step, for example) round as before. The °C
/// round trip can deliver 125.5 F as 125.49999, which is why the window is a
/// band and not an equality test.
static uint16_t setpoint_tenths_from(float requested_f, float current_f) {
  if (!std::isnan(current_f)) {
    float delta = requested_f - current_f;
    if (delta >= 0.25f && delta <= 0.75f) {
      return static_cast<uint16_t>((std::lround(current_f) + 1) * 10);
    }
    if (delta <= -0.25f && delta >= -0.75f) {
      return static_cast<uint16_t>((std::lround(current_f) - 1) * 10);
    }
  }
  return static_cast<uint16_t>(std::lround(requested_f) * 10);
}

bool WaterFurnaceAurora::set_heating_setpoint(float temp) {
  if (!this->awl_thermostat()) {
    ESP_LOGW(TAG,
             "Ignoring heating setpoint write — no AWL communicating thermostat "
             "(dry-contact / Tstat v%.2f)",
             this->thermostat_version_);
    return false;
  }
  if (std::isnan(temp) || temp < this->heating_setpoint_min_ || temp > this->heating_setpoint_max_) {
    ESP_LOGW(TAG, "Heating setpoint %.1f out of range (%.0f-%.0f)", temp,
             this->heating_setpoint_min_, this->heating_setpoint_max_);
    return false;
  }
  uint16_t value = setpoint_tenths_from(temp, this->heating_setpoint_);
  this->write_register(registers::HEATING_SETPOINT_WRITE, value);
  // Optimistic update uses the rounded value the thermostat will actually hold,
  // so the UI does not flick back when the write cooldown ends.
  this->heating_setpoint_ = value / 10.0f;
  this->last_setpoint_write_ = millis();
  return true;
}

bool WaterFurnaceAurora::set_cooling_setpoint(float temp) {
  if (!this->awl_thermostat()) {
    ESP_LOGW(TAG,
             "Ignoring cooling setpoint write — no AWL communicating thermostat "
             "(dry-contact / Tstat v%.2f)",
             this->thermostat_version_);
    return false;
  }
  if (std::isnan(temp) || temp < this->cooling_setpoint_min_ || temp > this->cooling_setpoint_max_) {
    ESP_LOGW(TAG, "Cooling setpoint %.1f out of range (%.0f-%.0f)", temp,
             this->cooling_setpoint_min_, this->cooling_setpoint_max_);
    return false;
  }
  uint16_t value = setpoint_tenths_from(temp, this->cooling_setpoint_);
  this->write_register(registers::COOLING_SETPOINT_WRITE, value);
  // Optimistic update uses the rounded value the thermostat will actually hold.
  this->cooling_setpoint_ = value / 10.0f;
  this->last_setpoint_write_ = millis();
  return true;
}

bool WaterFurnaceAurora::set_hvac_mode(HeatingMode mode) {
  if (!this->awl_thermostat()) {
    ESP_LOGW(TAG,
             "Ignoring HVAC mode write — no AWL communicating thermostat "
             "(dry-contact / Tstat v%.2f)",
             this->thermostat_version_);
    return false;
  }
  if (mode == HeatingMode::AUTO && this->is_hydrostat_profile()) {
    ESP_LOGW(TAG, "Ignoring Auto mode write — a HydroStat has Off, Heat, Cool and E-Heat");
    return false;
  }
  this->write_register(registers::HEATING_MODE_WRITE, static_cast<uint16_t>(mode));
  this->hvac_mode_ = mode;  // Optimistic update — prevents stale read-back during cooldown
  this->last_mode_write_ = millis();
  return true;
}

bool WaterFurnaceAurora::set_fan_mode(FanMode mode) {
  if (!this->awl_thermostat()) {
    ESP_LOGW(TAG,
             "Ignoring fan mode write — no AWL communicating thermostat "
             "(dry-contact / Tstat v%.2f)",
             this->thermostat_version_);
    return false;
  }
  if (this->is_hydrostat_profile()) {
    ESP_LOGW(TAG, "Ignoring fan mode write — a HydroStat has no fan setting");
    return false;
  }
  this->write_register(registers::FAN_MODE_WRITE, static_cast<uint16_t>(mode));
  this->fan_mode_ = mode;  // Optimistic update — prevents stale read-back during cooldown
  this->last_fan_write_ = millis();
  return true;
}

bool WaterFurnaceAurora::set_dhw_enabled(bool enabled) {
  // DHW registers use the same address for read and write (confirmed in Ruby gem dhw.rb).
  // Unlike thermostat setpoints which have split read/write addresses (e.g., 745/12619),
  // DHW enabled (400) and DHW setpoint (401) are read-write at the same address.
  this->write_register(registers::DHW_ENABLED, enabled ? 1 : 0);
  this->dhw_enabled_ = enabled;  // Optimistic update
  this->last_dhw_write_ = millis();
  return true;
}

bool WaterFurnaceAurora::set_dhw_setpoint(float temp) {
  if (temp < 100.0f || temp > 140.0f) {
    ESP_LOGW(TAG, "DHW setpoint %.1f out of range (100-140)", temp);
    return false;
  }
  // Same-address read/write — see set_dhw_enabled() comment.
  this->write_register(registers::DHW_SETPOINT, static_cast<uint16_t>(temp * 10));
  this->dhw_setpoint_ = temp;  // Optimistic update
  this->last_dhw_write_ = millis();
  return true;
}

bool WaterFurnaceAurora::set_blower_only_speed(uint8_t speed) {
  if (speed < 1 || speed > 12) { ESP_LOGW(TAG, "Blower speed %d out of range", speed); return false; }
  this->write_register(registers::BLOWER_ONLY_SPEED, speed);
  return true;
}

bool WaterFurnaceAurora::set_lo_compressor_speed(uint8_t speed) {
  if (speed < 1 || speed > 12) { ESP_LOGW(TAG, "Lo compressor speed %d out of range", speed); return false; }
  this->write_register(registers::LO_COMPRESSOR_ECM_SPEED, speed);
  return true;
}

bool WaterFurnaceAurora::set_hi_compressor_speed(uint8_t speed) {
  if (speed < 1 || speed > 12) { ESP_LOGW(TAG, "Hi compressor speed %d out of range", speed); return false; }
  this->write_register(registers::HI_COMPRESSOR_ECM_SPEED, speed);
  return true;
}

bool WaterFurnaceAurora::set_aux_heat_ecm_speed(uint8_t speed) {
  if (speed < 1 || speed > 12) { ESP_LOGW(TAG, "Aux heat speed %d out of range", speed); return false; }
  this->write_register(registers::AUX_HEAT_ECM_SPEED, speed);
  return true;
}

bool WaterFurnaceAurora::set_pump_speed(uint8_t speed) {
  if (speed < 1 || speed > 100) { ESP_LOGW(TAG, "Pump speed %d out of range", speed); return false; }
  this->write_register(registers::VS_PUMP_MANUAL, speed);
  return true;
}

bool WaterFurnaceAurora::set_pump_manual_control(bool enabled) {
  if (enabled) {
    // When enabling manual control, write the current pump speed.
    // If pump speed is cached, use it; otherwise default to 50%.
    const uint16_t *val = reg_find(this->register_cache_, registers::VS_PUMP_SPEED);
    uint16_t speed = (val && *val > 0 && *val <= 100) ? *val : 50;
    this->write_register(registers::VS_PUMP_MANUAL, speed);
  } else {
    // Write 0x7FFF to return to automatic control
    this->write_register(registers::VS_PUMP_MANUAL, 0x7FFF);
  }
  this->pump_manual_control_ = enabled;
  return true;
}

bool WaterFurnaceAurora::set_pump_min_speed(uint8_t speed) {
  if (speed < 1 || speed > 100) { ESP_LOGW(TAG, "Pump min speed %d out of range", speed); return false; }
  this->write_register(registers::VS_PUMP_MIN, speed);
  return true;
}

bool WaterFurnaceAurora::set_pump_max_speed(uint8_t speed) {
  if (speed < 1 || speed > 100) { ESP_LOGW(TAG, "Pump max speed %d out of range", speed); return false; }
  this->write_register(registers::VS_PUMP_MAX, speed);
  return true;
}

bool WaterFurnaceAurora::set_line_voltage_setting(uint16_t voltage) {
  if (voltage < 90 || voltage > 635) {
    ESP_LOGW(TAG, "Line voltage setting %d out of range (90-635)", voltage);
    return false;
  }
  this->write_register(registers::LINE_VOLTAGE_SETTING, voltage);
  return true;
}

bool WaterFurnaceAurora::set_fan_intermittent_on(uint8_t minutes) {
  if (!this->awl_thermostat()) {
    ESP_LOGW(TAG,
             "Ignoring fan intermittent on write — no AWL communicating thermostat "
             "(dry-contact / Tstat v%.2f)",
             this->thermostat_version_);
    return false;
  }
  if (minutes > 25 || (minutes % 5) != 0) {
    ESP_LOGW(TAG, "Fan on time %d invalid", minutes);
    return false;
  }
  this->write_register(registers::FAN_INTERMITTENT_ON_WRITE, minutes);
  return true;
}

bool WaterFurnaceAurora::set_fan_intermittent_off(uint8_t minutes) {
  if (!this->awl_thermostat()) {
    ESP_LOGW(TAG,
             "Ignoring fan intermittent off write — no AWL communicating thermostat "
             "(dry-contact / Tstat v%.2f)",
             this->thermostat_version_);
    return false;
  }
  if (minutes < 5 || minutes > 40 || (minutes % 5) != 0) {
    ESP_LOGW(TAG, "Fan off time %d invalid", minutes);
    return false;
  }
  this->write_register(registers::FAN_INTERMITTENT_OFF_WRITE, minutes);
  return true;
}

bool WaterFurnaceAurora::set_humidification_target(uint8_t percent) {
  if (!this->has_humidistat_targets()) {
    ESP_LOGW(TAG,
             "Ignoring humidification target write — humidistat targets unavailable "
             "(need AWL + humidifier/dehumidifier/VS)");
    return false;
  }
  if (percent < 15 || percent > 50) {
    ESP_LOGW(TAG, "Humidification target %d out of range (15-50)", percent);
    return false;
  }
  // Need current dehumidification target to build the combined register value
  uint16_t target_reg = (this->has_iz2_ && this->awl_communicating())
                            ? registers::IZ2_HUMIDISTAT_TARGETS
                            : registers::HUMIDISTAT_TARGETS;
  uint16_t write_reg = (this->has_iz2_ && this->awl_communicating())
                           ? registers::IZ2_HUMIDISTAT_TARGETS_WRITE
                           : registers::HUMIDISTAT_TARGETS;
  const uint16_t *current = reg_find(this->register_cache_, target_reg);
  uint8_t dehum_target = current ? (*current & 0xFF) : 50;
  this->write_register(write_reg, (percent << 8) | dehum_target);
  this->last_humidity_target_write_ = millis();
  return true;
}

bool WaterFurnaceAurora::set_dehumidification_target(uint8_t percent) {
  if (!this->has_humidistat_targets()) {
    ESP_LOGW(TAG,
             "Ignoring dehumidification target write — humidistat targets unavailable "
             "(need AWL + humidifier/dehumidifier/VS)");
    return false;
  }
  if (percent < 35 || percent > 65) {
    ESP_LOGW(TAG, "Dehumidification target %d out of range (35-65)", percent);
    return false;
  }
  uint16_t target_reg = (this->has_iz2_ && this->awl_communicating())
                            ? registers::IZ2_HUMIDISTAT_TARGETS
                            : registers::HUMIDISTAT_TARGETS;
  uint16_t write_reg = (this->has_iz2_ && this->awl_communicating())
                           ? registers::IZ2_HUMIDISTAT_TARGETS_WRITE
                           : registers::HUMIDISTAT_TARGETS;
  const uint16_t *current = reg_find(this->register_cache_, target_reg);
  uint8_t hum_target = current ? ((*current >> 8) & 0xFF) : 35;
  this->write_register(write_reg, (hum_target << 8) | percent);
  this->last_humidity_target_write_ = millis();
  return true;
}

bool WaterFurnaceAurora::set_humidifier_mode(bool auto_mode) {
  if (!this->has_humidistat_targets()) {
    ESP_LOGW(TAG,
             "Ignoring humidifier mode write — humidistat targets unavailable "
             "(need AWL + humidifier/dehumidifier/VS)");
    return false;
  }
  // Read current settings register to preserve other bits (like the Ruby gem does)
  uint16_t read_reg = (this->has_iz2_ && this->awl_communicating())
                          ? registers::IZ2_HUMIDISTAT_MODE
                          : registers::HUMIDISTAT_SETTINGS;
  uint16_t write_reg = (this->has_iz2_ && this->awl_communicating())
                           ? registers::IZ2_HUMIDISTAT_SETTINGS
                           : registers::HUMIDISTAT_SETTINGS;
  const uint16_t *current = reg_find(this->register_cache_, read_reg);
  if (!current) {
    ESP_LOGW(TAG, "Humidistat register %u not yet cached; writing with zeroed base "
                  "(other mode bits may be reset)", read_reg);
  }
  // Start with prior value, mask off humidifier auto bit (0x8000), preserve everything else
  uint16_t raw_value = current ? (*current & ~0x8000) : 0;
  if (auto_mode) raw_value |= 0x8000;
  ESP_LOGI(TAG, "Setting humidifier mode to %s (reg %d = 0x%04X)", auto_mode ? "Auto" : "Manual", write_reg, raw_value);
  this->write_register(write_reg, raw_value);
  this->humidifier_auto_ = auto_mode;
  return true;
}

bool WaterFurnaceAurora::set_dehumidifier_mode(bool auto_mode) {
  if (!this->has_humidistat_targets()) {
    ESP_LOGW(TAG,
             "Ignoring dehumidifier mode write — humidistat targets unavailable "
             "(need AWL + humidifier/dehumidifier/VS)");
    return false;
  }
  uint16_t read_reg = (this->has_iz2_ && this->awl_communicating())
                          ? registers::IZ2_HUMIDISTAT_MODE
                          : registers::HUMIDISTAT_SETTINGS;
  uint16_t write_reg = (this->has_iz2_ && this->awl_communicating())
                           ? registers::IZ2_HUMIDISTAT_SETTINGS
                           : registers::HUMIDISTAT_SETTINGS;
  const uint16_t *current = reg_find(this->register_cache_, read_reg);
  if (!current) {
    ESP_LOGW(TAG, "Humidistat register %u not yet cached; writing with zeroed base "
                  "(other mode bits may be reset)", read_reg);
  }
  // Start with prior value, mask off dehumidifier auto bit (0x4000), preserve everything else
  uint16_t raw_value = current ? (*current & ~0x4000) : 0;
  if (auto_mode) raw_value |= 0x4000;
  ESP_LOGI(TAG, "Setting dehumidifier mode to %s (reg %d = 0x%04X)", auto_mode ? "Auto" : "Manual", write_reg, raw_value);
  this->write_register(write_reg, raw_value);
  this->dehumidifier_auto_ = auto_mode;
  return true;
}

bool WaterFurnaceAurora::set_manual_operation(uint8_t mode, uint8_t compressor_speed,
                                               uint8_t blower_speed, bool aux_heat) {
  if (compressor_speed > 15) { ESP_LOGW(TAG, "Manual compressor speed %d out of range (0-15)", compressor_speed); return false; }
  if (blower_speed > 15 && blower_speed != 255) { ESP_LOGW(TAG, "Manual blower speed %d out of range (0-15 or 255=auto)", blower_speed); return false; }
  if (mode > 2) { ESP_LOGW(TAG, "Manual mode %d out of range (0=off, 1=heat, 2=cool)", mode); return false; }
  
  if (mode == 0) {
    return this->set_manual_operation_off();
  }
  
  // Build bitmask per Ruby gem abc_client.rb:307-332
  uint16_t value = 0;
  value |= (compressor_speed & 0x0F);
  value |= (blower_speed == 255) ? registers::MANUAL_BLOWER_WITH_COMPRESSOR
                                  : static_cast<uint16_t>((blower_speed & 0x0F) << 4);
  if (mode == 2) value |= registers::MANUAL_OPERATION_COOLING;
  if (aux_heat) value |= registers::MANUAL_OPERATION_AUX_HEAT;
  
  ESP_LOGI(TAG, "Setting manual operation: mode=%s compressor=%d blower=%s%s (reg 3002=0x%04X)",
           mode == 2 ? "cooling" : "heating", compressor_speed,
           blower_speed == 255 ? "auto" : "manual",
           aux_heat ? " +aux" : "", value);
  this->write_register(registers::MANUAL_OPERATION, value);
  return true;
}

bool WaterFurnaceAurora::set_manual_operation_off() {
  ESP_LOGI(TAG, "Turning off manual operation");
  this->write_register(registers::MANUAL_OPERATION, registers::MANUAL_OPERATION_OFF);
  return true;
}

bool WaterFurnaceAurora::set_test_mode(bool enabled) {
  ESP_LOGI(TAG, "%s test mode", enabled ? "Enabling" : "Disabling");
  this->write_register(registers::TEST_MODE, enabled ? 1 : 0);
  return true;
}

bool WaterFurnaceAurora::set_cooling_airflow_adjustment(int16_t value) {
  if (value < -10 || value > 10) { ESP_LOGW(TAG, "Cooling airflow adjustment out of range: %d", value); return false; }
  // NEGATABLE encoding: negative values stored as 0x10000 + value (two's complement)
  uint16_t raw = static_cast<uint16_t>(value);
  ESP_LOGD(TAG, "Setting cooling airflow adjustment to %d (raw 0x%04X)", value, raw);
  this->write_register(registers::COOLING_AIRFLOW_ADJUSTMENT, raw);
  return true;
}

bool WaterFurnaceAurora::set_loop_pressure_trip(float value) {
  if (value < 0.0f || value > 100.0f) { ESP_LOGW(TAG, "Loop pressure trip out of range: %.1f", value); return false; }
  // Register stores value * 10 (inverse of TO_TENTHS)
  uint16_t raw = static_cast<uint16_t>(value * 10);
  ESP_LOGD(TAG, "Setting loop pressure trip to %.1f psi (raw %d)", value, raw);
  this->write_register(registers::LOOP_PRESSURE_TRIP, raw);
  return true;
}

bool WaterFurnaceAurora::clear_fault_history() {
  ESP_LOGI(TAG, "Clearing fault history");
  this->write_register(registers::CLEAR_FAULT_HISTORY, registers::CLEAR_FAULT_MAGIC);
  // Refresh the summary once the Clear write drains instead of waiting for the
  // next slow-tier poll (up to 5 minutes). The read after a Clear gets a fresh
  // retry budget, even if a retry was already in flight.
  this->fault_history_refresh_ = true;
  this->fault_history_retries_ = 0;
  return true;
}

// IZ2 Zone controls
bool WaterFurnaceAurora::set_zone_heating_setpoint(uint8_t zone_number, float temp) {
  if (!this->validate_zone_number(zone_number)) return false;
  if (std::isnan(temp) || temp < 40.0f || temp > 90.0f) { ESP_LOGW(TAG, "Zone heating SP out of range"); return false; }
  uint16_t reg = registers::IZ2_HEAT_SP_WRITE_BASE + ((zone_number - 1) * 9);
  uint16_t value = setpoint_tenths_whole_f(temp);
  this->write_register(reg, value);
  // Optimistic update uses the rounded value the hardware will actually hold.
  this->iz2_zones_[zone_number - 1].heating_setpoint = value / 10.0f;
  this->last_setpoint_write_ = millis();
  return true;
}

bool WaterFurnaceAurora::set_zone_cooling_setpoint(uint8_t zone_number, float temp) {
  if (!this->validate_zone_number(zone_number)) return false;
  if (std::isnan(temp) || temp < 54.0f || temp > 99.0f) { ESP_LOGW(TAG, "Zone cooling SP out of range"); return false; }
  uint16_t reg = registers::IZ2_COOL_SP_WRITE_BASE + ((zone_number - 1) * 9);
  uint16_t value = setpoint_tenths_whole_f(temp);
  this->write_register(reg, value);
  // Optimistic update uses the rounded value the hardware will actually hold.
  this->iz2_zones_[zone_number - 1].cooling_setpoint = value / 10.0f;
  this->last_setpoint_write_ = millis();
  return true;
}

bool WaterFurnaceAurora::set_zone_hvac_mode(uint8_t zone_number, HeatingMode mode) {
  if (!this->validate_zone_number(zone_number)) return false;
  uint16_t reg = registers::IZ2_MODE_WRITE_BASE + ((zone_number - 1) * 9);
  this->write_register(reg, static_cast<uint16_t>(mode));
  this->last_mode_write_ = millis();
  return true;
}

bool WaterFurnaceAurora::set_zone_fan_mode(uint8_t zone_number, FanMode mode) {
  if (!this->validate_zone_number(zone_number)) return false;
  uint16_t reg = registers::IZ2_FAN_MODE_WRITE_BASE + ((zone_number - 1) * 9);
  this->write_register(reg, static_cast<uint16_t>(mode));
  this->iz2_zones_[zone_number - 1].target_fan_mode = mode;  // Optimistic update
  this->last_fan_write_ = millis();
  return true;
}

bool WaterFurnaceAurora::set_zone_fan_intermittent_on(uint8_t zone_number, uint8_t minutes) {
  if (!this->validate_zone_number(zone_number)) return false;
  if (minutes > 25 || (minutes % 5) != 0) { ESP_LOGW(TAG, "Fan on time invalid"); return false; }
  uint16_t reg = registers::IZ2_FAN_ON_WRITE_BASE + ((zone_number - 1) * 9);
  this->write_register(reg, minutes);
  return true;
}

bool WaterFurnaceAurora::set_zone_fan_intermittent_off(uint8_t zone_number, uint8_t minutes) {
  if (!this->validate_zone_number(zone_number)) return false;
  if (minutes < 5 || minutes > 40 || (minutes % 5) != 0) { ESP_LOGW(TAG, "Fan off time invalid"); return false; }
  uint16_t reg = registers::IZ2_FAN_OFF_WRITE_BASE + ((zone_number - 1) * 9);
  this->write_register(reg, minutes);
  return true;
}

// ============================================================================
// Derived Sensors
// ============================================================================

constexpr float BTU_PER_WATT_HOUR = 3.412f;

void WaterFurnaceAurora::publish_derived_sensors(const RegisterMap &regs) {
  // Water delta-T
  if (this->water_delta_t_sensor_ != nullptr) {
    const uint16_t *val_lw = reg_find(regs, registers::LEAVING_WATER);
    const uint16_t *val_ew = reg_find(regs, registers::ENTERING_WATER);
    if (val_lw && val_ew) {
      // Absolute value: in heating EWT > LWT (heat extracted), in cooling LWT > EWT
      this->water_delta_t_sensor_->publish_state(std::abs(to_signed_tenths(*val_lw) - to_signed_tenths(*val_ew)));
    }
  }
  
  // COP = useful heat output / electrical energy input
  //
  // The Aurora register names are from the ground loop's perspective:
  //   HEAT_OF_EXTRACTION = heat extracted FROM the ground (non-zero in heating)
  //   HEAT_OF_REJECTION  = heat rejected  TO  the ground (non-zero in cooling)
  //
  // Thermodynamics (energy conservation: Q_hot = Q_cold + W):
  //   Heating COP = Q_to_house   / W = (Q_from_ground + W) / W
  //   Cooling COP = Q_from_house / W = (Q_to_ground   - W) / W
  if (this->cop_sensor_ != nullptr) {
    bool compressor_running = (this->system_outputs_ & (OUTPUT_CC | OUTPUT_CC2)) != 0;
    if (compressor_running) {
      const uint16_t *tw_h = reg_find(regs, registers::TOTAL_WATTS);
      const uint16_t *tw_l = reg_find(regs, registers::TOTAL_WATTS + 1);
      if (tw_h && tw_l) {
        uint32_t total_watts = to_uint32(*tw_h, *tw_l);
        if (total_watts > 0) {
          bool cooling = (this->system_outputs_ & OUTPUT_RV) != 0;
          // Heating → ground-side heat is EXTRACTION; Cooling → ground-side heat is REJECTION.
          // When water_temps_swapped_, the ABC board's delta-T sign is inverted, so the
          // heat value lands in the opposite register — swap which one we read.
          bool swap = this->water_temps_swapped_;
          uint16_t heat_reg = (cooling != swap) ? registers::HEAT_OF_REJECTION : registers::HEAT_OF_EXTRACTION;
          const uint16_t *heat_h = reg_find(regs, heat_reg);
          const uint16_t *heat_l = reg_find(regs, heat_reg + 1);
          if (heat_h && heat_l) {
            float ground_btu = static_cast<float>(std::abs(to_int32(*heat_h, *heat_l)));
            float watts_btu = static_cast<float>(total_watts) * BTU_PER_WATT_HOUR;
            // Heating: useful output = ground heat + compressor work
            // Cooling: useful output = ground heat - compressor work
            float useful_btu = cooling ? (ground_btu - watts_btu) : (ground_btu + watts_btu);
            if (useful_btu > 0.0f) {
              float cop = useful_btu / watts_btu;
              if (cop >= 0.5f && cop <= 15.0f) {
                this->cop_sensor_->publish_state(cop);
              } else {
                ESP_LOGD(TAG, "COP %.2f outside plausible range [0.5, 15.0], skipping publish "
                              "(ground_btu=%.0f, watts_btu=%.0f, cooling=%d)", cop,
                              ground_btu, watts_btu, cooling);
              }
            }
          } else {
            ESP_LOGD(TAG, "COP: heat register %u not found in poll results (may appear during startup)", heat_reg);
          }
        }
      } else {
        ESP_LOGD(TAG, "COP: TOTAL_WATTS register not found in poll results (may appear during startup)");
      }
    } else {
      this->cop_sensor_->publish_state(0.0f);
    }
  }
  
  // Approach temperature — condenser approach, only meaningful when compressor is running.
  // In cooling: condenser is water-side HX → approach = sat_cond - EWT
  // In heating: condenser is indoor air coil → approach = sat_cond - leaving_air (reg 900)
  //   Leaving air requires AWL AXB; on non-AXB systems, heating approach is NAN.
  if (this->approach_temperature_sensor_ != nullptr) {
    bool compressor_on = (this->system_outputs_ & (OUTPUT_CC | OUTPUT_CC2)) != 0;
    if (compressor_on) {
      const uint16_t *val_sc = reg_find(regs, registers::SATURATED_CONDENSER_TEMP);
      if (val_sc) {
        float sat_cond = to_signed_tenths(*val_sc);
        bool cooling = (this->system_outputs_ & OUTPUT_RV) != 0;
        if (cooling) {
          // When water_temps_swapped_, actual EWT is in the LEAVING_WATER register
          uint16_t ewt_reg = this->water_temps_swapped_ ? registers::LEAVING_WATER : registers::ENTERING_WATER;
          const uint16_t *val_ew = reg_find(regs, ewt_reg);
          if (val_ew)
            this->approach_temperature_sensor_->publish_state(sat_cond - to_signed_tenths(*val_ew));
        } else {
          // Heating: condenser is air-side, use leaving air temp (register 900, requires AXB)
          const uint16_t *val_la = reg_find(regs, registers::LEAVING_AIR);
          if (val_la)
            this->approach_temperature_sensor_->publish_state(sat_cond - to_signed_tenths(*val_la));
          else if (sensor_value_changed_(this->approach_temperature_sensor_, NAN))
            this->approach_temperature_sensor_->publish_state(NAN);  // No AXB, no supply air
        }
      }
    } else if (sensor_value_changed_(this->approach_temperature_sensor_, NAN)) {
      this->approach_temperature_sensor_->publish_state(NAN);
    }
  }
}

// ============================================================================
// Dealer Information (gap 19) — one-shot read via func 0x41
// ============================================================================

void WaterFurnaceAurora::start_dealer_info_read_() {
  ESP_LOGD(TAG, "Reading dealer information (registers %d-%d)",
           registers::DEALER_INFO_START,
           registers::DEALER_INFO_START + registers::DEALER_INFO_COUNT - 1);
  // Use func 0x41 (read contiguous ranges) — consistent with Ruby gem's
  // read_multiple_holding_registers which dispatches Range args to func 0x41.
  auto frame = protocol::build_read_ranges_request(
      this->address_, {{registers::DEALER_INFO_START, registers::DEALER_INFO_COUNT}});

  // Build expected address list
  static uint16_t dealer_addrs[registers::DEALER_INFO_COUNT];
  static bool dealer_addrs_init = false;
  if (!dealer_addrs_init) {
    for (uint16_t i = 0; i < registers::DEALER_INFO_COUNT; i++) {
      dealer_addrs[i] = registers::DEALER_INFO_START + i;
    }
    dealer_addrs_init = true;
  }

  this->send_request_(frame, PendingRequest::POLL_DEALER_INFO,
                      dealer_addrs, registers::DEALER_INFO_COUNT);
}

void WaterFurnaceAurora::process_dealer_info_response_(const protocol::ParsedResponse &resp) {
  // Extract multi-register strings from response.
  // Each string field starts at a known register and spans N registers.
  struct DealerField {
    uint16_t start;
    uint16_t count;
    text_sensor::TextSensor *sensor;
    std::string *cached;
  };
  DealerField fields[] = {
    {registers::DEALER_NAME, 13, this->dealer_name_sensor_, &this->cached_dealer_name_},
    {registers::DEALER_PHONE, 8, this->dealer_phone_sensor_, &this->cached_dealer_phone_},
    {registers::DEALER_ADDRESS1, 13, this->dealer_address_1_sensor_, &this->cached_dealer_address_1_},
    {registers::DEALER_ADDRESS2, 13, this->dealer_address_2_sensor_, &this->cached_dealer_address_2_},
    {registers::DEALER_EMAIL, 13, this->dealer_email_sensor_, &this->cached_dealer_email_},
    {registers::DEALER_WEBSITE, 13, this->dealer_website_sensor_, &this->cached_dealer_website_},
  };

  for (auto &field : fields) {
    if (field.sensor == nullptr) continue;
    // Collect consecutive register values into a stack buffer
    uint16_t buf[13];  // Max field length
    size_t buf_count = 0;
    for (uint16_t i = 0; i < field.count && i < 13; i++) {
      // Search response registers for this address
      for (const auto &rv : resp.registers) {
        if (rv.address == field.start + i) {
          buf[buf_count++] = rv.value;
          break;
        }
      }
    }
    if (buf_count > 0) {
      std::string str = registers_to_string(buf, buf_count);
      this->publish_text_if_changed(field.sensor, *field.cached, str);
    }
  }

  this->dealer_info_read_ = true;
  ESP_LOGD(TAG, "Dealer info read complete");
  this->transition_(State::IDLE);
}

// ============================================================================
// HA API Custom Services
// ============================================================================

#ifdef USE_API_CUSTOM_SERVICES

void WaterFurnaceAurora::on_write_register_service_(int32_t address, int32_t value) {
  if (address < 0 || address > 65535 || value < 0 || value > 65535) {
    ESP_LOGW(TAG, "API write_register: invalid args address=%d value=%d",
             static_cast<int>(address), static_cast<int>(value));
    return;
  }
  ESP_LOGI(TAG, "API write_register: address=%d value=%d",
           static_cast<int>(address), static_cast<int>(value));
  this->write_register(static_cast<uint16_t>(address),
                       static_cast<uint16_t>(value));
}

#endif  // USE_API_CUSTOM_SERVICES

}  // namespace waterfurnace_aurora
}  // namespace esphome
