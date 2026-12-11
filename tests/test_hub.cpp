#include "catch_amalgamated.hpp"
#include "waterfurnace_aurora.h"
#include "number/aurora_number.h"
#include <set>

using namespace esphome;
using namespace esphome::waterfurnace_aurora;

// Test accessor: exposes protected state-machine helpers for focused timeout tests.
struct TestableHub : public WaterFurnaceAurora {
  void force_fault_history_read() { this->start_fault_history_read_(); }
  void set_state_waiting_response() { this->state_ = State::WAITING_RESPONSE; }
  void set_tx_complete_time(uint32_t t) { this->tx_complete_time_ = t; }
  PendingRequest get_pending_request() const { return this->pending_request_; }
  State get_state() const { return this->state_; }
  bool get_dealer_info_read() const { return this->dealer_info_read_; }
  size_t get_response_frame_len() const { return this->response_frame_len_; }
  size_t pending_writes() const { return this->pending_writes_len_; }
  std::pair<uint16_t, uint16_t> pending_write(size_t i) const {
    return this->pending_writes_[i];
  }
  void inject_register(uint16_t addr, uint16_t value) {
    reg_insert(this->register_cache_, addr, value);
  }
  void publish_humidity(const RegisterMap &regs) {
    this->publish_humidity_control_sensors_(regs);
  }
  bool detect_unready(const RegisterMap &regs) const {
    return this->detect_looks_unready_(regs);
  }
  void set_setup_retry_count(uint8_t value) { this->setup_retry_count_ = value; }
  bool ecm_blower() const { return this->is_ecm_blower(); }
  bool vs_pump() const { return this->is_vs_pump(); }
  bool awl_axb_controls() const { return this->awl_axb(); }
  bool hydrostat_profile() const { return this->is_hydrostat_profile(); }
  bool auto_mode_supported() const { return this->supports_auto_mode(); }
  bool fan_modes_supported() const { return this->supports_fan_modes(); }
  void set_needs_redetect(bool value) { this->needs_redetect_ = value; }
  void force_finish_setup() { this->finish_setup_(); }
  bool fault_refresh() const { return this->fault_history_refresh_; }
  void set_cached_setpoints(float heat, float cool) {
    this->heating_setpoint_ = heat;
    this->cooling_setpoint_ = cool;
  }
  uint8_t fault_retries() const { return this->fault_history_retries_; }
  static constexpr uint8_t max_fault_retries() { return MAX_FAULT_HISTORY_RETRIES; }
  void set_poll_tier_counter(uint8_t value) { this->poll_tier_counter_ = value; }
  void force_finish_poll_cycle() { this->finish_poll_cycle_(); }
  void drain_pending_writes() { this->pending_writes_len_ = 0; }
};

// Helper kept for call-site readability after a send.
// send_request_common_() now completes TX synchronously (write + flush + DE/RE
// release) and enters WAITING_RESPONSE immediately, so there is no TX_PENDING
// drain step. We still nudge the test clock and pump loop() once so existing
// sequences stay deterministic.
static void complete_tx(WaterFurnaceAurora &hub, uint32_t current_ms) {
  set_millis(current_ms + 1);
  hub.loop();  // already WAITING_RESPONSE — may collect any already-queued RX
}

static void drive_setup(WaterFurnaceAurora &hub);
static void drive_setup_thermostat(WaterFurnaceAurora &hub, uint16_t installed_val,
                                   uint16_t version_raw, bool humidifier = false);

// Helper: build a valid func 0x42 response frame from address-value pairs
static std::vector<uint8_t> make_response_42(const std::vector<std::pair<uint16_t, uint16_t>> &regs) {
  std::vector<uint8_t> frame;
  frame.push_back(0x01);  // slave
  frame.push_back(0x42);  // func
  frame.push_back(static_cast<uint8_t>(regs.size() * 2));  // byte count
  for (const auto &r : regs) {
    frame.push_back(r.second >> 8);
    frame.push_back(r.second & 0xFF);
  }
  uint16_t crc = protocol::crc16(frame.data(), frame.size());
  frame.push_back(crc & 0xFF);
  frame.push_back(crc >> 8);
  return frame;
}

// Helper: build a valid func 0x41 response frame from address-value pairs.
// func 0x41 reads contiguous register ranges; the byte count is reg_count * 2.
static std::vector<uint8_t> make_response_41(const std::vector<std::pair<uint16_t, uint16_t>> &regs) {
  std::vector<uint8_t> frame;
  frame.push_back(0x01);  // slave
  frame.push_back(0x41);  // func
  frame.push_back(static_cast<uint8_t>(regs.size() * 2));  // byte count
  for (const auto &r : regs) {
    frame.push_back(r.second >> 8);
    frame.push_back(r.second & 0xFF);
  }
  uint16_t crc = protocol::crc16(frame.data(), frame.size());
  frame.push_back(crc & 0xFF);
  frame.push_back(crc >> 8);
  return frame;
}

// Helper: build a valid func 0x03 response frame from raw values
static std::vector<uint8_t> make_response_03(const std::vector<uint16_t> &values) {
  std::vector<uint8_t> frame;
  frame.push_back(0x01);  // slave
  frame.push_back(0x03);  // func
  frame.push_back(static_cast<uint8_t>(values.size() * 2));  // byte count
  for (auto v : values) {
    frame.push_back(v >> 8);
    frame.push_back(v & 0xFF);
  }
  uint16_t crc = protocol::crc16(frame.data(), frame.size());
  frame.push_back(crc & 0xFF);
  frame.push_back(crc >> 8);
  return frame;
}

// ============================================================================
// Write Queue
// ============================================================================

TEST_CASE("Write queue", "[hub][write]") {
  WaterFurnaceAurora hub;
  // AWL + humidifier so range-validation sections exercise post-capability checks
  set_millis(0);
  drive_setup_thermostat(hub, 1, 300, true);
  set_millis(1000);

  SECTION("write_register queues a single write") {
    hub.write_register(100, 200);
    // We can't directly inspect pending_writes_ (protected), but we can
    // verify the control methods queue writes correctly via return value
  }

  SECTION("set_heating_setpoint validates range") {
    REQUIRE_FALSE(hub.set_heating_setpoint(30.0f));   // Too low
    REQUIRE_FALSE(hub.set_heating_setpoint(100.0f));  // Too high
    REQUIRE(hub.set_heating_setpoint(70.0f));          // Valid
  }

  SECTION("set_cooling_setpoint validates range") {
    REQUIRE_FALSE(hub.set_cooling_setpoint(50.0f));   // Too low
    REQUIRE_FALSE(hub.set_cooling_setpoint(100.0f));  // Too high
    REQUIRE(hub.set_cooling_setpoint(75.0f));          // Valid
  }

  SECTION("set_dhw_setpoint validates range") {
    REQUIRE_FALSE(hub.set_dhw_setpoint(90.0f));   // Too low
    REQUIRE_FALSE(hub.set_dhw_setpoint(150.0f));  // Too high
    REQUIRE(hub.set_dhw_setpoint(120.0f));         // Valid
  }

  SECTION("set_blower_only_speed validates range") {
    REQUIRE_FALSE(hub.set_blower_only_speed(0));   // Too low
    REQUIRE_FALSE(hub.set_blower_only_speed(13));  // Too high
    REQUIRE(hub.set_blower_only_speed(6));          // Valid
  }

  SECTION("set_pump_speed validates range") {
    REQUIRE_FALSE(hub.set_pump_speed(0));    // Too low
    REQUIRE_FALSE(hub.set_pump_speed(101));  // Too high
    REQUIRE(hub.set_pump_speed(50));          // Valid
  }

  SECTION("set_fan_intermittent_on validates multiples of 5") {
    REQUIRE_FALSE(hub.set_fan_intermittent_on(3));   // Not multiple of 5
    REQUIRE_FALSE(hub.set_fan_intermittent_on(30));  // Too high
    REQUIRE(hub.set_fan_intermittent_on(0));           // Valid
    REQUIRE(hub.set_fan_intermittent_on(15));          // Valid
  }

  SECTION("set_fan_intermittent_off validates multiples of 5") {
    REQUIRE_FALSE(hub.set_fan_intermittent_off(0));   // Too low
    REQUIRE_FALSE(hub.set_fan_intermittent_off(3));   // Not multiple of 5
    REQUIRE_FALSE(hub.set_fan_intermittent_off(45));  // Too high
    REQUIRE(hub.set_fan_intermittent_off(20));         // Valid
  }

  SECTION("set_pump_manual_control queues correct writes") {
    REQUIRE(hub.set_pump_manual_control(true));   // enables manual
    REQUIRE(hub.set_pump_manual_control(false));  // disables manual (writes 0x7FFF)
  }

  SECTION("set_line_voltage_setting validates range") {
    REQUIRE_FALSE(hub.set_line_voltage_setting(89));    // Too low
    REQUIRE_FALSE(hub.set_line_voltage_setting(636));   // Too high
    REQUIRE(hub.set_line_voltage_setting(90));            // Min valid
    REQUIRE(hub.set_line_voltage_setting(635));           // Max valid
    REQUIRE(hub.set_line_voltage_setting(240));           // Typical US
  }

  SECTION("set_humidification_target validates range") {
    REQUIRE_FALSE(hub.set_humidification_target(10));  // Too low
    REQUIRE_FALSE(hub.set_humidification_target(55));  // Too high
    REQUIRE(hub.set_humidification_target(35));         // Valid
  }

  SECTION("set_dehumidification_target validates range") {
    REQUIRE_FALSE(hub.set_dehumidification_target(30));  // Too low
    REQUIRE_FALSE(hub.set_dehumidification_target(70));  // Too high
    REQUIRE(hub.set_dehumidification_target(50));         // Valid
  }

  SECTION("set_hvac_mode succeeds when AWL") {
    REQUIRE(hub.set_hvac_mode(HeatingMode::HEAT));
    REQUIRE(hub.set_hvac_mode(HeatingMode::COOL));
    REQUIRE(hub.set_hvac_mode(HeatingMode::OFF));
  }

  SECTION("set_fan_mode succeeds when AWL") {
    REQUIRE(hub.set_fan_mode(FanMode::AUTO));
    REQUIRE(hub.set_fan_mode(FanMode::CONTINUOUS));
  }

  SECTION("clear_fault_history succeeds") {
    REQUIRE(hub.clear_fault_history());
  }
}

// ============================================================================
// IZ2 Zone Validation
// ============================================================================

TEST_CASE("IZ2 zone validation", "[hub][iz2]") {
  WaterFurnaceAurora hub;
  set_millis(1000);

  SECTION("zone 0 is invalid") {
    REQUIRE_FALSE(hub.set_zone_heating_setpoint(0, 70.0f));
  }

  SECTION("zone 7 is invalid") {
    REQUIRE_FALSE(hub.set_zone_cooling_setpoint(7, 75.0f));
  }

  SECTION("zone 1-6 with valid setpoints succeed") {
    for (uint8_t z = 1; z <= 6; z++) {
      REQUIRE(hub.set_zone_heating_setpoint(z, 70.0f));
      REQUIRE(hub.set_zone_cooling_setpoint(z, 75.0f));
    }
  }

  SECTION("zone setpoint range validation") {
    REQUIRE_FALSE(hub.set_zone_heating_setpoint(1, 30.0f));   // Too low
    REQUIRE_FALSE(hub.set_zone_heating_setpoint(1, 95.0f));   // Too high
    REQUIRE_FALSE(hub.set_zone_cooling_setpoint(1, 50.0f));   // Too low
    REQUIRE_FALSE(hub.set_zone_cooling_setpoint(1, 100.0f));  // Too high
  }

  SECTION("zone mode and fan always succeed for valid zones") {
    REQUIRE(hub.set_zone_hvac_mode(1, HeatingMode::HEAT));
    REQUIRE(hub.set_zone_fan_mode(2, FanMode::CONTINUOUS));
  }

  SECTION("set_zone_fan_mode optimistically updates zone data") {
    // Default should be AUTO
    REQUIRE(hub.get_zone_data(1).target_fan_mode == FanMode::AUTO);

    REQUIRE(hub.set_zone_fan_mode(1, FanMode::CONTINUOUS));
    REQUIRE(hub.get_zone_data(1).target_fan_mode == FanMode::CONTINUOUS);

    REQUIRE(hub.set_zone_fan_mode(1, FanMode::INTERMITTENT));
    REQUIRE(hub.get_zone_data(1).target_fan_mode == FanMode::INTERMITTENT);

    REQUIRE(hub.set_zone_fan_mode(1, FanMode::AUTO));
    REQUIRE(hub.get_zone_data(1).target_fan_mode == FanMode::AUTO);

    // Verify it works for different zones independently
    REQUIRE(hub.set_zone_fan_mode(2, FanMode::INTERMITTENT));
    REQUIRE(hub.get_zone_data(2).target_fan_mode == FanMode::INTERMITTENT);
    REQUIRE(hub.get_zone_data(1).target_fan_mode == FanMode::AUTO);  // zone 1 unchanged
  }

  SECTION("zone fan timing validates") {
    REQUIRE(hub.set_zone_fan_intermittent_on(1, 10));
    REQUIRE_FALSE(hub.set_zone_fan_intermittent_on(1, 7));  // Not mult of 5
    REQUIRE(hub.set_zone_fan_intermittent_off(1, 15));
    REQUIRE_FALSE(hub.set_zone_fan_intermittent_off(1, 0)); // Too low
  }
}

// ============================================================================
// Setup Failure & Re-Detection (Issue 17)
// ============================================================================

TEST_CASE("Setup failure and re-detection", "[hub][state][redetect]") {
  WaterFurnaceAurora hub;
  
  // Create a minimal sensor to verify normal operation restoration
  sensor::Sensor entering_water;
  hub.set_entering_water_temperature_sensor(&entering_water);
  
  set_millis(0);
  hub.setup();

  SECTION("setup timeout after MAX_SETUP_RETRIES sets needs_redetect") {
    // Loop through 5 timeout cycles
    for (int i = 0; i < 5; i++) {
      hub.loop();                  // sends ID request → WAITING_RESPONSE
      hub.mock_get_transmitted();  // drain tx
      complete_tx(hub, millis());  // WAITING_RESPONSE
      
      // Advance past timeout
      set_millis(millis() + 2100);
      hub.loop();  // handle_timeout_() -> increments retry count -> ERROR_BACKOFF
      
      if (i < 4) {
        // Advance past backoff to start next retry
        set_millis(millis() + 5000);
        hub.loop();  // exits ERROR_BACKOFF -> SETUP_READ_ID
      }
    }
    
    // On the 5th timeout (now), finish_setup_() is called with defaults
    REQUIRE(hub.is_setup_complete());
    REQUIRE(hub.needs_redetect());
    REQUIRE_FALSE(hub.get_axb_status()); // Default is false
  }

  SECTION("first successful poll after failed setup triggers re-detection") {
    // 1. Force state to failed setup
    // We can't easily drive the loop 5 times in a sub-section without copy-paste,
    // so we'll simulate the end state by using the public API where possible,
    // but here we really need to just drive it.
    for (int i = 0; i < 5; i++) {
      hub.loop(); hub.mock_get_transmitted(); complete_tx(hub, millis());
      set_millis(millis() + 2100); hub.loop();
      if (i < 4) { set_millis(millis() + 5000); hub.loop(); }
    }
    REQUIRE(hub.needs_redetect());

    // 2. Trigger a poll cycle
    set_millis(millis() + 100);
    hub.update(); // builds minimal fast-tier address list
    auto tx = hub.mock_get_transmitted();
    REQUIRE(tx.size() > 0);
    complete_tx(hub, millis());

    // 3. Feed a valid 0x42 response
    // Response just needs to correspond to the requested registers.
    // Since detection failed, it's the minimal set.
    size_t num_regs = (tx.size() - 4) / 2;
    std::vector<std::pair<uint16_t, uint16_t>> resp_vals;
    for (size_t i = 0; i < num_regs; i++) {
      uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
      resp_vals.emplace_back(addr, 0); // Value doesn't matter much for triggering re-detect
    }
    hub.mock_receive(make_response_42(resp_vals));

    // 4. Process response -> trigger re-detect
    set_millis(millis() + 50);
    hub.loop(); 
    
    // Should have transitioned back to setup
    REQUIRE_FALSE(hub.is_setup_complete());
    REQUIRE_FALSE(hub.needs_redetect()); // Flag cleared
    
    // Next loop should send ID request
    hub.loop();
    tx = hub.mock_get_transmitted();
    REQUIRE(tx.size() > 0);
    REQUIRE(tx[1] == 0x03); // func 0x03 ID request
  }
}

// ============================================================================
// Setup Callbacks
// ============================================================================

TEST_CASE("Setup callbacks", "[hub][setup]") {
  WaterFurnaceAurora hub;

  SECTION("callback fires immediately if setup already complete") {
    // Force setup_complete by calling finish through the public path isn't
    // possible without UART, so we test register_setup_callback when not complete
    bool called = false;
    hub.register_setup_callback([&called]() { called = true; });
    // setup is not complete yet, so callback should NOT have fired
    REQUIRE_FALSE(called);
  }

  SECTION("register_listener stores callback") {
    int count = 0;
    hub.register_listener([&count]() { count++; });
    // The callback is stored but won't fire until publish_all_sensors_ runs
    REQUIRE(count == 0);
  }
}

// ============================================================================
// State Machine Initial State
// ============================================================================

TEST_CASE("Initial state", "[hub][state]") {
  WaterFurnaceAurora hub;

  SECTION("setup_complete is false initially") {
    REQUIRE_FALSE(hub.is_setup_complete());
  }

  SECTION("default getters return sane values") {
    REQUIRE(std::isnan(hub.get_ambient_temperature()));
    REQUIRE(std::isnan(hub.get_heating_setpoint()));
    REQUIRE(std::isnan(hub.get_cooling_setpoint()));
    REQUIRE(hub.get_hvac_mode() == HeatingMode::OFF);
    REQUIRE(hub.get_fan_mode() == FanMode::AUTO);
    REQUIRE_FALSE(hub.is_dhw_enabled());
    REQUIRE(std::isnan(hub.get_dhw_setpoint()));
    REQUIRE(std::isnan(hub.get_dhw_temperature()));
    REQUIRE(hub.get_system_outputs() == 0);
    REQUIRE(hub.get_axb_outputs() == 0);
    REQUIRE_FALSE(hub.is_locked_out());
    REQUIRE_FALSE(hub.has_iz2());
    REQUIRE(hub.get_num_iz2_zones() == 0);
  }

  SECTION("update does nothing before setup completes") {
    set_millis(10000);
    // This should not crash or change state
    hub.update();
    REQUIRE_FALSE(hub.is_setup_complete());
  }
}

// ============================================================================
// Connected Sensor
// ============================================================================

TEST_CASE("Connected sensor", "[hub][connectivity]") {
  WaterFurnaceAurora hub;
  binary_sensor::BinarySensor connected;
  hub.set_connected_sensor(&connected);

  SECTION("starts disconnected after setup") {
    set_millis(0);
    hub.setup();
    // update_connected_(false) is a no-op when connected_ already == false,
    // so the sensor doesn't get an initial publish.  After a successful
    // response (connected_ transitions true→false later), it would publish.
    REQUIRE_FALSE(connected.has_state_);
  }

  SECTION("publishes true after successful comms then false on timeout") {
    set_millis(0);
    hub.setup();
    REQUIRE_FALSE(connected.has_state_);

    // Simulate the hub marking connected after a successful response
    // by driving a minimal setup flow.
    hub.loop();  // sends setup ID request → WAITING_RESPONSE
    auto tx = hub.mock_get_transmitted();
    REQUIRE(tx.size() > 0);

    complete_tx(hub, 0);

    // Feed a valid ID response (18 regs of spaces)
    std::vector<uint16_t> id_vals(18, 0x2020);
    hub.mock_receive(make_response_03(id_vals));
    set_millis(30);
    hub.loop();  // process response → update_connected_(true)

    REQUIRE(connected.has_state_);
    REQUIRE(connected.state == true);
  }
}

// ============================================================================
// State Machine: setup() flow
// ============================================================================

TEST_CASE("setup() is non-blocking", "[hub][state]") {
  WaterFurnaceAurora hub;
  set_millis(0);

  hub.setup();
  // After setup(), the hub should be in SETUP_READ_ID state
  // and setup should NOT be complete (non-blocking)
  REQUIRE_FALSE(hub.is_setup_complete());
}

// RS-485 turnaround: DE/RE must be released in the same send path as flush(),
// before returning to loop(). A deferred release loses the head of fast ABC
// replies (device-ID 0x03).
TEST_CASE("RS-485 turnaround releases flow-control pin synchronously", "[hub][state][rs485]") {
  WaterFurnaceAurora hub;
  GPIOPin flow_pin;
  hub.set_flow_control_pin(&flow_pin);
  set_millis(0);

  hub.setup();
  hub.loop();  // sends ID request; TX + pin release happen inside send path

  REQUIRE(hub.mock_get_transmitted().size() > 0);
  REQUIRE_FALSE(flow_pin.state_);  // listening (RX) before next loop() tick
}

// Leading noise before the slave address must be discarded so expected_frame_size()
// does not latch onto a false header.
TEST_CASE("RS-485 resync drops leading noise before slave address", "[hub][state][rs485]") {
  WaterFurnaceAurora hub;
  set_millis(0);
  hub.setup();
  hub.loop();  // ID request → WAITING_RESPONSE
  hub.mock_get_transmitted();
  complete_tx(hub, 0);

  std::vector<uint16_t> id_values(18, 0x2020);
  auto id_resp = make_response_03(id_values);
  // Glitch prefix, then a valid frame starting at address 0x01
  std::vector<uint8_t> noisy = {0xFF, 0x00, 0x55};
  noisy.insert(noisy.end(), id_resp.begin(), id_resp.end());
  hub.mock_receive(noisy);

  set_millis(30);
  hub.loop();

  // Successful ID parse advances setup past SETUP_READ_ID
  REQUIRE_FALSE(hub.is_setup_complete());  // still needs detect, but...
  // ...the ID step must have been accepted (next loop sends detect 0x42)
  hub.loop();
  auto tx = hub.mock_get_transmitted();
  REQUIRE(tx.size() > 0);
  REQUIRE(tx[1] == 0x42);
}

TEST_CASE("fault history timeout chains to dealer info read", "[hub][state][chain]") {
  TestableHub hub;
  text_sensor::TextSensor fault_history;
  text_sensor::TextSensor dealer_address_1;
  hub.set_fault_history_sensor(&fault_history);
  hub.set_dealer_address_1_sensor(&dealer_address_1);
  set_millis(0);  // Ensure deterministic setup timing independent of prior tests
  drive_setup(hub);
  REQUIRE(hub.is_setup_complete());

  // Force fault-history request and enter WAITING_RESPONSE.
  hub.force_fault_history_read();
  auto tx = hub.mock_get_transmitted();
  REQUIRE(tx.size() > 0);
  REQUIRE(tx[1] == 0x41);
  hub.set_state_waiting_response();
  hub.set_tx_complete_time(0);

  // Let the response timeout expire; handle_timeout_() should chain to dealer info.
  set_millis(WaterFurnaceAurora::RESPONSE_TIMEOUT_MS + 1);
  hub.loop();

  tx = hub.mock_get_transmitted();
  REQUIRE(tx.size() > 0);
  REQUIRE(tx[1] == 0x41);  // dealer info is also func 0x41
  REQUIRE(hub.get_state() == State::WAITING_RESPONSE);
  REQUIRE(hub.get_pending_request() == PendingRequest::POLL_DEALER_INFO);

  complete_tx(hub, WaterFurnaceAurora::RESPONSE_TIMEOUT_MS + 1);

  // Feed a valid dealer-info response. If the bug is present, pending_request_
  // was clobbered to NONE in handle_timeout_(), so the response is discarded
  // and dealer_address_1 never publishes.
  // Use printable ASCII for the dealer_address_1 range so registers_to_string()
  // produces a non-empty string and the sensor actually publishes.
  std::vector<std::pair<uint16_t, uint16_t>> dealer_vals;
  for (uint16_t i = 0; i < registers::DEALER_INFO_COUNT; i++) {
    uint16_t addr = registers::DEALER_INFO_START + i;
    uint16_t val = 0x2020;  // spaces for most fields
    if (addr >= registers::DEALER_ADDRESS1 && addr < registers::DEALER_ADDRESS1 + 13) {
      val = 0x4141;  // 'AA' — non-empty string for the sensor we assert on
    }
    dealer_vals.emplace_back(addr, val);
  }
  hub.mock_receive(make_response_41(dealer_vals));
  set_millis(WaterFurnaceAurora::RESPONSE_TIMEOUT_MS + 50);
  hub.loop();

  REQUIRE(hub.get_response_frame_len() > 0);
  REQUIRE(hub.get_dealer_info_read());
  REQUIRE(dealer_address_1.has_state_);
}

TEST_CASE("fault history retries ride the poll cycle and reset on success", "[hub][fault][retry]") {
  TestableHub hub;
  text_sensor::TextSensor fault_history;
  hub.set_fault_history_sensor(&fault_history);
  set_millis(0);
  drive_setup(hub);
  REQUIRE(hub.is_setup_complete());
  REQUIRE(hub.fault_refresh());  // the boot read is still pending

  // One non-slow poll cycle: finish_poll_cycle_() dispatches the fault read when
  // the refresh flag is set, otherwise it goes idle.
  auto poll_cycle = [&](uint32_t t, uint8_t tier) {
    hub.set_poll_tier_counter(tier);
    set_millis(t);
    hub.force_finish_poll_cycle();
  };
  auto fail_read = [&](uint32_t t) {
    hub.set_state_waiting_response();
    hub.set_tx_complete_time(t);
    set_millis(t + WaterFurnaceAurora::RESPONSE_TIMEOUT_MS + 1);
    hub.loop();
  };

  // Cycle 1 dispatches the boot read; the reply never arrives.
  poll_cycle(0, 1);
  auto tx = hub.mock_get_transmitted();
  REQUIRE(tx.size() > 0);
  REQUIRE(tx[1] == 0x41);
  fail_read(0);
  REQUIRE(hub.fault_refresh());
  REQUIRE(hub.fault_retries() == 1);

  // Retries ride ordinary (non-slow) poll cycles, not only the 60-cycle tier.
  for (uint8_t i = 2; i <= TestableHub::max_fault_retries(); i++) {
    poll_cycle(i * 100, i);
    tx = hub.mock_get_transmitted();
    REQUIRE(tx.size() > 0);
    REQUIRE(tx[1] == 0x41);
    fail_read(i * 100);
    REQUIRE(hub.fault_retries() == i);
  }
  REQUIRE(hub.fault_refresh());

  // One more attempt spends the budget; the cycle after that sends nothing and
  // rests until the slow tier comes round again.
  poll_cycle(1000, 4);
  tx = hub.mock_get_transmitted();
  REQUIRE(tx.size() > 0);
  REQUIRE(tx[1] == 0x41);
  fail_read(1000);
  REQUIRE_FALSE(hub.fault_refresh());
  REQUIRE(hub.fault_retries() == 0);
  poll_cycle(1100, 5);
  REQUIRE(hub.mock_get_transmitted().empty());
  REQUIRE_FALSE(fault_history.has_state_);

  // A good reply clears the budget and publishes the summary.
  hub.force_fault_history_read();
  REQUIRE(hub.mock_get_transmitted().size() > 0);
  std::vector<std::pair<uint16_t, uint16_t>> fault_vals;
  for (uint16_t i = 0; i < 99; i++) {
    uint16_t addr = registers::FAULT_HISTORY_START + i;
    fault_vals.emplace_back(addr, addr == 681 ? 3 : 0);  // E81 x3
  }
  hub.mock_receive(make_response_41(fault_vals));
  set_millis(1200);
  hub.loop();
  REQUIRE(hub.fault_retries() == 0);
  REQUIRE(fault_history.has_state_);
  REQUIRE(fault_history.state == "E81 x3 (ASB Leak Detect)");
}

TEST_CASE("hardware config summary publishes detected hardware", "[hub][hardware_config]") {
  TestableHub hub;
  text_sensor::TextSensor summary;
  hub.set_hardware_config_sensor(&summary);
  set_millis(0);
  drive_setup(hub);

  REQUIRE(summary.has_state_);
  REQUIRE(summary.state ==
          "Tstat: v3.00, AXB: no, VS: no, IZ2: no, Blower: PSC, Pump: Open Loop, "
          "Energy: 0, Hum: no, Dehum: no");

  SECTION("offline at boot publishes a waiting state, not zeroed defaults") {
    hub.set_needs_redetect(true);
    hub.force_finish_setup();
    REQUIRE(summary.state == "Waiting for heat pump");

    hub.set_needs_redetect(false);
    hub.force_finish_setup();
    REQUIRE(summary.state.rfind("Tstat: v3.00", 0) == 0);
  }

  SECTION("identical summary is not republished") {
    int publishes = summary.publish_count_;
    hub.force_finish_setup();
    REQUIRE(summary.publish_count_ == publishes);
  }
}

TEST_CASE("hardware config shows the forced thermostat profile", "[hub][hardware_config]") {
  TestableHub hub;
  text_sensor::TextSensor summary;
  hub.set_hardware_config_sensor(&summary);
  hub.set_thermostat_profile(ThermostatProfile::HYDROSTAT);
  set_millis(0);
  // HydroStat water-to-water units often report v0.00 on register 801.
  drive_setup_thermostat(hub, 1, 0);

  REQUIRE(summary.has_state_);
  REQUIRE(summary.state.rfind("Tstat: v0.00 (hydrostat)", 0) == 0);
}

TEST_CASE("fault history summary uses register address as the code", "[hub][fault_history]") {
  TestableHub hub;
  text_sensor::TextSensor fault_history;
  hub.set_fault_history_sensor(&fault_history);
  set_millis(0);
  drive_setup(hub);
  REQUIRE(hub.is_setup_complete());

  auto feed_history = [&hub](const std::vector<std::pair<uint16_t, uint16_t>> &vals) {
    hub.force_fault_history_read();
    hub.mock_get_transmitted();
    hub.set_state_waiting_response();
    hub.set_tx_complete_time(0);
    hub.mock_receive(make_response_41(vals));
    hub.loop();
  };

  std::vector<std::pair<uint16_t, uint16_t>> vals;
  for (uint16_t i = 0; i < 99; i++) vals.emplace_back(registers::FAULT_HISTORY_START + i, 0);
  vals[3].second = 3;    // 604 -> E4, count 3
  vals[98].second = 100; // 699 -> E99, count 100 (old decoder dropped this)

  feed_history(vals);
  REQUIRE(fault_history.has_state_);
  REQUIRE(fault_history.state == "E4 x3 (Freeze Detect FP2); E99 x100 (System Reset)");

  SECTION("identical history is not republished") {
    int publishes = fault_history.publish_count_;
    feed_history(vals);
    REQUIRE(fault_history.publish_count_ == publishes);
  }
}

TEST_CASE("fault history refresh lifecycle", "[hub][fault_history]") {
  TestableHub hub;
  text_sensor::TextSensor fault_history;
  hub.set_fault_history_sensor(&fault_history);
  set_millis(0);
  drive_setup(hub);
  hub.set_poll_tier_counter(1);  // not a slow-tier cycle; only the flag can trigger

  // Pending after boot so the summary fills on the first poll cycle.
  REQUIRE(hub.fault_refresh());
  hub.mock_get_transmitted();
  hub.force_finish_poll_cycle();
  auto tx = hub.mock_get_transmitted();
  REQUIRE(tx.size() > 0);
  REQUIRE(tx[1] == 0x41);
  REQUIRE_FALSE(hub.fault_refresh());

  // Clear Fault History re-arms the one-shot read.
  REQUIRE(hub.clear_fault_history());
  REQUIRE(hub.fault_refresh());

  // A queued Clear write must drain first: no fault read while it is pending.
  hub.force_finish_poll_cycle();
  REQUIRE(hub.pending_writes() > 0);
  REQUIRE(hub.mock_get_transmitted().empty());

  // Once drained, the next cycle reads immediately rather than waiting 5 minutes.
  hub.drain_pending_writes();
  hub.force_finish_poll_cycle();
  tx = hub.mock_get_transmitted();
  REQUIRE(tx.size() > 0);
  REQUIRE(tx[1] == 0x41);
  REQUIRE_FALSE(hub.fault_refresh());

  SECTION("slow tier still polls after the one-shot is consumed") {
    hub.set_poll_tier_counter(60);
    hub.force_finish_poll_cycle();
    tx = hub.mock_get_transmitted();
    REQUIRE(tx.size() > 0);
    REQUIRE(tx[1] == 0x41);
  }

  SECTION("non-slow cycle after the one-shot does not re-read") {
    hub.set_poll_tier_counter(1);
    hub.force_finish_poll_cycle();
    REQUIRE(hub.mock_get_transmitted().empty());
  }
}

// Helper: drive a hub through the full setup sequence (ID + detect + VS probe).
// Returns the hub in IDLE state with setup_complete_ == true.
// Callers can set overrides before calling this.
static void drive_setup(WaterFurnaceAurora &hub) {
  hub.setup();

  // Step 1: ID request (func 0x03)
  hub.loop();                  // sends ID request → WAITING_RESPONSE
  hub.mock_get_transmitted();  // drain tx buffer
  complete_tx(hub, 0);
  std::vector<uint16_t> id_values(18, 0x2020);
  hub.mock_receive(make_response_03(id_values));
  set_millis(50);
  hub.loop();                  // processes ID → SETUP_DETECT_COMPONENTS

  // Step 2: Detect request (func 0x42)
  hub.loop();                  // sends detect → WAITING_RESPONSE
  auto tx = hub.mock_get_transmitted();
  size_t num_detect_regs = (tx.size() - 4) / 2;
  std::vector<std::pair<uint16_t, uint16_t>> detect_vals;
  for (size_t i = 0; i < num_detect_regs; i++) {
    uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
    uint16_t val = 3;
    if (addr == registers::THERMOSTAT_INSTALLED) val = 1;
    if (addr == registers::THERMOSTAT_VERSION) val = 300;
    if (addr == registers::BLOWER_TYPE) val = 0;
    if (addr == registers::ENERGY_MONITOR) val = 0;
    if (addr == registers::PUMP_TYPE) val = 0;
    if (addr >= 88 && addr <= 91) val = 0x2020;
    detect_vals.emplace_back(addr, val);
  }
  complete_tx(hub, 50);
  hub.mock_receive(make_response_42(detect_vals));
  set_millis(100);
  hub.loop();  // processes detect → SETUP_DETECT_VS

  // Step 3: VS probe (no VS drive)
  hub.loop();                  // enters SETUP_DETECT_VS
  hub.loop();                  // sends VS probe → WAITING_RESPONSE
  hub.mock_get_transmitted();  // drain tx buffer
  complete_tx(hub, 100);
  hub.mock_receive(make_response_42({{3001, 0}, {3322, 0}, {3325, 0}}));
  set_millis(150);
  hub.loop();                  // processes VS probe → finish setup → IDLE
}


/// Custom setup with explicit thermostat installed status + version.
/// installed_val: COMPONENT_NOT_INSTALLED (3) = absent; any other = present (gem).
/// version_raw: register 801 units (300 = v3.00).
/// humidifier: DIP accessory_relay = HUMIDIFIER (bits 3-4 = 2 → raw 0x10).
static void drive_setup_thermostat(WaterFurnaceAurora &hub, uint16_t installed_val,
                                   uint16_t version_raw, bool humidifier) {
  hub.setup();

  hub.loop();
  hub.mock_get_transmitted();
  complete_tx(hub, 0);
  // Real model string so the ERROR_BACKOFF resume path stays on component
  // detection instead of falling back to the ID read.
  std::string id = "NEW066D10HCSS0DN";
  id.resize(36, ' ');
  std::vector<uint16_t> id_values(18, 0);
  for (size_t i = 0; i < 18; i++) {
    id_values[i] = static_cast<uint16_t>(
        (static_cast<uint8_t>(id[i * 2]) << 8) | static_cast<uint8_t>(id[i * 2 + 1]));
  }
  hub.mock_receive(make_response_03(id_values));
  set_millis(50);
  hub.loop();

  hub.loop();
  auto tx = hub.mock_get_transmitted();
  size_t num_detect_regs = (tx.size() - 4) / 2;
  std::vector<std::pair<uint16_t, uint16_t>> detect_vals;
  for (size_t i = 0; i < num_detect_regs; i++) {
    uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
    uint16_t val = 3;
    if (addr == registers::THERMOSTAT_INSTALLED) val = installed_val;
    if (addr == registers::THERMOSTAT_VERSION) val = version_raw;
    if (addr == registers::BLOWER_TYPE) val = 0;
    if (addr == registers::ENERGY_MONITOR) val = 0;
    if (addr == registers::PUMP_TYPE) val = 0;
    // accessory_relay HUMIDIFIER = 2 in bits 3-4 → (2 << 3) = 0x10
    if (addr == registers::DIP_SWITCH_STATUS && humidifier) val = 0x10;
    if (addr >= 88 && addr <= 91) val = 0x2020;
    detect_vals.emplace_back(addr, val);
  }
  complete_tx(hub, 50);
  hub.mock_receive(make_response_42(detect_vals));
  set_millis(100);
  hub.loop();

  hub.loop();
  hub.loop();
  hub.mock_get_transmitted();
  complete_tx(hub, 100);
  hub.mock_receive(make_response_42({{3001, 0}, {3322, 0}, {3325, 0}}));
  set_millis(150);
  hub.loop();
}

/// Ride out the detect retries for a fixture whose detect response is
/// implausible (a board installed at v0.00), then complete the VS probe.
/// Uses the same value mapping as drive_setup_thermostat().
static void finish_unready_detect(TestableHub &hub, uint16_t installed_val,
                                  uint16_t version_raw, bool humidifier) {
  while (hub.get_state() == State::ERROR_BACKOFF) {
    set_millis(millis() + WaterFurnaceAurora::DETECT_RETRY_DELAY_MS + 1);
    hub.loop();  // backoff expires -> SETUP_DETECT_COMPONENTS
    hub.loop();  // send detect
    auto tx = hub.mock_get_transmitted();
    size_t num_detect_regs = (tx.size() - 4) / 2;
    std::vector<std::pair<uint16_t, uint16_t>> detect_vals;
    for (size_t i = 0; i < num_detect_regs; i++) {
      uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
      uint16_t val = 3;
      if (addr == registers::THERMOSTAT_INSTALLED) val = installed_val;
      if (addr == registers::THERMOSTAT_VERSION) val = version_raw;
      if (addr == registers::BLOWER_TYPE) val = 0;
      if (addr == registers::ENERGY_MONITOR) val = 0;
      if (addr == registers::PUMP_TYPE) val = 0;
      if (addr == registers::DIP_SWITCH_STATUS && humidifier) val = 0x10;
      if (addr >= 88 && addr <= 91) val = 0x2020;
      detect_vals.emplace_back(addr, val);
    }
    complete_tx(hub, millis());
    hub.mock_receive(make_response_42(detect_vals));
    set_millis(millis() + 50);
    hub.loop();
  }

  if (hub.get_state() == State::SETUP_DETECT_VS) {
    hub.loop();  // send VS probe
    hub.mock_get_transmitted();
    complete_tx(hub, millis());
    hub.mock_receive(make_response_42({{3001, 0}, {3322, 0}, {3325, 0}}));
    set_millis(millis() + 50);
    hub.loop();
  }
}

TEST_CASE("Full setup flow with mock UART", "[hub][state][integration]") {
  WaterFurnaceAurora hub;
  set_millis(0);

  hub.setup();

  // First loop() sends the setup ID request → WAITING_RESPONSE
  hub.loop();
  auto tx = hub.mock_get_transmitted();
  REQUIRE(tx.size() > 0);
  REQUIRE(tx[1] == 0x03);  // func 0x03 holding read for model/serial

  complete_tx(hub, 0);

  // Feed a valid response for model/serial (18 regs of spaces)
  std::vector<uint16_t> id_values(18, 0x2020);  // spaces
  auto id_resp = make_response_03(id_values);
  hub.mock_receive(id_resp);

  set_millis(50);
  hub.loop();  // Process response, transition to SETUP_DETECT_COMPONENTS

  // Next loop() sends detect request → WAITING_RESPONSE
  hub.loop();
  tx = hub.mock_get_transmitted();
  REQUIRE(tx.size() > 0);
  REQUIRE(tx[1] == 0x42);  // func 0x42 for detect

  complete_tx(hub, 50);

  // Feed a response: AXB=3 (absent), IZ2=3 (absent), thermostat=300 (v3.00),
  // blower=0 (PSC), energy=0, pump=0, ABC program = 0
  size_t num_detect_regs = (tx.size() - 4) / 2;  // (frame - slave - func - crc) / 2 bytes per addr
  std::vector<std::pair<uint16_t, uint16_t>> detect_vals;
  for (size_t i = 0; i < num_detect_regs; i++) {
    uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
    uint16_t val = 3;  // Default = "removed" for component status
    if (addr == registers::THERMOSTAT_INSTALLED) val = 1;
    if (addr == registers::THERMOSTAT_VERSION) val = 300;
    if (addr == registers::BLOWER_TYPE) val = 0;
    if (addr == registers::ENERGY_MONITOR) val = 0;
    if (addr == registers::PUMP_TYPE) val = 0;
    if (addr >= 88 && addr <= 91) val = 0x2020;
    detect_vals.emplace_back(addr, val);
  }
  auto detect_resp = make_response_42(detect_vals);
  hub.mock_receive(detect_resp);

  set_millis(100);
  hub.loop();  // Process detect response

  // Since no VS drive detected from program, it should probe VS registers
  // next (SETUP_DETECT_VS).  After processing the detect response the hub
  // transitions to SETUP_DETECT_VS, but that state is entered on the NEXT
  // loop() call.  complete_tx() keeps the clock/loop pump consistent.
  hub.loop();  // Process detect response → transitions to SETUP_DETECT_VS
  hub.loop();  // Enter SETUP_DETECT_VS → send VS probe → WAITING_RESPONSE
  tx = hub.mock_get_transmitted();
  REQUIRE(tx.size() > 0);
  REQUIRE(tx[1] == 0x42);  // VS probe is also func 0x42

  complete_tx(hub, 100);

  // Feed VS probe response with all zeros (no VS drive)
  auto vs_resp = make_response_42({{3001, 0}, {3322, 0}, {3325, 0}});
  hub.mock_receive(vs_resp);

  set_millis(150);
  hub.loop();  // Process VS probe → finish setup

  // Setup should now be complete
  REQUIRE(hub.is_setup_complete());
}

// ============================================================================
// IZ2 Demand Sensors
// ============================================================================

TEST_CASE("IZ2 demand sensors", "[hub][iz2][sensors]") {
  WaterFurnaceAurora hub;
  sensor::Sensor fan_demand;
  sensor::Sensor unit_demand;
  hub.set_iz2_fan_demand_sensor(&fan_demand);
  hub.set_iz2_unit_demand_sensor(&unit_demand);
  hub.set_iz2_override(true);
  hub.set_iz2_zones_override(2);

  set_millis(0);
  drive_setup(hub);
  REQUIRE(hub.is_setup_complete());

  SECTION("register 31005 value 0x0403 → fan=4, unit=3") {
    // Verify IZ2 is configured
    REQUIRE(hub.has_iz2());
    REQUIRE(hub.get_num_iz2_zones() == 2);
    
    // Trigger a poll cycle
    set_millis(200);
    hub.update();  // starts poll → WAITING_RESPONSE
    auto tx = hub.mock_get_transmitted();
    REQUIRE(tx.size() > 0);
    complete_tx(hub, 200);

    // Build response: all registers zero except IZ2_DEMAND = 0x0403
    size_t num_regs = (tx.size() - 4) / 2;
    std::vector<std::pair<uint16_t, uint16_t>> resp_vals;
    for (size_t i = 0; i < num_regs; i++) {
      uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
      uint16_t val = 0;
      if (addr == registers::IZ2_DEMAND) val = 0x0403;
      resp_vals.emplace_back(addr, val);
    }
    hub.mock_receive(make_response_42(resp_vals));
    set_millis(400);
    hub.loop();  // process response → publish sensors

    REQUIRE(fan_demand.has_state_);
    REQUIRE(fan_demand.state == 4.0f);
    REQUIRE(unit_demand.has_state_);
    REQUIRE(unit_demand.state == 3.0f);
  }

  SECTION("register 31005 value 0x0000 → both zero") {
    set_millis(200);
    hub.update();
    auto tx = hub.mock_get_transmitted();
    complete_tx(hub, 200);

    size_t num_regs = (tx.size() - 4) / 2;
    std::vector<std::pair<uint16_t, uint16_t>> resp_vals;
    for (size_t i = 0; i < num_regs; i++) {
      uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
      uint16_t val = 0;
      // IZ2_DEMAND stays 0
      resp_vals.emplace_back(addr, val);
    }
    hub.mock_receive(make_response_42(resp_vals));
    set_millis(250);
    hub.loop();

    REQUIRE(fan_demand.has_state_);
    REQUIRE(fan_demand.state == 0.0f);
    REQUIRE(unit_demand.has_state_);
    REQUIRE(unit_demand.state == 0.0f);
  }

  SECTION("dedup: identical values don't re-publish") {
    // First poll
    set_millis(200);
    hub.update();
    auto tx = hub.mock_get_transmitted();
    complete_tx(hub, 200);

    size_t num_regs = (tx.size() - 4) / 2;
    std::vector<std::pair<uint16_t, uint16_t>> resp_vals;
    for (size_t i = 0; i < num_regs; i++) {
      uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
      uint16_t val = 0;
      if (addr == registers::IZ2_DEMAND) val = 0x0503;
      resp_vals.emplace_back(addr, val);
    }
    hub.mock_receive(make_response_42(resp_vals));
    set_millis(250);
    hub.loop();

    REQUIRE(fan_demand.publish_count_ == 1);
    REQUIRE(unit_demand.publish_count_ == 1);
    REQUIRE(fan_demand.state == 5.0f);
    REQUIRE(unit_demand.state == 3.0f);

    // Second poll with same values
    set_millis(300);
    hub.update();
    tx = hub.mock_get_transmitted();
    complete_tx(hub, 300);

    // Rebuild response (same values)
    num_regs = (tx.size() - 4) / 2;
    resp_vals.clear();
    for (size_t i = 0; i < num_regs; i++) {
      uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
      uint16_t val = 0;
      if (addr == registers::IZ2_DEMAND) val = 0x0503;
      resp_vals.emplace_back(addr, val);
    }
    hub.mock_receive(make_response_42(resp_vals));
    set_millis(350);
    hub.loop();

    // Should NOT have published again
    REQUIRE(fan_demand.publish_count_ == 1);
    REQUIRE(unit_demand.publish_count_ == 1);
  }
}

// ============================================================================
// Leaving Air Temperature Fallback
// ============================================================================

TEST_CASE("Leaving air temperature on non-AWL systems", "[hub][sensors]") {
  WaterFurnaceAurora hub;
  sensor::Sensor leaving_air;
  hub.set_leaving_air_temperature_sensor(&leaving_air);

  set_millis(0);

  SECTION("non-AWL-AXB publishes NAN after setup") {
    // drive_setup creates a non-AWL-AXB system by default (AXB absent)
    drive_setup(hub);
    REQUIRE(hub.is_setup_complete());

    // finish_setup_() should have published NAN for leaving air
    REQUIRE(leaving_air.has_state_);
    REQUIRE(std::isnan(leaving_air.state));
  }

  SECTION("AWL-AXB does not publish NAN after setup") {
    // Override to have AXB present — need to set up with AXB detected.
    // drive_setup defaults to no AXB; we override before calling it.
    hub.set_axb_override(true);

    // Custom drive_setup with AXB v2.00 (awl_axb = true: version >= 2.0)
    hub.setup();

    // Step 1: ID request
    hub.loop();
    hub.mock_get_transmitted();
    complete_tx(hub, 0);
    std::vector<uint16_t> id_values(18, 0x2020);
    hub.mock_receive(make_response_03(id_values));
    set_millis(50);
    hub.loop();

    // Step 2: Detect request
    hub.loop();
    auto tx = hub.mock_get_transmitted();
    size_t num_detect_regs = (tx.size() - 4) / 2;
    std::vector<std::pair<uint16_t, uint16_t>> detect_vals;
    for (size_t i = 0; i < num_detect_regs; i++) {
      uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
      uint16_t val = 3;
      if (addr == registers::THERMOSTAT_INSTALLED) val = 1;
      if (addr == registers::THERMOSTAT_VERSION) val = 300;
      if (addr == registers::AXB_VERSION) val = 200;  // AWL AXB v2.00
      if (addr == registers::BLOWER_TYPE) val = 0;
      if (addr == registers::ENERGY_MONITOR) val = 0;
      if (addr == registers::PUMP_TYPE) val = 0;
      if (addr >= 88 && addr <= 91) val = 0x2020;
      detect_vals.emplace_back(addr, val);
    }
    complete_tx(hub, 50);
    hub.mock_receive(make_response_42(detect_vals));
    set_millis(100);
    hub.loop();

    // Step 3: VS probe
    hub.loop();
    hub.loop();
    hub.mock_get_transmitted();
    complete_tx(hub, 100);
    hub.mock_receive(make_response_42({{3001, 0}, {3322, 0}, {3325, 0}}));
    set_millis(150);
    hub.loop();

    REQUIRE(hub.is_setup_complete());
    // AWL AXB detected — leaving air should NOT have been published as NAN
    REQUIRE_FALSE(leaving_air.has_state_);
  }
}

// ============================================================================
// Pressure Switch Polarity (field validation fix)
// ============================================================================

TEST_CASE("Pressure switch polarity", "[hub][sensors][binary]") {
  WaterFurnaceAurora hub;
  binary_sensor::BinarySensor lps;
  binary_sensor::BinarySensor hps;
  hub.set_low_pressure_switch_binary_sensor(&lps);
  hub.set_high_pressure_switch_binary_sensor(&hps);

  set_millis(0);
  drive_setup(hub);
  REQUIRE(hub.is_setup_complete());

  // Helper: run a poll cycle with a specific SYSTEM_STATUS value
  auto run_poll_with_status = [&](uint16_t status_val, uint32_t time_ms) {
    set_millis(time_ms);
    hub.update();
    auto tx = hub.mock_get_transmitted();
    REQUIRE(tx.size() > 0);
    complete_tx(hub, time_ms);

    size_t num_regs = (tx.size() - 4) / 2;
    std::vector<std::pair<uint16_t, uint16_t>> resp_vals;
    for (size_t i = 0; i < num_regs; i++) {
      uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
      uint16_t val = 0;
      if (addr == registers::SYSTEM_STATUS) val = status_val;
      resp_vals.emplace_back(addr, val);
    }
    hub.mock_receive(make_response_42(resp_vals));
    set_millis(time_ms + 50);
    hub.loop();
  };

  SECTION("bits set (closed) → no problem (false)") {
    // Both LPS (0x80) and HPS (0x100) bits set = switches closed = normal
    run_poll_with_status(STATUS_LPS | STATUS_HPS, 200);
    REQUIRE(lps.has_state_);
    REQUIRE(lps.state == false);  // not a problem
    REQUIRE(hps.has_state_);
    REQUIRE(hps.state == false);  // not a problem
  }

  SECTION("bits clear (open) → problem (true)") {
    // Both bits clear = switches open = fault condition
    run_poll_with_status(0x0000, 200);
    REQUIRE(lps.has_state_);
    REQUIRE(lps.state == true);  // problem
    REQUIRE(hps.has_state_);
    REQUIRE(hps.state == true);  // problem
  }

  SECTION("only LPS open → LPS problem, HPS ok") {
    // HPS bit set (0x100), LPS bit clear
    run_poll_with_status(STATUS_HPS, 200);
    REQUIRE(lps.state == true);   // LPS open = problem
    REQUIRE(hps.state == false);  // HPS closed = ok
  }

  SECTION("only HPS open → HPS problem, LPS ok") {
    // LPS bit set (0x80), HPS bit clear
    run_poll_with_status(STATUS_LPS, 200);
    REQUIRE(lps.state == false);  // LPS closed = ok
    REQUIRE(hps.state == true);   // HPS open = problem
  }
}

// ============================================================================
// Entering Air Temperature Zero-Suppression
// ============================================================================

TEST_CASE("Entering air temperature suppresses zero values", "[hub][sensors]") {
  WaterFurnaceAurora hub;
  sensor::Sensor entering_air;
  hub.set_entering_air_temperature_sensor(&entering_air);

  set_millis(0);
  drive_setup(hub);  // non-AWL system → reads register 567
  REQUIRE(hub.is_setup_complete());

  auto run_poll_with_entering_air = [&](uint16_t raw_val, uint32_t time_ms) {
    set_millis(time_ms);
    hub.update();
    auto tx = hub.mock_get_transmitted();
    REQUIRE(tx.size() > 0);
    complete_tx(hub, time_ms);

    size_t num_regs = (tx.size() - 4) / 2;
    std::vector<std::pair<uint16_t, uint16_t>> resp_vals;
    for (size_t i = 0; i < num_regs; i++) {
      uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
      uint16_t val = 0;
      if (addr == registers::ENTERING_AIR) val = raw_val;
      resp_vals.emplace_back(addr, val);
    }
    hub.mock_receive(make_response_42(resp_vals));
    set_millis(time_ms + 50);
    hub.loop();
  };

  SECTION("zero value is not published") {
    run_poll_with_entering_air(0, 200);
    // Zero should be suppressed — sensor should not have state
    REQUIRE_FALSE(entering_air.has_state_);
  }

  SECTION("non-zero value is published as signed tenths") {
    // 698 = 69.8°F
    run_poll_with_entering_air(698, 200);
    REQUIRE(entering_air.has_state_);
    REQUIRE(entering_air.state == Catch::Approx(69.8f));
  }

  SECTION("non-zero then zero does not overwrite") {
    // First: valid reading
    run_poll_with_entering_air(698, 200);
    REQUIRE(entering_air.state == Catch::Approx(69.8f));
    int count_after_first = entering_air.publish_count_;

    // Second: zero — should not publish, value stays at 69.8
    run_poll_with_entering_air(0, 300);
    REQUIRE(entering_air.publish_count_ == count_after_first);
    REQUIRE(entering_air.state == Catch::Approx(69.8f));
  }
}

// ============================================================================
// Outdoor Temperature Zero-Suppression
// ============================================================================

TEST_CASE("Outdoor temperature suppresses zero values", "[hub][sensors]") {
  WaterFurnaceAurora hub;
  sensor::Sensor outdoor_temp;
  hub.set_outdoor_temperature_sensor(&outdoor_temp);

  // Need AWL communicating to poll outdoor temp (register 742)
  // drive_setup creates thermostat v3.00 which satisfies awl_thermostat()
  set_millis(0);
  drive_setup(hub);
  REQUIRE(hub.is_setup_complete());

  auto run_poll_with_outdoor = [&](uint16_t raw_val, uint32_t time_ms) {
    set_millis(time_ms);
    hub.update();
    auto tx = hub.mock_get_transmitted();
    REQUIRE(tx.size() > 0);
    complete_tx(hub, time_ms);

    size_t num_regs = (tx.size() - 4) / 2;
    std::vector<std::pair<uint16_t, uint16_t>> resp_vals;
    for (size_t i = 0; i < num_regs; i++) {
      uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
      uint16_t val = 0;
      if (addr == registers::OUTDOOR_TEMP) val = raw_val;
      resp_vals.emplace_back(addr, val);
    }
    hub.mock_receive(make_response_42(resp_vals));
    set_millis(time_ms + 50);
    hub.loop();
  };

  SECTION("zero value is not published") {
    run_poll_with_outdoor(0, 200);
    REQUIRE_FALSE(outdoor_temp.has_state_);
  }

  SECTION("non-zero value is published") {
    // 350 = 35.0°F
    run_poll_with_outdoor(350, 200);
    REQUIRE(outdoor_temp.has_state_);
    REQUIRE(outdoor_temp.state == Catch::Approx(35.0f));
  }
}

// ============================================================================
// Approach Temperature Compressor Guard
// ============================================================================

TEST_CASE("Approach temperature requires compressor running", "[hub][sensors][derived]") {
  WaterFurnaceAurora hub;
  sensor::Sensor approach;
  hub.set_approach_temperature_sensor(&approach);

  // Need AXB for water temps, and refrigeration monitoring for sat condenser
  hub.set_axb_override(true);

  // Custom drive_setup with AXB + refrigeration monitoring
  set_millis(0);
  hub.setup();

  // Step 1: ID request
  hub.loop();
  hub.mock_get_transmitted();
  complete_tx(hub, 0);
  std::vector<uint16_t> id_values(18, 0x2020);
  hub.mock_receive(make_response_03(id_values));
  set_millis(50);
  hub.loop();

  // Step 2: Detect request — AXB present, energy monitor level 1 (refrigeration)
  hub.loop();
  auto tx = hub.mock_get_transmitted();
  size_t num_detect_regs = (tx.size() - 4) / 2;
  std::vector<std::pair<uint16_t, uint16_t>> detect_vals;
  for (size_t i = 0; i < num_detect_regs; i++) {
    uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
    uint16_t val = 3;
    if (addr == registers::THERMOSTAT_INSTALLED) val = 1;
    if (addr == registers::THERMOSTAT_VERSION) val = 300;
    if (addr == registers::AXB_VERSION) val = 200;  // AWL AXB v2.00
    if (addr == registers::BLOWER_TYPE) val = 0;
    if (addr == registers::ENERGY_MONITOR) val = 1;  // refrigeration monitoring
    if (addr == registers::PUMP_TYPE) val = 0;
    if (addr >= 88 && addr <= 91) val = 0x2020;
    detect_vals.emplace_back(addr, val);
  }
  complete_tx(hub, 50);
  hub.mock_receive(make_response_42(detect_vals));
  set_millis(100);
  hub.loop();

  // Step 3: VS probe
  hub.loop();
  hub.loop();
  hub.mock_get_transmitted();
  complete_tx(hub, 100);
  hub.mock_receive(make_response_42({{3001, 0}, {3322, 0}, {3325, 0}}));
  set_millis(150);
  hub.loop();
  REQUIRE(hub.is_setup_complete());

  auto run_poll = [&](uint16_t outputs, uint16_t sat_cond, uint16_t leaving_air,
                      uint16_t ewt, uint32_t time_ms) {
    set_millis(time_ms);
    hub.update();
    auto tx2 = hub.mock_get_transmitted();
    REQUIRE(tx2.size() > 0);
    complete_tx(hub, time_ms);

    size_t num_regs = (tx2.size() - 4) / 2;
    std::vector<std::pair<uint16_t, uint16_t>> resp_vals;
    for (size_t i = 0; i < num_regs; i++) {
      uint16_t addr = (tx2[2 + i * 2] << 8) | tx2[3 + i * 2];
      uint16_t val = 0;
      if (addr == registers::SYSTEM_OUTPUTS) val = outputs;
      if (addr == registers::SATURATED_CONDENSER_TEMP) val = sat_cond;
      if (addr == registers::LEAVING_AIR) val = leaving_air;
      if (addr == registers::ENTERING_WATER) val = ewt;
      resp_vals.emplace_back(addr, val);
    }
    hub.mock_receive(make_response_42(resp_vals));
    set_millis(time_ms + 50);
    hub.loop();
  };

  SECTION("compressor off → publishes NAN") {
    // No CC/CC2 in outputs = compressor off
    // sat_cond=500 (50.0), leaving_air=720 (72.0), ewt=480 (48.0)
    run_poll(0x0000, 500, 720, 480, 200);
    REQUIRE(approach.has_state_);
    REQUIRE(std::isnan(approach.state));
  }

  SECTION("compressor on heating → publishes SatCond - LeavingAir") {
    // CC bit (0x01) set, no RV = heating mode
    // In heating, condenser is indoor air coil: sat_cond > leaving_air.
    // sat_cond=1050 (105.0°F), leaving_air=1020 (102.0°F) → approach = 105.0 - 102.0 = 3.0
    run_poll(OUTPUT_CC, 1050, 1020, 480, 200);
    REQUIRE(approach.has_state_);
    REQUIRE(approach.state == Catch::Approx(3.0f));
  }

  SECTION("compressor on cooling → publishes SatCond - EWT") {
    // CC bit (0x01) + RV bit (0x04) = cooling mode
    // sat_cond=500 (50.0°F), leaving_air=550 (55.0°F), ewt=480 (48.0°F)
    // approach = 50.0 - 48.0 = 2.0 (leaving_air unused in cooling)
    run_poll(OUTPUT_CC | OUTPUT_RV, 500, 550, 480, 200);
    REQUIRE(approach.has_state_);
    REQUIRE(approach.state == Catch::Approx(2.0f));
  }

  SECTION("transition from running to idle clears to NAN") {
    // First: compressor running in cooling → valid approach
    run_poll(OUTPUT_CC | OUTPUT_RV, 500, 550, 480, 200);
    REQUIRE_FALSE(std::isnan(approach.state));

    // Then: compressor off → NAN
    run_poll(0x0000, 500, 550, 480, 300);
    REQUIRE(std::isnan(approach.state));
  }
}

// ============================================================================
// VS Pump Register Polling Gating
// ============================================================================

// Helper: extract the set of register addresses from a func 0x42 transmitted frame
static std::set<uint16_t> extract_poll_addresses(const std::vector<uint8_t> &tx) {
  std::set<uint16_t> addrs;
  if (tx.size() >= 4) {
    size_t num_regs = (tx.size() - 4) / 2;
    for (size_t i = 0; i < num_regs; i++) {
      addrs.insert((tx[2 + i * 2] << 8) | tx[3 + i * 2]);
    }
  }
  return addrs;
}

// Helper: custom drive_setup that allows setting pump type and AXB version.
// pump_type_val: raw register 413 value (0=open_loop, 3=VS_PUMP, etc.)
// axb_version_val: raw register 807 value (100=v1.00, 200=v2.00), 0 = AXB absent
// has_axb: whether to set the AXB override
static void drive_setup_with_pump(WaterFurnaceAurora &hub, uint16_t pump_type_val,
                                  uint16_t axb_version_val, bool has_axb) {
  if (has_axb) hub.set_axb_override(true);
  hub.setup();

  // Step 1: ID request
  hub.loop();
  hub.mock_get_transmitted();
  complete_tx(hub, 0);
  std::vector<uint16_t> id_values(18, 0x2020);
  hub.mock_receive(make_response_03(id_values));
  set_millis(50);
  hub.loop();

  // Step 2: Detect request
  hub.loop();
  auto tx = hub.mock_get_transmitted();
  size_t num_detect_regs = (tx.size() - 4) / 2;
  std::vector<std::pair<uint16_t, uint16_t>> detect_vals;
  for (size_t i = 0; i < num_detect_regs; i++) {
    uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
    uint16_t val = 3;
    if (addr == registers::THERMOSTAT_INSTALLED) val = 1;
    if (addr == registers::THERMOSTAT_VERSION) val = 300;
    if (addr == registers::AXB_VERSION) val = axb_version_val;
    if (addr == registers::BLOWER_TYPE) val = 0;
    if (addr == registers::ENERGY_MONITOR) val = 0;
    if (addr == registers::PUMP_TYPE) val = pump_type_val;
    if (addr >= 88 && addr <= 91) val = 0x2020;
    detect_vals.emplace_back(addr, val);
  }
  complete_tx(hub, 50);
  hub.mock_receive(make_response_42(detect_vals));
  set_millis(100);
  hub.loop();

  // Step 3: VS probe
  hub.loop();
  hub.loop();
  hub.mock_get_transmitted();
  complete_tx(hub, 100);
  hub.mock_receive(make_response_42({{3001, 0}, {3322, 0}, {3325, 0}}));
  set_millis(150);
  hub.loop();
  REQUIRE(hub.is_setup_complete());
}

TEST_CASE("Modulating loop-output register gating", "[hub][pump][poll]") {
  // Trigger a poll and return the set of requested addresses
  auto get_poll_addrs = [](WaterFurnaceAurora &hub, uint32_t time_ms) -> std::set<uint16_t> {
    set_millis(time_ms);
    hub.update();
    auto tx = hub.mock_get_transmitted();
    REQUIRE(tx.size() > 0);
    complete_tx(hub, time_ms);
    // Feed back a minimal valid response so the hub can process it
    size_t num_regs = (tx.size() - 4) / 2;
    std::vector<std::pair<uint16_t, uint16_t>> resp_vals;
    for (size_t i = 0; i < num_regs; i++) {
      uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
      resp_vals.emplace_back(addr, 0);
    }
    hub.mock_receive(make_response_42(resp_vals));
    set_millis(time_ms + 50);
    hub.loop();
    return extract_poll_addresses(tx);
  };

  SECTION("VS pump + AXB v1.x: polls 321, 322, 323 but NOT 325") {
    // AXB v1.01 — awl_axb() is false; VS pump type 3
    WaterFurnaceAurora hub;
    set_millis(0);
    drive_setup_with_pump(hub, 3, 101, true);  // pump=VS_PUMP, axb=v1.01

    // First poll (fast tier)
    auto addrs = get_poll_addrs(hub, 200);
    REQUIRE(addrs.count(registers::VS_PUMP_MANUAL) == 1);   // 323 — any VS pump
    REQUIRE(addrs.count(registers::VS_PUMP_SPEED) == 0);    // 325 — requires awl_axb

    // Run enough fast polls to get to a medium-tier poll (every 6th cycle)
    std::set<uint16_t> all_addrs;
    for (int i = 0; i < 7; i++) {
      auto a = get_poll_addrs(hub, 300 + i * 100);
      all_addrs.insert(a.begin(), a.end());
    }
    REQUIRE(all_addrs.count(registers::VS_PUMP_MIN) == 1);  // 321 — any VS pump
    REQUIRE(all_addrs.count(registers::VS_PUMP_MAX) == 1);  // 322 — any VS pump
  }

  SECTION("VS pump + AXB v2.x: polls 321, 322, 323, AND 325") {
    // AXB v2.00 — awl_axb() is true; VS pump type 3
    WaterFurnaceAurora hub;
    set_millis(0);
    drive_setup_with_pump(hub, 3, 200, true);  // pump=VS_PUMP, axb=v2.00

    // First poll (fast tier)
    auto addrs = get_poll_addrs(hub, 200);
    REQUIRE(addrs.count(registers::VS_PUMP_MANUAL) == 1);   // 323
    REQUIRE(addrs.count(registers::VS_PUMP_SPEED) == 1);    // 325

    // Run polls to reach medium tier
    std::set<uint16_t> all_addrs;
    for (int i = 0; i < 7; i++) {
      auto a = get_poll_addrs(hub, 300 + i * 100);
      all_addrs.insert(a.begin(), a.end());
    }
    REQUIRE(all_addrs.count(registers::VS_PUMP_MIN) == 1);  // 321
    REQUIRE(all_addrs.count(registers::VS_PUMP_MAX) == 1);  // 322
  }

  SECTION("OPEN_LOOP + AXB v2.x: polls 321, 322, 323, AND 325 (modulating 0-10V path)") {
    // Open loop shares the VS pump register bank for control valve / VFD output.
    // Extension beyond Ruby gem VSPump gating — see GitHub issue #30.
    WaterFurnaceAurora hub;
    set_millis(0);
    drive_setup_with_pump(hub, 0, 200, true);  // pump=OPEN_LOOP, axb=v2.00

    auto addrs = get_poll_addrs(hub, 200);
    REQUIRE(addrs.count(registers::VS_PUMP_MANUAL) == 1);  // 323
    REQUIRE(addrs.count(registers::VS_PUMP_SPEED) == 1);   // 325 — awl_axb

    std::set<uint16_t> all_addrs;
    for (int i = 0; i < 7; i++) {
      auto a = get_poll_addrs(hub, 300 + i * 100);
      all_addrs.insert(a.begin(), a.end());
    }
    REQUIRE(all_addrs.count(registers::VS_PUMP_MIN) == 1);  // 321
    REQUIRE(all_addrs.count(registers::VS_PUMP_MAX) == 1);  // 322
  }

  SECTION("OPEN_LOOP + AXB v1.x: polls 321, 322, 323 but NOT 325") {
    WaterFurnaceAurora hub;
    set_millis(0);
    drive_setup_with_pump(hub, 0, 101, true);  // pump=OPEN_LOOP, axb=v1.01

    auto addrs = get_poll_addrs(hub, 200);
    REQUIRE(addrs.count(registers::VS_PUMP_MANUAL) == 1);  // 323
    REQUIRE(addrs.count(registers::VS_PUMP_SPEED) == 0);   // 325 needs awl_axb

    std::set<uint16_t> all_addrs;
    for (int i = 0; i < 7; i++) {
      auto a = get_poll_addrs(hub, 300 + i * 100);
      all_addrs.insert(a.begin(), a.end());
    }
    REQUIRE(all_addrs.count(registers::VS_PUMP_MIN) == 1);
    REQUIRE(all_addrs.count(registers::VS_PUMP_MAX) == 1);
  }

  SECTION("FC1 fixed-speed + AXB: does NOT poll modulating loop-output registers") {
    // FC1 (type 1) is a fixed-speed circulator config — must stay gated off.
    WaterFurnaceAurora hub;
    set_millis(0);
    drive_setup_with_pump(hub, 1, 200, true);  // pump=FC1, axb=v2.00

    std::set<uint16_t> all_addrs;
    for (int i = 0; i < 7; i++) {
      auto a = get_poll_addrs(hub, 200 + i * 100);
      all_addrs.insert(a.begin(), a.end());
    }
    REQUIRE(all_addrs.count(registers::VS_PUMP_MIN) == 0);
    REQUIRE(all_addrs.count(registers::VS_PUMP_MAX) == 0);
    REQUIRE(all_addrs.count(registers::VS_PUMP_MANUAL) == 0);
    REQUIRE(all_addrs.count(registers::VS_PUMP_SPEED) == 0);
  }
}

// ============================================================================
// Water Temps Swapped
// ============================================================================

TEST_CASE("water_temps_swapped corrects sensor labels", "[hub][swap][sensors]") {
  WaterFurnaceAurora hub;
  sensor::Sensor ewt, lwt;
  hub.set_entering_water_temperature_sensor(&ewt);
  hub.set_leaving_water_temperature_sensor(&lwt);
  hub.set_axb_override(true);
  hub.set_water_temps_swapped(true);

  set_millis(0);
  drive_setup_with_pump(hub, 0, 200, true);

  // Run a poll with known EWT/LWT register values
  // ABC board register 1111 (ENTERING_WATER) = 480 → 48.0°F (physically LWT due to swap)
  // ABC board register 1110 (LEAVING_WATER)  = 450 → 45.0°F (physically EWT due to swap)
  set_millis(200);
  hub.update();
  auto tx = hub.mock_get_transmitted();
  REQUIRE(tx.size() > 0);
  complete_tx(hub, 200);
  size_t num_regs = (tx.size() - 4) / 2;
  std::vector<std::pair<uint16_t, uint16_t>> resp;
  for (size_t i = 0; i < num_regs; i++) {
    uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
    uint16_t val = 0;
    if (addr == registers::ENTERING_WATER) val = 480;  // ABC says "entering" = 48.0
    if (addr == registers::LEAVING_WATER) val = 450;   // ABC says "leaving" = 45.0
    resp.emplace_back(addr, val);
  }
  hub.mock_receive(make_response_42(resp));
  set_millis(250);
  hub.loop();

  // With swap: our EWT sensor should get the LEAVING_WATER register (45.0)
  //            our LWT sensor should get the ENTERING_WATER register (48.0)
  REQUIRE(ewt.has_state_);
  REQUIRE(ewt.state == Catch::Approx(45.0f));
  REQUIRE(lwt.has_state_);
  REQUIRE(lwt.state == Catch::Approx(48.0f));
}

TEST_CASE("water_temps_swapped corrects COP heat register", "[hub][swap][cop]") {
  WaterFurnaceAurora hub;
  sensor::Sensor cop;
  hub.set_cop_sensor(&cop);
  hub.set_axb_override(true);
  hub.set_water_temps_swapped(true);

  set_millis(0);
  // Custom setup with energy monitoring level 2 so COP registers are available
  hub.setup();
  hub.loop();
  hub.mock_get_transmitted();
  complete_tx(hub, 0);
  std::vector<uint16_t> id_values(18, 0x2020);
  hub.mock_receive(make_response_03(id_values));
  set_millis(50);
  hub.loop();

  hub.loop();
  auto tx = hub.mock_get_transmitted();
  size_t num_detect_regs = (tx.size() - 4) / 2;
  std::vector<std::pair<uint16_t, uint16_t>> detect_vals;
  for (size_t i = 0; i < num_detect_regs; i++) {
    uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
    uint16_t val = 3;
    if (addr == registers::THERMOSTAT_INSTALLED) val = 1;
    if (addr == registers::THERMOSTAT_VERSION) val = 300;
    if (addr == registers::AXB_VERSION) val = 200;
    if (addr == registers::BLOWER_TYPE) val = 0;
    if (addr == registers::ENERGY_MONITOR) val = 2;  // full energy monitoring
    if (addr == registers::PUMP_TYPE) val = 0;
    if (addr >= 88 && addr <= 91) val = 0x2020;
    detect_vals.emplace_back(addr, val);
  }
  complete_tx(hub, 50);
  hub.mock_receive(make_response_42(detect_vals));
  set_millis(100);
  hub.loop();

  hub.loop();
  hub.loop();
  hub.mock_get_transmitted();
  complete_tx(hub, 100);
  hub.mock_receive(make_response_42({{3001, 0}, {3322, 0}, {3325, 0}}));
  set_millis(150);
  hub.loop();
  REQUIRE(hub.is_setup_complete());

  // Helper to run a poll with specific register values
  auto run_cop_poll = [&](uint16_t outputs, uint16_t total_watts_h, uint16_t total_watts_l,
                          uint16_t extraction_h, uint16_t extraction_l,
                          uint16_t rejection_h, uint16_t rejection_l,
                          uint32_t time_ms) {
    set_millis(time_ms);
    hub.update();
    auto tx2 = hub.mock_get_transmitted();
    REQUIRE(tx2.size() > 0);
    complete_tx(hub, time_ms);
    size_t nr = (tx2.size() - 4) / 2;
    std::vector<std::pair<uint16_t, uint16_t>> resp;
    for (size_t i = 0; i < nr; i++) {
      uint16_t addr = (tx2[2 + i * 2] << 8) | tx2[3 + i * 2];
      uint16_t val = 0;
      if (addr == registers::SYSTEM_OUTPUTS) val = outputs;
      if (addr == registers::TOTAL_WATTS) val = total_watts_h;
      if (addr == registers::TOTAL_WATTS + 1) val = total_watts_l;
      if (addr == registers::HEAT_OF_EXTRACTION) val = extraction_h;
      if (addr == registers::HEAT_OF_EXTRACTION + 1) val = extraction_l;
      if (addr == registers::HEAT_OF_REJECTION) val = rejection_h;
      if (addr == registers::HEAT_OF_REJECTION + 1) val = rejection_l;
      resp.emplace_back(addr, val);
    }
    hub.mock_receive(make_response_42(resp));
    set_millis(time_ms + 50);
    hub.loop();
  };

  SECTION("heating with swapped temps reads REJECTION register for COP") {
    // Compressor on (CC=0x01), heating (no RV).
    // With swapped temps, ABC board puts heating heat into REJECTION register (wrong sign).
    // total_watts = 1000W, heat_of_rejection = 15000 BTU/h (where it actually ends up),
    // heat_of_extraction = 0 (empty because of sign inversion).
    //
    // COP heating = (ground_btu + watts_btu) / watts_btu
    //             = (15000 + 1000*3.412) / (1000*3.412)
    //             = (15000 + 3412) / 3412 = 18412 / 3412 ≈ 5.39
    run_cop_poll(OUTPUT_CC, 0, 1000, 0, 0, 0, 15000, 200);
    REQUIRE(cop.has_state_);
    REQUIRE(cop.state == Catch::Approx(18412.0f / 3412.0f).margin(0.01f));
  }

  SECTION("cooling with swapped temps reads EXTRACTION register for COP") {
    // Compressor on + reversing valve (CC=0x01 | RV=0x04), cooling mode.
    // With swapped temps, ABC board puts cooling heat into EXTRACTION register.
    // total_watts = 1000W, heat_of_extraction = 15000 BTU/h, heat_of_rejection = 0.
    //
    // COP cooling = (ground_btu - watts_btu) / watts_btu
    //             = (15000 - 3412) / 3412 = 11588 / 3412 ≈ 3.40
    run_cop_poll(OUTPUT_CC | OUTPUT_RV, 0, 1000, 0, 15000, 0, 0, 200);
    REQUIRE(cop.has_state_);
    REQUIRE(cop.state == Catch::Approx(11588.0f / 3412.0f).margin(0.01f));
  }
}

TEST_CASE("water_temps_swapped corrects approach temp in cooling", "[hub][swap][approach]") {
  WaterFurnaceAurora hub;
  sensor::Sensor approach;
  hub.set_approach_temperature_sensor(&approach);
  hub.set_axb_override(true);
  hub.set_water_temps_swapped(true);

  // Custom setup with AXB + refrigeration monitoring
  set_millis(0);
  hub.setup();
  hub.loop();
  hub.mock_get_transmitted();
  complete_tx(hub, 0);
  std::vector<uint16_t> id_values(18, 0x2020);
  hub.mock_receive(make_response_03(id_values));
  set_millis(50);
  hub.loop();

  hub.loop();
  auto tx = hub.mock_get_transmitted();
  size_t num_detect_regs = (tx.size() - 4) / 2;
  std::vector<std::pair<uint16_t, uint16_t>> detect_vals;
  for (size_t i = 0; i < num_detect_regs; i++) {
    uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
    uint16_t val = 3;
    if (addr == registers::THERMOSTAT_INSTALLED) val = 1;
    if (addr == registers::THERMOSTAT_VERSION) val = 300;
    if (addr == registers::AXB_VERSION) val = 200;
    if (addr == registers::BLOWER_TYPE) val = 0;
    if (addr == registers::ENERGY_MONITOR) val = 1;
    if (addr == registers::PUMP_TYPE) val = 0;
    if (addr >= 88 && addr <= 91) val = 0x2020;
    detect_vals.emplace_back(addr, val);
  }
  complete_tx(hub, 50);
  hub.mock_receive(make_response_42(detect_vals));
  set_millis(100);
  hub.loop();

  hub.loop();
  hub.loop();
  hub.mock_get_transmitted();
  complete_tx(hub, 100);
  hub.mock_receive(make_response_42({{3001, 0}, {3322, 0}, {3325, 0}}));
  set_millis(150);
  hub.loop();
  REQUIRE(hub.is_setup_complete());

  // Cooling mode: approach = sat_cond - EWT.
  // With swap, actual EWT is in LEAVING_WATER register.
  // sat_cond = 500 (50.0°F)
  // LEAVING_WATER (actual EWT) = 480 (48.0°F) → approach = 50.0 - 48.0 = 2.0
  // ENTERING_WATER (actual LWT) = 520 (52.0°F) — should NOT be used
  set_millis(200);
  hub.update();
  auto tx2 = hub.mock_get_transmitted();
  REQUIRE(tx2.size() > 0);
  complete_tx(hub, 200);
  size_t nr = (tx2.size() - 4) / 2;
  std::vector<std::pair<uint16_t, uint16_t>> resp;
  for (size_t i = 0; i < nr; i++) {
    uint16_t addr = (tx2[2 + i * 2] << 8) | tx2[3 + i * 2];
    uint16_t val = 0;
    if (addr == registers::SYSTEM_OUTPUTS) val = OUTPUT_CC | OUTPUT_RV;  // cooling
    if (addr == registers::SATURATED_CONDENSER_TEMP) val = 500;           // 50.0°F
    if (addr == registers::LEAVING_WATER) val = 480;                      // 48.0°F (actual EWT)
    if (addr == registers::ENTERING_WATER) val = 520;                     // 52.0°F (actual LWT)
    resp.emplace_back(addr, val);
  }
  hub.mock_receive(make_response_42(resp));
  set_millis(250);
  hub.loop();

  REQUIRE(approach.has_state_);
  // Should use LEAVING_WATER (actual EWT = 48.0) not ENTERING_WATER (actual LWT = 52.0)
  REQUIRE(approach.state == Catch::Approx(2.0f));
}

// ============================================================================
// VS Pump Manual Control
// ============================================================================

TEST_CASE("VS Pump manual control state tracking", "[hub][pump]") {
  WaterFurnaceAurora hub;
  set_millis(0);

  SECTION("initially not in manual control") {
    REQUIRE_FALSE(hub.is_pump_manual_control());
  }

  SECTION("set_pump_manual_control(true) sets state") {
    REQUIRE(hub.set_pump_manual_control(true));
    REQUIRE(hub.is_pump_manual_control());
  }

  SECTION("set_pump_manual_control(false) clears state") {
    hub.set_pump_manual_control(true);
    REQUIRE(hub.is_pump_manual_control());
    REQUIRE(hub.set_pump_manual_control(false));
    REQUIRE_FALSE(hub.is_pump_manual_control());
  }
}


// ============================================================================
// AWL thermostat / humidistat capability (gem-compatible)
// ============================================================================

TEST_CASE("awl_thermostat requires installed and version >= 3.0", "[hub][awl][capability]") {
  SECTION("version 3.00 but not installed") {
    WaterFurnaceAurora hub;
    set_millis(0);
    drive_setup_thermostat(hub, COMPONENT_NOT_INSTALLED, 300);
    REQUIRE(hub.is_setup_complete());
    REQUIRE_FALSE(hub.has_thermostat());
    REQUIRE_FALSE(hub.has_awl_thermostat_controls());
    REQUIRE_FALSE(hub.awl_communicating());
  }

  SECTION("installed + version 3.00") {
    WaterFurnaceAurora hub;
    set_millis(0);
    drive_setup_thermostat(hub, 1, 300);
    REQUIRE(hub.has_thermostat());
    REQUIRE(hub.has_awl_thermostat_controls());
    REQUIRE(hub.awl_communicating());
  }

  SECTION("installed + version 0.00 (dry-contact garbage version)") {
    TestableHub hub;
    set_millis(0);
    drive_setup_thermostat(hub, 1, 0);
    // Installed with v0.00 looks like an unready ABC: detection backs off and
    // retries before accepting the values.
    REQUIRE_FALSE(hub.is_setup_complete());
    REQUIRE(hub.get_state() == State::ERROR_BACKOFF);
    finish_unready_detect(hub, 1, 0, false);
    REQUIRE(hub.is_setup_complete());
    REQUIRE(hub.has_thermostat());
    REQUIRE_FALSE(hub.has_awl_thermostat_controls());
  }

  SECTION("not installed + version 0") {
    WaterFurnaceAurora hub;
    set_millis(0);
    drive_setup_thermostat(hub, COMPONENT_NOT_INSTALLED, 0);
    REQUIRE_FALSE(hub.has_awl_thermostat_controls());
  }
}

TEST_CASE("has_humidistat_targets matches gem", "[hub][awl][humidistat]") {
  SECTION("AWL thermostat without humidifier/dehumidifier/VS") {
    WaterFurnaceAurora hub;
    set_millis(0);
    drive_setup_thermostat(hub, 1, 300, false);
    REQUIRE(hub.has_awl_thermostat_controls());
    REQUIRE_FALSE(hub.has_humidistat_targets());
  }

  SECTION("AWL thermostat with humidifier") {
    WaterFurnaceAurora hub;
    set_millis(0);
    drive_setup_thermostat(hub, 1, 300, true);
    REQUIRE(hub.has_humidifier());
    REQUIRE(hub.has_humidistat_targets());
  }

  SECTION("non-AWL with humidifier") {
    WaterFurnaceAurora hub;
    set_millis(0);
    drive_setup_thermostat(hub, COMPONENT_NOT_INSTALLED, 0, true);
    REQUIRE(hub.has_humidifier());
    REQUIRE_FALSE(hub.has_awl_thermostat_controls());
    REQUIRE_FALSE(hub.has_humidistat_targets());
  }
}


TEST_CASE("Reject thermostat writes without AWL thermostat", "[hub][awl][write]") {
  TestableHub hub;
  set_millis(0);
  drive_setup_thermostat(hub, COMPONENT_NOT_INSTALLED, 0);
  REQUIRE_FALSE(hub.has_awl_thermostat_controls());
  REQUIRE(hub.pending_writes() == 0);

  REQUIRE_FALSE(hub.set_heating_setpoint(70.0f));
  REQUIRE_FALSE(hub.set_cooling_setpoint(74.0f));
  REQUIRE_FALSE(hub.set_hvac_mode(HeatingMode::HEAT));
  REQUIRE_FALSE(hub.set_fan_mode(FanMode::AUTO));
  REQUIRE_FALSE(hub.set_fan_intermittent_on(5));
  REQUIRE_FALSE(hub.set_fan_intermittent_off(10));
  REQUIRE_FALSE(hub.set_humidification_target(40));
  REQUIRE_FALSE(hub.set_dehumidification_target(50));
  REQUIRE_FALSE(hub.set_humidifier_mode(true));
  REQUIRE_FALSE(hub.set_dehumidifier_mode(true));

  REQUIRE(hub.pending_writes() == 0);
}

TEST_CASE("Allow thermostat writes with AWL thermostat", "[hub][awl][write]") {
  TestableHub hub;
  set_millis(0);
  drive_setup_thermostat(hub, 1, 300);
  REQUIRE(hub.has_awl_thermostat_controls());
  REQUIRE(hub.pending_writes() == 0);

  REQUIRE(hub.set_heating_setpoint(70.0f));
  REQUIRE(hub.set_cooling_setpoint(74.0f));
  REQUIRE(hub.set_hvac_mode(HeatingMode::HEAT));
  REQUIRE(hub.set_fan_mode(FanMode::CONTINUOUS));
  REQUIRE(hub.pending_writes() == 4);

  // Humidistat targets still require AWL + humidifier/dehumidifier/VS
  REQUIRE_FALSE(hub.has_humidistat_targets());
  size_t before = hub.pending_writes();
  REQUIRE_FALSE(hub.set_humidification_target(40));
  REQUIRE(hub.pending_writes() == before);
}

TEST_CASE("Allow humidistat target writes when AWL + humidifier", "[hub][awl][write]") {
  TestableHub hub;
  set_millis(0);
  drive_setup_thermostat(hub, 1, 300, true);
  REQUIRE(hub.has_humidistat_targets());
  REQUIRE(hub.set_humidification_target(40));
  REQUIRE(hub.set_dehumidification_target(50));
  REQUIRE(hub.set_humidifier_mode(true));
  REQUIRE(hub.set_dehumidifier_mode(false));
  // Target writes share one register address; mode writes share another — queue coalesces to 2.
  REQUIRE(hub.pending_writes() == 2);
}


TEST_CASE("Non-AWL publish ignores garbage setpoints; EAT climate fallback", "[hub][awl][publish]") {
  WaterFurnaceAurora hub;
  sensor::Sensor heat_sp;
  sensor::Sensor cool_sp;
  hub.set_heating_setpoint_sensor(&heat_sp);
  hub.set_cooling_setpoint_sensor(&cool_sp);

  set_millis(0);
  drive_setup_thermostat(hub, COMPONENT_NOT_INSTALLED, 0);
  REQUIRE_FALSE(hub.has_awl_thermostat_controls());

  set_millis(200);
  hub.update();
  auto tx = hub.mock_get_transmitted();
  REQUIRE(tx.size() > 0);

  // Non-AWL must not poll thermostat setpoint/mode/ambient/fan regs
  std::set<uint16_t> addrs;
  size_t num_regs = (tx.size() - 4) / 2;
  for (size_t i = 0; i < num_regs; i++) {
    uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
    addrs.insert(addr);
  }
  REQUIRE(addrs.count(registers::HEATING_SETPOINT) == 0);
  REQUIRE(addrs.count(registers::COOLING_SETPOINT) == 0);
  REQUIRE(addrs.count(registers::AMBIENT_TEMP) == 0);
  REQUIRE(addrs.count(registers::HEATING_MODE_READ) == 0);
  REQUIRE(addrs.count(registers::FAN_CONFIG) == 0);
  REQUIRE(addrs.count(registers::ENTERING_AIR) == 1);

  complete_tx(hub, 200);
  std::vector<std::pair<uint16_t, uint16_t>> resp_vals;
  for (size_t i = 0; i < num_regs; i++) {
    uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
    uint16_t val = 0;
    if (addr == registers::ENTERING_AIR) val = 740;  // 74.0 F
    // Even if somehow present, garbage should not stick — include in map only if polled
    if (addr == registers::HEATING_SETPOINT) val = 1260;
    if (addr == registers::COOLING_SETPOINT) val = 600;
    resp_vals.emplace_back(addr, val);
  }
  hub.mock_receive(make_response_42(resp_vals));
  set_millis(250);
  hub.loop();

  REQUIRE(std::isnan(hub.get_heating_setpoint()));
  REQUIRE(std::isnan(hub.get_cooling_setpoint()));
  REQUIRE(std::isnan(hub.get_ambient_temperature()));
  REQUIRE(hub.get_entering_air_temperature() == Catch::Approx(74.0f));
  REQUIRE(hub.get_climate_current_temperature_f() == Catch::Approx(74.0f));
  REQUIRE_FALSE(heat_sp.has_state_);
  REQUIRE_FALSE(cool_sp.has_state_);
}

TEST_CASE("has_awl_thermostat override enables thermostat registers", "[hub][awl][override]") {
  SECTION("override forces controls on a thermostat below v3.0") {
    TestableHub hub;
    hub.set_thermostat_profile(ThermostatProfile::AWL);
    set_millis(0);
    drive_setup_thermostat(hub, 0, 200);  // installed, v2.00
    REQUIRE(hub.is_setup_complete());
    REQUIRE(hub.has_awl_thermostat_controls());

    // Thermostat registers are polled again.
    set_millis(200);
    hub.update();
    auto tx = hub.mock_get_transmitted();
    REQUIRE(tx.size() > 0);
    std::set<uint16_t> addrs;
    size_t num_regs = (tx.size() - 4) / 2;
    for (size_t i = 0; i < num_regs; i++)
      addrs.insert(static_cast<uint16_t>((tx[2 + i * 2] << 8) | tx[3 + i * 2]));
    REQUIRE(addrs.count(registers::AMBIENT_TEMP) == 1);
    REQUIRE(addrs.count(registers::HEATING_SETPOINT) == 1);
    REQUIRE(addrs.count(registers::COOLING_SETPOINT) == 1);
    REQUIRE(addrs.count(registers::HEATING_MODE_READ) == 1);
    REQUIRE(addrs.count(registers::FAN_CONFIG) == 1);

    // Writes are accepted and queued.
    REQUIRE(hub.set_heating_setpoint(70.0f));
    REQUIRE(hub.pending_write(0).first == registers::HEATING_SETPOINT_WRITE);
    REQUIRE(hub.set_cooling_setpoint(74.0f));
    REQUIRE(hub.set_hvac_mode(HeatingMode::HEAT));
    REQUIRE(hub.get_hvac_mode() == HeatingMode::HEAT);
  }

  SECTION("without override a v2.00 thermostat stays status-only") {
    TestableHub hub;
    set_millis(0);
    drive_setup_thermostat(hub, 0, 200);
    REQUIRE(hub.is_setup_complete());
    REQUIRE_FALSE(hub.has_awl_thermostat_controls());
    REQUIRE_FALSE(hub.set_heating_setpoint(70.0f));
    REQUIRE_FALSE(hub.set_hvac_mode(HeatingMode::HEAT));
    REQUIRE(hub.pending_writes() == 0);
  }
}

TEST_CASE("Thermostat profiles force the control path", "[hub][awl][profile]") {
  SECTION("hydrostat forces controls on a v2.06 thermostat and tank ranges") {
    TestableHub hub;
    hub.set_thermostat_profile(ThermostatProfile::HYDROSTAT);
    hub.set_heating_setpoint_range(80.0f, 130.0f);
    hub.set_cooling_setpoint_range(40.0f, 85.0f);
    set_millis(0);
    drive_setup_thermostat(hub, 0, 206);  // installed, v2.06
    REQUIRE(hub.is_setup_complete());
    REQUIRE(hub.has_awl_thermostat_controls());

    REQUIRE(hub.set_heating_setpoint(128.0f));
    REQUIRE(hub.pending_write(0).first == registers::HEATING_SETPOINT_WRITE);
    REQUIRE(hub.pending_write(0).second == 1280);
    REQUIRE(hub.set_cooling_setpoint(45.0f));
    REQUIRE(hub.pending_write(1).second == 450);
    REQUIRE_FALSE(hub.set_heating_setpoint(131.0f));
  }

  SECTION("dry_contact forces the status-only path even on a v4.06 unit") {
    TestableHub hub;
    hub.set_thermostat_profile(ThermostatProfile::DRY_CONTACT);
    set_millis(0);
    drive_setup_thermostat(hub, 0, 406);  // installed, v4.06
    REQUIRE(hub.is_setup_complete());
    REQUIRE_FALSE(hub.has_awl_thermostat_controls());
    REQUIRE_FALSE(hub.set_heating_setpoint(70.0f));
    REQUIRE_FALSE(hub.set_hvac_mode(HeatingMode::HEAT));
    REQUIRE(hub.pending_writes() == 0);
  }

  SECTION("auto still follows the installed version") {
    TestableHub hub;
    hub.set_thermostat_profile(ThermostatProfile::AUTO);
    set_millis(0);
    drive_setup_thermostat(hub, 0, 306);
    REQUIRE(hub.has_awl_thermostat_controls());
  }

  SECTION("hydrostat refuses Auto and fan-mode writes") {
    TestableHub hub;
    hub.set_thermostat_profile(ThermostatProfile::HYDROSTAT);
    set_millis(0);
    drive_setup_thermostat(hub, 0, 206);  // installed, v2.06
    REQUIRE(hub.is_setup_complete());

    REQUIRE(hub.hydrostat_profile());
    REQUIRE_FALSE(hub.auto_mode_supported());
    REQUIRE_FALSE(hub.fan_modes_supported());

    REQUIRE_FALSE(hub.set_hvac_mode(HeatingMode::AUTO));
    REQUIRE_FALSE(hub.set_fan_mode(FanMode::CONTINUOUS));
    REQUIRE_FALSE(hub.set_fan_mode(FanMode::AUTO));
    REQUIRE(hub.pending_writes() == 0);

    // The modes a HydroStat does have still write.
    REQUIRE(hub.set_hvac_mode(HeatingMode::HEAT));
    REQUIRE(hub.pending_writes() == 1);  // one queued write per address
    REQUIRE(hub.pending_write(0).first == registers::HEATING_MODE_WRITE);
    REQUIRE(hub.pending_write(0).second == static_cast<uint16_t>(HeatingMode::HEAT));
    REQUIRE(hub.set_hvac_mode(HeatingMode::EHEAT));
    REQUIRE(hub.pending_writes() == 1);
    REQUIRE(hub.pending_write(0).second == static_cast<uint16_t>(HeatingMode::EHEAT));
    REQUIRE(hub.set_hvac_mode(HeatingMode::OFF));
    REQUIRE(hub.pending_write(0).second == 0);
  }

  SECTION("awl profile keeps Auto and fan-mode writes") {
    TestableHub hub;
    hub.set_thermostat_profile(ThermostatProfile::AWL);
    set_millis(0);
    drive_setup_thermostat(hub, 0, 406);  // installed, v4.06

    REQUIRE_FALSE(hub.hydrostat_profile());
    REQUIRE(hub.auto_mode_supported());
    REQUIRE(hub.fan_modes_supported());

    REQUIRE(hub.set_hvac_mode(HeatingMode::AUTO));
    REQUIRE(hub.pending_write(0).first == registers::HEATING_MODE_WRITE);
    REQUIRE(hub.pending_write(0).second == static_cast<uint16_t>(HeatingMode::AUTO));
    REQUIRE(hub.set_fan_mode(FanMode::CONTINUOUS));
    REQUIRE(hub.pending_writes() == 2);
    REQUIRE(hub.pending_write(1).first == registers::FAN_MODE_WRITE);
    REQUIRE(hub.pending_write(1).second == static_cast<uint16_t>(FanMode::CONTINUOUS));
  }
}

TEST_CASE("half-degree setpoint requests move one whole degree", "[hub][awl][setpoint]") {
  TestableHub hub;
  hub.set_thermostat_profile(ThermostatProfile::HYDROSTAT);
  hub.set_heating_setpoint_range(80.0f, 130.0f);
  hub.set_cooling_setpoint_range(40.0f, 85.0f);
  set_millis(0);
  drive_setup_thermostat(hub, 0, 206);  // installed, v2.06
  REQUIRE(hub.is_setup_complete());

  // One 0.5 F tap either way from 125 F reaches 126 or 124, not 125.
  hub.set_cached_setpoints(125.0f, 45.0f);
  REQUIRE(hub.set_heating_setpoint(125.49999f));  // the C round trip value
  REQUIRE(hub.pending_write(0).second == 1260);
  hub.set_cached_setpoints(125.0f, 45.0f);
  REQUIRE(hub.set_heating_setpoint(124.5f));
  REQUIRE(hub.pending_write(0).second == 1240);  // queued write replaced

  // A request nearer a whole degree (a 0.5 C step, for example) rounds as before.
  hub.set_cached_setpoints(125.0f, 45.0f);
  REQUIRE(hub.set_heating_setpoint(124.88f));
  REQUIRE(hub.pending_write(0).second == 1250);
  REQUIRE(hub.set_heating_setpoint(125.96f));
  REQUIRE(hub.pending_write(0).second == 1260);

  // The cooling setpoint takes the same path.
  hub.set_cached_setpoints(125.0f, 45.0f);
  REQUIRE(hub.set_cooling_setpoint(45.5f));
  REQUIRE(hub.pending_write(1).second == 460);
  hub.set_cached_setpoints(125.0f, 45.0f);
  REQUIRE(hub.set_cooling_setpoint(44.5f));
  REQUIRE(hub.pending_write(1).second == 440);

  // With no cached reading yet, a plain nearest-degree round still applies.
  hub.set_cached_setpoints(NAN, NAN);
  REQUIRE(hub.set_heating_setpoint(125.5f));
  REQUIRE(hub.pending_write(0).second == 1260);
}

TEST_CASE("AWL publish accepts valid setpoints and rejects out-of-range", "[hub][awl][publish]") {
  WaterFurnaceAurora hub;
  set_millis(0);
  drive_setup_thermostat(hub, 1, 300);
  REQUIRE(hub.has_awl_thermostat_controls());

  auto run_poll = [&](uint16_t heat_raw, uint16_t cool_raw, uint16_t ambient_raw, uint32_t t) {
    set_millis(t);
    hub.update();
    auto tx = hub.mock_get_transmitted();
    REQUIRE(tx.size() > 0);
    complete_tx(hub, t);
    size_t num_regs = (tx.size() - 4) / 2;
    std::vector<std::pair<uint16_t, uint16_t>> resp_vals;
    for (size_t i = 0; i < num_regs; i++) {
      uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
      uint16_t val = 0;
      if (addr == registers::HEATING_SETPOINT) val = heat_raw;
      if (addr == registers::COOLING_SETPOINT) val = cool_raw;
      if (addr == registers::AMBIENT_TEMP) val = ambient_raw;
      if (addr == registers::ENTERING_AIR) val = 800;  // 80 F EAT differs from ambient
      resp_vals.emplace_back(addr, val);
    }
    hub.mock_receive(make_response_42(resp_vals));
    set_millis(t + 50);
    hub.loop();
  };

  SECTION("valid setpoints and ambient preferred over EAT") {
    run_poll(700, 740, 720, 200);  // 70, 74, 72 F
    REQUIRE(hub.get_heating_setpoint() == Catch::Approx(70.0f));
    REQUIRE(hub.get_cooling_setpoint() == Catch::Approx(74.0f));
    REQUIRE(hub.get_ambient_temperature() == Catch::Approx(72.0f));
    REQUIRE(hub.get_climate_current_temperature_f() == Catch::Approx(72.0f));
  }

  SECTION("out-of-range heating forces NAN") {
    run_poll(700, 740, 720, 200);
    REQUIRE(hub.get_heating_setpoint() == Catch::Approx(70.0f));
    run_poll(1260, 740, 720, 400);  // 126 F garbage
    REQUIRE(std::isnan(hub.get_heating_setpoint()));
    REQUIRE(hub.get_cooling_setpoint() == Catch::Approx(74.0f));
  }
}

TEST_CASE("Humidistat targets not polled without has_humidistat_targets", "[hub][awl][publish]") {
  WaterFurnaceAurora hub;
  set_millis(0);
  drive_setup_thermostat(hub, 1, 300, false);  // AWL, no humidifier
  REQUIRE(hub.has_awl_thermostat_controls());
  REQUIRE_FALSE(hub.has_humidistat_targets());

  // Medium tier every 6th cycle — advance poll counter by calling update multiple times
  // with responses so tier advances. Simpler: request one poll at time where medium applies.
  // poll_tier_counter_ % 6 == 0 on first update after setup.
  set_millis(200);
  hub.update();
  auto tx = hub.mock_get_transmitted();
  std::set<uint16_t> addrs;
  size_t num_regs = (tx.size() - 4) / 2;
  for (size_t i = 0; i < num_regs; i++) {
    uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
    addrs.insert(addr);
  }
  // First poll may or may not be medium tier. Force medium by draining several cycles.
  complete_tx(hub, 200);
  // Feed empty zeros for all requested
  std::vector<std::pair<uint16_t, uint16_t>> resp;
  for (size_t i = 0; i < num_regs; i++) {
    uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
    resp.emplace_back(addr, 0);
  }
  hub.mock_receive(make_response_42(resp));
  set_millis(250);
  hub.loop();

  // Run 6 more full poll cycles to hit medium tier with certainty
  bool saw_medium_without_humidistat = false;
  for (int cycle = 0; cycle < 8; cycle++) {
    uint32_t t = 300 + cycle * 100;
    set_millis(t);
    hub.update();
    tx = hub.mock_get_transmitted();
    if (tx.empty()) continue;
    complete_tx(hub, t);
    num_regs = (tx.size() - 4) / 2;
    addrs.clear();
    resp.clear();
    for (size_t i = 0; i < num_regs; i++) {
      uint16_t addr = (tx[2 + i * 2] << 8) | tx[3 + i * 2];
      addrs.insert(addr);
      resp.emplace_back(addr, 0);
    }
    if (addrs.count(registers::LAST_LOCKOUT_FAULT)) {
      // medium tier
      REQUIRE(addrs.count(registers::HUMIDISTAT_TARGETS) == 0);
      REQUIRE(addrs.count(registers::HUMIDISTAT_SETTINGS) == 0);
      saw_medium_without_humidistat = true;
    }
    hub.mock_receive(make_response_42(resp));
    set_millis(t + 50);
    hub.loop();
  }
  REQUIRE(saw_medium_without_humidistat);
}

TEST_CASE("Humidistat target getters reject unpopulated and out-of-range bytes",
          "[hub][awl][humidistat]") {
  TestableHub hub;
  set_millis(0);
  drive_setup_thermostat(hub, 1, 300, true);  // AWL thermostat + humidifier
  REQUIRE(hub.has_humidistat_targets());

  SECTION("0xFFFF (both bytes 0xFF / 255) is no value") {
    // Water-to-water + AXB + no humidistat reports this even though the
    // register is polled (VS drive / IZ2 present).
    hub.inject_register(registers::HUMIDISTAT_TARGETS, 0xFFFF);
    REQUIRE(std::isnan(hub.get_humidification_target()));
    REQUIRE(std::isnan(hub.get_dehumidification_target()));
  }

  SECTION("0x00 bytes are no value") {
    hub.inject_register(registers::HUMIDISTAT_TARGETS, 0x0000);
    REQUIRE(std::isnan(hub.get_humidification_target()));
    REQUIRE(std::isnan(hub.get_dehumidification_target()));
  }

  SECTION("valid packed targets decode high and low bytes") {
    hub.inject_register(registers::HUMIDISTAT_TARGETS, (40 << 8) | 50);
    REQUIRE(hub.get_humidification_target() == Catch::Approx(40.0f));
    REQUIRE(hub.get_dehumidification_target() == Catch::Approx(50.0f));
  }

  SECTION("one bad byte does not hide the other") {
    hub.inject_register(registers::HUMIDISTAT_TARGETS, (51 << 8) | 55);
    REQUIRE(std::isnan(hub.get_humidification_target()));  // 51 > 50
    REQUIRE(hub.get_dehumidification_target() == Catch::Approx(55.0f));
  }

  SECTION("raw register ignored without humidistat capability") {
    TestableHub dry;
    set_millis(0);
    drive_setup_thermostat(dry, COMPONENT_NOT_INSTALLED, 0, false);
    REQUIRE_FALSE(dry.has_humidistat_targets());
    dry.inject_register(registers::HUMIDISTAT_TARGETS, (40 << 8) | 50);
    REQUIRE(std::isnan(dry.get_humidification_target()));
    REQUIRE(std::isnan(dry.get_dehumidification_target()));
  }
}

TEST_CASE("Humidistat publish skips unpopulated 0xFF", "[hub][awl][publish]") {
  TestableHub hub;
  sensor::Sensor hum;
  sensor::Sensor dehum;
  hub.set_humidification_target_sensor(&hum);
  hub.set_dehumidification_target_sensor(&dehum);

  set_millis(0);
  drive_setup_thermostat(hub, 1, 300, true);
  REQUIRE(hub.has_humidistat_targets());

  RegisterMap regs;
  reg_insert(regs, registers::HUMIDISTAT_TARGETS, 0xFFFF);
  hub.publish_humidity(regs);
  REQUIRE_FALSE(hum.has_state_);
  REQUIRE_FALSE(dehum.has_state_);

  regs.clear();
  reg_insert(regs, registers::HUMIDISTAT_TARGETS, (40 << 8) | 50);
  hub.publish_humidity(regs);
  REQUIRE(hum.has_state_);
  REQUIRE(hum.state == Catch::Approx(40.0f));
  REQUIRE(dehum.has_state_);
  REQUIRE(dehum.state == Catch::Approx(50.0f));
}

// AuroraNumber entity: the reported "Humidification Setpoint"/"Dehumidification
// Setpoint" entities must never publish an unpopulated 0xFF (255 %) byte.
struct TestableNumber : public AuroraNumber {
  void update_now() { this->update_state_(); }
  void control_now(float value) { this->control(value); }
};

TEST_CASE("Number entity rejects 255 % humidistat targets", "[number][humidistat]") {
  set_millis(0);

  SECTION("unpopulated 0xFFFF publishes nothing") {
    TestableHub hub;
    drive_setup_thermostat(hub, 1, 300, true);  // AWL + humidifier
    REQUIRE(hub.has_humidistat_targets());

    TestableNumber hum;
    hum.set_parent(&hub);
    hum.set_type(AuroraNumberType::HUMIDIFICATION_TARGET);
    hum.setup();
    TestableNumber dehum;
    dehum.set_parent(&hub);
    dehum.set_type(AuroraNumberType::DEHUMIDIFICATION_TARGET);
    dehum.setup();

    hub.inject_register(registers::HUMIDISTAT_TARGETS, 0xFFFF);
    hum.update_now();
    dehum.update_now();
    REQUIRE_FALSE(hum.has_state_);
    REQUIRE_FALSE(dehum.has_state_);

    hub.inject_register(registers::HUMIDISTAT_TARGETS, (40 << 8) | 50);
    hum.update_now();
    dehum.update_now();
    REQUIRE(hum.state == Catch::Approx(40.0f));
    REQUIRE(dehum.state == Catch::Approx(50.0f));

    // Back to 0xFF: the last valid value stays, 255 is never published.
    hub.inject_register(registers::HUMIDISTAT_TARGETS, 0xFFFF);
    hum.update_now();
    dehum.update_now();
    REQUIRE(hum.state == Catch::Approx(40.0f));
    REQUIRE(dehum.state == Catch::Approx(50.0f));
    REQUIRE(hum.publish_count_ == 1);
    REQUIRE(dehum.publish_count_ == 1);
  }

  SECTION("no humidistat capability publishes nothing and rejects writes") {
    TestableHub hub;
    drive_setup_thermostat(hub, COMPONENT_NOT_INSTALLED, 0, false);  // AXB-only water-to-water
    REQUIRE_FALSE(hub.has_humidistat_targets());

    TestableNumber hum;
    hum.set_parent(&hub);
    hum.set_type(AuroraNumberType::HUMIDIFICATION_TARGET);
    hum.setup();

    hub.inject_register(registers::HUMIDISTAT_TARGETS, (40 << 8) | 50);
    hum.update_now();
    REQUIRE_FALSE(hum.has_state_);

    hum.control_now(40.0f);
    REQUIRE_FALSE(hum.has_state_);
  }
}

// ============================================================================
// Configurable setpoint ranges — HydroStat water-to-water uses wider tank
// setpoints than an AWL air thermostat (heating 80-140, cooling 40-85).
// ============================================================================

TEST_CASE("Configurable setpoint ranges apply to reads and writes",
          "[hub][setpoint][range]") {
  auto poll_setpoints = [](TestableHub &hub, uint16_t heat_raw, uint16_t cool_raw,
                           uint32_t t) {
    set_millis(t);
    hub.update();
    auto tx = hub.mock_get_transmitted();
    REQUIRE(tx.size() > 0);
    complete_tx(hub, t);
    std::vector<std::pair<uint16_t, uint16_t>> resp;
    size_t n = (tx.size() - 4) / 2;
    for (size_t i = 0; i < n; i++) {
      uint16_t addr = static_cast<uint16_t>((tx[2 + i * 2] << 8) | tx[3 + i * 2]);
      uint16_t val = 0;
      if (addr == registers::HEATING_SETPOINT) val = heat_raw;
      if (addr == registers::COOLING_SETPOINT) val = cool_raw;
      if (addr == registers::AMBIENT_TEMP) val = 1200;
      resp.emplace_back(addr, val);
    }
    hub.mock_receive(make_response_42(resp));
    set_millis(t + 50);
    hub.loop();
  };

  SECTION("wider HydroStat ranges accepted for reads and writes") {
    TestableHub hub;
    hub.set_heating_setpoint_range(80.0f, 140.0f);
    hub.set_cooling_setpoint_range(40.0f, 85.0f);
    set_millis(0);
    drive_setup_thermostat(hub, 0, 300);  // installed, v3.00
    REQUIRE(hub.has_awl_thermostat_controls());

    poll_setpoints(hub, 1300, 450, 200);  // 130 F / 45 F
    REQUIRE(hub.get_heating_setpoint() == Catch::Approx(130.0f));
    REQUIRE(hub.get_cooling_setpoint() == Catch::Approx(45.0f));

    REQUIRE(hub.set_heating_setpoint(128.0f));
    REQUIRE(hub.pending_write(0).first == registers::HEATING_SETPOINT_WRITE);
    REQUIRE(hub.pending_write(0).second == 1280);
    REQUIRE_FALSE(hub.set_heating_setpoint(79.0f));

    REQUIRE(hub.set_cooling_setpoint(85.0f));
    REQUIRE(hub.pending_writes() == 2);
    REQUIRE(hub.pending_write(1).first == registers::COOLING_SETPOINT_WRITE);
    REQUIRE(hub.pending_write(1).second == 850);
    REQUIRE_FALSE(hub.set_cooling_setpoint(86.0f));
  }

  SECTION("default AWL ranges still reject HydroStat values") {
    TestableHub hub;
    set_millis(0);
    drive_setup_thermostat(hub, 0, 300);
    REQUIRE(hub.has_awl_thermostat_controls());

    poll_setpoints(hub, 1300, 450, 200);
    REQUIRE(std::isnan(hub.get_heating_setpoint()));
    REQUIRE(std::isnan(hub.get_cooling_setpoint()));

    REQUIRE_FALSE(hub.set_heating_setpoint(128.0f));
    REQUIRE_FALSE(hub.set_cooling_setpoint(40.0f));
    REQUIRE(hub.pending_writes() == 0);
  }
}

// ============================================================================
// Celsius setpoint rounding — the AWL thermostat stores whole degrees F and
// truncates tenths, so fractional F values landed one degree low.
// ============================================================================

TEST_CASE("Setpoint writes round to whole degrees F", "[hub][setpoint][celsius]") {
  set_millis(0);

  SECTION("heating setpoint rounds instead of truncating") {
    TestableHub hub;
    drive_setup_thermostat(hub, 1, 300);  // AWL thermostat
    REQUIRE(hub.has_awl_thermostat_controls());

    REQUIRE(hub.set_heating_setpoint(70.7f));  // 21.5 C
    REQUIRE(hub.pending_writes() == 1);
    auto w = hub.pending_write(0);
    REQUIRE(w.first == registers::HEATING_SETPOINT_WRITE);
    REQUIRE(w.second == 710);                   // 71 F, not 70 F
    REQUIRE(hub.get_heating_setpoint() == Catch::Approx(71.0f));

    REQUIRE(hub.set_heating_setpoint(71.6f));  // 22.0 C
    REQUIRE(hub.pending_write(0).second == 720);
    REQUIRE(hub.get_heating_setpoint() == Catch::Approx(72.0f));

    REQUIRE(hub.set_heating_setpoint(70.16f));  // 21.2 C
    REQUIRE(hub.pending_write(0).second == 700);
    REQUIRE(hub.get_heating_setpoint() == Catch::Approx(70.0f));
  }

  SECTION("cooling setpoint rounds instead of truncating") {
    TestableHub hub;
    drive_setup_thermostat(hub, 1, 300);
    REQUIRE(hub.set_cooling_setpoint(74.6f));  // 23.7 C
    REQUIRE(hub.pending_write(0).first == registers::COOLING_SETPOINT_WRITE);
    REQUIRE(hub.pending_write(0).second == 750);
    REQUIRE(hub.get_cooling_setpoint() == Catch::Approx(75.0f));
  }

  SECTION("IZ2 zone setpoints round too") {
    TestableHub hub;
    set_millis(1000);
    REQUIRE(hub.set_zone_heating_setpoint(1, 70.7f));
    REQUIRE(hub.pending_write(0).first ==
            registers::IZ2_HEAT_SP_WRITE_BASE);
    REQUIRE(hub.pending_write(0).second == 710);
    // Optimistic cache holds the rounded value, so the climate UI does not
    // flick back to the pre-write value once the cooldown ends.
    REQUIRE(hub.get_zone_data(1).heating_setpoint == Catch::Approx(71.0f));

    REQUIRE(hub.set_zone_cooling_setpoint(1, 74.6f));
    REQUIRE(hub.pending_write(1).first ==
            registers::IZ2_COOL_SP_WRITE_BASE);
    REQUIRE(hub.pending_write(1).second == 750);
    REQUIRE(hub.get_zone_data(1).cooling_setpoint == Catch::Approx(75.0f));
  }

  SECTION("NAN setpoints are rejected without queueing a write") {
    TestableHub hub;
    drive_setup_thermostat(hub, 1, 300);
    REQUIRE(hub.has_awl_thermostat_controls());
    REQUIRE(hub.pending_writes() == 0);

    REQUIRE_FALSE(hub.set_heating_setpoint(NAN));
    REQUIRE_FALSE(hub.set_cooling_setpoint(NAN));
    REQUIRE(hub.pending_writes() == 0);
    REQUIRE(std::isnan(hub.get_heating_setpoint()));
    REQUIRE(std::isnan(hub.get_cooling_setpoint()));

    REQUIRE_FALSE(hub.set_zone_heating_setpoint(1, NAN));
    REQUIRE_FALSE(hub.set_zone_cooling_setpoint(1, NAN));
    REQUIRE(hub.pending_writes() == 0);
    REQUIRE(std::isnan(hub.get_zone_data(1).heating_setpoint));
    REQUIRE(std::isnan(hub.get_zone_data(1).cooling_setpoint));
  }
}

// #38 — detection must retry when the ABC answers before it is ready
// ============================================================================

TEST_CASE("detect_looks_unready_ flags installed boards at v0.00",
          "[hub][setup][detect]") {
  TestableHub hub;

  auto regs = [](std::initializer_list<std::pair<uint16_t, uint16_t>> vals) {
    RegisterMap m(vals.begin(), vals.end());
    std::sort(m.begin(), m.end(),
              [](const auto &a, const auto &b) { return a.first < b.first; });
    return m;
  };

  SECTION("AXB installed with version 0.00") {
    REQUIRE(hub.detect_unready(regs({{registers::AXB_INSTALLED, 1},
                                     {registers::AXB_VERSION, 0}})));
  }

  SECTION("AXB installed with a real version") {
    REQUIRE_FALSE(hub.detect_unready(regs({{registers::AXB_INSTALLED, 0},
                                           {registers::AXB_VERSION, 401}})));
  }

  SECTION("AXB absent with version 0.00 is plausible") {
    REQUIRE_FALSE(hub.detect_unready(regs({{registers::AXB_INSTALLED, 3},
                                           {registers::AXB_VERSION, 0}})));
  }

  SECTION("thermostat installed with version 0.00") {
    REQUIRE(hub.detect_unready(regs({{registers::THERMOSTAT_INSTALLED, 0},
                                     {registers::THERMOSTAT_VERSION, 0}})));
  }

  SECTION("thermostat installed with a real version") {
    REQUIRE_FALSE(hub.detect_unready(regs({{registers::THERMOSTAT_INSTALLED, 0},
                                           {registers::THERMOSTAT_VERSION, 406}})));
  }

  SECTION("IZ2 installed with version 0.00") {
    REQUIRE(hub.detect_unready(regs({{registers::IZ2_INSTALLED, 0},
                                     {registers::IZ2_VERSION, 0}})));
  }

  SECTION("IZ2 unsupported (0xFFFF) with version 0.00 is plausible") {
    REQUIRE_FALSE(hub.detect_unready(regs({{registers::IZ2_INSTALLED, 0xFFFF},
                                           {registers::IZ2_VERSION, 0}})));
  }

  SECTION("all detected boards have real versions") {
    REQUIRE_FALSE(hub.detect_unready(regs({{registers::AXB_INSTALLED, 1},
                                           {registers::AXB_VERSION, 401},
                                           {registers::THERMOSTAT_INSTALLED, 0},
                                           {registers::THERMOSTAT_VERSION, 406},
                                           {registers::IZ2_INSTALLED, 3}})));
  }

  SECTION("AXB unsupported (0xFFFF) with version 0.00 is plausible") {
    REQUIRE_FALSE(hub.detect_unready(regs({{registers::AXB_INSTALLED, 0xFFFF},
                                           {registers::AXB_VERSION, 0}})));
  }

  SECTION("thermostat unsupported (0xFFFF) with version 0.00 is plausible") {
    REQUIRE_FALSE(hub.detect_unready(regs({{registers::THERMOSTAT_INSTALLED, 0xFFFF},
                                           {registers::THERMOSTAT_VERSION, 0}})));
  }
}

TEST_CASE("detect_looks_unready_ honours YAML overrides",
          "[hub][setup][detect]") {
  TestableHub hub;

  auto regs = [](std::initializer_list<std::pair<uint16_t, uint16_t>> vals) {
    RegisterMap m(vals.begin(), vals.end());
    std::sort(m.begin(), m.end(),
              [](const auto &a, const auto &b) { return a.first < b.first; });
    return m;
  };

  SECTION("overridden AXB present at v0.00 is unready") {
    hub.set_axb_override(true);
    REQUIRE(hub.detect_unready(regs({{registers::AXB_VERSION, 0}})));
    REQUIRE_FALSE(hub.detect_unready(regs({{registers::AXB_VERSION, 401}})));
  }

  SECTION("overridden AXB absent is plausible at v0.00") {
    hub.set_axb_override(false);
    REQUIRE_FALSE(hub.detect_unready(regs({{registers::AXB_VERSION, 0}})));
  }

  SECTION("overridden IZ2 present at v0.00 is unready") {
    hub.set_iz2_override(true);
    REQUIRE(hub.detect_unready(regs({{registers::IZ2_VERSION, 0}})));
    REQUIRE_FALSE(hub.detect_unready(regs({{registers::IZ2_VERSION, 100}})));
  }

  SECTION("overridden IZ2 absent is plausible at v0.00") {
    hub.set_iz2_override(false);
    REQUIRE_FALSE(hub.detect_unready(regs({{registers::IZ2_VERSION, 0}})));
  }

  SECTION("overridden AWL thermostat at v0.00 is plausible") {
    hub.set_thermostat_profile(ThermostatProfile::AWL);
    REQUIRE_FALSE(hub.detect_unready(regs({{registers::THERMOSTAT_INSTALLED, 0},
                                           {registers::THERMOSTAT_VERSION, 0}})));
  }

  SECTION("explicit thermostat profiles accept v0.00 and skip the retries") {
    for (auto profile : {ThermostatProfile::AWL, ThermostatProfile::HYDROSTAT,
                         ThermostatProfile::DRY_CONTACT}) {
      TestableHub h;
      h.set_thermostat_profile(profile);
      REQUIRE_FALSE(h.detect_unready(regs({{registers::THERMOSTAT_INSTALLED, 1},
                                           {registers::THERMOSTAT_VERSION, 0}})));
    }
  }
}

namespace {

// Drive setup through the ID exchange and one detect request. Returns the
// addresses requested so the caller can build the response.
std::vector<uint16_t> start_detect_request(WaterFurnaceAurora &hub, uint32_t t) {
  hub.setup();
  hub.loop();
  hub.mock_get_transmitted();
  complete_tx(hub, t);

  // A non-empty model keeps the ERROR_BACKOFF resume path on component
  // detection (it falls back to the ID read when the model is empty).
  std::string id = "NEW066D10HCSS0DN";
  id.resize(36, ' ');
  std::vector<uint16_t> id_values(18, 0);
  for (size_t i = 0; i < 18; i++) {
    id_values[i] = static_cast<uint16_t>(
        (static_cast<uint8_t>(id[i * 2]) << 8) | static_cast<uint8_t>(id[i * 2 + 1]));
  }
  hub.mock_receive(make_response_03(id_values));
  set_millis(t + 50);
  hub.loop();  // process ID -> SETUP_DETECT_COMPONENTS
  hub.loop();  // send detect request
  auto tx = hub.mock_get_transmitted();
  std::vector<uint16_t> addrs;
  size_t num = (tx.size() - 4) / 2;
  for (size_t i = 0; i < num; i++)
    addrs.push_back(static_cast<uint16_t>((tx[2 + i * 2] << 8) | tx[3 + i * 2]));
  return addrs;
}

std::vector<std::pair<uint16_t, uint16_t>>
zeroed_detect(const std::vector<uint16_t> &addrs) {
  std::vector<std::pair<uint16_t, uint16_t>> vals;
  for (auto addr : addrs) vals.emplace_back(addr, 0);
  return vals;
}

std::vector<std::pair<uint16_t, uint16_t>>
good_detect(const std::vector<uint16_t> &addrs) {
  std::vector<std::pair<uint16_t, uint16_t>> vals;
  for (auto addr : addrs) {
    uint16_t val = 3;  // absent for component-status registers
    if (addr == registers::AXB_INSTALLED) val = 1;
    else if (addr == registers::AXB_VERSION) val = 401;
    else if (addr == registers::THERMOSTAT_INSTALLED) val = 1;
    else if (addr == registers::THERMOSTAT_VERSION) val = 406;
    else if (addr == registers::BLOWER_TYPE) val = 2;   // ECM
    else if (addr == registers::ENERGY_MONITOR) val = 2;
    else if (addr == registers::PUMP_TYPE) val = 3;     // VS pump
    else if (addr == registers::AXB_INPUTS) val = 0x080;  // not dehumidifier
    else if (addr >= registers::ABC_PROGRAM && addr <= registers::ABC_PROGRAM + 3) val = 0;
    vals.emplace_back(addr, val);
  }
  return vals;
}

}  // namespace

TEST_CASE("Zeroed detect retries, then a later good detect replaces it",
          "[hub][setup][detect]") {
  TestableHub hub;
  set_millis(0);
  auto addrs = start_detect_request(hub, 0);
  REQUIRE_FALSE(addrs.empty());

  // ABC not ready: every register reads 0.
  complete_tx(hub, 50);
  hub.mock_receive(make_response_42(zeroed_detect(addrs)));
  set_millis(100);
  hub.loop();

  REQUIRE_FALSE(hub.is_setup_complete());
  REQUIRE(hub.get_state() == State::ERROR_BACKOFF);
  REQUIRE(hub.get_detect_retry_count() == 1);
  // Nothing from the unready response was adopted.
  REQUIRE_FALSE(hub.get_axb_status());
  REQUIRE_FALSE(hub.has_thermostat());
  REQUIRE_FALSE(hub.has_iz2());

  // After the delay the hub re-runs detection.
  uint32_t retry_at = 100 + WaterFurnaceAurora::DETECT_RETRY_DELAY_MS + 1;
  set_millis(retry_at);
  hub.loop();  // ERROR_BACKOFF -> SETUP_DETECT_COMPONENTS
  REQUIRE(hub.get_state() == State::SETUP_DETECT_COMPONENTS);
  hub.loop();  // send detect
  auto tx = hub.mock_get_transmitted();
  REQUIRE(tx.size() > 0);

  addrs.clear();
  size_t num = (tx.size() - 4) / 2;
  for (size_t i = 0; i < num; i++)
    addrs.push_back(static_cast<uint16_t>((tx[2 + i * 2] << 8) | tx[3 + i * 2]));

  complete_tx(hub, retry_at);
  hub.mock_receive(make_response_42(good_detect(addrs)));
  set_millis(retry_at + 50);
  hub.loop();  // process detect -> SETUP_DETECT_VS
  hub.loop();  // send VS probe
  hub.mock_get_transmitted();
  complete_tx(hub, retry_at + 50);
  hub.mock_receive(make_response_42({{3001, 1}, {3322, 0}, {3325, 0}}));
  set_millis(retry_at + 100);
  hub.loop();

  REQUIRE(hub.is_setup_complete());
  REQUIRE(hub.get_axb_status());
  REQUIRE(hub.awl_axb_controls());  // v4.01
  REQUIRE(hub.has_thermostat());
  REQUIRE(hub.has_awl_thermostat_controls());  // v4.06
  REQUIRE_FALSE(hub.has_iz2());
  REQUIRE(hub.ecm_blower());
  REQUIRE(hub.vs_pump());
  REQUIRE_FALSE(hub.has_dehumidifier());
  REQUIRE(hub.get_detect_retry_count() == 0);

  // Poll list was rebuilt from the good detect: AWL ambient is now polled.
  set_millis(retry_at + 200);
  hub.update();
  tx = hub.mock_get_transmitted();
  std::set<uint16_t> polled;
  num = (tx.size() - 4) / 2;
  for (size_t i = 0; i < num; i++)
    polled.insert(static_cast<uint16_t>((tx[2 + i * 2] << 8) | tx[3 + i * 2]));
  REQUIRE(polled.count(registers::AMBIENT_TEMP) == 1);
}

TEST_CASE("Detect retries do not flap the connected sensor",
          "[hub][setup][detect]") {
  // Retry delay must stay well below the default connected timeout, otherwise
  // loop() marks the hub disconnected just before each retry response arrives.
  STATIC_REQUIRE(WaterFurnaceAurora::DETECT_RETRY_DELAY_MS <
                 WaterFurnaceAurora::DEFAULT_CONNECTED_TIMEOUT_MS);

  TestableHub hub;
  set_millis(0);
  auto addrs = start_detect_request(hub, 0);

  complete_tx(hub, 50);
  hub.mock_receive(make_response_42(zeroed_detect(addrs)));
  set_millis(100);
  hub.loop();
  REQUIRE(hub.get_state() == State::ERROR_BACKOFF);
  REQUIRE(hub.is_connected());

  // Walk the whole backoff; connectivity must hold until the retry is sent.
  for (uint32_t t = 100; t < 100 + WaterFurnaceAurora::DETECT_RETRY_DELAY_MS; t += 1000) {
    set_millis(t);
    hub.loop();
    REQUIRE(hub.is_connected());
  }
}

TEST_CASE("Detect response resets the setup retry counter",
          "[hub][setup][detect]") {
  TestableHub hub;
  set_millis(0);
  auto addrs = start_detect_request(hub, 0);
  hub.set_setup_retry_count(5);  // MAX_SETUP_RETRIES

  complete_tx(hub, 50);
  hub.mock_receive(make_response_42(zeroed_detect(addrs)));
  set_millis(100);
  hub.loop();

  REQUIRE(hub.get_state() == State::ERROR_BACKOFF);
  REQUIRE(hub.get_setup_retry_count() == 0);
}

TEST_CASE("Detection accepts unready values after max retries",
          "[hub][setup][detect]") {
  TestableHub hub;
  set_millis(0);
  auto addrs = start_detect_request(hub, 0);
  uint32_t t = 50;

  // First MAX_DETECT_RETRIES unready responses all back off.
  for (uint8_t i = 0; i < WaterFurnaceAurora::MAX_DETECT_RETRIES; i++) {
    complete_tx(hub, t);
    hub.mock_receive(make_response_42(zeroed_detect(addrs)));
    set_millis(t + 50);
    hub.loop();
    REQUIRE(hub.get_detect_retry_count() == i + 1);
    REQUIRE(hub.get_state() == State::ERROR_BACKOFF);

    t += 50 + WaterFurnaceAurora::DETECT_RETRY_DELAY_MS;
    set_millis(t);
    hub.loop();  // backoff expires
    hub.loop();  // send detect again
    auto tx = hub.mock_get_transmitted();
    addrs.clear();
    size_t num = (tx.size() - 4) / 2;
    for (size_t k = 0; k < num; k++)
      addrs.push_back(static_cast<uint16_t>((tx[2 + k * 2] << 8) | tx[3 + k * 2]));
  }

  // Next unready response is accepted so a genuine 0.00 cannot loop forever.
  complete_tx(hub, t);
  hub.mock_receive(make_response_42(zeroed_detect(addrs)));
  set_millis(t + 50);
  hub.loop();
  REQUIRE(hub.get_state() == State::SETUP_DETECT_VS);  // proceeded past detect
  REQUIRE(hub.get_detect_retry_count() == WaterFurnaceAurora::MAX_DETECT_RETRIES);
}
