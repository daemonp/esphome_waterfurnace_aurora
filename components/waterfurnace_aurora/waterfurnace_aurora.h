#pragma once

#include "esphome/core/component.h"
#include "esphome/core/gpio.h"
#include "esphome/components/uart/uart.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"

#ifdef USE_API_CUSTOM_SERVICES
#include "esphome/components/api/custom_api_device.h"
#endif

#include "registers.h"
#include "protocol.h"

#include <array>
#include <cmath>
#include <cstring>
#include <functional>
#include <optional>
#include <utility>
#include <vector>

namespace esphome {
namespace waterfurnace_aurora {

// ============================================================================
// State Machine
// ============================================================================

// How the thermostat/AWL register path behaves. `auto` keeps the original
// version-based detection; the other profiles force it on or off.
enum class ThermostatProfile : uint8_t {
  AUTO = 0,         // detect: installed and version >= 3.0
  AWL = 1,          // force on with the air-thermostat setpoint ranges
  HYDROSTAT = 2,    // force on with the water-to-water tank setpoint ranges
  DRY_CONTACT = 3,  // force off (status-only, no 502/745/746/12006 control)
};

enum class State : uint8_t {
  SETUP_READ_ID,            // Read model/serial/program info
  SETUP_DETECT_COMPONENTS,  // Detect AXB, VS Drive, IZ2, blower, pump, energy
  SETUP_DETECT_VS,          // VS Drive probe (optional second detect step)
  IDLE,                     // Ready for next operation
  WAITING_RESPONSE,         // Request on the wire, collecting response bytes
  ERROR_BACKOFF,            // Communication error, waiting before retry
};

// Identifies what type of request is currently in-flight (for response routing)
enum class PendingRequest : uint8_t {
  NONE,
  SETUP_ID,          // func 0x03 read for model/serial
  SETUP_DETECT,      // func 0x42 read for hardware detection
  SETUP_VS_PROBE,    // func 0x42 read for VS drive probing
  POLL_REGISTERS,    // func 0x42 read for normal polling (first batch)
  POLL_REGISTERS_MEDIUM, // func 0x42 read for medium-tier overflow (second batch)
  POLL_FAULT_HISTORY,// func 0x03 read for fault history
  POLL_DEALER_INFO,  // func 0x03 read for dealer information
  WRITE_SINGLE,      // func 0x06 write
  // Note: func 0x43 (batch write) is supported by the protocol layer but NOT used
  // by the hub. The Aurora firmware rejects 0x43 with error 0x02. All writes use
  // individual 0x06 calls, matching the ccutrer/waterfurnace_aurora Ruby gem behavior.
};

// ============================================================================
// Hub Class
// ============================================================================

class WaterFurnaceAurora : public PollingComponent, public uart::UARTDevice
#ifdef USE_API_CUSTOM_SERVICES
    , public api::CustomAPIDevice
#endif
{
 public:
  // --- Timing constants ---
  static constexpr uint32_t RESPONSE_TIMEOUT_MS = 2000;
  static constexpr uint32_t ERROR_BACKOFF_MS = 5000;
  static constexpr size_t MAX_LISTENERS = 16;
  static constexpr uint32_t DEFAULT_CONNECTED_TIMEOUT_MS = 30000;
  static constexpr uint32_t WRITE_COOLDOWN_MS = 7000;
  /// How long to wait before re-running hardware detection when the ABC
  /// answers with unpopulated (v0.00) values right after a power-up.
  static constexpr uint32_t DETECT_RETRY_DELAY_MS = 15000;
  static constexpr uint8_t MAX_DETECT_RETRIES = 10;

  WaterFurnaceAurora() = default;

  void setup() override;
  void loop() override;
  void update() override;
  void dump_config() override;
  void on_shutdown() override;
  
  float get_setup_priority() const override { return setup_priority::DATA; }

  void set_address(uint8_t address) { this->address_ = address; }
  void set_flow_control_pin(GPIOPin *pin) { this->flow_control_pin_ = pin; }
  void set_read_retries(uint8_t retries) { this->read_retries_ = retries; }

  // Hardware override setters (skip auto-detection when set)
  void set_thermostat_profile(ThermostatProfile profile) {
    this->thermostat_profile_ = profile;
  }
  void set_thermostat_profile(uint8_t profile) {
    this->thermostat_profile_ = static_cast<ThermostatProfile>(profile);
  }
  // std::optional tri-state: unset = auto-detect, value = force that result.
  void set_axb_override(bool value) { this->axb_override_ = value; }
  void set_vs_drive_override(bool value) { this->vs_drive_override_ = value; }
  void set_iz2_override(bool value) { this->iz2_override_ = value; }
  void set_iz2_zones_override(uint8_t value) { this->iz2_zones_override_ = value; }
  void set_heating_setpoint_range(float min_f, float max_f) {
    this->heating_setpoint_min_ = min_f;
    this->heating_setpoint_max_ = max_f;
  }
  void set_cooling_setpoint_range(float min_f, float max_f) {
    this->cooling_setpoint_min_ = min_f;
    this->cooling_setpoint_max_ = max_f;
  }
  void set_water_temps_swapped(bool value) { this->water_temps_swapped_ = value; }

  // Connected sensor
  void set_connected_sensor(binary_sensor::BinarySensor *sensor) { this->connected_sensor_ = sensor; }
  void set_connected_timeout(uint32_t ms) { this->connected_timeout_ = ms; }

  // Register sensors
  void set_entering_air_temperature_sensor(sensor::Sensor *sensor) { this->entering_air_temperature_sensor_ = sensor; }
  void set_leaving_air_temperature_sensor(sensor::Sensor *sensor) { this->leaving_air_temperature_sensor_ = sensor; }
  void set_ambient_temperature_sensor(sensor::Sensor *sensor) { this->ambient_temperature_sensor_ = sensor; }
  void set_outdoor_temperature_sensor(sensor::Sensor *sensor) { this->outdoor_temperature_sensor_ = sensor; }
  void set_entering_water_temperature_sensor(sensor::Sensor *sensor) { this->entering_water_temperature_sensor_ = sensor; }
  void set_leaving_water_temperature_sensor(sensor::Sensor *sensor) { this->leaving_water_temperature_sensor_ = sensor; }
  void set_heating_setpoint_sensor(sensor::Sensor *sensor) { this->heating_setpoint_sensor_ = sensor; }
  void set_cooling_setpoint_sensor(sensor::Sensor *sensor) { this->cooling_setpoint_sensor_ = sensor; }
  void set_humidity_sensor(sensor::Sensor *sensor) { this->humidity_sensor_ = sensor; }
  void set_compressor_speed_sensor(sensor::Sensor *sensor) { this->compressor_speed_sensor_ = sensor; }
  void set_total_watts_sensor(sensor::Sensor *sensor) { this->total_watts_sensor_ = sensor; }
  void set_compressor_watts_sensor(sensor::Sensor *sensor) { this->compressor_watts_sensor_ = sensor; }
  void set_blower_watts_sensor(sensor::Sensor *sensor) { this->blower_watts_sensor_ = sensor; }
  void set_aux_heat_watts_sensor(sensor::Sensor *sensor) { this->aux_heat_watts_sensor_ = sensor; }
  void set_pump_watts_sensor(sensor::Sensor *sensor) { this->pump_watts_sensor_ = sensor; }
  void set_line_voltage_sensor(sensor::Sensor *sensor) { this->line_voltage_sensor_ = sensor; }
  void set_waterflow_sensor(sensor::Sensor *sensor) { this->waterflow_sensor_ = sensor; }
  void set_loop_pressure_sensor(sensor::Sensor *sensor) { this->loop_pressure_sensor_ = sensor; }
  void set_dhw_temperature_sensor(sensor::Sensor *sensor) { this->dhw_temperature_sensor_ = sensor; }
  void set_dhw_setpoint_sensor(sensor::Sensor *sensor) { this->dhw_setpoint_sensor_ = sensor; }
  void set_fault_code_sensor(sensor::Sensor *sensor) { this->fault_code_sensor_ = sensor; }
  void set_discharge_pressure_sensor(sensor::Sensor *sensor) { this->discharge_pressure_sensor_ = sensor; }
  void set_suction_pressure_sensor(sensor::Sensor *sensor) { this->suction_pressure_sensor_ = sensor; }
  void set_eev_open_percentage_sensor(sensor::Sensor *sensor) { this->eev_open_percentage_sensor_ = sensor; }
  void set_superheat_temperature_sensor(sensor::Sensor *sensor) { this->superheat_temperature_sensor_ = sensor; }
  void set_cooling_liquid_line_temperature_sensor(sensor::Sensor *sensor) { this->cooling_liquid_line_temperature_sensor_ = sensor; }
  void set_air_coil_temperature_sensor(sensor::Sensor *sensor) { this->air_coil_temperature_sensor_ = sensor; }
  void set_line_voltage_setting_sensor(sensor::Sensor *sensor) { this->line_voltage_setting_sensor_ = sensor; }
  void set_anti_short_cycle_sensor(sensor::Sensor *sensor) { this->anti_short_cycle_sensor_ = sensor; }
  
  // Additional compressor drive sensors
  void set_compressor_desired_speed_sensor(sensor::Sensor *sensor) { this->compressor_desired_speed_sensor_ = sensor; }
  void set_discharge_temperature_sensor(sensor::Sensor *sensor) { this->discharge_temperature_sensor_ = sensor; }
  void set_suction_temperature_sensor(sensor::Sensor *sensor) { this->suction_temperature_sensor_ = sensor; }
  void set_compressor_drive_temperature_sensor(sensor::Sensor *sensor) { this->compressor_drive_temperature_sensor_ = sensor; }
  void set_compressor_inverter_temperature_sensor(sensor::Sensor *sensor) { this->compressor_inverter_temperature_sensor_ = sensor; }
  
  // Additional compressor drive sensors
  void set_compressor_fan_speed_sensor(sensor::Sensor *sensor) { this->compressor_fan_speed_sensor_ = sensor; }
  void set_compressor_ambient_temperature_sensor(sensor::Sensor *sensor) { this->compressor_ambient_temperature_sensor_ = sensor; }
  void set_compressor_drive_watts_sensor(sensor::Sensor *sensor) { this->compressor_drive_watts_sensor_ = sensor; }
  void set_saturated_evaporator_discharge_temperature_sensor(sensor::Sensor *sensor) { this->saturated_evaporator_discharge_temperature_sensor_ = sensor; }
  void set_aux_heat_stage_sensor(sensor::Sensor *sensor) { this->aux_heat_stage_sensor_ = sensor; }
  
  // Compressor drive additional diagnostics
  void set_compressor_entering_water_temperature_sensor(sensor::Sensor *sensor) { this->compressor_entering_water_temperature_sensor_ = sensor; }
  void set_compressor_line_voltage_sensor(sensor::Sensor *sensor) { this->compressor_line_voltage_sensor_ = sensor; }
  void set_compressor_thermo_power_sensor(sensor::Sensor *sensor) { this->compressor_thermo_power_sensor_ = sensor; }
  void set_compressor_supply_voltage_sensor(sensor::Sensor *sensor) { this->compressor_supply_voltage_sensor_ = sensor; }
  void set_compressor_udc_voltage_sensor(sensor::Sensor *sensor) { this->compressor_udc_voltage_sensor_ = sensor; }
  
  // AXB current sensors
  void set_blower_amps_sensor(sensor::Sensor *sensor) { this->blower_amps_sensor_ = sensor; }
  void set_aux_amps_sensor(sensor::Sensor *sensor) { this->aux_amps_sensor_ = sensor; }
  void set_compressor_1_amps_sensor(sensor::Sensor *sensor) { this->compressor_1_amps_sensor_ = sensor; }
  void set_compressor_2_amps_sensor(sensor::Sensor *sensor) { this->compressor_2_amps_sensor_ = sensor; }

  // IZ2 desired speed sensors
  void set_iz2_compressor_speed_sensor(sensor::Sensor *sensor) { this->iz2_compressor_speed_sensor_ = sensor; }
  void set_iz2_blower_speed_sensor(sensor::Sensor *sensor) { this->iz2_blower_speed_sensor_ = sensor; }
  void set_iz2_fan_demand_sensor(sensor::Sensor *sensor) { this->iz2_fan_demand_sensor_ = sensor; }
  void set_iz2_unit_demand_sensor(sensor::Sensor *sensor) { this->iz2_unit_demand_sensor_ = sensor; }

  // Derived sensors
  void set_cop_sensor(sensor::Sensor *sensor) { this->cop_sensor_ = sensor; }
  void set_water_delta_t_sensor(sensor::Sensor *sensor) { this->water_delta_t_sensor_ = sensor; }
  void set_approach_temperature_sensor(sensor::Sensor *sensor) { this->approach_temperature_sensor_ = sensor; }

  // Blower/ECM sensors
  void set_blower_speed_sensor(sensor::Sensor *sensor) { this->blower_speed_sensor_ = sensor; }
  void set_blower_only_speed_sensor(sensor::Sensor *sensor) { this->blower_only_speed_sensor_ = sensor; }
  void set_low_compressor_speed_sensor(sensor::Sensor *sensor) { this->low_compressor_speed_sensor_ = sensor; }
  void set_high_compressor_speed_sensor(sensor::Sensor *sensor) { this->high_compressor_speed_sensor_ = sensor; }
  void set_aux_heat_speed_sensor(sensor::Sensor *sensor) { this->aux_heat_speed_sensor_ = sensor; }
  
  // Pump sensors
  void set_pump_speed_sensor(sensor::Sensor *sensor) { this->pump_speed_sensor_ = sensor; }
  void set_pump_min_speed_sensor(sensor::Sensor *sensor) { this->pump_min_speed_sensor_ = sensor; }
  void set_pump_max_speed_sensor(sensor::Sensor *sensor) { this->pump_max_speed_sensor_ = sensor; }
  
  // Refrigeration monitoring sensors
  void set_heating_liquid_line_temperature_sensor(sensor::Sensor *sensor) { this->heating_liquid_line_temperature_sensor_ = sensor; }
  void set_saturated_condenser_temperature_sensor(sensor::Sensor *sensor) { this->saturated_condenser_temperature_sensor_ = sensor; }
  void set_subcool_temperature_sensor(sensor::Sensor *sensor) { this->subcool_temperature_sensor_ = sensor; }
  void set_heat_of_extraction_sensor(sensor::Sensor *sensor) { this->heat_of_extraction_sensor_ = sensor; }
  void set_heat_of_rejection_sensor(sensor::Sensor *sensor) { this->heat_of_rejection_sensor_ = sensor; }
  
  // AXB diagnostic sensors
  void set_axb_leaving_air_temperature_sensor(sensor::Sensor *sensor) { this->axb_leaving_air_temperature_sensor_ = sensor; }
  void set_axb_suction_temperature_sensor(sensor::Sensor *sensor) { this->axb_suction_temperature_sensor_ = sensor; }
  void set_saturated_evaporator_temperature_sensor(sensor::Sensor *sensor) { this->saturated_evaporator_temperature_sensor_ = sensor; }
  void set_axb_superheat_sensor(sensor::Sensor *sensor) { this->axb_superheat_sensor_ = sensor; }
  void set_vapor_injector_open_sensor(sensor::Sensor *sensor) { this->vapor_injector_open_sensor_ = sensor; }

  // EEV2 sensors
  void set_eev_superheat_sensor(sensor::Sensor *sensor) { this->eev_superheat_sensor_ = sensor; }
  void set_eev_open_sensor(sensor::Sensor *sensor) { this->eev_open_sensor_ = sensor; }
  void set_eev_suction_temperature_sensor(sensor::Sensor *sensor) { this->eev_suction_temperature_sensor_ = sensor; }
  void set_eev_saturated_suction_temperature_sensor(sensor::Sensor *sensor) { this->eev_saturated_suction_temperature_sensor_ = sensor; }
  void set_eev2_ctl_sensor(text_sensor::TextSensor *sensor) { this->eev2_ctl_sensor_ = sensor; }

  // Configuration/settings sensors (gap 11)
  void set_brine_type_sensor(text_sensor::TextSensor *sensor) { this->brine_type_sensor_ = sensor; }
  void set_flow_meter_type_sensor(text_sensor::TextSensor *sensor) { this->flow_meter_type_sensor_ = sensor; }
  void set_smartgrid_action_sensor(text_sensor::TextSensor *sensor) { this->smartgrid_action_sensor_ = sensor; }
  void set_ha_alarm_1_action_sensor(text_sensor::TextSensor *sensor) { this->ha_alarm_1_action_sensor_ = sensor; }
  void set_ha_alarm_2_action_sensor(text_sensor::TextSensor *sensor) { this->ha_alarm_2_action_sensor_ = sensor; }
  void set_energy_phase_type_sensor(text_sensor::TextSensor *sensor) { this->energy_phase_type_sensor_ = sensor; }
  void set_off_time_length_sensor(sensor::Sensor *sensor) { this->off_time_length_sensor_ = sensor; }
  void set_power_adj_factor_l_sensor(sensor::Sensor *sensor) { this->power_adj_factor_l_sensor_ = sensor; }
  void set_power_adj_factor_h_sensor(sensor::Sensor *sensor) { this->power_adj_factor_h_sensor_ = sensor; }
  void set_smartgrid_trigger_binary_sensor(binary_sensor::BinarySensor *sensor) { this->smartgrid_trigger_sensor_ = sensor; }
  void set_ha_alarm_1_trigger_binary_sensor(binary_sensor::BinarySensor *sensor) { this->ha_alarm_1_trigger_sensor_ = sensor; }
  void set_ha_alarm_2_trigger_binary_sensor(binary_sensor::BinarySensor *sensor) { this->ha_alarm_2_trigger_sensor_ = sensor; }

  // Condensate sensor (gap 13)
  void set_condensate_sensor(sensor::Sensor *sensor) { this->condensate_sensor_ = sensor; }

  // Compressor drive 3200-range alt diagnostics (gap 14)
  void set_compressor_derate_alt_sensor(text_sensor::TextSensor *sensor) { this->compressor_derate_alt_sensor_ = sensor; }
  void set_compressor_safe_mode_alt_sensor(text_sensor::TextSensor *sensor) { this->compressor_safe_mode_alt_sensor_ = sensor; }
  void set_compressor_alarm_alt_sensor(text_sensor::TextSensor *sensor) { this->compressor_alarm_alt_sensor_ = sensor; }

  // Compressor drive EEV2 Ctl (gap 15)
  void set_compressor_eev2_ctl_sensor(text_sensor::TextSensor *sensor) { this->compressor_eev2_ctl_sensor_ = sensor; }

  // Dealer information (gap 19)
  void set_dealer_name_sensor(text_sensor::TextSensor *sensor) { this->dealer_name_sensor_ = sensor; }
  void set_dealer_phone_sensor(text_sensor::TextSensor *sensor) { this->dealer_phone_sensor_ = sensor; }
  void set_dealer_address_1_sensor(text_sensor::TextSensor *sensor) { this->dealer_address_1_sensor_ = sensor; }
  void set_dealer_address_2_sensor(text_sensor::TextSensor *sensor) { this->dealer_address_2_sensor_ = sensor; }
  void set_dealer_email_sensor(text_sensor::TextSensor *sensor) { this->dealer_email_sensor_ = sensor; }
  void set_dealer_website_sensor(text_sensor::TextSensor *sensor) { this->dealer_website_sensor_ = sensor; }

  // Humidifier sensors
  void set_humidification_target_sensor(sensor::Sensor *sensor) { this->humidification_target_sensor_ = sensor; }
  void set_dehumidification_target_sensor(sensor::Sensor *sensor) { this->dehumidification_target_sensor_ = sensor; }
  
  // Binary sensors
  void set_compressor_running_binary_sensor(binary_sensor::BinarySensor *sensor) { this->compressor_running_sensor_ = sensor; }
  void set_blower_running_binary_sensor(binary_sensor::BinarySensor *sensor) { this->blower_running_sensor_ = sensor; }
  void set_aux_heat_running_binary_sensor(binary_sensor::BinarySensor *sensor) { this->aux_heat_running_sensor_ = sensor; }
  void set_dhw_running_binary_sensor(binary_sensor::BinarySensor *sensor) { this->dhw_running_sensor_ = sensor; }
  void set_locked_out_binary_sensor(binary_sensor::BinarySensor *sensor) { this->locked_out_sensor_ = sensor; }
  void set_loop_pump_running_binary_sensor(binary_sensor::BinarySensor *sensor) { this->loop_pump_running_sensor_ = sensor; }
  void set_humidifier_running_binary_sensor(binary_sensor::BinarySensor *sensor) { this->humidifier_running_sensor_ = sensor; }
  void set_dehumidifier_running_binary_sensor(binary_sensor::BinarySensor *sensor) { this->dehumidifier_running_sensor_ = sensor; }
  void set_low_pressure_switch_binary_sensor(binary_sensor::BinarySensor *sensor) { this->low_pressure_switch_sensor_ = sensor; }
  void set_high_pressure_switch_binary_sensor(binary_sensor::BinarySensor *sensor) { this->high_pressure_switch_sensor_ = sensor; }
  void set_emergency_shutdown_binary_sensor(binary_sensor::BinarySensor *sensor) { this->emergency_shutdown_sensor_ = sensor; }
  void set_load_shed_binary_sensor(binary_sensor::BinarySensor *sensor) { this->load_shed_sensor_ = sensor; }
  void set_fan_call_binary_sensor(binary_sensor::BinarySensor *sensor) { this->fan_call_sensor_ = sensor; }
  void set_derated_binary_sensor(binary_sensor::BinarySensor *sensor) { this->derated_sensor_ = sensor; }
  void set_safe_mode_binary_sensor(binary_sensor::BinarySensor *sensor) { this->safe_mode_sensor_ = sensor; }
  void set_diverting_valve_binary_sensor(binary_sensor::BinarySensor *sensor) { this->diverting_valve_sensor_ = sensor; }

  // Individual fault history counters (E1-E99)
  static constexpr size_t FAULT_COUNTER_COUNT = 99;
  void set_fault_counter_sensor(uint8_t index, sensor::Sensor *sensor) {
    if (index < FAULT_COUNTER_COUNT) this->fault_counter_sensors_[index] = sensor;
  }
  bool has_any_fault_counter_sensor() const { return this->has_any_fault_counter_sensor_; }
  void set_has_any_fault_counter_sensor() { this->has_any_fault_counter_sensor_ = true; }

  // Text sensors
  void set_current_mode_sensor(text_sensor::TextSensor *sensor) { this->current_mode_sensor_ = sensor; }
  void set_fault_description_sensor(text_sensor::TextSensor *sensor) { this->fault_description_sensor_ = sensor; }
  void set_hvac_mode_sensor(text_sensor::TextSensor *sensor) { this->hvac_mode_sensor_ = sensor; }
  void set_fan_mode_sensor(text_sensor::TextSensor *sensor) { this->fan_mode_sensor_ = sensor; }
  void set_model_number_sensor(text_sensor::TextSensor *sensor) { this->model_number_sensor_ = sensor; }
  void set_serial_number_sensor(text_sensor::TextSensor *sensor) { this->serial_number_sensor_ = sensor; }
  void set_fault_history_sensor(text_sensor::TextSensor *sensor) { this->fault_history_sensor_ = sensor; }
  void set_hardware_config_sensor(text_sensor::TextSensor *sensor) { this->hardware_config_sensor_ = sensor; }
  void set_compressor_derate_sensor(text_sensor::TextSensor *sensor) { this->compressor_derate_sensor_ = sensor; }
  void set_compressor_safe_mode_sensor(text_sensor::TextSensor *sensor) { this->compressor_safe_mode_sensor_ = sensor; }
  void set_compressor_alarm_sensor(text_sensor::TextSensor *sensor) { this->compressor_alarm_sensor_ = sensor; }
  void set_axb_inputs_sensor(text_sensor::TextSensor *sensor) { this->axb_inputs_sensor_ = sensor; }
  void set_humidifier_mode_sensor(text_sensor::TextSensor *sensor) { this->humidifier_mode_sensor_ = sensor; }
  void set_dehumidifier_mode_sensor(text_sensor::TextSensor *sensor) { this->dehumidifier_mode_sensor_ = sensor; }
  void set_pump_type_sensor(text_sensor::TextSensor *sensor) { this->pump_type_sensor_ = sensor; }
  void set_lockout_fault_code_sensor(sensor::Sensor *sensor) { this->lockout_fault_code_sensor_ = sensor; }
  void set_lockout_fault_description_sensor(text_sensor::TextSensor *sensor) { this->lockout_fault_description_sensor_ = sensor; }
  void set_outputs_at_lockout_sensor(text_sensor::TextSensor *sensor) { this->outputs_at_lockout_sensor_ = sensor; }
  void set_inputs_at_lockout_sensor(text_sensor::TextSensor *sensor) { this->inputs_at_lockout_sensor_ = sensor; }

  // Control methods — now queue writes instead of blocking
  void write_register(uint16_t addr, uint16_t value);
  
  bool set_heating_setpoint(float temp);
  bool set_cooling_setpoint(float temp);
  bool set_hvac_mode(HeatingMode mode);
  bool set_fan_mode(FanMode mode);
  bool set_dhw_enabled(bool enabled);
  bool set_dhw_setpoint(float temp);
  
  // Blower speed controls
  bool set_blower_only_speed(uint8_t speed);
  bool set_lo_compressor_speed(uint8_t speed);
  bool set_hi_compressor_speed(uint8_t speed);
  bool set_aux_heat_ecm_speed(uint8_t speed);
  
  // Pump speed controls
  bool set_pump_speed(uint8_t speed);
  bool set_pump_min_speed(uint8_t speed);
  bool set_pump_max_speed(uint8_t speed);
  bool set_pump_manual_control(bool enabled);
  bool is_pump_manual_control() const { return this->pump_manual_control_; }
  
  // Fan intermittent timing
  bool set_fan_intermittent_on(uint8_t minutes);
  bool set_fan_intermittent_off(uint8_t minutes);
  
  // Energy monitor configuration
  bool set_line_voltage_setting(uint16_t voltage);
  
  // Humidifier controls
  bool set_humidification_target(uint8_t percent);
  bool set_dehumidification_target(uint8_t percent);
  bool set_humidifier_mode(bool auto_mode);
  bool set_dehumidifier_mode(bool auto_mode);
  
  // Manual operation / test mode
  /// Set manual operation mode.
  /// mode: 0=off, 1=heating, 2=cooling
  /// compressor_speed: 0-15 (0 = compressor off)
  /// blower_speed: 0-15, or 255 = match compressor ("with_compressor")
  /// aux_heat: enable auxiliary electric heat
  bool set_manual_operation(uint8_t mode, uint8_t compressor_speed,
                            uint8_t blower_speed, bool aux_heat);
  /// Turn off manual operation (write 0x7FFF to register 3002).
  bool set_manual_operation_off();
  /// Enable/disable test mode (register 45: 1=enable, 0=disable).
  bool set_test_mode(bool enabled);

  // Configuration controls (gap 11, 12)
  bool set_cooling_airflow_adjustment(int16_t value);
  bool set_loop_pressure_trip(float value);

  // System controls
  bool clear_fault_history();
  
  // IZ2 Zone controls (zone_number is 1-6)
  bool set_zone_heating_setpoint(uint8_t zone_number, float temp);
  bool set_zone_cooling_setpoint(uint8_t zone_number, float temp);
  bool set_zone_hvac_mode(uint8_t zone_number, HeatingMode mode);
  bool set_zone_fan_mode(uint8_t zone_number, FanMode mode);
  bool set_zone_fan_intermittent_on(uint8_t zone_number, uint8_t minutes);
  bool set_zone_fan_intermittent_off(uint8_t zone_number, uint8_t minutes);

  // Getters for current state
  float get_ambient_temperature() const { return this->ambient_temp_; }
  float get_heating_setpoint() const { return this->heating_setpoint_; }
  float get_cooling_setpoint() const { return this->cooling_setpoint_; }
  float get_heating_setpoint_min() const { return this->heating_setpoint_min_; }
  float get_heating_setpoint_max() const { return this->heating_setpoint_max_; }
  float get_cooling_setpoint_min() const { return this->cooling_setpoint_min_; }
  float get_cooling_setpoint_max() const { return this->cooling_setpoint_max_; }
  HeatingMode get_hvac_mode() const { return this->hvac_mode_; }
  FanMode get_fan_mode() const { return this->fan_mode_; }
  
  // Cooldown state queries — used by climate entities to skip stale overwrites
  bool setpoint_cooldown_active() const { return (millis() - this->last_setpoint_write_) <= WRITE_COOLDOWN_MS; }
  bool mode_cooldown_active() const { return (millis() - this->last_mode_write_) <= WRITE_COOLDOWN_MS; }
  bool fan_cooldown_active() const { return (millis() - this->last_fan_write_) <= WRITE_COOLDOWN_MS; }
  bool dhw_cooldown_active() const { return (millis() - this->last_dhw_write_) <= WRITE_COOLDOWN_MS; }
  bool humidity_target_cooldown_active() const { return (millis() - this->last_humidity_target_write_) <= WRITE_COOLDOWN_MS; }
  bool is_dhw_enabled() const { return this->dhw_enabled_; }
  float get_dhw_setpoint() const { return this->dhw_setpoint_; }
  float get_dhw_temperature() const { return this->dhw_temp_; }
  uint16_t get_system_outputs() const { return this->system_outputs_; }
  uint16_t get_axb_outputs() const { return this->axb_outputs_; }
  bool is_locked_out() const { return this->locked_out_; }
  bool is_setup_complete() const { return this->setup_complete_; }
  bool needs_redetect() const { return this->needs_redetect_; }
  bool is_connected() const { return this->connected_; }
  uint8_t get_detect_retry_count() const { return this->detect_retry_count_; }
  uint8_t get_setup_retry_count() const { return this->setup_retry_count_; }
  bool is_active_dehumidify() const { return this->active_dehumidify_; }
  float get_relative_humidity() const { return this->relative_humidity_; }
  bool get_humidifier_auto() const { return this->humidifier_auto_; }
  bool get_dehumidifier_auto() const { return this->dehumidifier_auto_; }
  bool awl_communicating() const { return this->awl_thermostat() || this->awl_iz2(); }
  bool has_thermostat() const { return this->has_thermostat_; }
  /// True when system-wide (non-IZ2) AWL thermostat setpoint/mode/fan regs are valid.
  bool has_awl_thermostat_controls() const { return this->awl_thermostat(); }
  /// Gem: awl_communicating && (humidifier || dehumidifier || VS drive).
  bool has_humidistat_targets() const {
    return this->awl_communicating() &&
           (this->has_humidifier_ || this->has_dehumidifier_ || this->has_vs_drive_);
  }
  /// Humidistat target byte sanity. An absent humidistat / unpopulated register
  /// reads as 0x00 or 0xFF (255), which must never be published as a percent.
  /// Ranges match the number entity schema and the gem's writable limits.
  static bool is_valid_humidification_target(uint8_t percent) {
    return percent >= 15 && percent <= 50;
  }
  static bool is_valid_dehumidification_target(uint8_t percent) {
    return percent >= 35 && percent <= 65;
  }
  /// Validated humidistat targets from the register cache, NAN when unavailable.
  /// Used by the number entities and the climate humidity slider.
  float get_humidification_target() const;
  float get_dehumidification_target() const;
  /// Ambient if AWL thermostat controls else entering-air cache (may be NAN).
  float get_climate_current_temperature_f() const;
  float get_entering_air_temperature() const { return this->entering_air_temp_; }
  bool has_humidifier() const { return this->has_humidifier_; }
  bool has_dehumidifier() const { return this->has_dehumidifier_; }
  const DipSwitchSettings &get_dip_switches() const { return this->dip_switches_; }
  
  /// Look up a raw register value from the cache. Returns NAN if not found.
  /// Used by AuroraNumber entities to get current read-back values.
  float get_cached_register(uint16_t addr) const {
    const uint16_t *val = reg_find(this->register_cache_, addr);
    return val ? static_cast<float>(*val) : NAN;
  }
  
  /// Look up a register value and return it divided by 10. Returns NAN if not found.
  float get_cached_register_tenths(uint16_t addr) const {
    const uint16_t *val = reg_find(this->register_cache_, addr);
    return val ? to_tenths(*val) : NAN;
  }

  /// Look up a register and return it as a signed integer (NEGATABLE). Returns NAN if not found.
  float get_cached_register_signed(uint16_t addr) const {
    const uint16_t *val = reg_find(this->register_cache_, addr);
    return val ? static_cast<float>(static_cast<int16_t>(*val)) : NAN;
  }

  /// Look up a register value and return it divided by 100. Returns NAN if not found.
  float get_cached_register_hundredths(uint16_t addr) const {
    const uint16_t *val = reg_find(this->register_cache_, addr);
    return val ? to_hundredths(*val) : NAN;
  }
  
  // Observer pattern: sub-entities register a callback to be notified when data updates.
  void register_listener(std::function<void()> callback) {
    if (this->listeners_len_ >= MAX_LISTENERS) {
      // Bounded by YAML config; if we hit this, the YAML has more sub-entities than expected.
      return;
    }
    this->listeners_[this->listeners_len_++] = std::move(callback);
  }

  // Deferred setup callbacks — fired when hardware detection completes.
  // If setup is already complete, the callback fires immediately.
  void register_setup_callback(std::function<void()> callback) {
    if (this->setup_complete_) {
      callback();
    } else if (this->setup_callbacks_len_ < MAX_SETUP_CALLBACKS) {
      this->setup_callbacks_[this->setup_callbacks_len_++] = std::move(callback);
    }
  }

  // IZ2 Zone getters
  bool get_axb_status() const { return this->has_axb_; }
  bool get_vs_drive_status() const { return this->has_vs_drive_; }
  bool has_iz2() const { return this->has_iz2_; }
  uint8_t get_num_iz2_zones() const { return this->num_iz2_zones_; }
  const IZ2ZoneData& get_zone_data(uint8_t zone_number) const;

 protected:
  /// Read register used for the packed humidistat targets (system vs IZ2).
  uint16_t humidistat_target_register_() const;

  // --- State machine operations ---
  void transition_(State new_state);
  /// Common send logic — clear RX, DE/RE TX, write+flush, DE/RE RX, WAITING_RESPONSE.
  void send_request_common_(const uint8_t *frame, size_t frame_len, PendingRequest type);
  /// Send a Modbus request frame and transition to WAITING_RESPONSE.
  void send_request_(const uint8_t *frame, size_t frame_len, PendingRequest type,
                     const uint16_t *expected_addrs, size_t expected_count);
  /// Overload with no expected addresses (for writes).
  void send_request_(const uint8_t *frame, size_t frame_len, PendingRequest type);
  /// Convenience overloads accepting std::vector (for protocol:: return values).
  void send_request_(const std::vector<uint8_t> &frame, PendingRequest type,
                     const uint16_t *expected_addrs, size_t expected_count) {
    this->send_request_(frame.data(), frame.size(), type, expected_addrs, expected_count);
  }
  void send_request_(const std::vector<uint8_t> &frame, PendingRequest type) {
    this->send_request_(frame.data(), frame.size(), type);
  }
  bool read_frame_();
  void process_response_();
  void handle_timeout_();
  
  // --- Setup steps (called from loop() state machine) ---
  void start_setup_read_id_();
  void start_setup_detect_();
  void start_setup_vs_probe_();
  void process_setup_id_response_(const protocol::ParsedResponse &resp);
  void process_setup_detect_response_(const protocol::ParsedResponse &resp);
  void process_setup_vs_probe_response_(const protocol::ParsedResponse &resp);
  void finish_setup_();
  
  // --- Polling ---
  void start_poll_cycle_();
  void start_medium_poll_();
  void start_fault_history_read_();
  void process_poll_response_(const protocol::ParsedResponse &resp);
  void process_medium_poll_response_(const protocol::ParsedResponse &resp);
  void finish_poll_cycle_();
  void process_fault_history_response_(const protocol::ParsedResponse &resp);
  void start_dealer_info_read_();
  void process_dealer_info_response_(const protocol::ParsedResponse &resp);
  /// Returns true if any dealer info text sensor is configured.
  bool has_any_dealer_sensor_() const {
    return this->dealer_name_sensor_ || this->dealer_phone_sensor_ ||
           this->dealer_address_1_sensor_ || this->dealer_address_2_sensor_ ||
           this->dealer_email_sensor_ || this->dealer_website_sensor_;
  }
  void publish_all_sensors_();
  void publish_fault_sensors_(const RegisterMap &regs);
  void publish_system_status_sensors_(const RegisterMap &regs);
  void publish_temperature_sensors_(const RegisterMap &regs);
  void publish_mode_sensors_(const RegisterMap &regs);
  void publish_power_loop_sensors_(const RegisterMap &regs);
  void publish_compressor_drive_sensors_(const RegisterMap &regs);
  void publish_equipment_sensors_(const RegisterMap &regs);
  void publish_config_sensors_(const RegisterMap &regs);
  void publish_humidity_control_sensors_(const RegisterMap &regs);
  void publish_iz2_zone_sensors_(const RegisterMap &regs);
  
  /// Bounds-checked address insertion for poll address arrays.
  /// Silently stops adding if the buffer is full (logged once in start_poll_cycle_).
  void add_poll_addr_(uint16_t addr) {
    if (this->addresses_to_read_len_ < MAX_POLL_ADDRESSES) {
      this->addresses_to_read_[this->addresses_to_read_len_++] = addr;
    }
  }
  
  // --- Write handling ---
  void process_pending_writes_();
  
  // --- Connectivity ---
  void update_connected_(bool connected);
  
  // Current mode string (computed from system outputs and state).
  // Returns a string literal (const char*) to avoid heap allocation in loop().
  const char *get_current_mode_string();
  
  // Zone number validation helper
  bool validate_zone_number(uint8_t zone_number) const;

#ifdef USE_API_CUSTOM_SERVICES
  // HA API custom service handler
  void on_write_register_service_(int32_t address, int32_t value);
#endif
  
  // AWL version helpers
  bool awl_axb() const { return this->has_axb_ && this->axb_version_ >= 2.0f; }
  // Match gem: thermostat? && version >= 3.0 (reg 800 != 3, reg 801 / 100).
  // The awl/hydrostat profiles force it on for units whose thermostat reports
  // an older/unknown version but whose 502/745/746/12006 registers are valid;
  // dry_contact forces the status-only path.
  bool awl_thermostat() const {
    switch (this->thermostat_profile_) {
      case ThermostatProfile::DRY_CONTACT:
        return false;
      case ThermostatProfile::AWL:
      case ThermostatProfile::HYDROSTAT:
        return true;
      case ThermostatProfile::AUTO:
      default:
        return this->has_thermostat_ && this->thermostat_version_ >= 3.0f;
    }
  }
  bool thermostat_profile_forced() const {
    return this->thermostat_profile_ != ThermostatProfile::AUTO;
  }
  /// HydroStat water-to-water profile. A HydroStat offers Off, Heat, Cool and
  /// E-Heat (IG2526EW): it has no Auto mode and no fan setting. Its ABC blower
  /// output still switches, and accessory relays can follow it, so a fan-mode
  /// write could hold that output on. Both controls stay off this profile.
  bool is_hydrostat_profile() const {
    return this->thermostat_profile_ == ThermostatProfile::HYDROSTAT;
  }
  /// Auto (Heat/Cool) mode is offered everywhere except the HydroStat profile.
  bool supports_auto_mode() const { return !this->is_hydrostat_profile(); }
  /// Fan modes are offered everywhere except the HydroStat profile.
  bool supports_fan_modes() const { return !this->is_hydrostat_profile(); }
  const char *get_thermostat_profile_string() const {
    switch (this->thermostat_profile_) {
      case ThermostatProfile::AWL:
        return "awl";
      case ThermostatProfile::HYDROSTAT:
        return "hydrostat";
      case ThermostatProfile::DRY_CONTACT:
        return "dry_contact";
      case ThermostatProfile::AUTO:
      default:
        return "auto";
    }
  }
  bool awl_iz2() const { return this->has_iz2_ && this->iz2_version_ >= 2.0f; }
  bool is_ecm_blower() const { return this->blower_type_ == BlowerType::ECM_208 || this->blower_type_ == BlowerType::ECM_265; }
  bool is_vs_pump() const {
    return this->pump_type_ == PumpType::VS_PUMP || this->pump_type_ == PumpType::VS_PUMP_26_99 ||
           this->pump_type_ == PumpType::VS_PUMP_UPS26_99;
  }
  /// True when registers 321-325 (min/max/manual/speed) should be polled.
  /// VS pump types always qualify. Open loop also qualifies: many installs use the
  /// same 0-10V output for a modulating control valve or VFD (GitHub issue #30).
  /// Fixed-speed types (FC1/FC2/GLNP) do not.
  bool has_modulating_loop_output() const {
    return this->is_vs_pump() || this->pump_type_ == PumpType::OPEN_LOOP;
  }
  bool refrigeration_monitoring() const { return this->energy_monitor_level_ >= 1; }
  bool energy_monitoring() const { return this->energy_monitor_level_ >= 2; }

  // Build the addresses list for the current poll cycle based on tier
  void build_poll_addresses_();

  // Sensor publication helpers — DRY extraction for the 50+ find-and-publish patterns.
  // Each helper skips publish_state() if the sensor already has state and the value
  // is unchanged. This avoids ~5-7ms of API/TCP overhead per sensor per cycle,
  // reducing total publish time from ~333ms to ~20-40ms for typical polling.
  static bool sensor_value_changed_(sensor::Sensor *sensor, float value) {
    if (sensor == nullptr) return false;
    if (!sensor->has_state()) return true;  // First publish — always send
    // Both NaN → no change; one NaN → changed; otherwise compare values
    if (std::isnan(value)) return !std::isnan(sensor->get_raw_state());
    if (std::isnan(sensor->get_raw_state())) return true;
    return value != sensor->get_raw_state();
  }

  bool publish_sensor(const RegisterMap &result, uint16_t reg,
                      sensor::Sensor *sensor) {
    const uint16_t *val = reg_find(result, reg);
    if (!val) return false;
    float fval = static_cast<float>(*val);
    if (sensor_value_changed_(sensor, fval)) sensor->publish_state(fval);
    return true;
  }
  
  bool publish_sensor_tenths(const RegisterMap &result, uint16_t reg,
                             sensor::Sensor *sensor) {
    const uint16_t *val = reg_find(result, reg);
    if (!val) return false;
    float fval = to_tenths(*val);
    if (sensor_value_changed_(sensor, fval)) sensor->publish_state(fval);
    return true;
  }
  
  bool publish_sensor_signed_tenths(const RegisterMap &result, uint16_t reg,
                                     sensor::Sensor *sensor) {
    const uint16_t *val = reg_find(result, reg);
    if (!val) return false;
    float fval = to_signed_tenths(*val);
    if (sensor_value_changed_(sensor, fval)) sensor->publish_state(fval);
    return true;
  }
  
  bool publish_sensor_uint32(const RegisterMap &result, uint16_t reg_high,
                              sensor::Sensor *sensor) {
    const uint16_t *val_h = reg_find(result, reg_high);
    const uint16_t *val_l = reg_find(result, reg_high + 1);
    if (!val_h || !val_l) return false;
    float fval = static_cast<float>(to_uint32(*val_h, *val_l));
    if (sensor_value_changed_(sensor, fval)) sensor->publish_state(fval);
    return true;
  }
  
  bool publish_sensor_int32(const RegisterMap &result, uint16_t reg_high,
                             sensor::Sensor *sensor) {
    const uint16_t *val_h = reg_find(result, reg_high);
    const uint16_t *val_l = reg_find(result, reg_high + 1);
    if (!val_h || !val_l) return false;
    float fval = static_cast<float>(to_int32(*val_h, *val_l));
    if (sensor_value_changed_(sensor, fval)) sensor->publish_state(fval);
    return true;
  }

  /// Publish a binary sensor only if its value has changed from the last published state.
  static void publish_binary_if_changed_(binary_sensor::BinarySensor *sensor, bool value) {
    if (sensor == nullptr) return;
    if (!sensor->has_state() || sensor->state != value) sensor->publish_state(value);
  }

  /// Publish a text sensor value only if it has changed from the cached value.
  /// Uses std::string comparison to avoid redundant publishes.
  void publish_text_if_changed(text_sensor::TextSensor *sensor, std::string &cached,
                                 const std::string &value) {
    if (sensor != nullptr && value != cached) {
      sensor->publish_state(value);
      cached = value;
    }
  }
  /// Overload for const char* — uses strcmp to avoid implicit std::string construction.
  void publish_text_if_changed(text_sensor::TextSensor *sensor, std::string &cached,
                                 const char *value) {
    if (sensor == nullptr || value == nullptr) return;
    if (cached.empty() || strcmp(cached.c_str(), value) != 0) {
      cached = value;
      sensor->publish_state(cached);
    }
  }
  
  // Derived sensors (COP, delta-T, approach)
  void publish_derived_sensors(const RegisterMap &regs);

  // --- Configuration ---
  uint8_t address_{1};
  uint8_t read_retries_{2};
  GPIOPin *flow_control_pin_{nullptr};
  
  // Hardware override flags
  std::optional<bool> axb_override_;
  std::optional<bool> vs_drive_override_;
  std::optional<bool> iz2_override_;
  std::optional<uint8_t> iz2_zones_override_;
  ThermostatProfile thermostat_profile_{ThermostatProfile::AUTO};
  bool water_temps_swapped_{false};  ///< Physical EWT/LWT thermistors on wrong pipes
  // Valid setpoint ranges in °F. AWL air thermostats use 40-90 heating / 54-99
  // cooling; HydroStat water-to-water uses 80-140 (capped at 130) / 40-85.
  float heating_setpoint_min_{40.0f};
  float heating_setpoint_max_{90.0f};
  float cooling_setpoint_min_{54.0f};
  float cooling_setpoint_max_{99.0f};
  
  // --- State machine ---
  State state_{State::SETUP_READ_ID};
  PendingRequest pending_request_{PendingRequest::NONE};
  bool setup_complete_{false};
  bool needs_redetect_{false};
  uint8_t setup_retry_count_{0};
  uint8_t poll_retry_count_{0};     // Retry counter for normal poll-cycle timeouts
  static constexpr uint8_t MAX_SETUP_RETRIES = 5;
  /// Detect response looks like the ABC answered before its config was loaded.
  bool detect_looks_unready_(const RegisterMap &result) const;
  uint8_t detect_retry_count_{0};
  
  // RX buffer — persists across loop() calls for incremental frame reading.
  // Fixed-size array eliminates heap allocation; bounded by MAX_FRAME_SIZE.
  std::array<uint8_t, protocol::MAX_FRAME_SIZE> rx_buffer_;
  size_t rx_buffer_len_{0};
  
  // Response frame buffer — reused across loop() calls to avoid heap allocation.
  // Fixed-size array; frame data lives in [0, response_frame_len_).
  std::array<uint8_t, protocol::MAX_FRAME_SIZE> response_frame_;
  size_t response_frame_len_{0};
  
  // Expected addresses for the current in-flight request.
  // Fixed-size array; up to MAX_REGISTERS_PER_REQUEST addresses.
  std::array<uint16_t, protocol::MAX_REGISTERS_PER_REQUEST> expected_addresses_;
  size_t expected_addresses_len_{0};
  
  // Timing
  uint32_t last_request_time_{0};
  uint32_t error_backoff_until_{0};
  uint32_t last_successful_response_{0};
  uint32_t tx_complete_time_{0};  // millis() when TX completed and RX listening began
  
  // Connectivity
  binary_sensor::BinarySensor *connected_sensor_{nullptr};
  uint32_t connected_timeout_{DEFAULT_CONNECTED_TIMEOUT_MS};
  bool connected_{false};
  
  // Write queue — writes are queued and dispatched non-blockingly from IDLE.
  // Fixed-size array eliminates heap allocation; capped at MAX_PENDING_WRITES.
  static constexpr size_t MAX_PENDING_WRITES = 16;
  std::array<std::pair<uint16_t, uint16_t>, MAX_PENDING_WRITES> pending_writes_;
  size_t pending_writes_len_{0};
  
  // Write cooldowns — prevent stale read-backs from reverting optimistic UI updates.
  // Initialized to ensure cooldown is INACTIVE at boot (unsigned wraparound arithmetic:
  // millis() - COOLDOWN_BOOT_INIT > WRITE_COOLDOWN_MS is true even when millis() == 0).
  static constexpr uint32_t COOLDOWN_BOOT_INIT = 0u - WRITE_COOLDOWN_MS - 1u;
  uint32_t last_mode_write_{COOLDOWN_BOOT_INIT};
  uint32_t last_setpoint_write_{COOLDOWN_BOOT_INIT};
  uint32_t last_fan_write_{COOLDOWN_BOOT_INIT};
  uint32_t last_dhw_write_{COOLDOWN_BOOT_INIT};
  uint32_t last_humidity_target_write_{COOLDOWN_BOOT_INIT};
  
  // Setup callbacks — fired once when hardware detection completes.
  // Fixed-size array; bounded by the number of sub-entities in YAML.
  static constexpr size_t MAX_SETUP_CALLBACKS = 16;
  std::array<std::function<void()>, MAX_SETUP_CALLBACKS> setup_callbacks_;
  size_t setup_callbacks_len_{0};
  
  // Cached register values — flat sorted vector
  RegisterMap register_cache_;
  
  // Pre-allocated array for register addresses (built each poll cycle).
  // Sized to 2× MAX_REGISTERS_PER_REQUEST to accommodate fast + medium tier
  // addresses before splitting into separate ABC requests (100-register limit).
  static constexpr size_t MAX_POLL_ADDRESSES = 200;
  std::array<uint16_t, MAX_POLL_ADDRESSES> addresses_to_read_;
  size_t addresses_to_read_len_{0};
  
  // --- Heat pump state ---
  float ambient_temp_{NAN};
  float entering_air_temp_{NAN};  // Cache for climate current-temp fallback
  float heating_setpoint_{NAN};
  float cooling_setpoint_{NAN};
  float dhw_temp_{NAN};
  float dhw_setpoint_{NAN};
  bool dhw_enabled_{false};
  HeatingMode hvac_mode_{HeatingMode::OFF};
  FanMode fan_mode_{FanMode::AUTO};
  uint16_t system_outputs_{0};
  uint16_t axb_outputs_{0};
  uint16_t current_fault_{0};
  bool locked_out_{false};
  bool has_axb_{false};
  bool has_vs_drive_{false};
  bool has_thermostat_{false};
  bool has_iz2_{false};
  uint8_t num_iz2_zones_{0};
  bool active_dehumidify_{false};
  float relative_humidity_{NAN};
  bool humidifier_auto_{false};
  bool dehumidifier_auto_{false};
  bool pump_manual_control_{false};

  // AWL version fields
  float thermostat_version_{0.0f};
  float axb_version_{0.0f};
  float iz2_version_{0.0f};

  // Hardware type detection
  BlowerType blower_type_{BlowerType::PSC};
  PumpType pump_type_{PumpType::OTHER};
  uint8_t energy_monitor_level_{0};
  DipSwitchSettings dip_switches_;    // Parsed DIP switch settings (register 33)
  bool has_humidifier_{false};         // DIP accessory_relay == HUMIDIFIER
  bool has_dehumidifier_{false};       // AXB present && accessory_relay2 == DEHUMIDIFIER
  
  // IZ2 Zone data
  IZ2ZoneData iz2_zones_[MAX_IZ2_ZONES];
  
  // =========================================================================
  // Sensor pointers — grouped by subsystem for readability.
  // All are set via set_*_sensor() from Python codegen; nullptr when not
  // configured in YAML.
  // =========================================================================

  // --- Core HVAC sensors ---
  sensor::Sensor *entering_air_temperature_sensor_{nullptr};
  sensor::Sensor *leaving_air_temperature_sensor_{nullptr};
  sensor::Sensor *ambient_temperature_sensor_{nullptr};
  sensor::Sensor *outdoor_temperature_sensor_{nullptr};
  sensor::Sensor *entering_water_temperature_sensor_{nullptr};
  sensor::Sensor *leaving_water_temperature_sensor_{nullptr};
  sensor::Sensor *heating_setpoint_sensor_{nullptr};
  sensor::Sensor *cooling_setpoint_sensor_{nullptr};
  sensor::Sensor *humidity_sensor_{nullptr};
  sensor::Sensor *compressor_speed_sensor_{nullptr};
  sensor::Sensor *fault_code_sensor_{nullptr};
  sensor::Sensor *line_voltage_setting_sensor_{nullptr};
  sensor::Sensor *anti_short_cycle_sensor_{nullptr};

  // --- Energy monitoring sensors ---
  sensor::Sensor *total_watts_sensor_{nullptr};
  sensor::Sensor *compressor_watts_sensor_{nullptr};
  sensor::Sensor *blower_watts_sensor_{nullptr};
  sensor::Sensor *aux_heat_watts_sensor_{nullptr};
  sensor::Sensor *pump_watts_sensor_{nullptr};
  sensor::Sensor *line_voltage_sensor_{nullptr};

  // --- Refrigeration sensors ---
  sensor::Sensor *discharge_pressure_sensor_{nullptr};
  sensor::Sensor *suction_pressure_sensor_{nullptr};
  sensor::Sensor *eev_open_percentage_sensor_{nullptr};
  sensor::Sensor *superheat_temperature_sensor_{nullptr};
  sensor::Sensor *cooling_liquid_line_temperature_sensor_{nullptr};
  sensor::Sensor *air_coil_temperature_sensor_{nullptr};
  sensor::Sensor *heating_liquid_line_temperature_sensor_{nullptr};
  sensor::Sensor *saturated_condenser_temperature_sensor_{nullptr};
  sensor::Sensor *subcool_temperature_sensor_{nullptr};
  sensor::Sensor *heat_of_extraction_sensor_{nullptr};
  sensor::Sensor *heat_of_rejection_sensor_{nullptr};

  // --- AXB / DHW sensors ---
  sensor::Sensor *waterflow_sensor_{nullptr};
  sensor::Sensor *loop_pressure_sensor_{nullptr};
  sensor::Sensor *dhw_temperature_sensor_{nullptr};
  sensor::Sensor *dhw_setpoint_sensor_{nullptr};
  sensor::Sensor *blower_amps_sensor_{nullptr};
  sensor::Sensor *aux_amps_sensor_{nullptr};
  sensor::Sensor *compressor_1_amps_sensor_{nullptr};
  sensor::Sensor *compressor_2_amps_sensor_{nullptr};

  // --- AXB diagnostic sensors ---
  sensor::Sensor *axb_leaving_air_temperature_sensor_{nullptr};
  sensor::Sensor *axb_suction_temperature_sensor_{nullptr};
  sensor::Sensor *saturated_evaporator_temperature_sensor_{nullptr};
  sensor::Sensor *axb_superheat_sensor_{nullptr};
  sensor::Sensor *vapor_injector_open_sensor_{nullptr};

  // --- EEV2 sensors ---
  sensor::Sensor *eev_superheat_sensor_{nullptr};
  sensor::Sensor *eev_open_sensor_{nullptr};
  sensor::Sensor *eev_suction_temperature_sensor_{nullptr};
  sensor::Sensor *eev_saturated_suction_temperature_sensor_{nullptr};

  // --- Compressor drive sensors ---
  sensor::Sensor *compressor_desired_speed_sensor_{nullptr};
  sensor::Sensor *discharge_temperature_sensor_{nullptr};
  sensor::Sensor *suction_temperature_sensor_{nullptr};
  sensor::Sensor *compressor_drive_temperature_sensor_{nullptr};
  sensor::Sensor *compressor_inverter_temperature_sensor_{nullptr};
  sensor::Sensor *compressor_fan_speed_sensor_{nullptr};
  sensor::Sensor *compressor_ambient_temperature_sensor_{nullptr};
  sensor::Sensor *compressor_drive_watts_sensor_{nullptr};
  sensor::Sensor *saturated_evaporator_discharge_temperature_sensor_{nullptr};
  sensor::Sensor *compressor_entering_water_temperature_sensor_{nullptr};
  sensor::Sensor *compressor_line_voltage_sensor_{nullptr};
  sensor::Sensor *compressor_thermo_power_sensor_{nullptr};
  sensor::Sensor *compressor_supply_voltage_sensor_{nullptr};
  sensor::Sensor *compressor_udc_voltage_sensor_{nullptr};

  // --- ECM / blower speed sensors ---
  sensor::Sensor *aux_heat_stage_sensor_{nullptr};
  sensor::Sensor *blower_speed_sensor_{nullptr};
  sensor::Sensor *blower_only_speed_sensor_{nullptr};
  sensor::Sensor *low_compressor_speed_sensor_{nullptr};
  sensor::Sensor *high_compressor_speed_sensor_{nullptr};
  sensor::Sensor *aux_heat_speed_sensor_{nullptr};

  // --- Pump sensors ---
  sensor::Sensor *pump_speed_sensor_{nullptr};
  sensor::Sensor *pump_min_speed_sensor_{nullptr};
  sensor::Sensor *pump_max_speed_sensor_{nullptr};

  // --- IZ2 zone sensors ---
  sensor::Sensor *iz2_compressor_speed_sensor_{nullptr};
  sensor::Sensor *iz2_blower_speed_sensor_{nullptr};
  sensor::Sensor *iz2_fan_demand_sensor_{nullptr};
  sensor::Sensor *iz2_unit_demand_sensor_{nullptr};

  // --- Humidity control sensors ---
  sensor::Sensor *humidification_target_sensor_{nullptr};
  sensor::Sensor *dehumidification_target_sensor_{nullptr};

  // --- Fault history counters (E1-E99) ---
  std::array<sensor::Sensor *, FAULT_COUNTER_COUNT> fault_counter_sensors_{};
  bool has_any_fault_counter_sensor_{false};

  // --- Configuration/settings sensors (gap 11) ---
  sensor::Sensor *off_time_length_sensor_{nullptr};
  sensor::Sensor *power_adj_factor_l_sensor_{nullptr};
  sensor::Sensor *power_adj_factor_h_sensor_{nullptr};

  // --- Condensate sensor (gap 13) ---
  sensor::Sensor *condensate_sensor_{nullptr};

  // --- Derived / computed sensors ---
  sensor::Sensor *cop_sensor_{nullptr};
  sensor::Sensor *water_delta_t_sensor_{nullptr};
  sensor::Sensor *approach_temperature_sensor_{nullptr};

  // =========================================================================
  // Binary sensors — grouped by subsystem
  // =========================================================================

  // --- System status ---
  binary_sensor::BinarySensor *compressor_running_sensor_{nullptr};
  binary_sensor::BinarySensor *blower_running_sensor_{nullptr};
  binary_sensor::BinarySensor *aux_heat_running_sensor_{nullptr};
  binary_sensor::BinarySensor *locked_out_sensor_{nullptr};
  binary_sensor::BinarySensor *emergency_shutdown_sensor_{nullptr};
  binary_sensor::BinarySensor *load_shed_sensor_{nullptr};
  binary_sensor::BinarySensor *fan_call_sensor_{nullptr};
  binary_sensor::BinarySensor *derated_sensor_{nullptr};
  binary_sensor::BinarySensor *safe_mode_sensor_{nullptr};

  // --- Pressure switches ---
  binary_sensor::BinarySensor *low_pressure_switch_sensor_{nullptr};
  binary_sensor::BinarySensor *high_pressure_switch_sensor_{nullptr};

  // --- AXB outputs ---
  binary_sensor::BinarySensor *dhw_running_sensor_{nullptr};
  binary_sensor::BinarySensor *loop_pump_running_sensor_{nullptr};
  binary_sensor::BinarySensor *diverting_valve_sensor_{nullptr};

  // --- Humidity ---
  binary_sensor::BinarySensor *humidifier_running_sensor_{nullptr};
  binary_sensor::BinarySensor *dehumidifier_running_sensor_{nullptr};

  // --- Configuration triggers (gap 11) ---
  binary_sensor::BinarySensor *smartgrid_trigger_sensor_{nullptr};
  binary_sensor::BinarySensor *ha_alarm_1_trigger_sensor_{nullptr};
  binary_sensor::BinarySensor *ha_alarm_2_trigger_sensor_{nullptr};

  // =========================================================================
  // Text sensors
  // =========================================================================
  text_sensor::TextSensor *current_mode_sensor_{nullptr};
  text_sensor::TextSensor *fault_description_sensor_{nullptr};
  text_sensor::TextSensor *hvac_mode_sensor_{nullptr};
  text_sensor::TextSensor *fan_mode_sensor_{nullptr};
  text_sensor::TextSensor *model_number_sensor_{nullptr};
  text_sensor::TextSensor *serial_number_sensor_{nullptr};
  text_sensor::TextSensor *fault_history_sensor_{nullptr};
  text_sensor::TextSensor *hardware_config_sensor_{nullptr};
  text_sensor::TextSensor *compressor_derate_sensor_{nullptr};
  text_sensor::TextSensor *compressor_safe_mode_sensor_{nullptr};
  text_sensor::TextSensor *compressor_alarm_sensor_{nullptr};
  text_sensor::TextSensor *axb_inputs_sensor_{nullptr};
  text_sensor::TextSensor *humidifier_mode_sensor_{nullptr};
  text_sensor::TextSensor *dehumidifier_mode_sensor_{nullptr};
  text_sensor::TextSensor *pump_type_sensor_{nullptr};
  text_sensor::TextSensor *eev2_ctl_sensor_{nullptr};

  // --- Configuration text sensors (gap 11) ---
  text_sensor::TextSensor *brine_type_sensor_{nullptr};
  text_sensor::TextSensor *flow_meter_type_sensor_{nullptr};
  text_sensor::TextSensor *smartgrid_action_sensor_{nullptr};
  text_sensor::TextSensor *ha_alarm_1_action_sensor_{nullptr};
  text_sensor::TextSensor *ha_alarm_2_action_sensor_{nullptr};
  text_sensor::TextSensor *energy_phase_type_sensor_{nullptr};

  // --- Compressor drive 3200-range alt diagnostics (gap 14) ---
  text_sensor::TextSensor *compressor_derate_alt_sensor_{nullptr};
  text_sensor::TextSensor *compressor_safe_mode_alt_sensor_{nullptr};
  text_sensor::TextSensor *compressor_alarm_alt_sensor_{nullptr};

  // --- Compressor drive EEV2 Ctl (gap 15) ---
  text_sensor::TextSensor *compressor_eev2_ctl_sensor_{nullptr};

  // --- Dealer information (gap 19) ---
  text_sensor::TextSensor *dealer_name_sensor_{nullptr};
  text_sensor::TextSensor *dealer_phone_sensor_{nullptr};
  text_sensor::TextSensor *dealer_address_1_sensor_{nullptr};
  text_sensor::TextSensor *dealer_address_2_sensor_{nullptr};
  text_sensor::TextSensor *dealer_email_sensor_{nullptr};
  text_sensor::TextSensor *dealer_website_sensor_{nullptr};

  // --- Lockout diagnostic sensors ---
  sensor::Sensor *lockout_fault_code_sensor_{nullptr};
  text_sensor::TextSensor *lockout_fault_description_sensor_{nullptr};
  text_sensor::TextSensor *outputs_at_lockout_sensor_{nullptr};
  text_sensor::TextSensor *inputs_at_lockout_sensor_{nullptr};
  
  // Observer callbacks — bounded at init time by the number of sub-entities
  // configured in YAML; no runtime growth path exists.
  // Fixed-size array eliminates the vector's heap allocation.
  std::array<std::function<void()>, MAX_LISTENERS> listeners_;
  size_t listeners_len_{0};
  
  // Cached text sensor values for publish-on-change.
  // Bitmask-derived strings also cache the raw register value to avoid
  // calling bitmask_to_string() (which heap-allocates) when unchanged.
  std::string cached_mode_string_;
  std::string cached_fault_description_;
  std::string cached_hvac_mode_;
  std::string cached_fan_mode_;
  std::string cached_compressor_derate_;
  uint16_t cached_compressor_derate_raw_{0xFFFF};
  std::string cached_compressor_safe_mode_;
  uint16_t cached_compressor_safe_mode_raw_{0xFFFF};
  std::string cached_compressor_alarm_;
  uint16_t cached_compressor_alarm1_raw_{0xFFFF};
  uint16_t cached_compressor_alarm2_raw_{0xFFFF};
  std::string cached_axb_inputs_;
  uint16_t cached_axb_inputs_raw_{0xFFFF};
  std::string cached_humidifier_mode_;
  std::string cached_dehumidifier_mode_;
  std::string cached_eev2_ctl_;
  uint16_t cached_eev2_ctl_raw_{0xFFFF};
  // Config register text sensor caches (gap 11)
  std::string cached_brine_type_;
  std::string cached_flow_meter_type_;
  std::string cached_smartgrid_action_;
  std::string cached_ha_alarm_1_action_;
  std::string cached_ha_alarm_2_action_;
  std::string cached_energy_phase_type_;
  // Compressor drive alt text sensor caches (gap 14)
  std::string cached_compressor_derate_alt_;
  uint16_t cached_compressor_derate_alt_raw_{0xFFFF};
  std::string cached_compressor_safe_mode_alt_;
  uint16_t cached_compressor_safe_mode_alt_raw_{0xFFFF};
  std::string cached_compressor_alarm_alt_;
  uint16_t cached_compressor_alarm1_alt_raw_{0xFFFF};
  uint16_t cached_compressor_alarm2_alt_raw_{0xFFFF};
  // Compressor drive EEV2 Ctl cache (gap 15)
  std::string cached_compressor_eev2_ctl_;
  uint16_t cached_compressor_eev2_ctl_raw_{0xFFFF};
  // Dealer info caches (gap 19)
  std::string cached_dealer_name_;
  std::string cached_dealer_phone_;
  std::string cached_dealer_address_1_;
  std::string cached_dealer_address_2_;
  std::string cached_dealer_email_;
  std::string cached_dealer_website_;
  bool dealer_info_read_{false};
  std::string cached_lockout_fault_description_;
  std::string cached_outputs_at_lockout_;
  uint16_t cached_outputs_at_lockout_raw_{0xFFFF};
  std::string cached_inputs_at_lockout_;
  uint16_t cached_inputs_at_lockout_raw_{0xFFFF};
  
  // Adaptive polling tier counter — intentionally uint8_t.
  // Wraps at 255; the modulo checks (% 6, % 60) produce correct results at all values.
  uint8_t poll_tier_counter_{0};
  
  // Cached device info
  std::string model_number_;
  std::string serial_number_;
  
  // Cached fault history string — reused across slow-tier poll cycles
  // to avoid heap allocation in loop(). Only rebuilt when content changes.
  std::string cached_fault_history_;
  // Last published hardware summary (detected once; re-published after re-detect).
  std::string cached_hardware_summary_;
  // Prompt retries after a failed read (a boot after an update, or a tool on the
  // bus, can miss the answer). Bounded so an ABC that ignores func 0x41 is not
  // re-polled every cycle once the budget is spent.
  static constexpr uint8_t MAX_FAULT_HISTORY_RETRIES = 3;
  uint8_t fault_history_retries_{0};
  // One-shot read of registers 601-699: true at boot (so the summary is populated
  // on the first poll) and after Clear Fault History.
  bool fault_history_refresh_{true};
};

}  // namespace waterfurnace_aurora
}  // namespace esphome
