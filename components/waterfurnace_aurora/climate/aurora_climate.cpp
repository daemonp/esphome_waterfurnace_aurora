#include "aurora_climate.h"
#include "aurora_climate_utils.h"
#include "climate_math.h"
#include "esphome/core/log.h"
#include "esphome/core/helpers.h"  // for fahrenheit_to_celsius / celsius_to_fahrenheit

#include <algorithm>
#include <cmath>

namespace esphome {
namespace waterfurnace_aurora {

static const char *const TAG = "aurora.climate";

void AuroraClimate::setup() {
  // Register custom fan modes on the Climate entity (not on ClimateTraits).
  // ClimateTraits::set_supported_custom_fan_modes() was deprecated in 2026.5.0
  // and removed in 2026.11.0; the Climate entity method stores them and wires
  // them into get_traits() automatically.
  // The HydroStat water-to-water profile has no fan setting: its ABC blower
  // output still switches, and accessory relays can follow it, so a fan write
  // could hold that output on. Skip the custom mode there.
  if (this->parent_ == nullptr || this->parent_->supports_fan_modes()) {
    this->set_supported_custom_fan_modes({CUSTOM_FAN_MODE_INTERMITTENT});
  }

  // Defer listener registration until hardware detection completes,
  // because is_iz2_mode_() depends on the result of has_iz2() detection.
  if (this->parent_->is_setup_complete()) {
    this->register_listeners_();
  } else {
    this->parent_->register_setup_callback(
        [this]() { this->register_listeners_(); });
  }
}

void AuroraClimate::register_listeners_() {
  ESP_LOGD(TAG, "Zone %d: registering as %s mode", this->zone_,
           this->is_iz2_mode_() ? "IZ2" : "thermostat");
  this->parent_->register_listener([this]() { this->update_state_(); });
}

void AuroraClimate::dump_config() {
  ESP_LOGCONFIG(TAG, "Aurora Climate (zone %d):", this->zone_);
  ESP_LOGCONFIG(TAG, "  Parent: %s", this->parent_ != nullptr ? "configured" : "NOT SET");
  if (this->parent_ != nullptr && this->parent_->is_setup_complete()) {
    ESP_LOGCONFIG(TAG, "  Mode: %s", this->is_iz2_mode_() ? "IZ2" : "thermostat");
    if (this->is_iz2_mode_()) {
      ESP_LOGCONFIG(TAG, "  IZ2 zones: %d", this->parent_->get_num_iz2_zones());
    } else {
      ESP_LOGCONFIG(TAG, "  AWL thermostat controls: %s",
                    this->parent_->has_awl_thermostat_controls() ? "yes" : "no (status-only)");
    }
  }
  ESP_LOGCONFIG(TAG, "  EMA alpha: %.2f", EMA_ALPHA);
  if (this->zone_priority_sensor_) ESP_LOGCONFIG(TAG, "  Zone priority sensor: configured");
  if (this->zone_size_sensor_) ESP_LOGCONFIG(TAG, "  Zone size sensor: configured");
  if (this->zone_normalized_size_sensor_) ESP_LOGCONFIG(TAG, "  Zone normalized size sensor: configured");
}

climate::ClimateTraits AuroraClimate::traits() {
  auto traits = climate::ClimateTraits();
  // A HydroStat water-to-water profile has no Auto: Off, Heat, Cool and E-Heat
  // only, and no fan or humidity controls (no humidity sensor or humidistat
  // target). IZ2 zones keep the full set (their writes use per-zone registers).
  const bool hydrostat = this->is_hydrostat_profile_();
  
  // Feature flags - use add_feature_flags() instead of deprecated set_supports_*() methods
  traits.add_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_TEMPERATURE);
  if (!hydrostat) {
    traits.add_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_HUMIDITY);
    traits.add_feature_flags(climate::CLIMATE_SUPPORTS_TARGET_HUMIDITY);
  }
  traits.add_feature_flags(climate::CLIMATE_SUPPORTS_TWO_POINT_TARGET_TEMPERATURE);
  traits.add_feature_flags(climate::CLIMATE_SUPPORTS_ACTION);
  
  // Supported modes from registers.rb HEATING_MODE
  // Note: DRY is not a selectable Aurora mode — active dehumidification is automatic
  // based on humidistat settings. CLIMATE_ACTION_DRYING shows when it's happening.
  traits.add_supported_mode(climate::CLIMATE_MODE_OFF);
  if (!hydrostat) {
    traits.add_supported_mode(climate::CLIMATE_MODE_HEAT_COOL);  // Auto
  }
  traits.add_supported_mode(climate::CLIMATE_MODE_COOL);
  traits.add_supported_mode(climate::CLIMATE_MODE_HEAT);
  
  // Supported fan modes from registers.rb FAN_MODE
  // Auto and On (Continuous) are built-in ESPHome fan modes.
  // Intermittent is a WaterFurnace-specific mode exposed as a custom fan mode string,
  // registered in setup() via Climate::set_supported_custom_fan_modes().
  // Skipped on the hydrostat profile: no blower, and 12621 has no known HydroStat
  // meaning. The Fan Mode sensor still reports what the board holds.
  if (!hydrostat) {
    traits.add_supported_fan_mode(climate::CLIMATE_FAN_AUTO);
    traits.add_supported_fan_mode(climate::CLIMATE_FAN_ON);  // Continuous
  }
  
  // Presets - use BOOST for emergency heat (there's no CLIMATE_PRESET_EMERGENCY_HEAT)
  traits.add_supported_preset(climate::CLIMATE_PRESET_NONE);
  traits.add_supported_preset(climate::CLIMATE_PRESET_BOOST);  // Emergency Heat
  
  // Temperature ranges in °C for the climate entity. The hub's configured
  // ranges are the union of heating and cooling, since a dual-setpoint dial
  // has one visual range. AWL air defaults: 40-90 F heating, 54-99 F cooling.
  // A HydroStat water-to-water profile can widen these to 80-130 F / 40-85 F.
  // IZ2 zones keep the original 40-99 F dial: their registers and write
  // checks are separate and physically cap at 99 F.
  float visual_min_f = 40.0f;
  float visual_max_f = 99.0f;
  if (this->parent_ != nullptr && !this->is_iz2_mode_()) {
    visual_min_f = std::min(this->parent_->get_heating_setpoint_min(),
                            this->parent_->get_cooling_setpoint_min());
    visual_max_f = std::max(this->parent_->get_heating_setpoint_max(),
                            this->parent_->get_cooling_setpoint_max());
  }
  traits.set_visual_min_temperature(fahrenheit_to_celsius(visual_min_f));
  traits.set_visual_max_temperature(fahrenheit_to_celsius(visual_max_f));
  traits.set_visual_temperature_step(0.5);
  
  // Humidity target range — union of humidification (15-50%) and dehumidification (35-65%).
  // HA caches visual min/max from ListEntitiesClimateResponse (sent once at connection),
  // so we advertise the full range. control() clamps to the mode-appropriate sub-range.
  // Skipped on the hydrostat profile, which does not advertise humidity support.
  if (!hydrostat) {
    traits.set_visual_min_humidity(15);
    traits.set_visual_max_humidity(65);
  }
  
  return traits;
}

void AuroraClimate::control(const climate::ClimateCall &call) {
  if (this->parent_ == nullptr) {
    ESP_LOGW(TAG, "Parent not set, cannot control zone %d", this->zone_);
    return;
  }

  if (this->is_iz2_mode_()) {
    if (!this->parent_->has_iz2()) {
      ESP_LOGW(TAG, "IZ2 not detected, cannot control zone %d", this->zone_);
      return;
    }
    if (this->zone_ > this->parent_->get_num_iz2_zones()) {
      ESP_LOGW(TAG, "Zone %d not available (only %d zones)", this->zone_,
               this->parent_->get_num_iz2_zones());
      return;
    }
  }

  // Handle mode change
  if (call.get_mode().has_value()) {
    if (!this->is_iz2_mode_() && this->parent_->is_hydrostat_profile() &&
        *call.get_mode() == climate::CLIMATE_MODE_HEAT_COOL) {
      ESP_LOGW(TAG, "Zone %d: HydroStat has no Auto mode; ignoring Heat/Cool", this->zone_);
    } else {
      HeatingMode aurora_mode;
      if (!esphome_to_aurora_mode(*call.get_mode(), aurora_mode)) {
        ESP_LOGW(TAG, "Unsupported mode for zone %d", this->zone_);
        return;
      }
      bool ok = this->is_iz2_mode_()
                    ? this->parent_->set_zone_hvac_mode(this->zone_, aurora_mode)
                    : this->parent_->set_hvac_mode(aurora_mode);
      if (ok) {
        this->mode = *call.get_mode();
      }
    }
  }

  // Handle target temperature changes (dual setpoint)
  // HA sends Celsius; hardware expects Fahrenheit
  if (call.get_target_temperature_low().has_value()) {
    float temp_c = *call.get_target_temperature_low();
    float temp_f = celsius_to_fahrenheit(temp_c);
    bool ok = this->is_iz2_mode_()
                  ? this->parent_->set_zone_heating_setpoint(this->zone_, temp_f)
                  : this->parent_->set_heating_setpoint(temp_f);
    if (ok) {
      // Publish the rounded value the hardware will actually hold, read back from
      // the hub's optimistic cache. Writing temp_c here makes HA jump when the
      // write cooldown ends and the rounded hub value is read.
      float rounded_f = this->is_iz2_mode_()
                            ? this->parent_->get_zone_data(this->zone_).heating_setpoint
                            : this->parent_->get_heating_setpoint();
      this->target_temperature_low =
          std::isnan(rounded_f) ? temp_c : fahrenheit_to_celsius(rounded_f);
    }
  }
  
  if (call.get_target_temperature_high().has_value()) {
    float temp_c = *call.get_target_temperature_high();
    float temp_f = celsius_to_fahrenheit(temp_c);
    bool ok = this->is_iz2_mode_()
                  ? this->parent_->set_zone_cooling_setpoint(this->zone_, temp_f)
                  : this->parent_->set_cooling_setpoint(temp_f);
    if (ok) {
      // Publish the rounded value the hardware will actually hold (see heating above).
      float rounded_f = this->is_iz2_mode_()
                            ? this->parent_->get_zone_data(this->zone_).cooling_setpoint
                            : this->parent_->get_cooling_setpoint();
      this->target_temperature_high =
          std::isnan(rounded_f) ? temp_c : fahrenheit_to_celsius(rounded_f);
    }
  }

  // Handle target humidity (mode-aware: humidification in heat, dehumidification in cool)
  // Humidistat is system-wide (not per-zone), but routing is per-zone based on zone mode.
  if (call.get_target_humidity().has_value()) {
    if (this->is_hydrostat_profile_()) {
      ESP_LOGW(TAG, "Zone %d: ignoring humidity target — HydroStat has no humidity control", this->zone_);
    } else if (!this->parent_->is_setup_complete()) {
      ESP_LOGW(TAG, "Skipping humidity target write — setup not complete");
    } else {
      char prefix[32];
      snprintf(prefix, sizeof(prefix), "Zone %d: ", this->zone_);
      float out_target;
      if (route_humidity_write(this->parent_, this->mode, *call.get_target_humidity(),
                               out_target, prefix)) {
        this->target_humidity = out_target;
      }
    }
  }

  // Handle fan mode (built-in: Auto/On, or custom: Intermittent)
  // Use set_fan_mode_() / set_custom_fan_mode_() to ensure mutual exclusion —
  // set_fan_mode_() clears custom_fan_mode, set_custom_fan_mode_() clears fan_mode.
  if (call.get_fan_mode().has_value()) {
    // Built-in fan mode selected (Auto or On/Continuous)
    FanMode aurora_fan = esphome_to_aurora_fan(*call.get_fan_mode());
    bool ok = this->is_iz2_mode_()
                  ? this->parent_->set_zone_fan_mode(this->zone_, aurora_fan)
                  : this->parent_->set_fan_mode(aurora_fan);
    if (ok) {
      this->set_fan_mode_(*call.get_fan_mode());
    }
  } else if (call.has_custom_fan_mode()) {
    // Custom fan mode selected (Intermittent)
    bool ok = this->is_iz2_mode_()
                  ? this->parent_->set_zone_fan_mode(this->zone_, FanMode::INTERMITTENT)
                  : this->parent_->set_fan_mode(FanMode::INTERMITTENT);
    if (ok) {
      this->set_custom_fan_mode_(CUSTOM_FAN_MODE_INTERMITTENT);
    }
  }

  // Handle preset (emergency heat)
  if (call.get_preset().has_value()) {
    climate::ClimatePreset preset = *call.get_preset();
    
    if (preset == climate::CLIMATE_PRESET_BOOST) {
      // BOOST preset = Emergency Heat mode
      bool ok = this->is_iz2_mode_()
                    ? this->parent_->set_zone_hvac_mode(this->zone_, HeatingMode::EHEAT)
                    : this->parent_->set_hvac_mode(HeatingMode::EHEAT);
      if (ok) {
        this->preset = preset;
        this->mode = climate::CLIMATE_MODE_HEAT;
      }
    } else if (preset == climate::CLIMATE_PRESET_NONE) {
      // Clear preset - if we were in E-Heat, switch back to regular heat
      if (this->is_iz2_mode_()) {
        const IZ2ZoneData& zone = this->parent_->get_zone_data(this->zone_);
        if (zone.target_mode == HeatingMode::EHEAT) {
          this->parent_->set_zone_hvac_mode(this->zone_, HeatingMode::HEAT);
        }
      } else {
        if (this->parent_->get_hvac_mode() == HeatingMode::EHEAT) {
          this->parent_->set_hvac_mode(HeatingMode::HEAT);
        }
      }
      this->preset = preset;
    }
  }

  this->publish_state();
}

void AuroraClimate::update_state_() {
  if (this->parent_ == nullptr) {
    return;
  }

  if (this->is_iz2_mode_()) {
    // === IZ2 path: read from per-zone data ===
    if (!this->parent_->has_iz2()) {
      return;
    }
    if (this->zone_ > this->parent_->get_num_iz2_zones()) {
      return;
    }

    const IZ2ZoneData& zone = this->parent_->get_zone_data(this->zone_);

    // Update current temperature (hardware reports °F, climate entity uses °C).
    // EMA smoothing suppresses ±0.1°F ADC jitter from IZ2 thermostats so the
    // HA climate card's current-temperature indicator doesn't visibly bounce.
    if (!std::isnan(zone.ambient_temperature)) {
      float raw_c = fahrenheit_to_celsius(zone.ambient_temperature);
      this->current_temperature = apply_ema(raw_c, this->temp_ema_, EMA_ALPHA);
    }

    // Update setpoints (hardware reports °F, climate entity uses °C)
    // Skip during cooldown to preserve optimistic values from control()
    if (!this->parent_->setpoint_cooldown_active()) {
      if (!std::isnan(zone.heating_setpoint)) {
        this->target_temperature_low = fahrenheit_to_celsius(zone.heating_setpoint);
      }
      if (!std::isnan(zone.cooling_setpoint)) {
        this->target_temperature_high = fahrenheit_to_celsius(zone.cooling_setpoint);
      }
    }

    // Update mode and preset (skip during mode cooldown)
    if (!this->parent_->mode_cooldown_active()) {
      climate::ClimateMode new_mode;
      climate::ClimatePreset new_preset;
      if (aurora_to_esphome_mode(zone.target_mode, new_mode, new_preset)) {
        this->mode = new_mode;
        this->preset = new_preset;
      }
    }

    // Update action based on zone damper and call state.
    // Dehumidifier detection: VS active dehumidify is gated on reversing valve (cooling
    // mode only); AXB dehumidifier relay is gated on has_dehumidifier() (DIP switch).
    bool cooling = (this->parent_->get_system_outputs() & OUTPUT_RV) != 0;
    bool dehumidifying = (this->parent_->is_active_dehumidify() && cooling)
                         || (this->parent_->has_dehumidifier()
                             && (this->parent_->get_axb_outputs() & AXB_OUTPUT_DEHUMIDIFIER) != 0);
    if (!zone.damper_open) {
      // Zone damper closed — show DRYING only for standalone dehumidifier (AXB relay)
      this->action = dehumidifying ? climate::CLIMATE_ACTION_DRYING : climate::CLIMATE_ACTION_IDLE;
    } else {
      switch (zone.current_call) {
        case ZoneCall::H1:
        case ZoneCall::H2:
        case ZoneCall::H3:
          this->action = climate::CLIMATE_ACTION_HEATING;
          break;
        case ZoneCall::C1:
        case ZoneCall::C2:
          // During cooling, show DRYING if actively dehumidifying
          this->action = dehumidifying ? climate::CLIMATE_ACTION_DRYING : climate::CLIMATE_ACTION_COOLING;
          break;
        default:
          // STANDBY, UNKNOWN1, UNKNOWN7
          this->action = dehumidifying ? climate::CLIMATE_ACTION_DRYING : climate::CLIMATE_ACTION_IDLE;
      }
    }

    // Update fan mode (skip during fan cooldown)
    // Use set_fan_mode_() / set_custom_fan_mode_() to ensure mutual exclusion —
    // set_fan_mode_() clears custom_fan_mode, set_custom_fan_mode_() clears fan_mode.
    if (!this->parent_->fan_cooldown_active()) {
      auto builtin = aurora_to_esphome_fan(zone.target_fan_mode);
      if (builtin.has_value()) {
        this->set_fan_mode_(*builtin);
      } else {
        this->set_custom_fan_mode_(CUSTOM_FAN_MODE_INTERMITTENT);
      }
    }
  } else {
    // === Thermostat path: system-wide registers (AWL) or status-only (dry-contact) ===

    // Current temperature: AWL ambient, else entering-air fallback (hub helper).
    float temp_f = this->parent_->get_climate_current_temperature_f();
    if (!std::isnan(temp_f)) {
      float raw_c = fahrenheit_to_celsius(temp_f);
      this->current_temperature = apply_ema(raw_c, this->temp_ema_, EMA_ALPHA);
    }

    if (this->parent_->has_awl_thermostat_controls()) {
      // Update setpoints (hardware reports °F, climate entity uses °C)
      // Skip during write cooldown — prevents stale device read-back from
      // overwriting the optimistic value set by control().
      if (!this->parent_->setpoint_cooldown_active()) {
        float heating_sp = this->parent_->get_heating_setpoint();
        if (!std::isnan(heating_sp)) {
          this->target_temperature_low = fahrenheit_to_celsius(heating_sp);
        }
        float cooling_sp = this->parent_->get_cooling_setpoint();
        if (!std::isnan(cooling_sp)) {
          this->target_temperature_high = fahrenheit_to_celsius(cooling_sp);
        }
      }

      // Update mode and preset (skip during mode cooldown)
      if (!this->parent_->mode_cooldown_active()) {
        climate::ClimateMode new_mode;
        climate::ClimatePreset new_preset;
        if (aurora_to_esphome_mode(this->parent_->get_hvac_mode(), new_mode, new_preset)) {
          this->mode = new_mode;
          this->preset = new_preset;
        }
      }

      // Update fan mode (skip during fan cooldown, and on the hydrostat profile,
      // which has no fan controls; the Fan Mode sensor still publishes the register)
      if (this->parent_->supports_fan_modes() && !this->parent_->fan_cooldown_active()) {
        FanMode aurora_fan = this->parent_->get_fan_mode();
        auto builtin = aurora_to_esphome_fan(aurora_fan);
        if (builtin.has_value()) {
          this->set_fan_mode_(*builtin);
        } else {
          this->set_custom_fan_mode_(CUSTOM_FAN_MODE_INTERMITTENT);
        }
      }
    } else {
      // Dry-contact / non-AWL: clear bogus temp targets; do not claim mode/fan from AWL regs.
      // Temperature NANs are fine — HA's esphome_float_state_property filters them to None.
      // Do NOT set target_humidity = NAN here: Climate advertises TARGET_HUMIDITY, and HA's
      // EsphomeClimateEntity.target_humidity does round(value) without an isfinite() guard.
      // round(nan) raises ValueError and leaves the climate entity permanently unavailable.
      this->target_temperature_low = NAN;
      this->target_temperature_high = NAN;
    }

    // Action always tracks equipment outputs (AWL and dry-contact)
    uint16_t outputs = this->parent_->get_system_outputs();
    bool compressor = (outputs & (OUTPUT_CC | OUTPUT_CC2)) != 0;
    bool cooling = (outputs & OUTPUT_RV) != 0;
    bool aux_heat = (outputs & (OUTPUT_EH1 | OUTPUT_EH2)) != 0;
    bool blower = (outputs & OUTPUT_BLOWER) != 0;
    bool dehumidifying = (this->parent_->is_active_dehumidify() && cooling)
                         || (this->parent_->has_dehumidifier()
                             && (this->parent_->get_axb_outputs() & AXB_OUTPUT_DEHUMIDIFIER) != 0);

    if (this->parent_->is_locked_out()) {
      this->action = climate::CLIMATE_ACTION_OFF;
    } else if (compressor && cooling) {
      this->action = dehumidifying ? climate::CLIMATE_ACTION_DRYING : climate::CLIMATE_ACTION_COOLING;
    } else if (compressor || aux_heat) {
      this->action = climate::CLIMATE_ACTION_HEATING;
    } else if (dehumidifying) {
      this->action = climate::CLIMATE_ACTION_DRYING;
    } else if (blower && !this->parent_->is_hydrostat_profile()) {
      // A water-to-water unit has no blower: its ABC blower output switches the
      // load pump and accessory relays around a call, so Fan Only would be wrong.
      this->action = climate::CLIMATE_ACTION_FAN;
    } else {
      this->action = climate::CLIMATE_ACTION_IDLE;
    }
  }

  // === Shared by both paths ===

  // Humidity state is only published on profiles that advertise humidity support.
  // The hydrostat profile has no humidity sensor or humidistat target.
  if (!this->is_hydrostat_profile_()) {
    // Update current humidity (system-wide from register 741 — IZ2 zones share one sensor)
    float rh = this->parent_->get_relative_humidity();
    if (!std::isnan(rh)) {
      this->current_humidity = rh;
    }

    // Target humidity — helper returns NAN without has_humidistat_targets() or bad cache.
    // Only assign when finite. Never force NAN onto the climate field (HA round() crash; see
    // dry-contact branch comment above). Default/zero remains until a real target arrives.
    if (!this->parent_->humidity_target_cooldown_active()) {
      float humidity_target = read_mode_humidity_target(this->parent_, this->mode);
      if (!std::isnan(humidity_target)) {
        this->target_humidity = humidity_target;
      }
    }
  }

  // Publish per-zone IZ2 diagnostic sensors
  if (this->is_iz2_mode_()) {
    this->publish_zone_diagnostics_();
  }

  this->publish_state_if_changed_();
}

void AuroraClimate::publish_zone_diagnostics_() {
  if (this->zone_ > this->parent_->get_num_iz2_zones()) return;
  
  const IZ2ZoneData &zone = this->parent_->get_zone_data(this->zone_);
  
  // Priority (text: "Comfort" or "Economy")
  if (this->zone_priority_sensor_ != nullptr) {
    const char *priority_str = (zone.priority == ZonePriority::ECONOMY) ? "Economy" : "Comfort";
    if (this->cached_zone_priority_ != priority_str) {
      this->cached_zone_priority_ = priority_str;
      this->zone_priority_sensor_->publish_state(priority_str);
    }
  }
  
  // Size (text: "0", "25", "45", "70" — from Ruby gem ZONE_SIZES)
  if (this->zone_size_sensor_ != nullptr) {
    const char *size_str;
    switch (zone.size) {
      case ZoneSize::QUARTER: size_str = "0"; break;
      case ZoneSize::HALF: size_str = "25"; break;
      case ZoneSize::THREE_QUARTER: size_str = "45"; break;
      case ZoneSize::FULL: size_str = "70"; break;
      default: size_str = "Unknown"; break;
    }
    if (this->cached_zone_size_ != size_str) {
      this->cached_zone_size_ = size_str;
      this->zone_size_sensor_->publish_state(size_str);
    }
  }
  
  // Normalized size (0-100%)
  if (this->zone_normalized_size_sensor_ != nullptr) {
    float norm_size = static_cast<float>(zone.normalized_size);
    if (!this->zone_normalized_size_sensor_->has_state() ||
        this->zone_normalized_size_sensor_->get_raw_state() != norm_size) {
      this->zone_normalized_size_sensor_->publish_state(norm_size);
    }
  }
}

void AuroraClimate::publish_state_if_changed_() {
  // Dead-band epsilons — suppress ADC jitter without masking real changes.
  //   Temperature: 0.05 °C ≈ 0.09 °F — absorbs 0.1 °F LSB noise.
  //   Humidity:    0.5 %RH — absorbs ±1 count jitter from the sensor.
  static constexpr float TEMP_EPSILON = 0.05f;
  static constexpr float HUMIDITY_EPSILON = 0.5f;

  if (this->has_published_) {
    bool changed = false;
    changed = changed || float_changed(this->current_temperature, this->last_current_temp_, TEMP_EPSILON);
    changed = changed || float_changed(this->current_humidity, this->last_current_humidity_, HUMIDITY_EPSILON);
    changed = changed || float_changed(this->target_temperature_low, this->last_target_low_, TEMP_EPSILON);
    changed = changed || float_changed(this->target_temperature_high, this->last_target_high_, TEMP_EPSILON);
    changed = changed || float_changed(this->target_humidity, this->last_target_humidity_, HUMIDITY_EPSILON);
    changed = changed || (this->mode != this->last_mode_);
    changed = changed || (this->action != this->last_action_);
    changed = changed || (this->fan_mode != this->last_fan_mode_);
    changed = changed || (this->preset != this->last_preset_);
    // custom_fan_mode_ is a const char* — pointer comparison is correct since
    // set_custom_fan_mode_() always resolves to the canonical pointer in traits.
    changed = changed || (this->get_custom_fan_mode().c_str() != this->last_custom_fan_mode_);
    if (!changed) {
      return;
    }
  }

  this->last_current_temp_ = this->current_temperature;
  this->last_current_humidity_ = this->current_humidity;
  this->last_target_low_ = this->target_temperature_low;
  this->last_target_high_ = this->target_temperature_high;
  this->last_target_humidity_ = this->target_humidity;
  this->last_mode_ = this->mode;
  this->last_action_ = this->action;
  this->last_fan_mode_ = this->fan_mode;
  this->last_preset_ = this->preset;
  this->last_custom_fan_mode_ = this->get_custom_fan_mode().c_str();
  this->has_published_ = true;
  this->publish_state();
}

}  // namespace waterfurnace_aurora
}  // namespace esphome
