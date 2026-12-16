# Exposed Entities

Complete reference of all Home Assistant entities created by this component.

## Sensors

| Sensor | Unit | Description | Register |
| :--- | :--- | :--- | :--- |
| `entering_air_temperature` | °F | Return air temperature (air entering the unit) | 567/740 |
| `leaving_air_temperature` | °F | Supply air temperature (air leaving the unit) | 900 |
| `ambient_temperature` | °F | Room/zone temperature | 502 |
| `outdoor_temperature` | °F | Outdoor temperature (AWL) | 742 |
| `entering_water_temperature` | °F | Loop water entering the unit | 1111 |
| `leaving_water_temperature` | °F | Loop water leaving the unit | 1110 |
| `heating_setpoint` | °F | Current heating setpoint | 745 |
| `cooling_setpoint` | °F | Current cooling setpoint | 746 |
| `humidity` | % | Humidity level | 741 |
| `compressor_speed` | RPM | Actual compressor speed (VS) | 3001 |
| `compressor_desired_speed` | RPM | Target compressor speed (VS) | 3000 |
| `discharge_pressure` | psi | Refrigerant discharge pressure | 3322 |
| `suction_pressure` | psi | Refrigerant suction pressure | 3323 |
| `superheat_temperature` | °F | Superheat temperature | 3906 |
| `eev_open_percentage` | % | Electronic expansion valve opening | 3808 |
| `line_voltage` | V | Incoming line voltage | 16 |
| `total_watts` | W | Total unit power consumption | 1152-1153 |
| `compressor_watts` | W | Compressor power consumption | 1146-1147 |
| `blower_watts` | W | Indoor blower power consumption | 1148-1149 |
| `aux_heat_watts` | W | Aux electric heat power consumption | 1150-1151 |
| `pump_watts` | W | Loop pump power consumption | 1164-1165 |
| `waterflow` | GPM | Loop water flow rate | 1117 |
| `loop_pressure` | psi | Loop pressure | 1119 |
| `dhw_temperature` | °F | Domestic hot water temperature | 1114 |
| `dhw_setpoint` | °F | DHW setpoint | 401 |
| `fault_code` | - | Current/last fault code | 25 |
| `fp1_temperature` | °F | Freeze protection sensor 1 (liquid line) | 19 |
| `fp2_temperature` | °F | Freeze protection sensor 2 (air coil) | 20 |
| `anti_short_cycle` | s | Anti-short-cycle countdown | 6 |
| `discharge_temperature` | °F | Compressor discharge temperature | 3325 |
| `suction_temperature` | °F | Compressor suction temperature | 3903 |
| `vs_drive_temperature` | °F | VS drive board temperature | 3327 |
| `vs_inverter_temperature` | °F | VS inverter temperature | 3522 |
| `blower_speed` | - | Current indoor blower ECM speed | 344 |
| `pump_speed` | % | Current modulating loop output (VS pump or open-loop 0–10V) | 325 |
| `heating_liquid_line_temperature` | °F | Heating mode liquid line temp | 1109 |
| `saturated_condenser_temperature` | °F | Saturated condenser temperature | 1134 |
| `subcool_temperature` | °F | Subcooling temperature | 1135/1136 |
| `heat_of_extraction` | BTU/h | Heat extracted from loop | 1154-1155 |
| `heat_of_rejection` | BTU/h | Heat rejected to loop | 1156-1157 |
| `cop` | - | Coefficient of Performance (heating or cooling) | Derived |
| `water_delta_t` | °F | Water temperature delta (leaving - entering) | Derived |
| `approach_temperature` | °F | Heat exchanger approach temperature | Derived |
| `vs_fan_speed` | % | VS drive fan speed (5/7-Series) | 3524 |
| `vs_ambient_temperature` | °F | VS compressor ambient temperature (5/7-Series) | 3326 |
| `vs_compressor_watts` | W | VS drive compressor power (5/7-Series) | 3422-3423 |
| `saturated_evaporator_discharge_temperature` | °F | Saturated evaporator discharge temp | 3905 |
| `aux_heat_stage` | - | Aux electric heat stage (0=off, 1=EH1, 2=EH1+EH2) | Derived (reg 30) |
| `blower_only_speed` | - | Indoor blower-only ECM speed setting | 340 |
| `lo_compressor_speed` | - | Low compressor ECM speed setting | 341 |
| `hi_compressor_speed` | - | High compressor ECM speed setting | 342 |
| `aux_heat_speed` | - | Aux electric heat ECM speed setting | 347 |
| `pump_min_speed` | % | Loop output minimum setting (VS pump or open loop) | 321 |
| `pump_max_speed` | % | Loop output maximum setting (VS pump or open loop) | 322 |
| `humidification_target` | % | Humidification setpoint | 12310/31110 |
| `dehumidification_target` | % | Dehumidification setpoint | 12310/31110 |
| `line_voltage_setting` | V | Configured line voltage setting | 112 |
| `vs_entering_water_temperature` | °F | VS Drive entering water temperature | 3330 |
| `vs_line_voltage` | V | VS Drive line voltage | 3331 |
| `vs_thermo_power` | % | VS Drive thermo power | 3332 |
| `vs_supply_voltage` | V | VS Drive supply voltage | 3424-3425 |
| `vs_udc_voltage` | V | VS Drive UDC voltage | 3523 |
| `blower_amps` | A | AXB blower current draw | 1105 |
| `aux_amps` | A | AXB aux heat current draw | 1106 |
| `compressor_1_amps` | A | AXB compressor 1 current draw | 1107 |
| `compressor_2_amps` | A | AXB compressor 2 current draw | 1108 |
| `lockout_fault_code` | - | Last lockout fault code (numeric) | 26 |
| `iz2_compressor_speed` | - | IZ2 desired compressor speed | 564 |
| `iz2_blower_speed` | % | IZ2 desired blower speed | 565 |
| `iz2_fan_demand` | - | IZ2 fan demand (high byte) | 31005 |
| `iz2_unit_demand` | - | IZ2 unit demand (low byte) | 31005 |

### HydroStat water-to-water profile notes

With `thermostat: hydrostat`, sensor keys and Home Assistant entity IDs stay the same as on air-to-air units, but a few registers carry different readings. On the water-to-water profile:

- `outdoor_temperature` (register 742) is the **entering load water temperature**: WaterFurnace's 504W11 manual wires the HydroStat OAT and GND terminals to the ELWT well sensor.
- `leaving_air_temperature` (register 900) is the **leaving load water temperature**.
- `entering_air_temperature` (register 740) repeats the **tank temperature** (register 502); a HydroStat unit has no return-air sensor.
- `humidity` (register 741) has no sensor and reads 0.0. The climate entity does not advertise humidity support on this profile.
- `blower_watts` (registers 1148-1149) can be a **pump power reading**, not an indoor blower: on water-to-water units Aurora's energy kit can place that CT on a pump (York's W2W manual lists load-pump and aux-heat CTs). Keep the entity key, but treat its value as a pump power reading on those units rather than an indoor blower. `pump_watts` (registers 1164-1165) is the separate loop pump register and can read 0 on a fixed-speed flow center.

### Derived Sensor Details

**COP (Coefficient of Performance)**: computed on-device each cycle:
- **Heating mode**: `Heat_of_Rejection / (Total_Watts * 3.412)`
- **Cooling mode**: `Heat_of_Extraction / (Total_Watts * 3.412)`
- Returns `0.0` when the compressor is off. Values are clamped to the 0.5-15.0 range; outliers are rejected as sensor noise.

**Subcool Temperature**: automatically selects the correct register based on the current operating mode (register 1135 during heating, register 1136 during cooling, based on reversing valve state).

**Approach Temperature**: heat exchanger approach:
- **Heating mode**: `Leaving Water - Saturated Condenser`
- **Cooling mode**: `Saturated Condenser - Entering Water`

## Binary Sensors

| Sensor | Description | Source |
| :--- | :--- | :--- |
| `compressor_running` | Compressor is running | Register 30 (CC/CC2 bits) |
| `blower_running` | Indoor blower is running | Register 30 (BLOWER bit) |
| `aux_heat_running` | Aux electric heat is active | Register 30 (EH1/EH2 bits) |
| `dhw_running` | DHW mode is active | Register 1104 (DHW bit) |
| `loop_pump_running` | Loop pump is running | Register 1104 (LOOP_PUMP bit) |
| `lockout` | System is in lockout | Register 25 (bit 15) |
| `low_pressure_switch` | LPS has tripped | Register 31 (bit 7) |
| `high_pressure_switch` | HPS has tripped | Register 31 (bit 8) |
| `emergency_shutdown` | Emergency shutdown active | Register 31 (bit 6) |
| `load_shed` | Load shed/demand response active | Register 31 (bit 9) |
| `fan_call` | Fan call (G signal from thermostat bus) | Register 31 (bit 4) |
| `derated` | Compressor is derated (fault 41-46) | Derived (register 25) |
| `safe_mode` | VS drive in safe mode (fault 47-49/72/74) | Derived (register 25) |
| `diverting_valve` | AXB diverting valve active | Register 1104 (bit 2) |
| `humidifier_running` | Humidifier is running | Register 30 (ACCESSORY bit) |
| `dehumidifier_running` | Dehumidifier/active dehum | Register 362 / 1104 |

## Text Sensors

| Sensor | Description |
| :--- | :--- |
| `current_mode` | Current operating mode (see values below) |
| `hvac_mode` | Configured HVAC mode (Off, Auto, Cool, Heat, E-Heat) |
| `fan_mode` | Configured fan mode (Auto, Continuous, Intermittent) |
| `fault_description` | Human-readable fault description |
| `fault_history` | Lifetime fault counts, e.g. `E4 x3 (Freeze Detect FP2); E99 x2 (System Reset)` (semicolon-separated, under HA's 255-character limit) |
| `model_number` | Heat pump model number (registers 92-103) |
| `serial_number` | Heat pump serial number (registers 105-109) |
| `vs_derate` | VS Drive derate status flags (5/7-Series) |
| `vs_safe_mode` | VS Drive safe mode status flags (5/7-Series) |
| `vs_alarm` | VS Drive alarm codes (5/7-Series) |
| `axb_inputs` | AXB DIP switch input states |
| `pump_type` | Detected pump type (e.g., "VS Pump", "FC1", "Open Loop") |
| `hardware_config` | Detected hardware summary, e.g. `Tstat: v4.06, AXB: v4.01, VS: yes, IZ2: no, Blower: ECM, Pump: VS Pump, Energy: 2, Hum: no, Dehum: no`; forced profile/overrides are marked |
| `lockout_fault_description` | Human-readable description of last lockout fault (register 26) |
| `outputs_at_lockout` | System outputs bitmask at time of lockout (register 27) |
| `inputs_at_lockout` | System inputs bitmask at time of lockout (register 28) |

### `current_mode` Values

| Value | Description |
| :--- | :--- |
| `Standby` | System idle, no demand |
| `Heating` | Compressor running in heating mode |
| `Cooling` | Compressor running in cooling mode |
| `Heating + Aux` | Heating with auxiliary electric heat |
| `Emergency Heat` | Electric heat only, compressor locked out |
| `Dehumidify` | Active dehumidification |
| `Fan Only` | Indoor blower running, no compressor |
| `Waiting` | Anti-short-cycle countdown active |
| `Lockout` | System locked out due to fault |

## Controls (Numbers)

| Control | Range | Description |
| :--- | :--- | :--- |
| `blower_only_speed` | 1-12 | Indoor blower ECM speed for fan-only mode |
| `lo_compressor_speed` | 1-12 | Indoor blower ECM speed for low compressor |
| `hi_compressor_speed` | 1-12 | Indoor blower ECM speed for high compressor |
| `aux_heat_speed` | 1-12 | Indoor blower ECM speed for aux electric heat |
| `pump_min_speed` | 1-100% | Loop output minimum (VS pump or open-loop 0–10V) |
| `pump_max_speed` | 1-100% | Loop output maximum (VS pump or open-loop 0–10V) |
| `fan_intermittent_on` | 0-25 min | Fan on time (intermittent mode) |
| `fan_intermittent_off` | 5-40 min | Fan off time (intermittent mode) |
| `pump_speed` | 1-100% | Loop output override (VS pump or open loop; requires AXB ≥ v2 for readback) |
| `humidification_target` | 15-50% | Humidification setpoint (see [Humidity Control](#humidity-control)) |
| `dehumidification_target` | 35-65% | Dehumidification setpoint (see [Humidity Control](#humidity-control)) |
| `line_voltage_setting` | 90-635 V | Configured line voltage (register 112) |
| `dhw_setpoint` | 100-140 F | DHW temperature setpoint (legacy; superseded by water_heater entity) |

## Selects

| Select | Options | Description |
| :--- | :--- | :--- |
| `humidifier_mode` | Auto, Manual | Humidifier operating mode |
| `dehumidifier_mode` | Auto, Manual | Dehumidifier operating mode |

## Switches

| Switch | Description |
| :--- | :--- |
| `dhw_enabled` | Enable/disable domestic hot water (legacy; superseded by water_heater entity) |
| `pump_manual_control` | Manual override for modulating loop output (writes speed or auto/`0x7FFF` to register 323); VS pump or open loop |

## Buttons

| Button | Description |
| :--- | :--- |
| `clear_fault_history` | Clear the fault history log |

## Climate Entities

The component creates climate entities for thermostat control:

- **Main thermostat**: full HVAC control (heat, cool, auto, emergency heat) with dual setpoints, fan modes, and humidity target. With `thermostat: hydrostat` the climate entity offers Off, Heat, Cool and Emergency Heat (Boost) only, with temperature targets only: no Auto, fan modes, or current/target humidity.
- **IZ2 Zone thermostats** (zones 1-6): per-zone climate entities with independent temperature, setpoints, mode, fan, and humidity target controls

The climate entity reports the current **action** in real time: Idle, Heating, Cooling, Drying (active dehumidification), or Fan. The Drying action appears when the VS drive is actively dehumidifying with the reversing valve engaged, or when the AXB dehumidifier relay is active.

### Dry-contact / non-AWL thermostats

Installs **without** an AWL-compliant communicating thermostat or IntelliZone 2
(`Tstat` not installed or version < 3.00) still show useful **status** on the
climate entity (the entity itself stays **available**):

- **Action** tracks equipment from ABC outputs (heating/cooling/fan/idle)
- **Current temperature** uses entering/return air when ambient (register 502)
  is not valid for dry-contact
- **Target temperatures, HVAC mode, and fan mode** are not meaningful from holding
  registers and are left unset/unavailable; climate `control()` writes are rejected
- **Humidity target numbers/selects** and system **fan intermittent** numbers stay
  unavailable (those registers are not polled without AWL thermostat / humidistat path)

Full setpoint/mode/fan/humidity control requires a communicating AWL thermostat
(version ≥ 3.00, installed) or IZ2 zones. Home Assistant may still show climate
controls (traits are static); target values stay empty and commands are ignored
with a warning in the ESPHome log.

### Mode-Aware Humidity Slider (`target_humidity`)

The Aurora has two independent humidity targets (humidification to add moisture, dehumidification to remove it) packed as two bytes in a single 16-bit register. Rather than exposing two separate sliders, the climate entity's single humidity slider **automatically routes to the correct target based on the current HVAC mode**:

| HVAC Mode | Slider Controls | Clamp Range |
| :--- | :--- | :--- |
| Heat, Emergency Heat (Boost), Auto | Humidification target (high byte) | 15–50% |
| Cool | Dehumidification target (low byte) | 35–65% |
| Off | Disabled (write ignored, value preserved) | n/a |

**What this means in practice**: in winter (Heat/Auto mode), the slider sets how dry your house can get before the humidifier kicks in. In summer (Cool mode), the same slider sets how humid it can get before the system dehumidifies. You never need to think about which target you're adjusting; the firmware handles it based on what your system is actually doing.

When you switch modes, the slider value updates to reflect the newly relevant target. The two targets are stored independently (different bytes of the same register), so adjusting one never affects the other. Out-of-range values are clamped automatically with a log warning.

The advertised slider range is 15–65% (the union of both sub-ranges) because Home Assistant caches visual limits at connection time and cannot change them per-mode.

**IZ2 systems**: All zones share the same system-wide humidistat targets, but each zone's slider routes based on *that zone's* mode. Zone 1 in Heat shows the humidification target while Zone 2 in Cool shows the dehumidification target simultaneously.

> **Note**: On IZ2 systems, disable the main thermostat entity and use zone-specific entities instead. See [IZ2 Zone Configuration](../README.md#iz2-zone-configuration) in the README.

## Water Heater Entity

The component creates a water heater entity for DHW (Domestic Hot Water) control:

- **Domestic Hot Water**: current water temperature, target setpoint (100-140 F), and mode (Off / Heat Pump)

## Humidity Control

The Aurora has a built-in humidistat with **two independent targets**: a humidification target (15-50%) for adding moisture and a dehumidification target (35-65%) for removing moisture. Both targets are packed as a high/low byte pair in a single 16-bit register.

### Climate Card (Recommended)

The **simplest way** to control humidity is through the climate card's built-in humidity slider (no extra HA configuration required). The slider automatically routes to the correct target based on the current HVAC mode:

- **Heat / Auto / Emergency Heat** → slider controls the **humidification** target (15-50%)
- **Cool** → slider controls the **dehumidification** target (35-65%)

See [Mode-Aware Humidity Slider](#mode-aware-humidity-slider-target_humidity) above for full details.

### Individual Entities

The component also exposes each humidistat control as a standalone entity. These are useful for HA automations, dashboards that show both targets at once, or as the building blocks for template humidifier cards.

| Entity | Platform | Purpose |
| :--- | :--- | :--- |
| `humidity` | sensor | Current relative humidity (%) (register 741) |
| `humidification_target` | number | Humidification setpoint (15-50%, writable) (high byte of register 12310 / 31110) |
| `dehumidification_target` | number | Dehumidification setpoint (35-65%, writable) (low byte of register 12310 / 31110) |
| `humidifier_mode` | select | Humidifier mode: Auto or Manual (bit 15 of register 12309 / 31109) |
| `dehumidifier_mode` | select | Dehumidifier mode: Auto or Manual (bit 14 of register 12309 / 31109) |
| `humidifier_running` | binary_sensor | Humidifier relay active (ACCESSORY bit of register 30) |
| `dehumidifier_running` | binary_sensor | Active dehumidification (VS drive) or AXB dehumidifier relay (register 362 / 1104) |

Both the climate slider and the individual entities write through the same hub methods, so they stay in sync automatically.

Targets are only exposed when the hub reports `has_humidistat_targets()` (AWL communicating **and** a humidifier, dehumidifier, or VS drive). Raw bytes of `0x00` or `0xFF` (which shows up as **255 %** on units with no humidistat) and values outside the hardware ranges are treated as "no value": nothing is published, the entities stay unknown, and writes are rejected. This also covers water-to-water units with AXB and no humidistat, where the packed register reads `0xFFFF`.

**IZ2 register differences**: IZ2 systems read targets from register 31110 and write to 21115 (separate read/write addresses). Non-IZ2 systems use register 12310 for both. The component handles this transparently.

### Template Humidifier Cards (Optional)

For users who prefer full humidifier/dehumidifier domain cards in Lovelace (with target slider, mode selector, and on/off toggle), a ready-to-paste HA template is provided in **[`docs/ha_humidifier_templates.yaml`](ha_humidifier_templates.yaml)**. Copy it into your HA `configuration.yaml` and replace `waterfurnace_aurora` with your ESPHome device name.

This creates two entities that compose the individual entities above into proper humidifier cards:
- `humidifier.aurora_humidifier` (device_class: humidifier, adds moisture)
- `humidifier.aurora_dehumidifier` (device_class: dehumidifier, removes moisture)
