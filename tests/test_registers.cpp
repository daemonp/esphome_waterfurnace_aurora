#include "catch_amalgamated.hpp"
#include "registers.h"

using namespace esphome::waterfurnace_aurora;

// ============================================================================
// Inline Conversion Functions
// ============================================================================

TEST_CASE("to_tenths", "[registers][conversion]") {
  REQUIRE(to_tenths(700) == Catch::Approx(70.0f));
  REQUIRE(to_tenths(0) == 0.0f);
  REQUIRE(to_tenths(1) == Catch::Approx(0.1f));

  SECTION("sentinel 999.9 -> NAN") {
    REQUIRE(std::isnan(to_tenths(0x270F)));
  }
}

TEST_CASE("to_signed_tenths", "[registers][conversion]") {
  REQUIRE(to_signed_tenths(700) == Catch::Approx(70.0f));

  SECTION("negative values") {
    uint16_t neg = static_cast<uint16_t>(static_cast<int16_t>(-105));
    REQUIRE(to_signed_tenths(neg) == Catch::Approx(-10.5f));
  }

  uint16_t neg200 = static_cast<uint16_t>(static_cast<int16_t>(-200));
  REQUIRE(to_signed_tenths(neg200) == Catch::Approx(-20.0f));

  SECTION("sentinel -999.9 -> NAN") {
    REQUIRE(std::isnan(to_signed_tenths(0xD8F1)));
  }

  SECTION("sentinel 999.9 -> NAN") {
    REQUIRE(std::isnan(to_signed_tenths(0x270F)));
  }

  SECTION("unpopulated register 0x7FFF -> NAN") {
    // FP2 on water-to-water units with no air coil reads 0x7FFF; it used to
    // publish as 3276.7 F.
    REQUIRE(std::isnan(to_signed_tenths(0x7FFF)));
  }

  SECTION("unpopulated register 0x8000 -> NAN") {
    REQUIRE(std::isnan(to_signed_tenths(0x8000)));
  }
}

// ============================================================================
// 32-bit Assembly Functions
// ============================================================================

TEST_CASE("32-bit assembly", "[registers][conversion]") {
  SECTION("to_uint32") {
    REQUIRE(to_uint32(0x0001, 0x0000) == 0x00010000);
    REQUIRE(to_uint32(0, 100) == 100);
    REQUIRE(to_uint32(1, 500) == 65536 + 500);
  }

  SECTION("to_int32 positive") {
    REQUIRE(to_int32(0, 100) == 100);
  }

  SECTION("to_int32 negative") {
    REQUIRE(to_int32(0xFFFF, 0xFFFF) == -1);
    REQUIRE(to_int32(0xFFFF, 0xFFFE) == -2);
  }
}

// ============================================================================
// registers_to_string
// ============================================================================

TEST_CASE("registers_to_string", "[registers]") {
  SECTION("ASCII conversion") {
    // 'A' = 0x41, 'B' = 0x42 -> register 0x4142
    std::vector<uint16_t> regs = {0x4142, 0x4344};
    REQUIRE(registers_to_string(regs) == "ABCD");
  }

  SECTION("strips trailing spaces") {
    std::vector<uint16_t> regs = {0x4142, 0x2020};  // "AB  "
    REQUIRE(registers_to_string(regs) == "AB");
  }

  SECTION("stops at null") {
    std::vector<uint16_t> regs = {0x4142, 0x0043};  // "AB" + null + 'C'
    REQUIRE(registers_to_string(regs) == "AB");
  }

  SECTION("empty input") {
    REQUIRE(registers_to_string({}).empty());
  }

  SECTION("pointer overload matches vector overload") {
    uint16_t regs[] = {0x4142, 0x4344};
    REQUIRE(registers_to_string(regs, 2) == "ABCD");
  }

  SECTION("pointer overload strips trailing spaces") {
    uint16_t regs[] = {0x4142, 0x2020};
    REQUIRE(registers_to_string(regs, 2) == "AB");
  }
}

// ============================================================================
// Fault Descriptions
// ============================================================================

TEST_CASE("get_fault_description", "[registers][fault]") {
  SECTION("known codes") {
    REQUIRE(std::string(get_fault_description(0)) == "No Fault");
    REQUIRE(std::string(get_fault_description(1)) == "Input Error");
    REQUIRE(std::string(get_fault_description(2)) == "High Pressure");
    REQUIRE(std::string(get_fault_description(99)) == "System Reset");
  }

  SECTION("unknown code") {
    REQUIRE(std::string(get_fault_description(50)) == "Unknown Fault");
    REQUIRE(std::string(get_fault_description(100)) == "Unknown Fault");
    REQUIRE(std::string(get_fault_description(255)) == "Unknown Fault");
  }

  SECTION("R-454B codes from the AID Tool list") {
    // A 7 Series AID Tool names the EEV2 block at 75-78 and the refrigerant
    // sensor board at 81/82; the gem keeps the older 71-74 numbering.
    REQUIRE(std::string(get_fault_description(75)) == "Loss of Charge");
    REQUIRE(std::string(get_fault_description(76)) == "Suction Temperature Sensor");
    REQUIRE(std::string(get_fault_description(77)) == "Leaving Air Temperature Sensor");
    REQUIRE(std::string(get_fault_description(78)) == "Maximum Operating Pressure");
    REQUIRE(std::string(get_fault_description(81)) == "ASB Leak Detect");
    REQUIRE(std::string(get_fault_description(82)) == "ASB Sensor Problem");
    REQUIRE(std::string(get_fault_description(97)) == "Invalid Config");
    // The older numbering still resolves.
    REQUIRE(std::string(get_fault_description(71)) == "Loss of Charge");
    REQUIRE(std::string(get_fault_description(74)) == "Maximum Operating Pressure");
  }
}

TEST_CASE("format_hardware_summary", "[registers][hardware_config]") {
  HardwareSummary summary;

  SECTION("minimal unit") {
    REQUIRE(format_hardware_summary(summary) ==
            "Tstat: none, AXB: no, VS: no, IZ2: no, Blower: PSC, Pump: Open Loop, "
            "Energy: 0, Hum: no, Dehum: no");
  }

  SECTION("fully populated unit") {
    summary.thermostat_installed = true;
    summary.thermostat_version = 4.06f;
    summary.axb = true;
    summary.axb_version = 4.01f;
    summary.vs_drive = true;
    summary.iz2 = true;
    summary.iz2_version = 2.01f;
    summary.iz2_zones = 3;
    summary.blower_type = BlowerType::ECM_208;
    summary.pump_type = PumpType::VS_PUMP;
    summary.energy_monitor_level = 2;
    summary.humidifier = true;
    summary.dehumidifier = true;
    REQUIRE(format_hardware_summary(summary) ==
            "Tstat: v4.06, AXB: v4.01, VS: yes, IZ2: v2.01, 3z, Blower: ECM (208V), "
            "Pump: VS Pump, Energy: 2, Hum: yes, Dehum: yes");
  }

  SECTION("hydrostat profile shows the raw v0.00 and the profile name") {
    summary.thermostat_installed = true;
    summary.thermostat_version = 0.0f;
    summary.thermostat_profile = "hydrostat";
    REQUIRE(format_hardware_summary(summary).rfind("Tstat: v0.00 (hydrostat)", 0) == 0);
  }

  SECTION("missing thermostat with a forced profile") {
    summary.thermostat_profile = "awl";
    REQUIRE(format_hardware_summary(summary).rfind("Tstat: none (awl)", 0) == 0);
  }

  SECTION("forced overrides are marked") {
    summary.axb = true;
    summary.axb_version = 4.01f;
    summary.axb_forced = true;
    summary.vs_drive = true;
    summary.vs_forced = true;
    summary.iz2_forced = true;
    std::string out = format_hardware_summary(summary);
    REQUIRE(out.find("AXB: v4.01 (forced)") != std::string::npos);
    REQUIRE(out.find("VS: yes (forced)") != std::string::npos);
    REQUIRE(out.find("IZ2: no (forced)") != std::string::npos);
  }

  SECTION("stays within the Home Assistant text limit") {
    summary.thermostat_installed = true;
    summary.thermostat_version = 4.06f;
    summary.thermostat_profile = "dry_contact";
    summary.axb = true;
    summary.axb_version = 4.01f;
    summary.axb_forced = true;
    summary.vs_drive = true;
    summary.vs_forced = true;
    summary.iz2 = true;
    summary.iz2_version = 2.01f;
    summary.iz2_zones = 6;
    summary.iz2_forced = true;
    summary.blower_type = BlowerType::ECM_265;
    summary.pump_type = PumpType::VS_PUMP_UPS26_99;
    summary.energy_monitor_level = 2;
    summary.humidifier = true;
    summary.dehumidifier = true;
    REQUIRE(format_hardware_summary(summary).size() <= 255);
  }
}

TEST_CASE("format_fault_history", "[registers][fault]") {
  uint16_t counts[99] = {0};

  SECTION("no faults") {
    REQUIRE(format_fault_history(counts, 99) == "No faults");
  }

  SECTION("empty input") {
    REQUIRE(format_fault_history(nullptr, 0) == "No faults");
  }

  SECTION("codes come from position, counts from value") {
    counts[3] = 3;    // E4
    counts[98] = 2;   // E99
    REQUIRE(format_fault_history(counts, 99) ==
            "E4 x3 (Freeze Detect FP2); E99 x2 (System Reset)");
  }

  SECTION("count of 100 is preserved") {
    // Regression: the old decoder used value % 100 as the code, so a count of
    // 100 decoded to fault code 0 and was silently dropped.
    counts[98] = 100;
    REQUIRE(format_fault_history(counts, 99) == "E99 x100 (System Reset)");
  }

  SECTION("0 and 0xFFFF are treated as unpopulated") {
    counts[0] = 0;
    counts[1] = 0xFFFF;
    counts[2] = 1;
    REQUIRE(format_fault_history(counts, 99) == "E3 x1 (Low Pressure)");
  }

  SECTION("unknown fault code omits the description") {
    counts[49] = 7;  // E50 has no description
    REQUIRE(format_fault_history(counts, 99) == "E50 x7");
  }

  SECTION("compact form when descriptions overflow 255 characters") {
    for (size_t i = 0; i < 30; i++) counts[i] = 1;
    std::string out = format_fault_history(counts, 99);
    REQUIRE(out.size() <= 255);
    REQUIRE(out.find('(') == std::string::npos);  // descriptions dropped
    REQUIRE(out.rfind("E1 x1; E2 x1", 0) == 0);
    REQUIRE(out.find("E30 x1") != std::string::npos);  // nothing lost yet
    REQUIRE(out.size() >= 150);
  }

  SECTION("hard cap keeps whole entries and reports the remainder") {
    for (size_t i = 0; i < 99; i++) counts[i] = 65534;
    std::string out = format_fault_history(counts, 99);
    REQUIRE(out.size() <= 255);
    REQUIRE(out.rfind("E1 x65534", 0) == 0);
    REQUIRE(out.find("more)") != std::string::npos);
    // Never truncate mid-entry: every "E" token is followed by " x<count>".
    REQUIRE(out.find("E1 x65534; E2 x65534") == 0);
  }
}

// ============================================================================
// String Lookups
// ============================================================================

TEST_CASE("get_hvac_mode_string", "[registers]") {
  REQUIRE(std::string(get_hvac_mode_string(HeatingMode::OFF)) == "Off");
  REQUIRE(std::string(get_hvac_mode_string(HeatingMode::AUTO)) == "Auto");
  REQUIRE(std::string(get_hvac_mode_string(HeatingMode::COOL)) == "Cool");
  REQUIRE(std::string(get_hvac_mode_string(HeatingMode::HEAT)) == "Heat");
  REQUIRE(std::string(get_hvac_mode_string(HeatingMode::EHEAT)) == "Emergency Heat");
}

TEST_CASE("get_fan_mode_string", "[registers]") {
  REQUIRE(std::string(get_fan_mode_string(FanMode::AUTO)) == "Auto");
  REQUIRE(std::string(get_fan_mode_string(FanMode::CONTINUOUS)) == "Continuous");
  REQUIRE(std::string(get_fan_mode_string(FanMode::INTERMITTENT)) == "Intermittent");
}

TEST_CASE("get_pump_type_string", "[registers]") {
  REQUIRE(std::string(get_pump_type_string(PumpType::OPEN_LOOP)) == "Open Loop");
  REQUIRE(std::string(get_pump_type_string(PumpType::VS_PUMP)) == "VS Pump");
  REQUIRE(std::string(get_pump_type_string(PumpType::OTHER)) == "Other");
}

// ============================================================================
// Bitmask-to-String
// ============================================================================

TEST_CASE("bitmask_to_string", "[registers][bitmask]") {
  SECTION("zero returns None") {
    REQUIRE(bitmask_to_string(0, VS_DERATE_BITS, VS_DERATE_BITS_COUNT) == "None");
  }

  SECTION("single flag") {
    REQUIRE(bitmask_to_string(VS_DERATE_DRIVE_OVER_TEMP, VS_DERATE_BITS, VS_DERATE_BITS_COUNT) == "Drive Over Temp");
  }

  SECTION("multiple flags") {
    uint16_t val = VS_DERATE_DRIVE_OVER_TEMP | VS_DERATE_OUTPUT_POWER_LIMIT;
    std::string result = bitmask_to_string(val, VS_DERATE_BITS, VS_DERATE_BITS_COUNT);
    REQUIRE(result.find("Drive Over Temp") != std::string::npos);
    REQUIRE(result.find("Output Power Limit") != std::string::npos);
    REQUIRE(result.find(", ") != std::string::npos);
  }
}

TEST_CASE("get_vs_derate_string", "[registers][bitmask]") {
  REQUIRE(get_vs_derate_string(0) == "None");
  REQUIRE(get_vs_derate_string(VS_DERATE_DRIVE_OVER_TEMP) == "Drive Over Temp");
}

TEST_CASE("get_vs_safe_mode_string", "[registers][bitmask]") {
  REQUIRE(get_vs_safe_mode_string(0) == "None");
  REQUIRE(get_vs_safe_mode_string(VS_SAFE_EEV_INDOOR_FAILED) == "EEV Indoor Failed");
}

TEST_CASE("get_vs_alarm_string", "[registers][bitmask]") {
  REQUIRE(get_vs_alarm_string(0, 0) == "None");
  REQUIRE(get_vs_alarm_string(0x8000, 0).find("Internal Error") != std::string::npos);
  REQUIRE(get_vs_alarm_string(0, 0x0001).find("Multi Safe Modes") != std::string::npos);
}

TEST_CASE("get_axb_inputs_string", "[registers]") {
  // Always includes Addr= and Acc2=
  std::string result = get_axb_inputs_string(0);
  REQUIRE(result.find("Addr=") != std::string::npos);
  REQUIRE(result.find("Acc2=") != std::string::npos);

  // SmartGrid flag
  result = get_axb_inputs_string(0x001);
  REQUIRE(result.find("SmartGrid") != std::string::npos);
}

TEST_CASE("get_outputs_string", "[registers][bitmask]") {
  REQUIRE(get_outputs_string(0) == "None");
  REQUIRE(get_outputs_string(OUTPUT_CC) == "CC");
  REQUIRE(get_outputs_string(OUTPUT_CC | OUTPUT_BLOWER) == "CC, Blower");
  REQUIRE(get_outputs_string(OUTPUT_LOCKOUT).find("Lockout") != std::string::npos);
}

TEST_CASE("get_inputs_string", "[registers][bitmask]") {
  REQUIRE(get_inputs_string(0) == "None");
  REQUIRE(get_inputs_string(STATUS_Y1) == "Y1");
  REQUIRE(get_inputs_string(STATUS_LPS | STATUS_HPS) == "LPS, HPS");
  REQUIRE(get_inputs_string(STATUS_EMERGENCY_SHUTDOWN).find("Emergency") != std::string::npos);
}

TEST_CASE("Lockout register constants", "[registers]") {
  // Verify register addresses
  REQUIRE(registers::LAST_LOCKOUT_FAULT == 26);
  REQUIRE(registers::OUTPUTS_AT_LOCKOUT == 27);
  REQUIRE(registers::INPUTS_AT_LOCKOUT == 28);
}

// ============================================================================
// IZ2 Zone Extraction
// ============================================================================

TEST_CASE("iz2_extract_mode", "[registers][iz2]") {
  SECTION("standard modes") {
    // mode bits are at config2 >> 8, 3-bit mask
    REQUIRE(iz2_extract_mode(0x0000) == HeatingMode::OFF);
    REQUIRE(iz2_extract_mode(0x0100) == HeatingMode::AUTO);
    REQUIRE(iz2_extract_mode(0x0200) == HeatingMode::COOL);
    REQUIRE(iz2_extract_mode(0x0300) == HeatingMode::HEAT);
  }

  SECTION("E-Heat uses 3-bit mask (our fix over Ruby gem's 2-bit)") {
    REQUIRE(iz2_extract_mode(0x0400) == HeatingMode::EHEAT);
  }

  SECTION("values > 4 clamp to OFF") {
    REQUIRE(iz2_extract_mode(0x0500) == HeatingMode::OFF);
    REQUIRE(iz2_extract_mode(0x0700) == HeatingMode::OFF);
  }
}

TEST_CASE("iz2_extract_fan_mode", "[registers][iz2]") {
  REQUIRE(iz2_extract_fan_mode(0x0000) == FanMode::AUTO);
  REQUIRE(iz2_extract_fan_mode(0x0080) == FanMode::CONTINUOUS);
  REQUIRE(iz2_extract_fan_mode(0x0100) == FanMode::INTERMITTENT);
}

TEST_CASE("iz2_extract_cooling_setpoint", "[registers][iz2]") {
  // cooling_sp = ((config1 & 0x7e) >> 1) + 36
  // If bits 1-6 = 36 (decimal), sp = 36 + 36 = 72
  uint16_t config1 = 36 << 1;  // 0x48
  REQUIRE(iz2_extract_cooling_setpoint(config1) == Catch::Approx(72.0f));

  // Min: bits = 0 → 36
  REQUIRE(iz2_extract_cooling_setpoint(0x0000) == Catch::Approx(36.0f));
}

TEST_CASE("iz2_extract_heating_setpoint", "[registers][iz2]") {
  // heating_sp = ((carry << 5) | ((config2 & 0xf800) >> 11)) + 36
  // Test: carry=0, config2 upper 5 bits = 20 → sp = 20 + 36 = 56
  uint16_t config1 = 0x0000;  // carry = bit 0 = 0
  uint16_t config2 = 20 << 11;  // 0xA000
  REQUIRE(iz2_extract_heating_setpoint(config1, config2) == Catch::Approx(56.0f));

  // Test with carry bit
  config1 = 0x0001;  // carry = 1
  config2 = 0x0000;  // upper 5 bits = 0
  // sp = ((1 << 5) | 0) + 36 = 32 + 36 = 68
  REQUIRE(iz2_extract_heating_setpoint(config1, config2) == Catch::Approx(68.0f));
}

TEST_CASE("iz2_extract_damper_open", "[registers][iz2]") {
  REQUIRE_FALSE(iz2_extract_damper_open(0x0000));
  REQUIRE(iz2_extract_damper_open(0x0010));
}

TEST_CASE("iz2_extract_current_call", "[registers][iz2]") {
  // call = (config2 >> 1) & 0x7
  REQUIRE(iz2_extract_current_call(0x0000) == ZoneCall::STANDBY);
  REQUIRE(iz2_extract_current_call(0x0004) == ZoneCall::H1);  // (4 >> 1) & 7 = 2
  REQUIRE(iz2_extract_current_call(0x000A) == ZoneCall::C1);  // (10 >> 1) & 7 = 5
}

TEST_CASE("iz2_extract_fan_on_time", "[registers][iz2]") {
  // fan_on = ((config1 >> 9) & 0x7) * 5
  uint16_t config1 = 3 << 9;  // bits 9-11 = 3
  REQUIRE(iz2_extract_fan_on_time(config1) == 15);

  REQUIRE(iz2_extract_fan_on_time(0) == 0);
}

TEST_CASE("iz2_extract_fan_off_time", "[registers][iz2]") {
  // fan_off = (((config1 >> 12) & 0x7) + 1) * 5
  uint16_t config1 = 2 << 12;  // bits 12-14 = 2
  REQUIRE(iz2_extract_fan_off_time(config1) == 15);  // (2+1)*5

  REQUIRE(iz2_extract_fan_off_time(0) == 5);  // (0+1)*5
}

TEST_CASE("iz2_fan_desired", "[registers][iz2]") {
  REQUIRE(iz2_fan_desired(1) == 25);
  REQUIRE(iz2_fan_desired(2) == 40);
  REQUIRE(iz2_fan_desired(3) == 55);
  REQUIRE(iz2_fan_desired(4) == 70);
  REQUIRE(iz2_fan_desired(5) == 85);
  REQUIRE(iz2_fan_desired(6) == 100);
  REQUIRE(iz2_fan_desired(0) == 0);  // Fallback
}

// ============================================================================
// Register Map (flat sorted vector)
// ============================================================================

TEST_CASE("RegisterMap operations", "[registers][map]") {
  RegisterMap map;

  SECTION("insert and find") {
    reg_insert(map, 502, 700);
    const uint16_t *val = reg_find(map, 502);
    REQUIRE(val != nullptr);
    REQUIRE(*val == 700);
  }

  SECTION("find returns nullptr for missing") {
    REQUIRE(reg_find(map, 999) == nullptr);
  }

  SECTION("update existing key") {
    reg_insert(map, 502, 700);
    reg_insert(map, 502, 800);
    const uint16_t *val = reg_find(map, 502);
    REQUIRE(val != nullptr);
    REQUIRE(*val == 800);
  }

  SECTION("maintains sorted order") {
    reg_insert(map, 742, 100);
    reg_insert(map, 19, 200);
    reg_insert(map, 502, 300);

    REQUIRE(map.size() == 3);
    REQUIRE(map[0].first == 19);
    REQUIRE(map[1].first == 502);
    REQUIRE(map[2].first == 742);

    REQUIRE(*reg_find(map, 19) == 200);
    REQUIRE(*reg_find(map, 502) == 300);
    REQUIRE(*reg_find(map, 742) == 100);
  }
}

// ============================================================================
// DIP Switch Parsing (register 33)
// ============================================================================

TEST_CASE("parse_dip_switches", "[registers][dip_switch]") {
  SECTION("manual mode (0x7FFF)") {
    auto ds = parse_dip_switches(0x7FFF);
    REQUIRE(ds.manual == true);
  }

  SECTION("all zeros — default settings") {
    auto ds = parse_dip_switches(0x0000);
    REQUIRE(ds.manual == false);
    REQUIRE(ds.fp1 == 15);        // bit 0 clear → 15
    REQUIRE(ds.fp2 == 0);         // bit 1 clear → off (0)
    REQUIRE(ds.reversing_valve == ReversingValveType::B_TYPE);  // bit 2 clear
    REQUIRE(ds.accessory_relay == AccessoryRelay::COMPRESSOR);  // bits 3-4 = 0
    REQUIRE(ds.compressor_stages == 2);  // bit 5 clear → dual stage
    REQUIRE(ds.lockout == LockoutType::PULSE);  // bit 6 clear
    REQUIRE(ds.dehumidifier_reheat == DehumidifierReheat::REHEAT);  // bit 7 clear
  }

  SECTION("all bits set (0xFF)") {
    auto ds = parse_dip_switches(0xFF);
    REQUIRE(ds.manual == false);
    REQUIRE(ds.fp1 == 30);        // bit 0 set → 30
    REQUIRE(ds.fp2 == 30);        // bit 1 set → 30
    REQUIRE(ds.reversing_valve == ReversingValveType::O_TYPE);  // bit 2 set
    REQUIRE(ds.accessory_relay == AccessoryRelay::BLOWER);  // bits 3-4 = 0b11 = 3
    REQUIRE(ds.compressor_stages == 1);  // bit 5 set → single stage
    REQUIRE(ds.lockout == LockoutType::CONTINUOUS);  // bit 6 set
    REQUIRE(ds.dehumidifier_reheat == DehumidifierReheat::DEHUMIDIFIER);  // bit 7 set
  }

  SECTION("humidifier accessory relay (bits 3-4 = 0b10 = 2)") {
    // bits 3-4 = 0b10 → value 2 → HUMIDIFIER
    uint16_t value = 0x10;  // bit 4 set → (0x10 >> 3) & 3 = 2
    auto ds = parse_dip_switches(value);
    REQUIRE(ds.accessory_relay == AccessoryRelay::HUMIDIFIER);
  }

  SECTION("slow opening water valve (bits 3-4 = 0b01 = 1)") {
    uint16_t value = 0x08;  // bit 3 set → (0x08 >> 3) & 3 = 1
    auto ds = parse_dip_switches(value);
    REQUIRE(ds.accessory_relay == AccessoryRelay::SLOW_OPENING_WATER_VALVE);
  }

  SECTION("dual stage compressor from bit 5 clear") {
    auto ds = parse_dip_switches(0x00);  // bit 5 clear
    REQUIRE(ds.compressor_stages == 2);
  }

  SECTION("single stage compressor from bit 5 set") {
    auto ds = parse_dip_switches(0x20);  // bit 5 set
    REQUIRE(ds.compressor_stages == 1);
  }

  SECTION("mixed realistic config — O-type RV, humidifier, single stage, continuous lockout") {
    // bit 2 (RV O-type) | bit 4 (acc=humidifier) | bit 5 (single) | bit 6 (continuous)
    uint16_t value = 0x04 | 0x10 | 0x20 | 0x40;
    auto ds = parse_dip_switches(value);
    REQUIRE(ds.reversing_valve == ReversingValveType::O_TYPE);
    REQUIRE(ds.accessory_relay == AccessoryRelay::HUMIDIFIER);
    REQUIRE(ds.compressor_stages == 1);
    REQUIRE(ds.lockout == LockoutType::CONTINUOUS);
    REQUIRE(ds.dehumidifier_reheat == DehumidifierReheat::REHEAT);
  }
}

// ============================================================================
// AXB Accessory Relay 2 Extraction (register 1103 bits 7-8)
// ============================================================================

TEST_CASE("axb_extract_accessory_relay2", "[registers][axb]") {
  SECTION("neither bit set → DEHUMIDIFIER (default)") {
    REQUIRE(axb_extract_accessory_relay2(0x000) == AxbAccessoryRelay2::DEHUMIDIFIER);
  }

  SECTION("bit 7 only → HIGH_CAPACITY_COMPRESSOR") {
    REQUIRE(axb_extract_accessory_relay2(0x080) == AxbAccessoryRelay2::HIGH_CAPACITY_COMPRESSOR);
  }

  SECTION("bit 8 only → LOW_CAPACITY_COMPRESSOR") {
    REQUIRE(axb_extract_accessory_relay2(0x100) == AxbAccessoryRelay2::LOW_CAPACITY_COMPRESSOR);
  }

  SECTION("both bits set → BLOWER") {
    REQUIRE(axb_extract_accessory_relay2(0x180) == AxbAccessoryRelay2::BLOWER);
  }

  SECTION("other bits do not affect result") {
    // Bits 0-6 set, but bits 7-8 clear → still DEHUMIDIFIER
    REQUIRE(axb_extract_accessory_relay2(0x07F) == AxbAccessoryRelay2::DEHUMIDIFIER);
    // Bits 0-6 and 9+ set, bits 7-8 = 0b10 → HIGH_CAPACITY_COMPRESSOR
    REQUIRE(axb_extract_accessory_relay2(0x07F | 0x080 | 0x200) == AxbAccessoryRelay2::HIGH_CAPACITY_COMPRESSOR);
  }
}
