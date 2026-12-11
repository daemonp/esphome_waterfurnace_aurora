#include "registers.h"

#include <cstdio>

namespace esphome {
namespace waterfurnace_aurora {

// ============================================================================
// Bit Label Tables (one copy in this TU, declared extern in registers.h)
// ============================================================================

const BitLabel OUTPUT_BITS[] = {
  {OUTPUT_CC, "CC"},
  {OUTPUT_CC2, "CC2"},
  {OUTPUT_RV, "RV"},
  {OUTPUT_BLOWER, "Blower"},
  {OUTPUT_EH1, "EH1"},
  {OUTPUT_EH2, "EH2"},
  {OUTPUT_ACCESSORY, "Accessory"},
  {OUTPUT_LOCKOUT, "Lockout"},
  {OUTPUT_ALARM, "Alarm"},
};

const BitLabel INPUT_BITS[] = {
  {STATUS_Y1, "Y1"},
  {STATUS_Y2, "Y2"},
  {STATUS_W, "W"},
  {STATUS_O, "O"},
  {STATUS_G, "G"},
  {STATUS_DH_RH, "DH/RH"},
  {STATUS_EMERGENCY_SHUTDOWN, "Emergency Shutdown"},
  {STATUS_LPS, "LPS"},
  {STATUS_HPS, "HPS"},
  {STATUS_LOAD_SHED, "Load Shed"},
};

const BitLabel VS_DERATE_BITS[] = {
  {VS_DERATE_DRIVE_OVER_TEMP, "Drive Over Temp"},
  {VS_DERATE_LOW_SUCTION_PRESSURE, "Low Suction Pressure"},
  {VS_DERATE_LOW_DISCHARGE_PRESSURE, "Low Discharge Pressure"},
  {VS_DERATE_HIGH_DISCHARGE_PRESSURE, "High Discharge Pressure"},
  {VS_DERATE_OUTPUT_POWER_LIMIT, "Output Power Limit"},
};

const BitLabel VS_SAFE_MODE_BITS[] = {
  {VS_SAFE_EEV_INDOOR_FAILED, "EEV Indoor Failed"},
  {VS_SAFE_EEV_OUTDOOR_FAILED, "EEV Outdoor Failed"},
  {VS_SAFE_INVALID_AMBIENT_TEMP, "Invalid Ambient Temp"},
};

const BitLabel EEV2_CTL_BITS[] = {
  {EEV2_INVALID_SUCTION_TEMP, "Invalid Suction Temp"},
  {EEV2_INVALID_LEAVING_AIR_TEMP, "Invalid Leaving Air Temp"},
  {EEV2_INVALID_SUCTION_PRESSURE, "Invalid Suction Pressure"},
};

// ============================================================================
// Bitmask-to-String
// ============================================================================

std::string bitmask_to_string(uint16_t value, const BitLabel *bits, size_t count) {
  if (value == 0) return "None";

  std::string result;
  result.reserve(64);
  for (size_t i = 0; i < count; i++) {
    if (value & bits[i].mask) {
      if (!result.empty()) result += ", ";
      result += bits[i].label;
    }
  }
  return result.empty() ? "Unknown" : result;
}

// ============================================================================
// registers_to_string
// ============================================================================

std::string registers_to_string(const uint16_t *regs, size_t count) {
  std::string result;
  result.reserve(count * 2);

  for (size_t i = 0; i < count; i++) {
    char high_char = static_cast<char>(regs[i] >> 8);
    char low_char = static_cast<char>(regs[i] & 0xFF);

    if (high_char == '\0') break;
    result += high_char;

    if (low_char == '\0') break;
    result += low_char;
  }

  // Strip trailing spaces/nulls (matches Ruby gem behavior)
  while (!result.empty() && (result.back() == ' ' || result.back() == '\0')) {
    result.pop_back();
  }

  return result;
}

std::string registers_to_string(const std::vector<uint16_t> &regs) {
  return registers_to_string(regs.data(), regs.size());
}

// ============================================================================
// Fault Description Lookup
// ============================================================================

const char *get_fault_description(uint16_t code) {
  switch (code) {
    case 0: return "No Fault";
    case 1: return "Input Error";
    case 2: return "High Pressure";
    case 3: return "Low Pressure";
    case 4: return "Freeze Detect FP2";
    case 5: return "Freeze Detect FP1";
    case 7: return "Condensate Overflow";
    case 8: return "Over/Under Voltage";
    case 9: return "AirF/RPM";
    case 10: return "Compressor Monitor";
    case 11: return "FP1/2 Sensor Error";
    case 12: return "RefPerfrm Error";
    case 13: return "Non-Critical AXB Sensor Error";
    case 14: return "Critical AXB Sensor Error";
    case 15: return "Hot Water Limit";
    case 16: return "VS Pump Error";
    case 17: return "Communicating Thermostat Error";
    case 18: return "Non-Critical Communications Error";
    case 19: return "Critical Communications Error";
    case 21: return "Low Loop Pressure";
    case 22: return "Communicating ECM Error";
    case 23: return "HA Alarm 1";
    case 24: return "HA Alarm 2";
    case 25: return "AxbEev Error";
    case 41: return "High Drive Temp";
    case 42: return "High Discharge Temp";
    case 43: return "Low Suction Pressure";
    case 44: return "Low Condensing Pressure";
    case 45: return "High Condensing Pressure";
    case 46: return "Output Power Limit";
    case 47: return "EEV ID Comm Error";
    case 48: return "EEV OD Comm Error";
    case 49: return "Cabinet Temperature Sensor";
    case 51: return "Discharge Temp Sensor";
    case 52: return "Suction Pressure Sensor";
    case 53: return "Condensing Pressure Sensor";
    case 54: return "Low Supply Voltage";
    case 55: return "Out of Envelope";
    case 56: return "Drive Over Current";
    case 57: return "Drive Over/Under Voltage";
    case 58: return "High Drive Temp";
    case 59: return "Internal Drive Error";
    case 61: return "Multiple Safe Mode";
    // EEV2 block. The Ruby gem lists these at 71-74; the AID Tool on an
    // R-454B 7 Series lists the same descriptions at 75-78, so both ranges
    // are named and an unrecognised code still shows as its own number.
    case 71: return "Loss of Charge";
    case 72: return "Suction Temperature Sensor";
    case 73: return "Leaving Air Temperature Sensor";
    case 74: return "Maximum Operating Pressure";
    case 75: return "Loss of Charge";
    case 76: return "Suction Temperature Sensor";
    case 77: return "Leaving Air Temperature Sensor";
    case 78: return "Maximum Operating Pressure";
    // Refrigerant sensor board (ASB), R-454B units. Names from the AID Tool
    // fault list: 81 ASB-Leak Detect, 82 ASB-Sensor Prob.
    case 81: return "ASB Leak Detect";
    case 82: return "ASB Sensor Problem";
    case 97: return "Invalid Config";
    case 99: return "System Reset";
    default: return "Unknown Fault";
  }
}

// ============================================================================
// Fault History Formatting
// ============================================================================

// Home Assistant rejects text sensor states longer than 255 characters and
// reports them as "Unknown"; keep the summary at or below this limit.
static constexpr size_t FAULT_HISTORY_MAX_LEN = 255;

static std::string format_fault_entry(uint16_t code, uint16_t occurrences, bool with_description) {
  std::string out = "E";
  out += std::to_string(code);
  out += " x";
  out += std::to_string(occurrences);
  if (with_description) {
    const char *desc = get_fault_description(code);
    if (desc != nullptr && strcmp(desc, "Unknown Fault") != 0) {
      out += " (";
      out += desc;
      out += ")";
    }
  }
  return out;
}

std::string format_fault_history(const uint16_t *counts, size_t count) {
  if (counts == nullptr || count == 0) return "No faults";

  // Registers 601-699 are lifetime counters, so list codes in ascending order.
  struct Entry {
    uint16_t code;
    uint16_t occurrences;
  };
  std::vector<Entry> entries;
  entries.reserve(count);
  for (size_t i = 0; i < count; i++) {
    if (counts[i] == 0 || counts[i] == 0xFFFF) continue;
    entries.push_back({static_cast<uint16_t>(i + 1), counts[i]});
  }
  if (entries.empty()) return "No faults";

  // Stage 1: full text with descriptions.
  std::string full;
  for (size_t i = 0; i < entries.size(); i++) {
    if (i > 0) full += "; ";
    full += format_fault_entry(entries[i].code, entries[i].occurrences, true);
  }
  if (full.size() <= FAULT_HISTORY_MAX_LEN) return full;

  // Stage 2: compact codes and counts only.
  std::string compact;
  for (size_t i = 0; i < entries.size(); i++) {
    if (i > 0) compact += "; ";
    compact += format_fault_entry(entries[i].code, entries[i].occurrences, false);
  }
  if (compact.size() <= FAULT_HISTORY_MAX_LEN) return compact;

  // Stage 3: keep whole entries and count the remainder.
  std::string capped = format_fault_entry(entries[0].code, entries[0].occurrences, false);
  for (size_t i = 1; i < entries.size(); i++) {
    std::string suffix = "; ... (+" + std::to_string(entries.size() - i) + " more)";
    std::string piece = "; " + format_fault_entry(entries[i].code, entries[i].occurrences, false);
    if (capped.size() + piece.size() + suffix.size() > FAULT_HISTORY_MAX_LEN) {
      capped += suffix;
      return capped;
    }
    capped += piece;
  }
  return capped;
}

// ============================================================================
// String Lookup Functions
// ============================================================================

const char *get_hvac_mode_string(HeatingMode mode) {
  switch (mode) {
    case HeatingMode::OFF: return "Off";
    case HeatingMode::AUTO: return "Auto";
    case HeatingMode::COOL: return "Cool";
    case HeatingMode::HEAT: return "Heat";
    case HeatingMode::EHEAT: return "Emergency Heat";
    default: return "Unknown";
  }
}

const char *get_fan_mode_string(FanMode mode) {
  switch (mode) {
    case FanMode::AUTO: return "Auto";
    case FanMode::CONTINUOUS: return "Continuous";
    case FanMode::INTERMITTENT: return "Intermittent";
    default: return "Unknown";
  }
}

const char *get_pump_type_string(PumpType type) {
  switch (type) {
    case PumpType::OPEN_LOOP: return "Open Loop";
    case PumpType::FC1: return "FC1";
    case PumpType::FC2: return "FC2";
    case PumpType::VS_PUMP: return "VS Pump";
    case PumpType::VS_PUMP_26_99: return "VS Pump + 26-99";
    case PumpType::VS_PUMP_UPS26_99: return "VS Pump + UPS26-99";
    case PumpType::FC1_GLNP: return "FC1_GLNP";
    case PumpType::FC2_GLNP: return "FC2_GLNP";
    default: return "Other";
  }
}

const char *get_blower_type_string(BlowerType type) {
  switch (type) {
    case BlowerType::PSC: return "PSC";
    case BlowerType::ECM_208: return "ECM (208V)";
    case BlowerType::ECM_265: return "ECM (265V)";
    case BlowerType::FIVE_SPEED: return "5-Speed";
    default: return "Unknown";
  }
}

// ============================================================================
// Hardware Summary
// ============================================================================

namespace {
void append_field(std::string &out, const std::string &field) {
  if (!out.empty()) out += ", ";
  out += field;
}
}  // namespace

std::string format_hardware_summary(const HardwareSummary &summary) {
  std::string out;

  // Thermostat: always show what the board reports, then the forced profile.
  // HydroStat units often report v0.00; the profile keeps their registers live
  // and the summary must not hide that.
  {
    std::string tstat = "Tstat: ";
    if (summary.thermostat_installed) {
      char ver[16];
      snprintf(ver, sizeof(ver), "v%.2f", summary.thermostat_version);
      tstat += ver;
    } else {
      tstat += "none";
    }
    if (summary.thermostat_profile != nullptr && summary.thermostat_profile[0] != '\0') {
      tstat += " (";
      tstat += summary.thermostat_profile;
      tstat += ")";
    }
    append_field(out, tstat);
  }

  {
    std::string axb = "AXB: ";
    if (summary.axb) {
      char ver[16];
      snprintf(ver, sizeof(ver), "v%.2f", summary.axb_version);
      axb += ver;
    } else {
      axb += "no";
    }
    if (summary.axb_forced) axb += " (forced)";
    append_field(out, axb);
  }

  {
    std::string vs = std::string("VS: ") + (summary.vs_drive ? "yes" : "no");
    if (summary.vs_forced) vs += " (forced)";
    append_field(out, vs);
  }

  {
    std::string iz2;
    if (summary.iz2) {
      char ver[48];
      snprintf(ver, sizeof(ver), "IZ2: v%.2f, %uz", summary.iz2_version,
               static_cast<unsigned>(summary.iz2_zones));
      iz2 = ver;
    } else {
      iz2 = "IZ2: no";
    }
    if (summary.iz2_forced) iz2 += " (forced)";
    append_field(out, iz2);
  }

  append_field(out, std::string("Blower: ") + get_blower_type_string(summary.blower_type));
  append_field(out, std::string("Pump: ") + get_pump_type_string(summary.pump_type));
  append_field(out, std::string("Energy: ") + std::to_string(summary.energy_monitor_level));
  append_field(out, std::string("Hum: ") + (summary.humidifier ? "yes" : "no"));
  append_field(out, std::string("Dehum: ") + (summary.dehumidifier ? "yes" : "no"));

  // Defensive: current fields top out near 130 chars, but trim an unexpected
  // combination rather than let Home Assistant mark the state Unknown.
  static constexpr size_t MAX_LEN = 255;
  if (out.size() > MAX_LEN) {
    out.resize(MAX_LEN - 3);
    out += "...";
  }
  return out;
}

std::string get_vs_derate_string(uint16_t value) {
  return bitmask_to_string(value, VS_DERATE_BITS, VS_DERATE_BITS_COUNT);
}

std::string get_vs_safe_mode_string(uint16_t value) {
  return bitmask_to_string(value, VS_SAFE_MODE_BITS, VS_SAFE_MODE_BITS_COUNT);
}

std::string get_vs_alarm_string(uint16_t alarm1, uint16_t alarm2) {
  if (alarm1 == 0 && alarm2 == 0) return "None";

  std::string result;
  result.reserve(128);

  // Alarm1 flags
  if (alarm1 & 0x8000) {
    if (!result.empty()) result += ", ";
    result += "Internal Error";
  }

  // Alarm2 flags — use inline table since this one has many specific bits
  static constexpr BitLabel ALARM2_BITS[] = {
    {0x0001, "Multi Safe Modes"},
    {0x0002, "Out of Envelope"},
    {0x0004, "Over Current"},
    {0x0008, "Over Voltage"},
    {0x0010, "Drive Over Temp"},
    {0x0020, "Under Voltage"},
    {0x0040, "High Discharge Temp"},
    {0x0080, "Invalid Discharge Temp"},
    {0x0100, "OEM Comms Timeout"},
    {0x0200, "MOC Safety"},
    {0x0400, "DC Under Voltage"},
    {0x0800, "Invalid Suction Pressure"},
    {0x1000, "Invalid Discharge Pressure"},
    {0x2000, "Low Discharge Pressure"},
  };

  for (const auto &bit : ALARM2_BITS) {
    if (alarm2 & bit.mask) {
      if (!result.empty()) result += ", ";
      result += bit.label;
    }
  }

  return result.empty() ? "Unknown" : result;
}

std::string get_eev2_ctl_string(uint16_t value) {
  return bitmask_to_string(value, EEV2_CTL_BITS, EEV2_CTL_BITS_COUNT);
}

// ============================================================================
// Configuration Register String Lookups (gap 11)
// ============================================================================

const char *get_brine_type_string(uint16_t value) {
  return (value == 485) ? "Antifreeze" : "Water";
}

const char *get_flow_meter_type_string(uint16_t value) {
  switch (value) {
    case 0: return "None";
    case 1: return "3/4\"";
    case 2: return "1\"";
    default: return "Other";
  }
}

const char *get_smartgrid_action_string(uint16_t value) {
  switch (value) {
    case 0: return "None";
    case 1: return "Unoccupied Set Points";
    case 2: return "Load Shed";
    case 3: return "Capacity Limiting";
    case 4: return "Off Time";
    default: return "Unknown";
  }
}

const char *get_ha_alarm_action_string(uint16_t value) {
  switch (value) {
    case 0: return "None";
    case 1: return "General";
    case 2: return "Security";
    case 3: return "Sump";
    case 4: return "Carbon Monoxide";
    case 5: return "Dirty Filter";
    default: return "Unknown";
  }
}

const char *get_energy_phase_type_string(uint16_t value) {
  switch (value) {
    case 0: return "Single";
    case 1: return "Three";
    default: return "Other";
  }
}

std::string get_axb_inputs_string(uint16_t value) {
  std::string result;
  result.reserve(64);

  if (value & 0x001) {
    if (!result.empty()) result += ", ";
    result += "SmartGrid";
  }
  if (value & 0x002) {
    if (!result.empty()) result += ", ";
    result += "HA1";
  }
  if (value & 0x004) {
    if (!result.empty()) result += ", ";
    result += "HA2";
  }
  if (value & 0x008) {
    if (!result.empty()) result += ", ";
    result += "PumpSlave";
  }

  // MB Address: bit 4 determines address 3 or 4
  if (!result.empty()) result += ", ";
  result += "Addr=";
  result += (value & 0x010) ? "3" : "4";

  // Accessory relay 2 mode (bits 7-8)
  if (!result.empty()) result += ", ";
  result += "Acc2=";
  bool bit7 = (value & 0x080) != 0;
  bool bit8 = (value & 0x100) != 0;
  if (bit7 && bit8) {
    result += "Blower";
  } else if (bit8) {
    result += "LowCapComp";
  } else if (bit7) {
    result += "HighCapComp";
  } else {
    result += "Dehum";
  }

  return result;
}

std::string get_outputs_string(uint16_t value) {
  return bitmask_to_string(value, OUTPUT_BITS, OUTPUT_BITS_COUNT);
}

std::string get_inputs_string(uint16_t value) {
  return bitmask_to_string(value, INPUT_BITS, INPUT_BITS_COUNT);
}

}  // namespace waterfurnace_aurora
}  // namespace esphome
