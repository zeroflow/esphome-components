#pragma once

#include <string>
#include <cmath>

namespace esphome {
namespace ups_hid {

struct BatteryData {
  // Core battery metrics
  float level{NAN};                    // Battery charge level (0-100%)
  float voltage{NAN};                  // Current battery voltage (V)
  float voltage_nominal{NAN};          // Nominal battery voltage (V)
  float runtime_minutes{NAN};          // Estimated runtime (minutes)
  
  // Battery thresholds
  float charge_low{NAN};               // Low battery threshold (%)
  // Gegenprobe zu charge_low: Rohwert aus Report 0x22 (RemainingCapacityLimitSetting),
  // waehrend charge_low aus Report 0x08 (RemainingCapacityLimit) stammt (02-CONTEXT.md
  // D-05). Rein additiv -- speist weder is_low() noch is_valid() noch eine bestehende
  // Entity; eine bestehende Entity wechselt nie die Quelle (D-12 aus Phase 1).
  float charge_low_setting{NAN};       // Gegenprobe zu charge_low, Report 0x22 (D-05)
  float charge_warning{NAN};           // Warning battery threshold (%)
  float runtime_low{NAN};              // Low runtime threshold (minutes)
  
  // Vom Geraet selbst gemeldete Unterspannungs-/Abschaltwarnung
  // (BelowRemainingCapacityLimit, ShutdownImminent). Bewusst getrennt von
  // charge_low: ein Flag der USV darf die eingestellte Abschaltschwelle nicht
  // ueberschreiben, sonst kippt is_low() genau dann auf false, wenn das Geraet
  // warnt.
  bool low_battery_flag{false};

  // Battery status information
  std::string status{};                // Battery status text
  std::string type{};                  // Battery chemistry type
  std::string mfr_date{};              // Battery manufacture date
  
  // Validation and utility methods
  bool is_valid() const { 
    return !std::isnan(level) || !std::isnan(voltage) || !std::isnan(runtime_minutes);
  }
  
  bool is_low() const {
    if (low_battery_flag) {
      return true;
    }
    return !std::isnan(level) && !std::isnan(charge_low) && level <= charge_low;
  }
  
  bool is_warning() const {
    return !std::isnan(level) && !std::isnan(charge_warning) && level <= charge_warning;
  }
  
  bool has_runtime_estimate() const {
    return !std::isnan(runtime_minutes) && runtime_minutes > 0;
  }
  
  void reset() { 
    *this = BatteryData{}; 
  }
  
  // Copy constructor and assignment for safe copying
  BatteryData() = default;
  BatteryData(const BatteryData&) = default;
  BatteryData& operator=(const BatteryData&) = default;
  BatteryData(BatteryData&&) = default;
  BatteryData& operator=(BatteryData&&) = default;
};

}  // namespace ups_hid
}  // namespace esphome