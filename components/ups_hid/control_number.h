#pragma once

#include "esphome/core/defines.h"

#ifdef USE_NUMBER

#include <cmath>

#include "esphome/core/component.h"
#include "esphome/core/preferences.h"
#include "esphome/components/number/number.h"
#include "ups_hid.h"

namespace esphome {
namespace ups_hid {

enum NumberType {
  NUMBER_DELAY_SHUTDOWN,
  NUMBER_DELAY_START,
  NUMBER_DELAY_REBOOT,
  NUMBER_BATTERY_CHARGE_LOW,
};

class UpsControlNumber : public number::Number, public Component {
 public:
  void setup() override;
  void dump_config() override;

  void set_parent(UpsHidComponent *parent) { this->parent_ = parent; }
  void set_number_type(NumberType type) { this->number_type_ = type; }

  // Nur fuer die ESP-lokalen Delay-Sollwerte (shutdown/start/reboot, D-01):
  // restore_value_ steuert, ob setup() den Startwert aus dem NVS laedt;
  // initial_value_ ist die Vorgabe, falls nichts geladen wurde.
  void set_restore_value(bool v) { this->restore_value_ = v; }
  void set_initial_value(float v) { this->initial_value_ = v; }

  // Called when user changes the number value
  void control(float value) override;

  // Update the displayed value from UPS data
  void update_value(float value);

  NumberType get_number_type() const;

 protected:
  UpsHidComponent *parent_{nullptr};
  NumberType number_type_;

  bool restore_value_{true};
  float initial_value_{NAN};
  ESPPreferenceObject pref_;

  // true fuer NUMBER_DELAY_SHUTDOWN/START/REBOOT (D-01/D-02): diese drei sind
  // ESP-lokale Sollwerte im NVS und schreiben nicht mehr in die USV.
  // NUMBER_BATTERY_CHARGE_LOW bleibt ein echter USB-Schreibzugriff.
  bool ist_lokaler_sollwert_() const;

  // Reicht einen neuen Sollwert an UpsHidComponent weiter (set_shutdown_delay_setpoint()/
  // set_start_delay_setpoint()) -- der einzige Verbraucher der lokalen Delay-Numbers.
  void uebergebe_sollwert_(float wert);

  const char *number_type_to_string() const;
};

}  // namespace ups_hid
}  // namespace esphome

#endif  // USE_NUMBER
