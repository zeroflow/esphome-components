#pragma once

#include "esphome/core/defines.h"

#ifdef USE_NUMBER

#include "esphome/core/component.h"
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
  
  // Called when user changes the number value
  void control(float value) override;
  
  // Update the displayed value from UPS data
  void update_value(float value);

  NumberType get_number_type() const;
  
 protected:
  UpsHidComponent *parent_{nullptr};
  NumberType number_type_;

  const char *number_type_to_string() const;
};

}  // namespace ups_hid
}  // namespace esphome

#endif  // USE_NUMBER
