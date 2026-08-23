#include "control_number.h"

#ifdef USE_NUMBER
#include "esphome/core/log.h"

namespace esphome {
namespace ups_hid {

static const char *const TAG_NUMBER = "ups_hid.number";

void UpsControlNumber::setup() {
  ESP_LOGD(TAG_NUMBER, "Setting up UPS control number '%s' for %s",
           this->get_name().c_str(), this->number_type_to_string());
}

void UpsControlNumber::dump_config() {
  LOG_NUMBER("", "UPS Control Number", this);
  ESP_LOGCONFIG(TAG_NUMBER, "  Type: %s", this->number_type_to_string());
}

void UpsControlNumber::control(float value) {
  ESP_LOGI(TAG_NUMBER, "Setting %s to %.0f", this->number_type_to_string(), value);
  
  if (this->parent_ == nullptr) {
    ESP_LOGW(TAG_NUMBER, "Parent UPS HID component not set");
    return;
  }
  
  // Wie beim Knopf: dieser Aufruf kommt aus der API-Schleife und laeuft damit auf dem
  // Loop-Task, unter dem Task-Watchdog (5 s, PANIC=y). set_battery_charge_low() liest
  // und schreibt, jeweils mit protocol_timeout (konfiguriert 15 s). Die Klammer
  // begrenzt, wie lange dieser Durchlauf am USB-Bus haengen darf.
  UpsHidComponent::LoopBudget budget(this->parent_, UpsHidComponent::LoopBudget::Art::EINZELAKTION);

  // Call parent to set the delay value via USB HID
  bool success = false;
  switch (this->number_type_) {
    case NUMBER_DELAY_SHUTDOWN:
      success = this->parent_->set_shutdown_delay(static_cast<int>(value));
      break;
    case NUMBER_DELAY_START:
      success = this->parent_->set_start_delay(static_cast<int>(value));
      break;
    case NUMBER_DELAY_REBOOT:
      success = this->parent_->set_reboot_delay(static_cast<int>(value));
      break;
    case NUMBER_BATTERY_CHARGE_LOW:
      success = this->parent_->set_battery_charge_low(static_cast<int>(value));
      break;
  }

  if (success) {
    // Update displayed value if write succeeded
    this->publish_state(value);
    ESP_LOGI(TAG_NUMBER, "%s set successfully to %.0f",
             this->number_type_to_string(), value);
  } else {
    ESP_LOGW(TAG_NUMBER, "Failed to set %s", this->number_type_to_string());
    // Optionally refresh from device to show actual value
    this->parent_->request_delay_refresh();
  }
}

void UpsControlNumber::update_value(float value) {
  if (!std::isnan(value) && this->state != value) {
    this->publish_state(value);
  }
}

const char *UpsControlNumber::number_type_to_string() const {
  switch (this->number_type_) {
    case NUMBER_DELAY_SHUTDOWN:
      return "shutdown delay";
    case NUMBER_DELAY_START:
      return "start delay";
    case NUMBER_DELAY_REBOOT:
      return "reboot delay";
    case NUMBER_BATTERY_CHARGE_LOW:
      return "battery charge low threshold";
    default:
      return "unknown";
  }
}

NumberType UpsControlNumber::get_number_type() const { return this->number_type_; }

}  // namespace ups_hid
}  // namespace esphome

#endif  // USE_NUMBER
