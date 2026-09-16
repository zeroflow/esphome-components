#include "control_number.h"

#ifdef USE_NUMBER
#include "esphome/core/log.h"

namespace esphome {
namespace ups_hid {

static const char *const TAG_NUMBER = "ups_hid.number";

bool UpsControlNumber::ist_lokaler_sollwert_() const {
  return this->number_type_ == NUMBER_DELAY_SHUTDOWN || this->number_type_ == NUMBER_DELAY_START ||
         this->number_type_ == NUMBER_DELAY_REBOOT;
}

void UpsControlNumber::setup() {
  ESP_LOGD(TAG_NUMBER, "Setting up UPS control number '%s' for %s",
           this->get_name().c_str(), this->number_type_to_string());

  if (!this->ist_lokaler_sollwert_()) {
    return;
  }

  // ESP-lokaler Sollwert (D-01/D-02, F-07-Falle geschlossen): kein USB-Zugriff
  // und keine LoopBudget-Klammer hier -- beim Boot geht nichts an die USV (R4).
  float wert = NAN;
  bool geladen = false;
  if (this->restore_value_) {
    this->pref_ = this->make_entity_preference<float>();
    geladen = this->pref_.load(&wert);
  }
  if (!geladen) {
    wert = this->initial_value_;
  }
  if (std::isnan(wert)) {
    wert = this->traits.get_min_value();
  }

  this->publish_state(wert);
  this->uebergebe_sollwert_(wert);
}

void UpsControlNumber::dump_config() {
  LOG_NUMBER("", "UPS Control Number", this);
  ESP_LOGCONFIG(TAG_NUMBER, "  Type: %s", this->number_type_to_string());
  if (this->ist_lokaler_sollwert_()) {
    ESP_LOGCONFIG(TAG_NUMBER, "  ESP-lokaler Sollwert (NVS: %s)", this->restore_value_ ? "ja" : "nein");
  }
}

void UpsControlNumber::control(float value) {
  if (this->parent_ == nullptr) {
    ESP_LOGW(TAG_NUMBER, "Parent UPS HID component not set");
    return;
  }

  if (this->ist_lokaler_sollwert_()) {
    // F-07/P-09: shutdown/start/reboot schrieben frueher bei jeder Aenderung
    // sofort in die USV (reboot sogar ueber set_reboot_delay() beide Reports
    // auf denselben Wert) -- ein Countdown startete durch einen blossen
    // HA-Slider-Zug. Diese drei sind seit 06-02 ESP-lokale Sollwerte im NVS;
    // nur die Tasten "USV Power-Cycle starten/abbrechen" (control_button.cpp)
    // und die Automatik (06-04) schreiben noch in die USV.
    this->publish_state(value);
    if (this->restore_value_) {
      this->pref_.save(&value);
    }
    this->uebergebe_sollwert_(value);
    ESP_LOGI(TAG_NUMBER, "%s = %.0f s gespeichert -- ESP-lokaler Sollwert, schreibt nicht in die USV (D-01)",
             this->number_type_to_string(), value);
    return;
  }

  ESP_LOGI(TAG_NUMBER, "Setting %s to %.0f", this->number_type_to_string(), value);

  // Wie beim Knopf: dieser Aufruf kommt aus der API-Schleife und laeuft damit auf dem
  // Loop-Task, unter dem Task-Watchdog (5 s, PANIC=y). set_battery_charge_low() liest
  // und schreibt, jeweils mit protocol_timeout (konfiguriert 15 s). Die Klammer
  // begrenzt, wie lange dieser Durchlauf am USB-Bus haengen darf.
  UpsHidComponent::LoopBudget budget(this->parent_, UpsHidComponent::LoopBudget::Art::EINZELAKTION);

  bool success = false;
  if (this->number_type_ == NUMBER_BATTERY_CHARGE_LOW) {
    success = this->parent_->set_battery_charge_low(static_cast<int>(value));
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

void UpsControlNumber::uebergebe_sollwert_(float wert) {
  if (this->parent_ == nullptr) {
    ESP_LOGW(TAG_NUMBER, "Parent UPS HID component not set");
    return;
  }

  switch (this->number_type_) {
    case NUMBER_DELAY_SHUTDOWN:
      this->parent_->set_shutdown_delay_setpoint(static_cast<int32_t>(std::lround(wert)));
      break;
    case NUMBER_DELAY_START:
      this->parent_->set_start_delay_setpoint(static_cast<int32_t>(std::lround(wert)));
      break;
    case NUMBER_DELAY_REBOOT:
      // Kein Verbraucher seit Phase 6 (D-01) -- der bisherige reboot-Typ rief
      // set_reboot_delay() (beide Reports auf denselben Wert), das ist mit
      // der F-07-Falle entfallen. Der Sollwert bleibt NVS-gehalten und in der
      // YAML sichtbar, ohne Wirkung auf die USV.
      break;
    case NUMBER_BATTERY_CHARGE_LOW:
      // ist_lokaler_sollwert_() ist fuer diesen Typ false -- uebergebe_sollwert_()
      // wird fuer ihn nie gerufen.
      break;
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
