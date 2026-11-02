#include "protocol_eaton.h"
#include "ups_hid.h"
#include "constants_hid.h"
#include "constants_ups.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/portmacro.h"
#include "esp_err.h"
#include "esp_log_buffer.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include <algorithm>
#include <cctype>

namespace esphome {
namespace ups_hid {

static const char *const EATON_TAG = "ups_hid.eaton_hid";

// Report-IDs, an denen die Erkennung das Geraet festmacht (aus den NUT-Debuglogs).
// Bewusst eine gemeinsame Quelle fuer detect() und detect_slice(): liefen die beiden
// Listen auseinander, erkaennte der Wiederanlauf ein Geraet nicht wieder, das beim
// Start problemlos erkannt wurde.
const uint8_t EatonProtocol::DETECT_REPORT_IDS[4] = {
  BATTERY_RUNTIME_REPORT_ID,
  PRESENT_STATUS_REPORT_ID,
  OUTPUT_VOLTAGE_REPORT_ID,
  BATTERY_SYSTEM_REPORT_ID
};

// Present Status bitmasks
static const uint8_t EATON_PRESENT_AC_PRESENT               = 0x01;
static const uint8_t EATON_PRESENT_BELOW_REMAINING_CAPACITY = 0x02;
static const uint8_t EATON_PRESENT_CHARGING                 = 0x04;
static const uint8_t EATON_PRESENT_COMMUNICATION_LOST       = 0x08;
static const uint8_t EATON_PRESENT_DISCHARGING              = 0x10;
static const uint8_t EATON_PRESENT_GOOD                     = 0x20;
static const uint8_t EATON_PRESENT_INTERNAL_FAILURE         = 0x40;
static const uint8_t EATON_PRESENT_NEED_REPLACEMENT         = 0x80;

bool EatonProtocol::detect_exhausted() const { return detect_resume_ >= detect_slice_count(); }

bool EatonProtocol::detect() {
  ESP_LOGD(EATON_TAG, "Detecting Eaton HID protocol (ab Scheibe %u)",
           static_cast<unsigned>(detect_resume_));

  // Check device connection status first
  if (!parent_->is_device_connected()) {
    ESP_LOGD(EATON_TAG, "Device not connected, skipping protocol detection");
    detect_resume_ = 0;
    return false;
  }

  // Hier stand eine Schleife ueber die vier Report-IDs, jede ueber read_hid_report() und
  // damit mit parent_->get_protocol_timeout() -- konfiguriert 15 s, zwei Versuche je ID,
  // in Summe bis zu 120 s am Stueck auf dem Loop-Task. Der Task-Watchdog steht auf 5 s
  // mit Panik, und diese Erkennung laeuft nicht in setup(), sondern im ersten update();
  // ein Geraet, das beim Start schweigt, schickte die Bruecke damit in eine
  // Neustartschleife, aus der sie nie herausfindet. Das faellt heute nur deshalb nicht
  // auf, weil die Ellipse ECO ueber Report 0x06 sofort antwortet.
  //
  // Jetzt laeuft die Erkennung ueber dieselben Scheiben wie der Wiederanlauf: eine
  // Scheibe ist genau ein Control-Transfer mit
  // timing::USB_CONTROL_TRANSFER_TIMEOUT_MS (1 s). Bei der Erkennung geht es nur um die
  // Frage, ob ueberhaupt jemand antwortet -- dafuer ist protocol_timeout die falsche
  // Groesse. Wie viele Scheiben in diesen Aufruf passen, entscheidet das Zeitbudget des
  // Loop-Tasks; der Rest folgt im naechsten update(). detect_resume_ haelt den Stand.
  const uint8_t scheiben = detect_slice_count();

  if (detect_resume_ == 0) {
    // Nur vor der allerersten Scheibe: dem Geraet Zeit nach dem Verbindungsaufbau geben
    // (so macht es auch APC). Zwischen den uebrigen Scheiben braucht es keine Pause --
    // dort liegt entweder gar nichts oder ein ganzes Poll-Intervall dazwischen, und das
    // ist um Groessenordnungen mehr als die 50 ms, die hier frueher standen.
    vTaskDelay(pdMS_TO_TICKS(timing::USB_INITIALIZATION_DELAY_MS));
  }

  while (detect_resume_ < scheiben) {
    if (!parent_->is_device_connected()) {
      // Der Stand wird abgeraeumt und nicht bloss stehengelassen. Ein Abriss sagt
      // nichts darueber aus, ob die schon geprobten Report-IDs geschwiegen haben --
      // ihre Antwort ist mit der Verbindung verlorengegangen, nicht ausgeblieben.
      // Bliebe detect_resume_ auf dem Zwischenstand, wuerden sie nach der Rueckkehr
      // desselben Geraets nie wieder gefragt: der Kandidat setzte bei Scheibe n fort,
      // liefe durch und gaelte als erschoepft. Das ist die Einrast-Krankheit, gegen die
      // dieser ganze Zyklus gebaut ist -- selbstheilend nach einem Durchgang, aber
      // genau einen Durchgang zu spaet.
      ESP_LOGD(EATON_TAG, "Device disconnected during protocol detection");
      detect_resume_ = 0;
      return false;
    }

    if (parent_->loop_budget_expired()) {
      // Kein Fehlschlag: der Kandidat hat noch Scheiben, nur dieser Durchlauf ist zu
      // Ende. detect_exhausted() meldet das dem Aufrufer, der den Kandidaten stehen
      // laesst.
      parent_->note_loop_budget_truncation();
      ESP_LOGD(EATON_TAG, "Erkennung: Zeitbudget aufgebraucht vor Scheibe %u von %u",
               static_cast<unsigned>(detect_resume_), static_cast<unsigned>(scheiben));
      return false;
    }

    const uint8_t scheibe = detect_resume_;
    detect_resume_++;

    if (detect_slice(scheibe)) {
      // Erkannt. Der Stand wird zurueckgesetzt, damit ein spaeterer Aufruf desselben
      // Objekts wieder von vorn beginnt.
      detect_resume_ = 0;
      return true;
    }
  }

  ESP_LOGD(EATON_TAG, "Eaton HID protocol not detected");
  // detect_resume_ bleibt bewusst auf scheiben stehen: daran erkennt der Aufrufer, dass
  // dieser Kandidat durch ist und der naechste an die Reihe kommt.
  return false;
}

uint8_t EatonProtocol::detect_slice_count() const {
  // Zwei Scheiben je Report-ID: erst als Feature-Report, dann -- wenn der schweigt --
  // als Input-Report. Genau diese beiden Versuche macht read_hid_report() sonst
  // hintereinander; hier bekommt jeder seinen eigenen update()-Aufruf.
  return sizeof(DETECT_REPORT_IDS) * 2;
}

bool EatonProtocol::detect_slice(uint8_t index) {
  if (index >= detect_slice_count()) {
    return false;
  }

  if (!parent_->is_device_connected()) {
    ESP_LOGD(EATON_TAG, "Scheibenerkennung: Geraet nicht verbunden, Scheibe %u entfaellt", index);
    return false;
  }

  const uint8_t report_id = DETECT_REPORT_IDS[index / 2];
  const uint8_t report_type = (index % 2 == 0) ? HID_REPORT_TYPE_FEATURE : HID_REPORT_TYPE_INPUT;

  // Bewusst nicht read_hid_report(): das arbeitet mit parent_->get_protocol_timeout()
  // -- konfiguriert sind 15 s -- und macht beide Versuche am Stueck. Das sind bis zu
  // 30 s Blockade fuer eine einzige Report-ID auf dem Loop-Task, und der Task-Watchdog
  // steht auf 5 s mit PANIC=y. Der Erkennungspfad bekommt deshalb sein eigenes, kleines
  // Budget: genau ein Control-Transfer mit hoechstens 1 s. Die Grenze haelt, weil
  // hid_get_report() intern auf einem Semaphor mit genau diesem Timeout wartet
  // (transport_esp32.cpp: xSemaphoreTake(done_sem, pdMS_TO_TICKS(timeout_ms))).
  //
  // Auch der vTaskDelay() aus detect() entfaellt: zwischen zwei Scheiben liegt ein
  // volles Poll-Intervall, das ist um Groessenordnungen mehr, als das Geraet zum
  // Sortieren braucht.
  uint8_t buffer[limits::MAX_HID_REPORT_SIZE];
  size_t buffer_len = sizeof(buffer);
  esp_err_t ret = parent_->hid_get_report(report_type, report_id, buffer, &buffer_len,
                                          timing::USB_CONTROL_TRANSFER_TIMEOUT_MS);
  if (ret == ESP_OK && buffer_len > 0) {
    ESP_LOGI(EATON_TAG, "Scheibenerkennung: Eaton HID ueber Report 0x%02X (Typ 0x%02X, %zu Byte) erkannt",
             report_id, report_type, buffer_len);
    return true;
  }

  ESP_LOGD(EATON_TAG, "Scheibenerkennung: Scheibe %u (Report 0x%02X, Typ 0x%02X) ohne Antwort: %s",
           index, report_id, report_type, esp_err_to_name(ret));
  return false;
}

bool EatonProtocol::initialize() {
  ESP_LOGI(EATON_TAG, "Initializing Eaton HID protocol");

  // Reset scaling factors
  battery_voltage_scale_ = 1.0f;
  battery_scale_checked_ = false;

  return true;
}

bool EatonProtocol::read_data(UpsData &data) {
  ESP_LOGD(EATON_TAG, "Reading Eaton HID data");

  // Zwei getrennte Merker, weil zwei verschiedene Fragen zu beantworten sind.
  //
  // any_report sagt nur, ob ueberhaupt irgendein Report geantwortet hat. Daran haengt
  // allein, ob Hersteller und Modell stehenbleiben duerfen.
  //
  // status_ok ist das Erfolgskriterium des Lesezyklus und haengt an genau einem
  // Report: 0x01 (PRESENT_STATUS_REPORT_ID). Nur er liefert ACPresent und Discharging,
  // und nur er setzt aus ACPresent die input_voltage.
  //
  // Fehlt er, hat die Komponente ueber den Netzzustand keine Information -- aber sie
  // schweigt darueber nicht, sondern luegt: input_voltage bleibt NAN,
  // PowerData::input_voltage_valid() liefert false, und daraus wird is_online() ==
  // false und is_on_battery() == *true* (ups_hid.cpp, is_online()/is_on_battery()).
  // get_ups_status() meldete also OB -- einen Stromausfall, den niemand gemessen hat.
  // Dazu kann is_low() aus battery.level (0x06) und battery.charge_low (0x08) allein
  // kippen (data_battery.h:39-42), ganz ohne 0x01; aus dem erfundenen OB wuerde dann
  // ein erfundenes "OB LB", und darauf faehrt ein upsmon den Rechner herunter.
  //
  // Frueher genuegte ein einziger beliebiger Report, damit der ganze Zyklus als Erfolg
  // galt. Damit galt ein fast leerer Datensatz als frisch, last_successful_read_ wurde
  // fortgeschrieben und die Alterspruefung des NUT-Servers griff nie -- der ganze
  // Zweck jener Pruefung ist aber, dass im Ausfall nichts erfunden wird.
  //
  // Bewusst NICHT zur Bedingung gemacht: 0x10 (Geraetetexte), 0x08 (Kapazitaets-
  // grenzen), 0x06 (Ladung und Restlaufzeit), 0x03 (Eingangsspannungslage), 0x0e
  // (Ausgangsspannung), 0x12 (Nennspannung), 0x07 (Last), 0x13 und 0x14
  // (Transfergrenzen), 0x09 und 0x0a (Verzoegerungen), 0x1f (Summer). Sie tragen
  // Messwerte und Einstellungen, keine Statusaussage. Waeren sie Bedingung, verwuerfe
  // ein einzelner stummer Nebenreport den ganzen Zyklus samt gueltigem Netzstatus --
  // ein stummes 0x1f wuerde dann einen echten Stromausfall verschlucken.
  bool any_report = false;
  bool status_ok = false;

  // ---- Zeitbudget und Reihenfolge ----
  //
  // Ein Zyklus setzt vierzehn Reportanfragen ab, jede mit zwei Versuchen (erst Feature,
  // dann Input) und jede mit parent_->get_protocol_timeout() -- konfiguriert 15 s. Ohne
  // Grenze sind das bis zu 420 s am Stueck auf dem Loop-Task, gegen ein Watchdogfenster
  // von 5 s mit Panik. Vor jeder Anfrage wird deshalb gefragt, ob das Budget des
  // Durchlaufs noch reicht; reicht es nicht, endet der Zyklus mit dem, was bis dahin
  // gelesen wurde. Die Frist des einzelnen Transfers kuerzt zusaetzlich
  // UpsHidComponent::hid_get_report() auf die Restzeit -- eine Pruefung, die nur die
  // Summe begrenzt, liefe an der Sache vorbei, weil schon ein einziger stummer Report
  // 15 s am Stueck kostet.
  //
  // Zwei Dinge daran sind wichtig:
  //
  // 1. Der Abbruch ist *kein* Fehler. Ein wegen Budget abgebrochener Zyklus, der 0x01
  //    gelesen hat, gilt als Erfolg -- er hat den Netzzustand, und nur der entscheidet
  //    (siehe status_ok oben). Andernfalls liefe die eigene Bremse als Ausloeser in die
  //    Erholungsleiter und erzeugte genau die Instabilitaet, gegen die sie gebaut ist.
  //
  // 2. Genau deshalb steht 0x01 jetzt zuerst, gefolgt von 0x06 und 0x08: ein knappes
  //    Budget darf nicht ausgerechnet die Reports verschlucken, an denen der Zyklus
  //    haengt. Vorher stand 0x01 an vierter Stelle.
  //
  // Nachgeprueft, dass keine Auswertung von einer frueheren abhaengt: die einzige
  // Reihenfolgeabhaengigkeit, die es hier je gab, war Befund 1 aus
  // docs/code-review-hid-nut.md -- 0x01 ueberschrieb battery.charge_low aus 0x08. Sie ist
  // aufgeloest, seit die Geraetewarnung in battery.low_battery_flag steht und
  // charge_low unangetastet laesst. Kein anderer aktiver Parser schreibt in ein Feld,
  // das ein anderer liest: power.status und battery.status setzt allein 0x01, und
  // parse_overload_report(), der einzige weitere Schreiber von power.status, ist
  // auskommentiert.
  bool budget_abbruch = false;
  auto budget_reicht = [&]() {
    if (parent_->loop_budget_expired()) {
      budget_abbruch = true;
      return false;
    }
    return true;
  };

  // Read status flags (Report 0x01) -- der Pflichtreport, deshalb zuerst
  HidReport status_report;
  if (budget_reicht() && read_hid_report(PRESENT_STATUS_REPORT_ID, status_report)) {
    any_report = true;
    // Nicht das blosse Antworten zaehlt, sondern das gelungene Auswerten: ein zu
    // kurzer Report laesst parse_present_status_report() ohne jede Zuweisung
    // zurueckkehren, ACPresent und Discharging haetten dann genauso wenig einen Wert
    // wie bei gar keiner Antwort.
    status_ok = parse_present_status_report(status_report, data);
  }

  // Read battery level and runtime (Report 0x06). Zusammen mit 0x08 die Grundlage von
  // BatteryData::is_low() und damit das Naechstwichtige nach dem Netzzustand.
  HidReport battery_runtime_report;
  if (budget_reicht() && read_hid_report(BATTERY_RUNTIME_REPORT_ID, battery_runtime_report)) {
    parse_battery_runtime_report(battery_runtime_report, data);
    any_report = true;
  }

  // Read battery capacity limits (Report 0x08) -- die vom Geraet gemeldete
  // Abschaltschwelle, die zweite Haelfte von is_low().
  HidReport battery_capacity_report;
  if (budget_reicht() && read_hid_report(BATTERY_CAPACITY_REPORT_ID, battery_capacity_report)) {
    parse_battery_capacity_report(battery_capacity_report, data);
    any_report = true;
  }

  // Ab hier nur noch Messwerte und Einstellungen. Faellt eine dieser Anfragen dem Budget
  // zum Opfer, bleibt der Zyklus trotzdem gueltig.

  // Read general device information (Report 0x10). Loest bis zu sieben
  // Textdeskriptor-Transfers aus und ist damit die teuerste Anfrage des Zyklus -- die
  // Texte aendern sich nie, sie stehen deshalb hinter allem, was sich aendert.
  HidReport device_info_report;
  if (budget_reicht() && read_hid_report(DEVICE_INFORMATION_REPORT_ID, device_info_report)) {
    parse_device_information_report(device_info_report, data);
    any_report = true;
  }

  // Read input voltage status report (Report 0x03)
  HidReport voltage_status_report;
  if (budget_reicht() && read_hid_report(VOLTAGE_STATUS_REPORT_ID, voltage_status_report)) {
    parse_voltage_status_report(voltage_status_report, data);
    any_report = true;
  }

  // Read output voltage (Report 0x0e)
  HidReport output_voltage_report;
  if (budget_reicht() && read_hid_report(OUTPUT_VOLTAGE_REPORT_ID, output_voltage_report)) {
    parse_output_voltage_report(output_voltage_report, data);
    any_report = true;
  }

  // Read output voltage nominal (Report 0x12)
  HidReport config_voltage_report;
  if (budget_reicht() && read_hid_report(CONFIG_VOLTAGE_REPORT_ID, config_voltage_report)) {
    parse_config_voltage_report(config_voltage_report, data);
  }

  // Read load percentage (Report 0x07)
  HidReport battery_system_report;
  if (budget_reicht() && read_hid_report(BATTERY_SYSTEM_REPORT_ID, battery_system_report)) {
    parse_battery_system_report(battery_system_report, data);
    any_report = true;
  }

  // Additional sensors (enhance functionality)
  // Read battery voltage (Report 0x0a)
/*
  HidReport battery_voltage_report;
  if (read_hid_report(BATTERY_VOLTAGE_REPORT_ID, battery_voltage_report)) {
    parse_battery_voltage_report(battery_voltage_report, data);
  }

  // Read battery voltage nominal (Report 0x09)
  HidReport battery_voltage_nominal_report;
  if (read_hid_report(BATTERY_VOLTAGE_NOMINAL_REPORT_ID, battery_voltage_nominal_report)) {
    parse_battery_voltage_nominal_report(battery_voltage_nominal_report, data);
  }
*/

  // Read input transfer limits (Report 0x13)
  HidReport input_transfer_high_report;
  if (budget_reicht() && read_hid_report(INPUT_TRANSFER_HIGH_REPORT_ID, input_transfer_high_report)) {
    parse_input_transfer_high_report(input_transfer_high_report, data);
  }

  // Read input transfer limits (Report 0x14)
  HidReport input_transfer_low_report;
  if (budget_reicht() && read_hid_report(INPUT_TRANSFER_LOW_REPORT_ID, input_transfer_low_report)) {
    parse_input_transfer_low_report(input_transfer_low_report, data);
  }

  // Read delay settings (Reports 0x09, 0x0a)
  HidReport delay_shutdown_report;
  if (budget_reicht() && read_hid_report(DELAY_SHUTDOWN_REPORT_ID, delay_shutdown_report)) {
    parse_delay_shutdown_report(delay_shutdown_report, data);
  }

  HidReport delay_start_report;
  if (budget_reicht() && read_hid_report(DELAY_START_REPORT_ID, delay_start_report)) {
    parse_delay_start_report(delay_start_report, data);
  }

  // Read nominal power (Report 0x18)
  /*HidReport realpower_nominal_report;
  if (read_hid_report(REALPOWER_NOMINAL_REPORT_ID, realpower_nominal_report)) {
    parse_realpower_nominal_report(realpower_nominal_report, data);
  }

  // Read input sensitivity (Report 0x1a)
  HidReport input_sensitivity_report;
  if (read_hid_report(INPUT_SENSITIVITY_REPORT_ID, input_sensitivity_report)) {
    parse_input_sensitivity_report(input_sensitivity_report, data);
  }

  // Read overload status (Report 0x17)
  HidReport overload_report;
  if (read_hid_report(OVERLOAD_REPORT_ID, overload_report)) {
    parse_overload_report(overload_report, data);
  }
*/
  // Read beeper status (Report 0x1f)
  HidReport beeper_status_report;
  if (budget_reicht() && read_hid_report(BEEPER_STATUS_REPORT_ID, beeper_status_report)) {
    parse_beeper_status_report(beeper_status_report, data);
  }

  // Kein set_remaining_capacity_limit() hier. Die Vorlage rief das - als FIXME
  // markiert - bei jedem Poll auf und ueberschrieb damit alle 10 s die
  // Abschaltschwelle der USV mit einem fest verdrahteten Wert. An der Ellipse
  // ECO 1200 nachgewiesen: die Schwelle sprang beim ersten Lesezyklus von
  // 20 % auf 30 %. read_data() darf das Geraet nicht veraendern.

  // Set frequency to NaN - not available for Eaton CP1500 model
  // Try to read frequency from HID reports
  if (budget_reicht()) {
    read_frequency_data(data);
  }

  // Gegenprobe zu Report 0x08, spekulativ und additiv (D-04/D-05 aus 02-CONTEXT.md).
  // Steht bewusst als letzter Lesevorgang der ganzen Kette (D-07): bei
  // update_interval 10s gegen protocol_timeout 15s wuerde ein Report, der haengt
  // statt schnell zu scheitern, jeden nachfolgenden Lesevorgang verdraengen -- die
  // budgetkritischen Pflichtreports 0x01/0x06/0x08 sind an dieser Stelle laengst
  // gelesen. read_hid_report() bleibt unveraendert und bekommt keine _ex-Variante
  // (Begruendung: 02-01-PLAN.md Abschnitt "Planer-Entscheidung") -- die
  // Zwei-Versuchs-Kosten aus 02-RESEARCH.md Pitfall 3 gelten hier wie ueberall.
  HidReport capacity_limit_setting_report;
  if (budget_reicht() && read_hid_report(CAPACITY_LIMIT_SETTING_REPORT_ID, capacity_limit_setting_report)) {
    parse_capacity_limit_setting_report(capacity_limit_setting_report, data);
    any_report = true;
  } else {
    // Der konkrete esp_err_t beider Versuche (Feature, dann Input) steht bereits in
    // der unmittelbar davorstehenden Logzeile von read_hid_report() ("Feature Report
    // 0x22 failed: ..." / "Input Report 0x22 failed: ..."). Ein ESP_ERR_TIMEOUT dort
    // belegt nicht, dass der Report nicht existiert -- nur ein STALL
    // (ESP_ERR_INVALID_RESPONSE) traegt diese Aussage (02-01-PLAN.md).
    ESP_LOGD(EATON_TAG, "0x22-Gegenprobe: Report 0x%02X ohne Antwort, esp_err_t siehe vorige Zeile",
             CAPACITY_LIMIT_SETTING_REPORT_ID);
  }

  if (budget_abbruch) {
    // Genau eine Zeile je abgebrochenem Zyklus, nicht je uebersprungenem Report. Ohne
    // sie ist die Ursachensuche beim naechsten Mal wieder blind: von aussen saehe ein
    // abgebrochener Zyklus wie ein Geraet aus, das nur noch die Haelfte liefert. Die
    // Entity usb_state fuehrt denselben Zustand als trunc=1.
    parent_->note_loop_budget_truncation();
    ESP_LOGW(EATON_TAG,
             "Eaton: Lesezyklus wegen Zeitbudget des Loop-Tasks abgebrochen -- Pflichtreport 0x%02X %s",
             PRESENT_STATUS_REPORT_ID,
             status_ok ? "war gelesen, der Zyklus gilt als Erfolg"
                       : "fehlt, der Zyklus gilt als gescheitert");
  }

  if (status_ok) {
    ESP_LOGD(EATON_TAG, "Eaton data read completed successfully");
  } else if (any_report) {
    // Das Geraet antwortet, ausgerechnet der Statusreport aber nicht. Der Zyklus gilt
    // trotzdem als gescheitert: lieber meldet der NUT-Server die Daten als veraltet,
    // als dass er aus Teildaten einen Netzzustand ableitet, den niemand gemessen hat.
    ESP_LOGW(EATON_TAG, "Eaton: Statusreport 0x%02X fehlt oder ist unbrauchbar - Lesezyklus gilt als gescheitert",
             PRESENT_STATUS_REPORT_ID);
  } else {
    ESP_LOGW(EATON_TAG, "Failed to read any Eaton HID reports");
    // Leave manufacturer and model unset when HID communication fails
    data.device.manufacturer.clear();
    data.device.model.clear();
  }

  // Restrisiko dieser Wahl, damit es niemand versehentlich zurueckdreht: schweigt
  // ausgerechnet 0x01, waehrend 0x06 und 0x08 eine echte Tiefentladung melden, wird
  // diese Evidenz mitverworfen -- der Zyklus gilt als gescheitert, und der NUT-Server
  // meldet DATA-STALE statt LB. Der Trade-off ist bewusst so herum gewaehlt: ein
  // stummes 0x01 erzeugt sonst bei *jedem* Poll ein erfundenes OB (siehe oben), waehrend
  // der hier verlorene Fall ein stummes 0x01 bei gleichzeitig echtem Tiefstand
  // voraussetzt. DATA-STALE laesst den upsmon anhalten und Alarm schlagen; ein
  // erfundenes OB LB laesst ihn herunterfahren. Von beiden Fehlern ist der erste der
  // harmlosere.
  return status_ok;
}

bool EatonProtocol::read_hid_report(uint8_t report_id, HidReport &report) {
  // Check device connection before any HID communication
  if (!parent_->is_device_connected()) {
    ESP_LOGV(EATON_TAG, "Device not connected, skipping HID report 0x%02X", report_id);
    return false;
  }

  uint8_t buffer[limits::MAX_HID_REPORT_SIZE]; // Maximum HID report size
  size_t buffer_len = sizeof(buffer);
  esp_err_t ret;

  // Add debug info about parent device state
  ESP_LOGD(EATON_TAG, "Attempting to read report 0x%02X from parent device", report_id);

  // Eaton devices primarily use Feature Reports (0x03) - based on NUT debug logs
  ret = parent_->hid_get_report(HID_REPORT_TYPE_FEATURE, report_id, buffer, &buffer_len, parent_->get_protocol_timeout());
  if (ret == ESP_OK && buffer_len > 0) {
    if (!antwort_annehmen_(HID_REPORT_TYPE_FEATURE, report_id, buffer, buffer_len)) {
      // Bewusst kein Rueckfall auf den Input-Report: das Geraet hat geantwortet, nur
      // eben mit einem fremden Rahmen -- es ist gerade durcheinander, nicht stumm. Ein
      // sofort nachgeschobener Input-Abruf bekaeme womoeglich ebenfalls Fremdes, und
      // weil fuer Input meist noch keine Laenge gelernt ist, wuerde er sie mit genau
      // diesem Fremden anlernen. Der Report faellt fuer diesen Zyklus aus; ist es 0x01,
      // gilt der Zyklus als gescheitert und die letzten guten Daten bleiben stehen
      // (read_ups_data()). Erholungsstufe 1 kommt erst nach drei Intervallen ohne
      // Erfolg (STAGE1_TRIGGER_INTERVALS) -- ein einzelner Ausfall eskaliert nicht.
      return false;
    }
    report.report_id = report_id;
    report.data.assign(buffer, buffer + buffer_len);
    ESP_LOGD(EATON_TAG, "READ SUCCESS: Report 0x%02X (%zu bytes)", report_id, buffer_len);
    return true;
  }

  // Log the specific error for Feature Report
  ESP_LOGD(EATON_TAG, "Feature Report 0x%02X failed: %s", report_id, esp_err_to_name(ret));

  // Check connection again before trying Input report
  if (!parent_->is_device_connected()) {
    ESP_LOGV(EATON_TAG, "Device disconnected during HID communication for report 0x%02X", report_id);
    return false;
  }

  // Fallback: try Input Report (0x01) for real-time data
  buffer_len = sizeof(buffer);
  ret = parent_->hid_get_report(HID_REPORT_TYPE_INPUT, report_id, buffer, &buffer_len, parent_->get_protocol_timeout());
  if (ret == ESP_OK && buffer_len > 0) {
    if (!antwort_annehmen_(HID_REPORT_TYPE_INPUT, report_id, buffer, buffer_len)) {
      return false;
    }
    report.report_id = report_id;
    report.data.assign(buffer, buffer + buffer_len);
    ESP_LOGD(EATON_TAG, "READ SUCCESS (Input): Report 0x%02X (%zu bytes)", report_id, buffer_len);
    return true;
  }

  // Log the specific error for Input Report
  ESP_LOGD(EATON_TAG, "Input Report 0x%02X failed: %s", report_id, esp_err_to_name(ret));
  ESP_LOGV(EATON_TAG, "Failed to read report 0x%02X: %s", report_id, esp_err_to_name(ret));
  return false;
}

// Strukturelle Pruefung einer GET_REPORT-Antwort (hid_antwort.h, Anlass:
// .planning/debug/shutdown-return-fehlausloesung.md). Ein verworfener Rahmen wird mit
// vollem Hexdump geloggt -- beim Vorfall vom 2026-10-21 fehlte genau das: Byte 0 des
// fremden Rahmens stand in keiner Logzeile, und woher er kam, liess sich deshalb nur
// eingrenzen, nicht belegen.
bool EatonProtocol::antwort_annehmen_(uint8_t report_type, uint8_t report_id, const uint8_t *daten,
                                      size_t laenge) {
  const HidAntwortBefund befund = antwort_pruefung_.pruefe(report_type, report_id, daten, laenge);
  const char *typ = report_type == HID_REPORT_TYPE_FEATURE ? "Feature" : "Input";

  if (hid_antwort_angenommen(befund)) {
    if (befund == HidAntwortBefund::GELERNT) {
      ESP_LOGD(EATON_TAG, "%s-Report 0x%02X: Laenge %zu Byte gelernt", typ, report_id, laenge);
    } else if (befund == HidAntwortBefund::UMGELERNT) {
      ESP_LOGW(EATON_TAG, "%s-Report 0x%02X: Laenge auf %zu Byte umgelernt (%u-mal in Folge abweichend)", typ,
               report_id, laenge, static_cast<unsigned>(hid_antwort_vorgaben::UMLERNEN_NACH));
    }
    return true;
  }

  char hex[limits::MAX_HID_REPORT_SIZE * 3];
  format_hex_pretty_to(hex, daten, std::min(laenge, static_cast<size_t>(limits::MAX_HID_REPORT_SIZE)));
  ESP_LOGW(EATON_TAG, "%s-Report 0x%02X: Antwort verworfen (%s) -- %zu Byte, gelernt %u Byte [%s]", typ, report_id,
           hid_antwort_befund_marke(befund), laenge,
           static_cast<unsigned>(antwort_pruefung_.gelernte_laenge(report_type, report_id)), hex);
  return false;
}

bool EatonProtocol::read_usb_descriptor(uint8_t index, std::string &string, const std::string &info) {
    esp_err_t ret = parent_->usb_get_string_descriptor(index, string);

    if (ret == ESP_OK && !string.empty()) {
      ESP_LOGI(EATON_TAG, "Successfully read Eaton %s from USB descriptor: \"%s\"", info.c_str(), string.c_str());
      return true;
    }

    string.clear();  // Set to unset state instead of hardcoded fallback
    ESP_LOGW(EATON_TAG, "Failed to read USB descriptor: %s, leaving %s unset", esp_err_to_name(ret), info.c_str());
    return false;
}

void EatonProtocol::parse_device_information_report(const HidReport &report, UpsData &data) {
  // Path: UPS.PowerSummary.i*, Type: Feature, ReportID: 0x10
  //
  // The payload is a list of USB string descriptor indices:
  //   [ID, iDeviceChemistry, iManufacturer, iModel, iProduct,
  //    (iReferenceNumber,) iSerialNumber, iVersion]
  //
  // iReferenceNumber is device specific. The Eaton 3S the original mapping came
  // from sends all seven indices (8 bytes); the Ellipse ECO 1200 omits it and
  // sends six (7 bytes), which shifts serial and version down by one. Verified
  // on the device: report 0x10 returns [10:05:01:03:02:04:06], and those
  // descriptors read back as "PbAc", "EATON", "1200", "Ellipse ECO",
  // "000000000", "02". Requiring 8 bytes discarded all of it, including the
  // battery chemistry, which is why ups.mfr and ups.model stayed "Unknown".
  if (report.data.size() < 7) {
    char hex[limits::MAX_HID_REPORT_SIZE * 3];
    format_hex_pretty_to(hex, report.data);
    ESP_LOGW(EATON_TAG, "Device information report 0x%02X too short: %zu bytes [%s]",
             report.report_id, report.data.size(), hex);
    return;
  }

  const bool has_reference_number = report.data.size() >= 8;

  uint8_t device_chemistry_index  = report.data[1];
  uint8_t manufacturer_index      = report.data[2];
  uint8_t model_index             = report.data[3];
  uint8_t product_index           = report.data[4];
  uint8_t reference_number_index  = has_reference_number ? report.data[5] : 0;
  uint8_t serial_number_index     = has_reference_number ? report.data[6] : report.data[5];
  uint8_t version_index           = has_reference_number ? report.data[7] : report.data[6];

  // NUT shows: UPS.PowerSummary.iDeviceChemistry = "PbAcid"
  std::string device_chemistry;
  if (read_usb_descriptor(device_chemistry_index, device_chemistry, "battery chemistry")) {
    data.battery.type = device_chemistry;

    // Normalize battery chemistry names
    if ( data.battery.type == "PbAc" ) {
      data.battery.type = battery_chemistry::LEAD_ACID;
    }
  } else {
    data.battery.type = battery_chemistry::UNKNOWN;
  }

  // NUT shows: UPS.PowerSummary.iManufacturer -> "EATON"
  std::string manufacturer;
  read_usb_descriptor(manufacturer_index, manufacturer, "manufacturer");
  data.device.manufacturer = manufacturer;

  // The model name is split across two descriptors: iProduct carries the
  // series ("Ellipse ECO"), iModel the rating ("1200").
  std::string model;
  read_usb_descriptor(model_index, model, "model");

  std::string product;
  read_usb_descriptor(product_index, product, "product");

  data.device.model = product + " " + model;

  // Read only for diagnostics; NUT does not expose it either.
  if (has_reference_number) {
    std::string reference_number;
    read_usb_descriptor(reference_number_index, reference_number, "reference number");
  }

  std::string serial_number;
  read_usb_descriptor(serial_number_index, serial_number, "serial number");
  data.device.serial_number = serial_number;

  std::string version;
  read_usb_descriptor(version_index, version, "version");
  data.device.firmware_version = version;
}

void EatonProtocol::parse_battery_runtime_report(const HidReport &report, UpsData &data) {
  // RunTimeToEmpty is 32 Bit ab Offset 8 laut Deskriptor, der Report ist damit
  // 6 Byte lang (mit Report-ID). Bei nur 5 Byte fehlt das oberste Laufzeitbyte
  // und der Wert wuerde still abgeschnitten, also muss die Pruefung 6 verlangen.
  if (report.data.size() < 6) {
    ESP_LOGW(EATON_TAG, "Battery runtime report too short: %zu bytes", report.data.size());
    return;
  }

  // Path: UPS.PowerSummary.RemainingCapacity, Type: Feature, ReportID: 0x06, Offset: 0, Size: 8
  // Path: UPS.PowerSummary.RunTimeToEmpty, Type: Feature, ReportID: 0x06, Offset: 8, Size: 32

  // NUT mapping:
  // Offset 0 (byte 1): RemainingCapacity (battery %) - Size: 8
  // Offset 8 (bytes 2-4): RunTimeToEmpty - Size: 32, little-endian (IN SECONDS)
  uint8_t battery_percentage = report.data[1];

  // RunTimeToEmpty is declared Size: 32 at offset 8, i.e. bytes 2..5. The
  // original mapping read only three bytes into a uint16_t, which silently
  // truncated any runtime above 18 h. The guard above now guarantees all four
  // bytes are present, so read them unconditionally.
  uint32_t runtime_seconds = static_cast<uint32_t>(report.data[2]) |
                             (static_cast<uint32_t>(report.data[3]) << 8) |
                             (static_cast<uint32_t>(report.data[4]) << 16) |
                             (static_cast<uint32_t>(report.data[5]) << 24);

  // Clamp battery to 100% like NUT does
  data.battery.level = static_cast<float>(battery_percentage > battery::MAX_LEVEL_PERCENT ? battery::MAX_LEVEL_PERCENT : battery_percentage);

  // Eaton reports runtime in seconds, ESPHome expects minutes
  data.battery.runtime_minutes = static_cast<float>(runtime_seconds) / 60.0f;

  // No battery.runtime.low here. The original code derived it from bytes 4-5,
  // which overlap RunTimeToEmpty's own upper bytes - it read the runtime's high
  // half and called it a threshold, yielding 0 for every realistic runtime. The
  // author had it marked FIXME. Leaving runtime_low unset keeps the NUT server
  // from publishing a fabricated battery.runtime.low.
  ESP_LOGD(EATON_TAG, "Battery: %.0f%%, Runtime: %.1f min (%u sec, %zu byte report)",
           data.battery.level, data.battery.runtime_minutes, runtime_seconds, report.data.size());
}

// Rueckgabe: true, wenn der Report ausgewertet werden konnte. Das ist das
// Erfolgskriterium von read_data() -- ohne diese Auswertung gibt es keinen
// Netzzustand, und ohne Netzzustand darf nach aussen keiner gemeldet werden.
bool EatonProtocol::parse_present_status_report(const HidReport &report, UpsData &data) {
  // Report 0x01 fuehrt laut Deskriptor 3 Nutzbytes: 8 Statusbits, Overload,
  // ShutdownImminent. Mit Report-ID sind das 4 Byte -- data[3] wird gelesen,
  // also muss die Pruefung 4 verlangen.
  if (report.data.size() < 4) {
    ESP_LOGW(EATON_TAG, "Present status report too short: %zu bytes", report.data.size());
    return false;
  }

  // Based on NUT debug logs - bit flags in first byte
  uint8_t status_byte = report.data[1];

  // Path: UPS.PowerSummary.PresentStatus.ACPresent, Type: Feature, ReportID: 0x01, Offset: 0, Size: 1
  // Path: UPS.PowerSummary.PresentStatus.BelowRemainingCapacityLimit, Type: Feature, ReportID: 0x01, Offset: 1, Size: 1,
  // Path: UPS.PowerSummary.PresentStatus.Charging, Type: Feature, ReportID: 0x01, Offset: 2, Size: 1
  // Path: UPS.PowerSummary.PresentStatus.CommunicationLost, Type: Feature, ReportID: 0x01, Offset: 3
  // Path: UPS.PowerSummary.PresentStatus.Discharging, Type: Feature, ReportID: 0x01, Offset: 4, Size: 1
  // Path: UPS.PowerSummary.PresentStatus.Good, Type: Feature, ReportID: 0x01, Offset: 5, Size: 1
  // Path: UPS.PowerSummary.PresentStatus.InternalFailure, Type: Feature, ReportID: 0x01, Offset: 6, Size: 1
  // Path: UPS.PowerSummary.PresentStatus.NeedReplacement, Type: Feature, ReportID: 0x01, Offset: 7, Size: 1
  // Path: UPS.PowerSummary.PresentStatus.Overload, Type: Feature, ReportID: 0x01, Offset: 8, Size: 8

  // Parse status bits (based on HID paths from debug)
  bool ac_present         = status_byte & EATON_PRESENT_AC_PRESENT;
  bool below_capacity     = status_byte & EATON_PRESENT_BELOW_REMAINING_CAPACITY;
  bool charging           = status_byte & EATON_PRESENT_CHARGING;
  bool communication_lost = status_byte & EATON_PRESENT_COMMUNICATION_LOST;
  bool discharging        = status_byte & EATON_PRESENT_DISCHARGING;
  bool good               = status_byte & EATON_PRESENT_GOOD;
  bool internal_failure   = status_byte & EATON_PRESENT_INTERNAL_FAILURE;
  bool need_replacement   = status_byte & EATON_PRESENT_NEED_REPLACEMENT;

  bool overload           = report.data[2] != 0;
  bool shutdown_imminent  = report.data[3] != 0;

  // Rohbits fuer die Plausibilitaetspruefung der shutdown_return-Automatik
  // (data_power.h, PresentStatusBits). Aus den zusammengesetzten Feldern unten liessen
  // sie sich nicht mehr zuruecklesen: battery.status "Charging - Shutdown Imminent"
  // ist fuer is_charging() schon nicht mehr "Charging".
  data.power.present_status.gelesen = true;
  data.power.present_status.ac_present = ac_present;
  data.power.present_status.charging = charging;
  data.power.present_status.below_remaining_capacity_limit = below_capacity;
  data.power.present_status.overload = overload;

  // Update power status based on AC presence (as described in MGE-SHUT documentation)
  if (ac_present) {
    data.power.input_voltage = parent_->get_fallback_nominal_voltage();  // Use configured fallback voltage when AC present
    data.power.status = status::ONLINE;
  } else {
    data.power.input_voltage = NAN;     // No AC input
    data.power.status = status::ON_BATTERY;
  }

  if (overload) {
    data.power.status += " - Overload";
  }

  // Set battery status based on charging/discharging state
  if (charging) {
    data.battery.status = battery_status::CHARGING;
  } else if (discharging || !ac_present) {
    data.battery.status = battery_status::DISCHARGING;
  /*} else if (fully_charged) {
    data.battery.status = battery_status::FULLY_CHARGED;*/
  } else {
    data.battery.status = battery_status::NORMAL;
  }

  // Handle battery issues
  // charge_low bleibt stehen: das ist die vom Geraet gemeldete Abschaltschwelle
  // aus Report 0x08 (parse_battery_capacity_report), die als battery.charge.low
  // nach NUT exportiert und ueber die Number-Entity auch geschrieben wird.
  // Frueher wurde sie hier mit LOW_THRESHOLD_PERCENT (10 %) ueberschrieben --
  // bei einer Geraeteschwelle von 20 % wurde aus "20 <= 20" dann "20 <= 10",
  // und der NUT-Status meldete OB ohne LB, obwohl die USV die Warnung gesetzt
  // hatte. Das Flag wird darum getrennt gefuehrt.
  if (below_capacity || shutdown_imminent) {
    data.battery.low_battery_flag = true;
    if (shutdown_imminent) {
      data.battery.status += battery_status::SHUTDOWN_IMMINENT_SUFFIX;
    }
  }

  if (need_replacement) {
    data.battery.status += battery_status::REPLACE_BATTERY_SUFFIX;
  }

  ESP_LOGD(EATON_TAG, "Status: AC:%s Charging:%s Discharging:%s OnBatt:%s Overload:%s BattStatus:\"%s\" ShutdownImm:%s (raw: 0x%X)",
           ac_present ? "Yes" : "No",
           charging ? "Yes" : "No",
           discharging ? "Yes" : "No",
           (!ac_present || discharging) ? "Yes" : "No",
           overload ? "Yes" : "No",
           data.battery.status.c_str(),
           shutdown_imminent ? "Yes" : "No",
           status_byte);

  return true;
}

void EatonProtocol::parse_voltage_status_report(const HidReport &report, UpsData &data) {
  if (report.data.size() < 3) {
    ESP_LOGW(EATON_TAG, "Voltage status report too short: %zu bytes", report.data.size());
    return;
  }

  // Path: UPS.BatterySystem.Charger.PresentStatus.VoltageTooHigh, Type: Feature, ReportID: 0x03, Offset: 0, Size: 8
  // Path: UPS.BatterySystem.Charger.PresentStatus.VoltageTooLow, Type: Feature, ReportID: 0x03, Offset: 8, Size: 8
  uint8_t voltage_too_high   = report.data[1];
  uint8_t voltage_too_low    = report.data[2];
  std::string voltage_status = {};

  if (voltage_too_high == 0x00 && voltage_too_low == 0x00) {
    voltage_status = "good";
  } else if (voltage_too_high > 0) {
    voltage_status = "critical-high";
  } else {
    voltage_status = "critical-low";
  }

  ESP_LOGD(EATON_TAG, "Input voltage status: %s (raw status high: %zu, raw status low: %zu", voltage_status.c_str(), voltage_too_high, voltage_too_low);
}

void EatonProtocol::parse_output_voltage_report(const HidReport &report, UpsData &data) {
  // Path: UPS.PowerConverter.Output.Voltage, Type: Feature, ReportID: 0x0e
  //
  // Report width is device specific. The Eaton 3S the original mapping came
  // from answers with [ID, volt_low, volt_high] - 16 bit little endian. The
  // Ellipse ECO 1200 answers with [ID, volt] - 8 bit; verified on the device,
  // report 0x0E returns [0E:E6], and 0xE6 = 230 V matches what usbhid-ups
  // reports as output.voltage for the same unit. Accept both widths rather
  // than discarding the reading.
  uint16_t voltage_raw;
  if (report.data.size() >= 3) {
    voltage_raw = report.data[1] | (report.data[2] << 8);
  } else if (report.data.size() == 2) {
    voltage_raw = report.data[1];
  } else {
    char hex[limits::MAX_HID_REPORT_SIZE * 3];
    format_hex_pretty_to(hex, report.data);
    ESP_LOGW(EATON_TAG, "Output voltage report 0x%02X too short: %zu bytes [%s]",
             report.report_id, report.data.size(), hex);
    return;
  }
  // Input voltage is in volts directly, no scaling needed (unlike battery voltage)
  data.power.output_voltage = static_cast<float>(voltage_raw);

  // Print the decoded value, not indexed bytes: report.data[2] does not exist
  // in the 2-byte form and reading it was out of bounds.
  ESP_LOGD(EATON_TAG, "Output voltage: %.1fV (raw: 0x%04X, %zu byte report)",
           data.power.output_voltage, voltage_raw, report.data.size());
}













void EatonProtocol::parse_battery_system_report(const HidReport &report, UpsData &data) {
  if (report.data.size() < 2) {
    ESP_LOGW(EATON_TAG, "Load percentage report too short: %zu bytes", report.data.size());
    return;
  }

  uint8_t load_percent = report.data[1];
  data.power.load_percent = static_cast<float>(load_percent);

  ESP_LOGD(EATON_TAG, "Load: %.0f%% (raw: 0x%02X = %u)",
           data.power.load_percent, load_percent, load_percent);
}



















void EatonProtocol::check_battery_voltage_scaling(float battery_voltage, float nominal_voltage) {
  if (battery_scale_checked_) {
    return;
  }

  // NUT implements scaling check: if voltage > 1.4 * nominal, apply 2/3 scaling
  const float sanity_ratio = 1.4f;

  if (battery_voltage > (nominal_voltage * sanity_ratio)) {
    ESP_LOGI(EATON_TAG, "Battery voltage %.1fV exceeds %.1fV * %.1f, applying 2/3 scaling",
             battery_voltage, nominal_voltage, sanity_ratio);
    battery_voltage_scale_ = 2.0f / 3.0f;
  } else {
    ESP_LOGD(EATON_TAG, "Battery voltage %.1fV is within normal range, no scaling needed",
             battery_voltage);
    battery_voltage_scale_ = 1.0f;
  }

  battery_scale_checked_ = true;
}

/*
void EatonProtocol::parse_battery_voltage_report(const HidReport &report, UpsData &data) {
  if (report.data.size() < 2) {
    ESP_LOGW(EATON_TAG, "Battery voltage nominal report too short: %zu bytes", report.data.size());
    return;
  }

  ESP_LOGD(EATON_TAG, "Battery voltage nominal size: %zu", report.data.size());

  // NUT debug shows: Report 0x09, Value: 24 (ConfigVoltage)
  // Some Eaton models report in decivolts (240 = 24.0V)
  uint8_t voltage_raw = report.data[1];
  data.battery.voltage_nominal = static_cast<float>(voltage_raw) / battery::VOLTAGE_SCALE_FACTOR;

  ESP_LOGD(EATON_TAG, "Battery voltage nominal: %.0fV (raw: 0x%02X = %d)",
           data.battery.voltage_nominal, voltage_raw, voltage_raw);
}
*/

void EatonProtocol::parse_beeper_status_report(const HidReport &report, UpsData &data) {
  if (report.data.size() < 2) {
    ESP_LOGW(EATON_TAG, "Beeper status report too short: %zu bytes", report.data.size());
    return;
  }

  // Path: UPS.PowerSummary.AudibleAlarmControl, Type: Feature, ReportID: 0x1f, Offset: 0, Size: 8
  // NUT debug shows: Report 0x0c, Value: 2 (AudibleAlarmControl)
  uint8_t beeper_raw = report.data[1];

  // Map NUT values: 1=disabled, 2=enabled, 3=muted
  switch (beeper_raw) {
    case beeper::CONTROL_DISABLE:
      data.config.beeper_status = beeper::ACTION_DISABLE;
      break;
    case beeper::CONTROL_ENABLE:
      data.config.beeper_status = "enabled";
      break;
    case beeper::CONTROL_MUTE:
      data.config.beeper_status = beeper::ACTION_MUTE;
      break;
    default:
      data.config.beeper_status = sensitivity::UNKNOWN;
      break;
  }

  ESP_LOGD(EATON_TAG, "Beeper status: %s (raw: 0x%02X = %d)",
           data.config.beeper_status.c_str(), beeper_raw, beeper_raw);
}

bool EatonProtocol::set_battery_charge_low(int percent) {
  if (percent < 0 || percent > 100) {
    ESP_LOGW(EATON_TAG, "Battery charge low threshold %d out of range (0-100)", percent);
    return false;
  }
  return set_remaining_capacity_limit(static_cast<uint8_t>(percent));
}

bool EatonProtocol::set_remaining_capacity_limit(uint8_t percent) {
  if (percent > 100) {
    ESP_LOGW(EATON_TAG, "Invalid percentage %d for remaining capacity limit", percent);
  }

  ESP_LOGD(EATON_TAG, "Setting remaining capacity limit to %d", percent);

  // Eaton DEVICE SPECIFIC: From NUT debug, device uses report ID 0x22
  // Path: UPS.PowerSummary.RemainingCapacityLimitSetting, Type: Feature, ReportID: 0x22, Offset: 0, Size: 8
  ESP_LOGD(EATON_TAG, "Trying to set remaining capacity limit to %d with report ID 0x%02X",
    percent, CAPACITY_LIMIT_SETTING_REPORT_ID);

  uint8_t capacity_limit_data[2] = {CAPACITY_LIMIT_SETTING_REPORT_ID, percent};  // Report ID, Value=<percent>

  esp_err_t ret = parent_->hid_set_report(HID_REPORT_TYPE_FEATURE, CAPACITY_LIMIT_SETTING_REPORT_ID, capacity_limit_data, sizeof(capacity_limit_data), parent_->get_protocol_timeout());
  if (ret == ESP_OK) {
    ESP_LOGI(EATON_TAG, "Eaton remaining capacity limit successfully set to %d with report ID 0x%02X",
      percent, CAPACITY_LIMIT_SETTING_REPORT_ID);
    return true;
  } else {
    ESP_LOGW(EATON_TAG, "Failed to set Eaton remaining capacity limit to %d with report ID 0x%02X: %s",
      percent, CAPACITY_LIMIT_SETTING_REPORT_ID, esp_err_to_name(ret));
    return false;
  }
}

void EatonProtocol::parse_config_voltage_report(const HidReport &report, UpsData &data) {
  if (report.data.size() < 2) {
    ESP_LOGW(EATON_TAG, "Config voltage report too short: %zu bytes", report.data.size());
    return;
  }

  ESP_LOGD(EATON_TAG, "Config voltage size: %zu", report.data.size());

  // Path: UPS.Flow.[4].ConfigVoltage, Type: Feature, ReportID: 0x12, Offset: 0, Size: 8

  // NUT debug shows: Report 0x0e, Value: 230 (ConfigVoltage)
  uint8_t voltage_raw = report.data[1];
  data.power.output_voltage_nominal = static_cast<float>(voltage_raw);

  ESP_LOGD(EATON_TAG, "Output voltage nominal: %.0fV (raw: 0x%02X = %d)",
           data.power.output_voltage_nominal, voltage_raw, voltage_raw);
}

void EatonProtocol::parse_input_transfer_high_report(const HidReport &report, UpsData &data) {
  if (report.data.size() < 3) {
    ESP_LOGW(EATON_TAG, "Input transfer high report too short: %zu bytes", report.data.size());
    return;
  }

  // NUT debug shows: Report 0x13
  // Path: UPS.PowerConverter.Output.HighVoltageTransfer, Type: Feature, ReportID: 0x13, Offset: 0, Size: 16
  // Offset 0, Size 16: HighVoltageTransfer = 260
  uint16_t high_transfer = report.data[1] | (report.data[2] << 8);

  data.power.input_transfer_high = static_cast<float>(high_transfer);

  ESP_LOGD(EATON_TAG, "Input transfer limits: High=%.0fV",
           data.power.input_transfer_high);
}


void EatonProtocol::parse_input_transfer_low_report(const HidReport &report, UpsData &data) {
  if (report.data.size() < 2) {
    ESP_LOGW(EATON_TAG, "Input transfer low report too short: %zu bytes", report.data.size());
    return;
  }

  // NUT debug shows: Report 0x14
  // Path: UPS.PowerConverter.Output.LowVoltageTransfer, Type: Feature, ReportID: 0x14, Offset: 0, Size: 8
  // Offset 0, Size 8: LowVoltageTransfer = 170
  uint16_t low_transfer = report.data[1];

  data.power.input_transfer_low = static_cast<float>(low_transfer);

  ESP_LOGD(EATON_TAG, "Input transfer limits: Low=%.0fV",
           data.power.input_transfer_low);
}


void EatonProtocol::parse_delay_shutdown_report(const HidReport &report, UpsData &data) {
  if (report.data.size() < 5) {
    ESP_LOGW(EATON_TAG, "Delay shutdown report too short: %zu bytes", report.data.size());
    return;
  }

  ESP_LOG_BUFFER_HEXDUMP(EATON_TAG, report.data.data(), report.data.size(), ESP_LOG_DEBUG);

  // Path: UPS.PowerSummary.DelayBeforeShutdown, Type: Feature, ReportID: 0x09, Offset: 0, Size: 32

  // Rohwert ohne Ersatz (F-06/D-03): -1 heisst "kein Countdown laeuft", jeder
  // andere Wert im int16_t-Bereich sind Restsekunden bis zum Abschalten. Die
  // frueher hier verwendeten 20/30 s waren NUT-Treibervorgaben (usbhid-ups
  // DEFAULT_OFFDELAY/-ONDELAY), keine Geraeteeigenschaft -- sie verdeckten
  // einen laufenden Countdown als vermeintlich unveraenderten Zustand.
  int32_t delay_raw = static_cast<int32_t>(report.data[1] | (report.data[2] << 8 ) | (report.data[3] << 16 ) | (report.data[4] << 24 ));

  if (delay_raw >= -1 && delay_raw <= 32767) {
    data.config.delay_shutdown = static_cast<int16_t>(delay_raw);
    data.config.delay_shutdown_valid = true;
    if (delay_raw == -1) {
      ESP_LOGD(EATON_TAG, "Countdown DelayBeforeShutdown: kein Countdown (raw: %d)", delay_raw);
    } else {
      ESP_LOGI(EATON_TAG, "Countdown DelayBeforeShutdown: %d s", data.config.delay_shutdown);
    }
  } else {
    ESP_LOGW(EATON_TAG, "DelayBeforeShutdown ausserhalb des erwarteten Bereichs, verworfen (raw: %d)", delay_raw);
  }
}

void EatonProtocol::parse_delay_start_report(const HidReport &report, UpsData &data) {
  if (report.data.size() < 5) {
    ESP_LOGW(EATON_TAG, "Delay start report too short: %zu bytes", report.data.size());
    return;
  }

  ESP_LOG_BUFFER_HEXDUMP(EATON_TAG, report.data.data(), report.data.size(), ESP_LOG_DEBUG);

  // Path: UPS.PowerSummary.DelayBeforeStartup, Type: Feature, ReportID: 0x0a, Offset: 0, Size: 32

  // Rohwert ohne Ersatz (F-06/D-03): siehe parse_delay_shutdown_report() oben.
  int32_t delay_raw = static_cast<int32_t>(report.data[1] | (report.data[2] << 8 ) | (report.data[3] << 16 ) | (report.data[4] << 24 ));

  if (delay_raw >= -1 && delay_raw <= 32767) {
    data.config.delay_start = static_cast<int16_t>(delay_raw);
    data.config.delay_start_valid = true;
    if (delay_raw == -1) {
      ESP_LOGD(EATON_TAG, "Countdown DelayBeforeStartup: kein Countdown (raw: %d)", delay_raw);
    } else {
      ESP_LOGI(EATON_TAG, "Countdown DelayBeforeStartup: %d s", data.config.delay_start);
    }
  } else {
    ESP_LOGW(EATON_TAG, "DelayBeforeStartup ausserhalb des erwarteten Bereichs, verworfen (raw: %d)", delay_raw);
  }
}

/*void EatonProtocol::parse_realpower_nominal_report(const HidReport &report, UpsData &data) {
  if (report.data.size() < 3) {
    ESP_LOGW(EATON_TAG, "Real power nominal report too short: %zu bytes", report.data.size());
    return;
  }

  // NUT debug shows: Report 0x18, Value: 900 (ConfigActivePower)
  uint16_t power_raw = report.data[1] | (report.data[2] << 8);
  data.power.realpower_nominal = static_cast<float>(power_raw);

  ESP_LOGD(EATON_TAG, "UPS nominal real power: %.0fW", data.power.realpower_nominal);
}

void EatonProtocol::parse_input_sensitivity_report(const HidReport &report, UpsData &data) {
  if (report.data.size() < 2) {
    ESP_LOGW(EATON_TAG, "Input sensitivity report too short: %zu bytes", report.data.size());
    return;
  }

  // NUT debug shows: Report 0x1a, Value: 1 (CPSInputSensitivity)
  uint8_t sensitivity_raw = report.data[1];
  ESP_LOGD(EATON_TAG, "Raw Eaton sensitivity from report 0x1a: 0x%02X (%d)", sensitivity_raw, sensitivity_raw);

  // DYNAMIC SENSITIVITY MAPPING: Handle known Eaton values with intelligent fallbacks
  switch (sensitivity_raw) {
    case 0:
      data.config.input_sensitivity = sensitivity::HIGH;
      ESP_LOGI(EATON_TAG, "Eaton input sensitivity: high (raw: %d)", sensitivity_raw);
      break;
    case 1:
      data.config.input_sensitivity = sensitivity::NORMAL;
      ESP_LOGI(EATON_TAG, "Eaton input sensitivity: normal (raw: %d)", sensitivity_raw);
      break;
    case 2:
      data.config.input_sensitivity = sensitivity::LOW;
      ESP_LOGI(EATON_TAG, "Eaton input sensitivity: low (raw: %d)", sensitivity_raw);
      break;
    default:
      // DYNAMIC HANDLING: For unknown values, provide better context
      if (sensitivity_raw >= 100) {
        // Large values might indicate report format issue
        ESP_LOGW(EATON_TAG, "Unexpected large Eaton sensitivity value: %d (0x%02X) - possible report format issue",
                 sensitivity_raw, sensitivity_raw);

        // Try alternative parsing - some models might use different byte
        if (report.data.size() >= 3) {
          uint8_t alt_value = report.data[2];
          ESP_LOGD(EATON_TAG, "Trying alternative sensitivity parsing from byte[2]: %d", alt_value);

          if (alt_value <= 2) {
            sensitivity_raw = alt_value;
            switch (sensitivity_raw) {
              case 0: data.config.input_sensitivity = sensitivity::HIGH; break;
              case 1: data.config.input_sensitivity = sensitivity::NORMAL; break;
              case 2: data.config.input_sensitivity = sensitivity::LOW; break;
            }
            ESP_LOGI(EATON_TAG, "Eaton input sensitivity (alt parsing): %s (raw: %d)",
                     data.config.input_sensitivity.c_str(), sensitivity_raw);
            return;
          }
        }

        // Fallback for problematic values
        data.config.input_sensitivity = sensitivity::NORMAL;
        ESP_LOGW(EATON_TAG, "Using default 'normal' sensitivity due to unexpected value: %d", sensitivity_raw);
      } else {
        // Values 3-99 - extend mapping for future Eaton models
        if (sensitivity_raw == 3) {
          data.config.input_sensitivity = sensitivity::AUTO;
          ESP_LOGI(EATON_TAG, "Eaton input sensitivity: auto (raw: %d)", sensitivity_raw);
        } else {
          data.config.input_sensitivity = sensitivity::UNKNOWN;
          ESP_LOGW(EATON_TAG, "Unknown Eaton sensitivity value: %d - please report this for future support",
                   sensitivity_raw);
        }
      }
      break;
  }
}
*/


/*
void EatonProtocol::parse_overload_report(const HidReport &report, UpsData &data) {
  if (report.data.size() < 2) {
    ESP_LOGW(EATON_TAG, "Overload report too short: %zu bytes", report.data.size());
    return;
  }

  // NUT debug shows: Report 0x17, Offset: 1, Value: 0 (UPS.Output.Overload)
  // Offset 1 means it's in the second byte of the report
  uint8_t overload_byte = report.data[1];
  bool overload = (overload_byte & 0x01) != 0;  // Check bit 0 (Offset 1 in NUT = bit 0)

  if (overload) {
    data.power.status += " - Overload";
    ESP_LOGW(EATON_TAG, "Eaton UPS OVERLOAD detected (raw: 0x%02X)", overload_byte);
  } else {
    // Remove overload from status if it was there
    size_t pos = data.power.status.find(" - Overload");
    if (pos != std::string::npos) {
      data.power.status.erase(pos, 11);  // Length of " - Overload"
    }
    ESP_LOGD(EATON_TAG, "Eaton UPS overload status: normal (raw: 0x%02X)", overload_byte);
  }
}
*/
// read_missing_dynamic_values() wurde entfernt: unaufgerufener toter Code, dessen
// Timer-Ableitung (-delay_shutdown / -delay_start) bei den hier konfigurierten
// Verzoegerungen ohnehin einen falschen Wert (-20 bzw. -30 statt der NUT-Konvention
// -1 fuer "kein Countdown aktiv") geliefert haette. Siehe
// docs/nut-variablen-abgleich.md, Abschnitt zu ups.timer.shutdown/ups.timer.start,
// fuer die vollstaendige Begruendung, bevor hier wieder etwas angeschlossen wird.

void EatonProtocol::parse_battery_capacity_report(const HidReport &report, UpsData &data) {
  if (report.data.size() < 2) {
    ESP_LOGW(EATON_TAG, "Battery capacity limits report too short: %zu bytes", report.data.size());
    return;
  }

  // Path: UPS.PowerSummary.RemainingCapacityLimit, Type: Feature, ReportID: 0x08, Offset: 0, Size: 8

  uint8_t remaining_limit = report.data[1]; // Offset 8 bits = byte 0 + 1
  data.battery.charge_low = static_cast<float>(remaining_limit);
  ESP_LOGI(EATON_TAG, "Eaton Battery charge low threshold: %.0f%% (raw: %d)",
            data.battery.charge_low, remaining_limit);

  // Extract full charge capacity (offset 40 = byte 6) - this is NOT used for battery.status
  // FullChargeCapacity represents maximum capacity (100%), not current status
  /*if (report.data.size() > 6) {
    uint8_t full_charge_capacity = report.data[6]; // Offset 40 bits = byte 5 + 1
    ESP_LOGD(EATON_TAG, "Eaton FullChargeCapacity: %d%% (always 100%% for healthy battery)", full_charge_capacity);
    // Note: battery_status is now set from charging state in parse_present_status_report
  }*/
}

void EatonProtocol::parse_capacity_limit_setting_report(const HidReport &report, UpsData &data) {
  if (report.data.size() < 2) {
    ESP_LOGW(EATON_TAG, "Capacity limit setting report too short: %zu bytes", report.data.size());
    return;
  }

  // Path: UPS.PowerSummary.RemainingCapacityLimitSetting, Type: Feature, ReportID: 0x22, Offset: 0, Size: 8
  //
  // Reine Gegenprobe zu Report 0x08 (D-05 aus 02-CONTEXT.md): data.battery.charge_low
  // bleibt an dieser Stelle unangetastet und wird ausschliesslich von
  // parse_battery_capacity_report() gesetzt. Eine bestehende Entity darf nie die Quelle
  // wechseln (D-12 aus Phase 1) -- eine Umwidmung risse eine nicht schliessbare Luecke
  // in die HA-Historie.
  uint8_t setting = report.data[1];
  data.battery.charge_low_setting = static_cast<float>(setting);
  ESP_LOGI(EATON_TAG, "0x22-Gegenprobe: Eaton CapacityLimitSetting %.0f%% (raw: %d)",
            data.battery.charge_low_setting, setting);
}

bool EatonProtocol::beeper_enable() {
  ESP_LOGD(EATON_TAG, "Sending Eaton beeper enable command");

  // Eaton DEVICE SPECIFIC: From NUT debug, device uses report ID 0x0c
  // NUT shows: "UPS.PowerSummary.AudibleAlarmControl, Type: Feature, ReportID: 0x0c"
  ESP_LOGD(EATON_TAG, "Trying beeper enable with report ID 0x%02X", BEEPER_STATUS_REPORT_ID);

  uint8_t beeper_data[2] = {BEEPER_STATUS_REPORT_ID, beeper::CONTROL_ENABLE};  // Report ID, Value=2 (enabled)

  esp_err_t ret = parent_->hid_set_report(HID_REPORT_TYPE_FEATURE, BEEPER_STATUS_REPORT_ID, beeper_data, sizeof(beeper_data), parent_->get_protocol_timeout());
  if (ret == ESP_OK) {
    ESP_LOGI(EATON_TAG, "Eaton beeper enabled successfully with report ID 0x%02X", BEEPER_STATUS_REPORT_ID);
    return true;
  } else {
    ESP_LOGW(EATON_TAG, "Failed to enable Eaton beeper with report ID 0x%02X: %s", BEEPER_STATUS_REPORT_ID, esp_err_to_name(ret));
    return false;
  }
}

bool EatonProtocol::beeper_disable() {
  ESP_LOGD(EATON_TAG, "Sending Eaton beeper disable command");

  // Eaton DEVICE SPECIFIC: From NUT debug, device uses report ID 0x0c
  ESP_LOGD(EATON_TAG, "Trying beeper disable with report ID 0x%02X", BEEPER_STATUS_REPORT_ID);

  uint8_t beeper_data[2] = {BEEPER_STATUS_REPORT_ID, beeper::CONTROL_DISABLE};  // Report ID, Value=1 (disabled)

  esp_err_t ret = parent_->hid_set_report(HID_REPORT_TYPE_FEATURE, BEEPER_STATUS_REPORT_ID, beeper_data, sizeof(beeper_data), parent_->get_protocol_timeout());
  if (ret == ESP_OK) {
    ESP_LOGI(EATON_TAG, "Eaton beeper disabled successfully with report ID 0x%02X", BEEPER_STATUS_REPORT_ID);
    return true;
  } else {
    ESP_LOGW(EATON_TAG, "Failed to disable Eaton beeper with report ID 0x%02X: %s", BEEPER_STATUS_REPORT_ID, esp_err_to_name(ret));
    return false;
  }
}

bool EatonProtocol::beeper_mute() {
  ESP_LOGD(EATON_TAG, "Sending Eaton beeper mute command");

  // MUTE FUNCTIONALITY (Value 3):
  // - Acknowledges and silences current active alarms
  // - Beeper may still sound for new critical events
  // - Different from DISABLE (1) which turns off beeper completely
  uint8_t beeper_data[2] = {BEEPER_STATUS_REPORT_ID, beeper::CONTROL_MUTE};  // Report ID, Value=3 (muted/acknowledged)

  esp_err_t ret = parent_->hid_set_report(HID_REPORT_TYPE_FEATURE, BEEPER_STATUS_REPORT_ID, beeper_data, sizeof(beeper_data), parent_->get_protocol_timeout());
  if (ret == ESP_OK) {
    ESP_LOGI(EATON_TAG, "Eaton beeper muted (current alarms acknowledged) successfully");
    return true;
  } else {
    ESP_LOGW(EATON_TAG, "Failed to mute Eaton beeper: %s", esp_err_to_name(ret));
    return false;
  }
}

bool EatonProtocol::beeper_test() {
  ESP_LOGD(EATON_TAG, "Starting Eaton beeper test sequence");

  // Diese Sequenz haelt 3000 + 500 ms feste Wartezeit -- keine Transfer, sondern
  // Beobachtungspausen, damit der Zustandswechsel am Geraet ueberhaupt wahrnehmbar
  // ist. Eine feste Wartezeit ist von keinem Zeitbudget zu kuerzen: sie wartet nicht
  // auf den Bus, sie ist der Zweck. Auf einem Task unter dem Task-Watchdog (5 s,
  // PANIC=y) ergaebe die Sequenz zusammen mit den bis zu 2500 ms Transferzeit rund
  // 6 s am Stueck -- eine Panik, und die ist der eine Neustart, den die
  // Selbstbegrenzung der Erholungsstufe 4 nicht erreicht.
  //
  // Ein armiertes Budget ist genau das Merkmal "dieser Task steht unter dem
  // Watchdog": armiert wird ausschliesslich auf dem Loop-Task (update(), Knopf,
  // Number-Entity). Die Abweisung steht deshalb hier und nicht an der Knopfstelle --
  // so deckt sie jeden kuenftigen Aufrufer mit ab, ohne dass jemand daran denken muss.
  //
  // Bewusst *vor* dem ersten Schritt und nicht mittendrin: ein Abbruch nach Schritt 1
  // liesse den Summer abgeschaltet zurueck, und ein stiller Summer ist eine
  // Falschmeldung an den Menschen davor. Ueber den NUT-Server (upscmd beeper.test)
  // laeuft die Sequenz weiter vollstaendig -- dessen Task ist beim Task-Watchdog nicht
  // angemeldet, dort ist das Warten folgenlos.
  if (parent_->loop_budget_armed()) {
    ESP_LOGW(EATON_TAG,
             "Summer-Testsequenz entfaellt: sie braucht 3,5 s feste Wartezeit und liefe hier "
             "auf dem Loop-Task in den Task-Watchdog. Ueber NUT ausfuehrbar: upscmd beeper.test");
    return false;
  }

  // First, read current beeper status to restore later
  HidReport current_report;
  if (!read_hid_report(BEEPER_STATUS_REPORT_ID, current_report)) {
    ESP_LOGW(EATON_TAG, "Failed to read current beeper status for test");
    return false;
  }

  uint8_t original_state = (current_report.data.size() >= 2) ? current_report.data[1] : 0x02;
  ESP_LOGI(EATON_TAG, "Original beeper state: %d", original_state);

  // For Eaton beeper test, we need to:
  // 1. Enable beeper first (if disabled)
  // 2. Wait for beeper to sound (longer delay)
  // 3. Disable beeper to stop the test sound
  // 4. Restore original state

  // FOCUS ON ENABLE/DISABLE: Since NUT shows beeper currently "enabled" (value=2)
  // Test by disabling first (may be audible), then re-enabling
  ESP_LOGI(EATON_TAG, "Step 1: Disabling beeper (from current enabled state)");
  if (!beeper_disable()) {
    ESP_LOGW(EATON_TAG, "Failed to disable beeper for test");
    return false;
  }

  ESP_LOGI(EATON_TAG, "Step 2: Waiting 3 seconds with beeper disabled");
  vTaskDelay(pdMS_TO_TICKS(3000));

  ESP_LOGI(EATON_TAG, "Step 3: Re-enabling beeper");
  if (!beeper_enable()) {
    ESP_LOGW(EATON_TAG, "Failed to re-enable beeper");
    // Don't return false - continue to restore original state
  }

  // Brief delay before restoration
  vTaskDelay(pdMS_TO_TICKS(500));

  // Step 4: Restore original beeper state
  ESP_LOGI(EATON_TAG, "Step 4: Restoring original beeper state: %d", original_state);
  uint8_t restore_data[2] = {BEEPER_STATUS_REPORT_ID, original_state};
  esp_err_t ret = parent_->hid_set_report(HID_REPORT_TYPE_FEATURE, BEEPER_STATUS_REPORT_ID, restore_data, sizeof(restore_data), parent_->get_protocol_timeout());

  if (ret == ESP_OK) {
    ESP_LOGI(EATON_TAG, "Eaton beeper test sequence completed successfully");
    return true;
  } else {
    ESP_LOGW(EATON_TAG, "Beeper test completed but failed to restore original state: %s", esp_err_to_name(ret));
    return true; // Test succeeded even if restore failed
  }
}
/*
// Test control methods implementation (based on NUT CPS-HID driver analysis)
bool EatonProtocol::start_battery_test_quick() {
  ESP_LOGI(EATON_TAG, "Initiating quick battery test");

  // Eaton uses UPS.Output.Test path, HID report ID 0x14
  // Quick test command value is 1 (from NUT test_write_info)
  uint8_t test_data[2] = {TEST_RESULT_REPORT_ID, test::COMMAND_QUICK}; // Report ID 0x14, value 1 = Quick test

  esp_err_t ret = parent_->hid_set_report(HID_REPORT_TYPE_FEATURE, TEST_RESULT_REPORT_ID, test_data, 2, parent_->get_protocol_timeout());
  if (ret == ESP_OK) {
    ESP_LOGI(EATON_TAG, "Quick battery test command sent successfully");
    return true;
  } else {
    ESP_LOGW(EATON_TAG, "Failed to send quick battery test command: %s", esp_err_to_name(ret));
    return false;
  }
}

bool EatonProtocol::start_battery_test_deep() {
  ESP_LOGI(EATON_TAG, "Initiating deep battery test");

  // Deep test command value is 2 (from NUT test_write_info)
  uint8_t test_data[2] = {TEST_RESULT_REPORT_ID, test::COMMAND_DEEP}; // Report ID 0x14, value 2 = Deep test

  esp_err_t ret = parent_->hid_set_report(HID_REPORT_TYPE_FEATURE, TEST_RESULT_REPORT_ID, test_data, 2, parent_->get_protocol_timeout());
  if (ret == ESP_OK) {
    ESP_LOGI(EATON_TAG, "Deep battery test command sent successfully");
    return true;
  } else {
    ESP_LOGW(EATON_TAG, "Failed to send deep battery test command: %s", esp_err_to_name(ret));
    return false;
  }
}

bool EatonProtocol::stop_battery_test() {
  ESP_LOGI(EATON_TAG, "Stopping battery test");

  // Abort test command value is 3 (from NUT test_write_info)
  uint8_t test_data[2] = {TEST_RESULT_REPORT_ID, test::COMMAND_ABORT}; // Report ID 0x14, value 3 = Abort test

  esp_err_t ret = parent_->hid_set_report(HID_REPORT_TYPE_FEATURE, TEST_RESULT_REPORT_ID, test_data, 2, parent_->get_protocol_timeout());
  if (ret == ESP_OK) {
    ESP_LOGI(EATON_TAG, "Battery test stop command sent successfully");
    return true;
  } else {
    ESP_LOGW(EATON_TAG, "Failed to send battery test stop command: %s", esp_err_to_name(ret));
    return false;
  }
}

bool EatonProtocol::start_ups_test() {
  // Eaton doesn't seem to have separate UPS test from battery test
  // Redirect to battery test quick as the closest equivalent
  ESP_LOGI(EATON_TAG, "Eaton UPS test redirected to quick battery test");
  return start_battery_test_quick();
}

bool EatonProtocol::stop_ups_test() {
  // Redirect to battery test stop
  ESP_LOGI(EATON_TAG, "Eaton UPS test stop redirected to battery test stop");
  return stop_battery_test();
}

void EatonProtocol::parse_test_result_report(const HidReport &report, UpsData &data) {
  // Parse test result from Report 0x14 (UPS.Output.Test)
  // Based on NUT test_read_info lookup table
  if (report.data.size() < 2) {
    data.test.ups_test_result = test::RESULT_ERROR_READING;
    return;
  }

  // Based on NUT test_read_info lookup table for Eaton:
  // 1 = "Done and passed", 2 = "Done and warning", 3 = "Done and error"
  // 4 = "Aborted", 5 = "In progress", 6 = "No test initiated", 7 = "Test scheduled"
  uint8_t test_result_value = report.data[1];

  ESP_LOGD(EATON_TAG, "Raw test result from report 0x14: 0x%02X (%d)", test_result_value, test_result_value);

  switch (test_result_value) {
    case 1:
      data.test.ups_test_result = test::RESULT_DONE_PASSED;
      break;
    case 2:
      data.test.ups_test_result = test::RESULT_DONE_WARNING;
      break;
    case 3:
      data.test.ups_test_result = test::RESULT_DONE_ERROR;
      break;
    case 4:
      data.test.ups_test_result = test::RESULT_ABORTED;
      break;
    case 5:
      data.test.ups_test_result = test::RESULT_IN_PROGRESS;
      break;
    case 6:
      data.test.ups_test_result = test::RESULT_NO_TEST;
      break;
    case 7:
      data.test.ups_test_result = test::RESULT_SCHEDULED;
      break;
    default:
      data.test.ups_test_result = "Unknown test result (" + std::to_string(test_result_value) + ")";
      ESP_LOGW(EATON_TAG, "Unknown Eaton test result value: %d", test_result_value);
      break;
  }

  ESP_LOGI(EATON_TAG, "Eaton Test result: %s (raw: %d)", data.test.ups_test_result.c_str(), test_result_value);
}
*/
void EatonProtocol::read_frequency_data(UpsData &data) {
  // Initialize to NaN. Report 0x0D carries both ConfigApparentPower and
  // ConfigFrequency (same UPS.Flow collection), read together below.
  data.power.output_frequency_nominal = NAN;
  data.power.apparent_power_nominal = NAN;

  HidReport config_frequency_report;
  if (read_hid_report(CONFIG_FREQUENCY_REPORT_ID, config_frequency_report)) {
    parse_config_flow_report(config_frequency_report, data);
  }
}

void EatonProtocol::parse_config_flow_report(const HidReport &report, UpsData &data) {
  if (report.data.size() < 4) {
    ESP_LOGW(EATON_TAG, "Config flow report too short: %zu bytes", report.data.size());
    return;
  }

  // Path: UPS.Flow.[4].ConfigApparentPower, Type: Feature, ReportID: 0x0D, Bytes 1-2 (16-bit LE)
  uint16_t apparent_power_raw = report.data[1] | (report.data[2] << 8);
  data.power.apparent_power_nominal = static_cast<float>(apparent_power_raw);

  // Path: UPS.Flow.[4].ConfigFrequency, Type: Feature, ReportID: 0x0D, Byte 3
  // Nominal frequency of the output flow, not a measured input frequency.
  uint8_t freq_raw = report.data[3];
  data.power.output_frequency_nominal = static_cast<float>(freq_raw);

  ESP_LOGD(EATON_TAG, "Apparent power nominal: %.0fVA (raw: 0x%04X = %u)",
           data.power.apparent_power_nominal, apparent_power_raw, apparent_power_raw);
  ESP_LOGD(EATON_TAG, "Output frequency nominal: %.1fHz (raw: 0x%02X = %d)",
           data.power.output_frequency_nominal, freq_raw, freq_raw);
}
/*
void EatonProtocol::parse_manufacturing_date_report(const HidReport &report, UpsData &data) {
  if (report.data.size() < 4) {
    ESP_LOGD(EATON_TAG, "Manufacturing date report 0x%02X too short: %zu bytes", report.report_id, report.data.size());
    return;
  }

  // Try different Eaton manufacturing date formats
  // Format 1: Similar to APC - 16-bit date value (could be at different offsets)
  for (size_t offset = 1; offset <= report.data.size() - 2; offset++) {
    uint16_t date_raw = report.data[offset] | (report.data[offset + 1] << 8);
    if (date_raw > 0x0100 && date_raw < 0xFFFF) { // Reasonable date range
      // Try to decode as packed date (MMYY or YYMM format)
      uint8_t byte1 = date_raw & 0xFF;
      uint8_t byte2 = (date_raw >> 8) & 0xFF;

      // Try MMYY format (month/year)
      if (byte1 >= 1 && byte1 <= 12 && byte2 >= 0 && byte2 <= 99) {
        int year = 2000 + byte2; // Assume 2000s
        int month = byte1;
        char date_str[16];
        snprintf(date_str, sizeof(date_str), "%04d/%02d", year, month);

        data.battery.mfr_date = std::string(date_str);
        ESP_LOGI(EATON_TAG, "Eaton Battery manufacturing date: %s (raw: 0x%04X from report 0x%02X)",
                 data.battery.mfr_date.c_str(), date_raw, report.report_id);
        return;
      }

      // Try YYMM format (year/month)
      if (byte2 >= 1 && byte2 <= 12 && byte1 >= 0 && byte1 <= 99) {
        int year = 2000 + byte1; // Assume 2000s
        int month = byte2;
        char date_str[16];
        snprintf(date_str, sizeof(date_str), "%04d/%02d", year, month);

        data.battery.mfr_date = std::string(date_str);
        ESP_LOGI(EATON_TAG, "Eaton Battery manufacturing date: %s (raw: 0x%04X from report 0x%02X)",
                 data.battery.mfr_date.c_str(), date_raw, report.report_id);
        return;
      }
    }
  }

  ESP_LOGD(EATON_TAG, "Could not decode manufacturing date from report 0x%02X (%zu bytes)",
           report.report_id, report.data.size());
}
            */
/*
bool EatonProtocol::read_timer_data(UpsData &data) {
  ESP_LOGD(EATON_TAG, "Reading Eaton timer countdown data");

  HidReport delay_shutdown_report;
  HidReport delay_start_report;
  bool success = false;

  // Read delay shutdown report (timer countdown data)
  if (read_hid_report(DELAY_SHUTDOWN_REPORT_ID, delay_shutdown_report)) {
    // Parse the delay configuration (this updates data.config.delay_shutdown)
    parse_delay_shutdown_report(delay_shutdown_report, data);

    // For Eaton, follow NUT behavior: timer shows negative of delay configuration during normal operation
    // From CP_NUT_debug.md: ups.delay.shutdown: 60, ups.timer.shutdown: -60 (normal operation)
    // During actual shutdown, the timer would show positive countdown values

    // In normal operation, Eaton timers should be negative of the configured delay
    if (data.config.delay_shutdown > 0) {
      // Normal operation - timer is inactive, show negative of configuration value
      data.test.timer_shutdown = -data.config.delay_shutdown;
      ESP_LOGV(EATON_TAG, "Timer shutdown inactive: %d (config: %d)",
               data.test.timer_shutdown, data.config.delay_shutdown);
    } else {
      // Use default if no configuration available
      //data.test.timer_shutdown = -defaults::EATON_SHUTDOWN_DELAY_SEC;
      ESP_LOGV(EATON_TAG, "Timer shutdown inactive (default): %d", data.test.timer_shutdown);
    }

    // TODO: During actual UPS shutdown, we would need to detect the active countdown state
    // This would require monitoring for changing values or specific status indicators
    // For now, we follow NUT's normal operation behavior

    success = true;
  }

  // Read delay start report (timer countdown data)
  if (read_hid_report(DELAY_START_REPORT_ID, delay_start_report)) {
    // Parse the delay configuration (this updates data.config.delay_start)
    parse_delay_start_report(delay_start_report, data);

    // Follow same pattern as shutdown timer
    if (data.config.delay_start > 0) {
      // Normal operation - timer is inactive, show negative of configuration value
      data.test.timer_start = -data.config.delay_start;
      ESP_LOGV(EATON_TAG, "Timer start inactive: %d (config: %d)",
               data.test.timer_start, data.config.delay_start);
    } else {
      // Use default if no configuration available
      //data.test.timer_start = -defaults::EATON_STARTUP_DELAY_SEC;
      ESP_LOGV(EATON_TAG, "Timer start inactive (default): %d", data.test.timer_start);
    }
    success = true;
  }

  // Eaton typically doesn't have a separate reboot timer, use shutdown timer
  data.test.timer_reboot = data.test.timer_shutdown;

  if (success) {
    ESP_LOGD(EATON_TAG, "Eaton timer data updated - shutdown: %d, start: %d, reboot: %d",
             data.test.timer_shutdown, data.test.timer_start, data.test.timer_reboot);
  }

  return success;
}
*/

// Delay configuration methods
bool EatonProtocol::set_shutdown_delay(int seconds) {
  ESP_LOGI(EATON_TAG, "Setting shutdown delay to %d seconds", seconds);

  // Validate range (0-600 seconds = 0-10 minutes), but allow -1 to disable
  if (seconds < -1 || seconds > 600) {
    ESP_LOGW(EATON_TAG, "Shutdown delay %d seconds out of range (-1 to 600)", seconds);
    return false;
  }

  // Check if device supports SET_REPORT operations
  if (!parent_->is_connected()) {
    ESP_LOGW(EATON_TAG, "Cannot set shutdown delay - device not connected");
    return false;
  }

  // Prepare HID SET_REPORT data for shutdown delay
  // Format: Report ID 0x15, 4 bytes little-endian seconds value
  /*uint8_t delay_data[4];
  delay_data[0] = seconds & 0xFF;           // Low byte
  delay_data[1] = (seconds >> 8) & 0xFF;    // High byte
  delay_data[2] = (seconds >> 16) & 0xFF;    // High byte
  delay_data[3] = (seconds >> 24) & 0xFF;    // High byte
*/
  uint8_t delay_data[5] = {
    DELAY_SHUTDOWN_REPORT_ID,
    seconds & 0xFF,
    (seconds >> 8) & 0xFF,
    (seconds >> 16) & 0xFF,
    (seconds >> 24) & 0xFF
  };
/*
  // Restore default FIXME
  uint8_t delay_data[5] = {
    DELAY_SHUTDOWN_REPORT_ID,
    0xFF,
    0xFF,
    0xFF,
    0xFF
  };
*/
  ESP_LOGD(EATON_TAG, "Writing shutdown delay: Report 0x%02X, Value: %d (0x%02X 0x%02X 0x%02X 0x%02X)",
           DELAY_SHUTDOWN_REPORT_ID, seconds, delay_data[1], delay_data[2], delay_data[3], delay_data[4]);

  // Attempt SET_REPORT via control transfer (works even on INPUT-ONLY devices sometimes)
  esp_err_t ret = parent_->hid_set_report(HID_REPORT_TYPE_FEATURE, DELAY_SHUTDOWN_REPORT_ID,
                                         delay_data, sizeof(delay_data), parent_->get_protocol_timeout());

  if (ret == ESP_OK) {
    ESP_LOGI(EATON_TAG, "Shutdown delay set successfully to %d seconds", seconds);
    return true;
  } else if (ret == ESP_ERR_NOT_SUPPORTED) {
    ESP_LOGW(EATON_TAG, "Device does not support delay configuration (INPUT-ONLY device)");
    return false;
  } else {
    ESP_LOGW(EATON_TAG, "Failed to set shutdown delay: %s", esp_err_to_name(ret));
    return false;
  }
}

bool EatonProtocol::set_start_delay(int seconds) {
  ESP_LOGI(EATON_TAG, "Setting start delay to %d seconds", seconds);

  // Validate range (0-600 seconds = 0-10 minutes), but allow -1 to disable
  if (seconds < -1 || seconds > 600) {
    ESP_LOGW(EATON_TAG, "Start delay %d seconds out of range (-1 to 600)", seconds);
    return false;
  }

  // Check if device supports SET_REPORT operations
  if (!parent_->is_connected()) {
    ESP_LOGW(EATON_TAG, "Cannot set start delay - device not connected");
    return false;
  }

  // Format: Report ID 0x0a, 4 bytes little-endian seconds value (wie set_shutdown_delay())
  uint8_t delay_data[5] = {
    DELAY_START_REPORT_ID,
    static_cast<uint8_t>(seconds & 0xFF),
    static_cast<uint8_t>((seconds >> 8) & 0xFF),
    static_cast<uint8_t>((seconds >> 16) & 0xFF),
    static_cast<uint8_t>((seconds >> 24) & 0xFF)
  };

  ESP_LOGD(EATON_TAG, "Writing start delay: Report 0x%02X, Value: %d (0x%02X 0x%02X 0x%02X 0x%02X)",
           DELAY_START_REPORT_ID, seconds, delay_data[1], delay_data[2], delay_data[3], delay_data[4]);

  // Attempt SET_REPORT via control transfer
  esp_err_t ret = parent_->hid_set_report(HID_REPORT_TYPE_FEATURE, DELAY_START_REPORT_ID,
                                         delay_data, sizeof(delay_data), parent_->get_protocol_timeout());

  if (ret == ESP_OK) {
    ESP_LOGI(EATON_TAG, "Start delay set successfully to %d seconds", seconds);
    return true;
  } else if (ret == ESP_ERR_NOT_SUPPORTED) {
    ESP_LOGW(EATON_TAG, "Device does not support delay configuration (INPUT-ONLY device)");
    return false;
  } else {
    ESP_LOGW(EATON_TAG, "Failed to set start delay: %s", esp_err_to_name(ret));
    return false;
  }
}

// shutdown.return (06-02): liest 0x09/0x0A als Rohwert, unabhaengig von
// read_data()'s Lesezyklus -- shutdown_return()/shutdown_return_cancel()
// brauchen den Stand *nach* ihrem eigenen Schreibzugriff, nicht erst beim
// naechsten Poll (R7). Liefert nur true, wenn BEIDE Reports gelesen werden
// konnten -- ein halber Readback waere fuer die Sperrlogik (D-05) unbrauchbar.
bool EatonProtocol::read_delay_countdowns(int32_t &shutdown_s, int32_t &start_s) {
  HidReport shutdown_report;
  HidReport start_report;

  if (!read_hid_report(DELAY_SHUTDOWN_REPORT_ID, shutdown_report) || shutdown_report.data.size() < 5) {
    ESP_LOGW(EATON_TAG, "read_delay_countdowns: DelayBeforeShutdown 0x09 nicht lesbar");
    return false;
  }
  if (!read_hid_report(DELAY_START_REPORT_ID, start_report) || start_report.data.size() < 5) {
    ESP_LOGW(EATON_TAG, "read_delay_countdowns: DelayBeforeStartup 0x0A nicht lesbar");
    return false;
  }

  shutdown_s = static_cast<int32_t>(shutdown_report.data[1] | (shutdown_report.data[2] << 8) |
                                     (shutdown_report.data[3] << 16) | (shutdown_report.data[4] << 24));
  start_s = static_cast<int32_t>(start_report.data[1] | (start_report.data[2] << 8) |
                                  (start_report.data[3] << 16) | (start_report.data[4] << 24));
  return true;
}

bool EatonProtocol::set_reboot_delay(int seconds) {
  ESP_LOGI(EATON_TAG, "Setting reboot delay to %d seconds", seconds);

  // Eaton typically uses shutdown delay for reboot timing
  // But some models may have a separate reboot delay report
  // For now, we'll set both shutdown and start delays for reboot

  bool shutdown_ok = set_shutdown_delay(seconds);
  bool start_ok = set_start_delay(seconds);

  if (shutdown_ok && start_ok) {
    ESP_LOGI(EATON_TAG, "Reboot delay set successfully to %d seconds", seconds);
    return true;
  } else {
    ESP_LOGW(EATON_TAG, "Failed to set reboot delay completely");
    return false;
  }
}


}  // namespace ups_hid
}  // namespace esphome

// Protocol Factory Self-Registration
#include "protocol_factory.h"

namespace esphome {
namespace ups_hid {



// Creator function for Eaton protocol
std::unique_ptr<UpsProtocolBase> create_eaton_protocol(UpsHidComponent *parent) {
  return std::make_unique<EatonProtocol>(parent);
}

}  // namespace ups_hid
}  // namespace esphome

// Register Eaton protocol for vendor ID 0x0463
//
// Uses the shared macro rather than a hand-written registrar. The macro's
// constructor does not log: it runs during static initialization, before
// App.setup() constructs the Logger, and esp_log_printf_() (core/log.cpp)
// only null-checks logger::global_logger under ESPHOME_DEBUG - which release
// builds do not define. A log call here dereferences null and resets the
// device before the logger or the network are up, so the failure is invisible
// over the API and ends in an OTA rollback to the previous slot.
//
// Name and description match register_builtin_protocols() so that the
// duplicate suppression in register_protocol_for_vendor() keeps a single entry.
REGISTER_UPS_PROTOCOL_FOR_VENDOR(0x0463, eaton_hid_protocol, esphome::ups_hid::create_eaton_protocol, "Eaton HID Protocol", "Eaton HID protocol with comprehensive sensor support and test functionality", 100);
