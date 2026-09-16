#pragma once

#include <cstdint>

namespace esphome {
namespace ups_hid {

// ==================== Timing Constants ====================
namespace timing {
    static constexpr uint32_t USB_INITIALIZATION_DELAY_MS = 100;
    static constexpr uint32_t REPORT_RETRY_DELAY_MS = 50;
    static constexpr uint32_t REPORT_DISCOVERY_DELAY_MS = 5;
    static constexpr uint32_t EXTENDED_DISCOVERY_DELAY_MS = 10;
    static constexpr uint32_t PROTOCOL_DETECTION_DELAY_MS = 100;
    
    static constexpr uint32_t MIN_PROTOCOL_TIMEOUT_MS = 5000;      // 5 seconds
    static constexpr uint32_t MAX_PROTOCOL_TIMEOUT_MS = 300000;    // 5 minutes
    static constexpr uint32_t DEFAULT_HID_TIMEOUT_MS = 1000;       // 1 second
    
    static constexpr uint32_t ERROR_RATE_LIMIT_WINDOW_MS = 5000;   // 5 seconds
    static constexpr uint32_t MAX_ERRORS_PER_WINDOW = 3;
    
    // USB operation timeouts
    static constexpr uint32_t USB_CONTROL_TRANSFER_TIMEOUT_MS = 1000;  // 1 second
    static constexpr uint32_t USB_SEMAPHORE_TIMEOUT_MS = 1000;         // 1 second  
    static constexpr uint32_t USB_CLIENT_EVENT_TIMEOUT_MS = 100;       // 100ms for event polling

    // Zeitbudget eines einzelnen Durchlaufs auf dem Loop-Task.
    //
    // Der Loop-Task ist beim Task-Watchdog angemeldet (esphome/components/esp32/hal.cpp:
    // esp_task_wdt_add(nullptr)), der Watchdog steht auf 5 s mit CONFIG_ESP_TASK_WDT_
    // PANIC=y, und waehrend eines update() fuettert ihn niemand: Application::setup()
    // und der Loop rufen feed_wdt() *zwischen* den Komponenten, nicht in ihnen
    // (core/application.cpp:77,98). Eine Watchdog-Panik ist ausserdem kein
    // App.safe_reboot() -- sie geht an der Selbstbegrenzung der Erholungsstufe 4 vorbei
    // und zaehlt in keinem Budget. Genau das ist die Bootschleife, gegen die diese
    // Firmware gebaut ist.
    //
    // 2500 ms sind die Haelfte des Fensters. Die andere Haelfte ist Luft fuer alles, was
    // im selben Durchlauf noch passiert (die uebrigen Komponenten des Loops, der
    // NUT-Server, die API) und fuer den einen Transfer, der die Grenze gerade
    // ueberschreitet, wenn sie geprueft wird.
    static constexpr uint32_t LOOP_BUDGET_MS = 2500;

    // So alt darf der zwischengespeicherte Stand von usb_host_lib_info() hoechstens
    // sein, bevor device_count() ehrlich "unbekannt" (-1) meldet.
    //
    // Der usb_client_task frischt ihn in jedem Durchlauf auf, also rund alle 110 ms.
    // Braucht er dafuer laenger als das Vielfache hier, haengt er selbst -- und genau
    // das ist eine Aussage, die nach aussen gehoert: ein veralteter Zahlenwert saehe aus
    // wie eine Messung, "unbekannt" sieht aus wie der Ausfall, der es ist.
    static constexpr uint32_t DEVICE_COUNT_MAX_AGE_MS = 5000;
}

// ==================== Erholung nach einem USB-Ausfall ====================
namespace recovery {
    // Stufe 1 (Protokoll gezielt neu erkennen) laeuft an, wenn so viele Poll-Intervalle
    // ohne einen erfolgreichen Lesezyklus vergangen sind. Bei update_interval: 10s sind
    // das die 30 s aus docs/hid-robustheit.md, Abschnitt 5.
    static constexpr uint32_t STAGE1_TRIGGER_INTERVALS = 3;

    // Stufe 2 (Geraet schliessen und neu oeffnen) laeuft an, wenn so viele
    // Poll-Intervalle ohne einen erfolgreichen Lesezyklus vergangen sind. Bei
    // update_interval: 10s sind das die 90 s aus docs/hid-robustheit.md, Abschnitt 5.
    static constexpr uint32_t STAGE2_TRIGGER_INTERVALS = 9;

    // So lange wartet Stufe 2 im usb_client_task auf inflight_control() == 0, bevor sie
    // ohne Erfolg zurueckkehrt.
    //
    // Untergrenze: der laengste Transfer, der noch regulaer unterwegs sein darf. Das ist
    // der Lesepfad mit protocol_timeout (konfiguriert 15 s, base_ups.yaml:13); mit einer
    // kuerzeren Frist erklaerte die Stufe einen bloss langsamen Bus fuer verkeilt.
    // Obergrenze: die Frist muss ablaufen, solange die Erholung noch Sinn hat -- 20 s
    // sind zwei Poll-Intervalle, danach eskaliert die Leiter auf Stufe 3.
    //
    // Ohne Frist waere die Stufe nicht bloss langsam, sondern tot: heruntergezaehlt wird
    // inflight_control_ ausschliesslich vom Completion-Callback, und genau der bleibt
    // bei einem haengenden EP0-Transfer aus.
    static constexpr uint32_t STAGE2_INFLIGHT_WAIT_MS = 20000;

    // So lange wartet Stufe 1 an ihren beiden Toren (Eintritt in
    // maybe_start_protocol_redetect(), Fortsetzung in redetect_protocol_slice()) auf
    // inflight_control() == 0, bevor sie trotz eines noch haengenden Transfers anlaeuft
    // bzw. weiterlaeuft.
    //
    // Ausfall 2026-08-29 (D-V2): 367 Stichproben, streng monoton 4 auf 371, kein
    // einziger Rueckgang -- diese Vorbedingung ist bei verkeiltem EP0 per Software
    // unerfuellbar (siehe Stufe 2 oben), und Stufe 1 lief in 65 Minuten null Mal. Anders
    // als Stufe 2 schliesst Stufe 1 aber kein Geraet: sie baut nur ein Protokollobjekt
    // neu auf und kann den Close-Assert (assert(num_ctrl_xfers_inflight == 0),
    // usbh.c:1058) also gar nicht ausloesen. Die Vorbedingung ist fuer sie fachlich
    // keine -- sie bekommt trotzdem eine Frist statt eines ersatzlosen Wegfalls, weil
    // D-V2 das ausdruecklich verlangt.
    //
    // Wert bewusst gleich STAGE2_INFLIGHT_WAIT_MS: dieselbe Untergrenze gilt (der
    // laengste noch regulaer unterwegs seiende Transfer, der Lesepfad mit
    // protocol_timeout, konfiguriert 15 s), und Gleichheit ist der pruefbare Zustand --
    // die Invariante "jede Stufe, die auf eine Transportbedingung wartet, hat eine
    // Frist" laesst sich an zwei gleichen Zahlen leichter als eingehalten erkennen als
    // an zwei verschiedenen. Mit dem Ausloeser bei STAGE1_TRIGGER_INTERVALS (3
    // Poll-Intervalle) laeuft Stufe 1 damit rund 50 s nach Beginn der Serie an --
    // weiterhin vor Stufe 2 bei 9 Intervallen.
    static constexpr uint32_t STAGE1_INFLIGHT_WAIT_MS = 20000;

    // Stufe 3 (Root-Port stromlos schalten) laeuft an, wenn so viele Poll-Intervalle
    // ohne einen erfolgreichen Lesezyklus vergangen sind. Bei update_interval: 10s sind
    // das 150 s.
    //
    // Der zeitbasierte Ausloeser ist nicht bloss eine zweite Meinung neben "Stufe 2 hat
    // ihre Anlaeufe verbraucht": bleibt der usb_client_task wirklich verkeilt, nimmt
    // Stufe 2 gar keinen Auftrag mehr an, verbucht damit auch keinen Anlauf, und ein
    // Ausloeser, der auf ihre Anlaeufe wartet, wartet fuer immer. Die kaputte Vorstufe
    // wuerde genau die Stufe blockieren, die den Schaden beheben soll.
    static constexpr uint32_t STAGE3_TRIGGER_INTERVALS = 15;

    // Frist auf USB_HOST_LIB_EVENT_FLAGS_ALL_FREE nach dem Abschalten (Schritt 6/7).
    // Laeuft sie ab, wird *nicht* erneut abgeschaltet und *nicht* deinstalliert: dann
    // hat der Client das Geraet nicht geschlossen, es kommt nie zur Port-Recovery
    // (hcd_dwc.c:1553-1555), der Port bliebe stumm und stromlos. Das ist der leise
    // Fehlausgang, und dagegen hilft nur der Neustart.
    static constexpr uint32_t PORT_POWER_ALL_FREE_MS = 2000;

    // Taktung der Zustandsmaschine waehrend eines Zyklus: so lange wartet der
    // usb_lib_task hoechstens auf ein Ereignis, bevor er seine Fristen nachrechnet.
    // Ausserhalb eines Zyklus bleibt es bei portMAX_DELAY.
    static constexpr uint32_t PORT_POWER_POLL_MS = 100;

    // Frist fuer das Wiedereinschalten (Schritt 8): die Abfolge nennt "~10 x 100 ms".
    //
    // Gerechnet wird sie in Wanduhrzeit und *nicht* in Schleifenrunden. Eine Runde des
    // usb_lib_task dauert nur dann rund PORT_POWER_POLL_MS, wenn wirklich nichts
    // passiert; liegt ein Ereignis an oder kehrt handle_events() mit einem Fehler
    // zurueck, kommt sie sofort wieder. Ein Rundenzaehler waere dann in Mikrosekunden
    // verbraucht, das Einschalten haette faktisch einen einzigen Anlauf gehabt, und der
    // Ausgang waere ein Geraeteneustart -- genau der stille Fehlausgang, gegen den
    // Schritt 8 gebaut ist.
    static constexpr uint32_t PORT_POWER_ON_RETRY_MS = 1000;

    // Frist auf die Neu-Enumeration nach dem Einschalten (Schritt 10). Espressifs
    // eigener Ablauf erwartet das Geraet binnen ~3 s zurueck; der Rest ist Luft fuer
    // Debounce (CONFIG_USB_HOST_DEBOUNCE_DELAY_MS) und die Enumeration selbst.
    static constexpr uint32_t PORT_POWER_NEW_DEV_MS = 10000;

    // Notbremse der Komponente: so lange darf der Transport hoechstens PENDING melden.
    // Die Summe aller Phasenfristen ist rund 13 s; laeuft es laenger, antwortet der
    // usb_lib_task nicht mehr, und dann muss die Komponente ihre Buchfuehrung selbst
    // freigeben, statt mit ihm zu haengen.
    static constexpr uint32_t PORT_POWER_TOTAL_LIMIT_MS = 30000;

    // ==== Stufe 4: selbstbegrenzter Geraeteneustart ====

    // Zeitbasierter Ausloeser der Stufe 4: 30 min ohne einen erfolgreichen Lesezyklus
    // (docs/hid-robustheit.md, Abschnitt 5, "Stufe 4").
    //
    // Gerechnet wird in Wanduhrzeit und nicht in Poll-Intervallen. Die Stufen 1 bis 3
    // zaehlen Intervalle, weil ihre Fristen ohnehin an das Pollen gebunden sind; hier
    // waere das falsch: die Frist begruendet einen *Neustart*, und 180 Intervalle sind
    // je nach update_interval alles zwischen 15 min und drei Stunden. Die Zyklenzahl
    // steht trotzdem als zweite Bedingung daneben -- sie deckt den Fall ab, dass seit
    // dem Booten ueberhaupt noch nie gelesen wurde, in dem ein "Alter" nicht existiert.
    static constexpr uint32_t STAGE4_TRIGGER_MS = 1800000;
    static constexpr uint32_t STAGE4_TRIGGER_INTERVALS = 4;

    // Selbstbegrenzung der automatischen Neustarts. Ohne sie ist die ganze Leiter nicht
    // einschaltbar: die Sperrfristen der Stufen und ihre max_attempts liegen im RAM, und
    // genau das Ereignis, das sie begrenzen sollen, loescht den RAM. Bleibt der Ausfall
    // bestehen, ergaebe das eine Bootschleife mit rund drei Minuten Periode.
    //
    // Die Zahlen stammen aus docs/hid-robustheit.md, Abschnitt 5, "Stufe 4", und beide
    // Richtungen sind belegt: der Vorfall vom 2026-08-23 wurde erst vom *zweiten*
    // Neustart behoben -- einer genuegt also nicht --, und drei in Folge sind eine
    // Bootschleife.
    static constexpr uint32_t REBOOT_MAX_CONSECUTIVE = 2;   // je Ausfall, bis zum naechsten Erfolg
    static constexpr uint32_t REBOOT_MIN_SPACING_MS = 600000;   // 10 min Abstand
    static constexpr uint32_t REBOOT_MAX_PER_WINDOW = 3;    // im gleitenden Fenster
    static constexpr uint32_t REBOOT_WINDOW_MS = 86400000;  // 24 h

    // Letzter Rueckfall der Stufenaufsicht: so lange darf eine Stufe hoechstens laufen,
    // bevor sie unabhaengig von jedem stufenspezifischen Grund abgebrochen wird.
    //
    // Er ist bewusst grosszuegig, weil er nicht die erste Verteidigung ist, sondern die
    // letzte: die stufenspezifischen Pruefungen greifen in Sekunden, dieser Deckel faengt
    // nur ab, woran niemand gedacht hat. Er muss den laengsten regulaeren Durchlauf
    // ueberdauern -- Stufe 1 sind acht Scheiben zu je einem Poll --, deshalb rechnet der
    // Aufrufer zusaetzlich gegen das tatsaechliche update_interval.
    static constexpr uint32_t STAGE_RUNTIME_LIMIT_MS = 600000;
}

// ==================== Letzter Fehlergrund einer Erholungsstufe (DIAG-02) ====================
//
// abandon_recovery_stage() fuehrt den Grund eines Abbruchs heute schon als Freitext fuer
// den Sensor "last_recovery" -- ausfuehrlich, aber nicht maschinell auswertbar und ohne
// Garantie, dass sich der Wortlaut nie aendert. Dieses Enum ist der zusaetzliche,
// maschinenlesbare Kanal daneben (D-11): jeder Wert ist aus einem tatsaechlich
// vorhandenen Freitextgrund abgeleitet, keiner ist erfunden.
//
// Die kurzen Marken, die die freie Funktion darunter liefert, werden Teil der HA-Historie
// (text_sensor "last_recovery_reason") und duerfen deshalb spaeter nicht mehr umbenannt
// werden -- eine Umbenennung sprengte jede bestehende Automatisierung, die sich auf den
// Wortlaut stuetzt.
enum class RecoveryFailureReason : uint8_t {
    NONE = 0,                    // noch kein Abbruch, seit dem Boot oder seit recovery_reset()
    TRANSPORT_DISCONNECTED,      // "Transport meldet getrennt, es kommt keine Scheibe mehr"
    NO_TRANSPORT,                // "kein Transport mehr, der den Zyklus beantworten koennte" / "kein Transport mehr"
    TIME_BUDGET_EXCEEDED,        // "Zeitdeckel ueberschritten, die Stufe kommt nicht zum Ende"
    CLIENT_TASK_UNRESPONSIVE,    // "der usb_client_task antwortet nicht"
    LIB_TASK_UNRESPONSIVE,       // "der usb_lib_task antwortet nicht" -- nur im geschuetzten Stufe-3-Bereich erreichbar
};

// Kurze, stabile Marke je Fehlergrund fuer die HA-Entity. NONE faellt bewusst auf denselben
// default-Zweig wie ein (bei einem enum class ueber uint8_t technisch nicht ausschliessbarer)
// unbekannter Rohwert -- "kein Abbruch" und "kein bekannter Grund" sind fuer die Entity
// ohnehin dieselbe Aussage: nichts zu melden.
constexpr const char *recovery_failure_reason_token(RecoveryFailureReason grund) {
    switch (grund) {
        case RecoveryFailureReason::TRANSPORT_DISCONNECTED: return "transport_disconnected";
        case RecoveryFailureReason::NO_TRANSPORT: return "no_transport";
        case RecoveryFailureReason::TIME_BUDGET_EXCEEDED: return "time_budget";
        case RecoveryFailureReason::CLIENT_TASK_UNRESPONSIVE: return "client_task_stuck";
        case RecoveryFailureReason::LIB_TASK_UNRESPONSIVE: return "lib_task_stuck";
        case RecoveryFailureReason::NONE:
        default:
            return "none";
    }
}

// ==================== Protocol Limits ====================
namespace limits {
    static constexpr uint32_t MAX_CONSECUTIVE_FAILURES = 5;
    static constexpr uint32_t MAX_PROTOCOL_DETECTION_ATTEMPTS = 3;
    static constexpr uint32_t MAX_DISCOVERY_ATTEMPTS = 3;
    static constexpr uint32_t MAX_EXTENDED_DISCOVERY_ATTEMPTS = 10;
    
    static constexpr size_t MAX_HID_REPORT_SIZE = 64;
    static constexpr size_t MIN_HID_REPORT_SIZE = 8;
    static constexpr size_t USB_STRING_DESCRIPTOR_MAX_LENGTH = 256;
}

// ==================== Battery Constants ====================
namespace battery {
    static constexpr float LOW_THRESHOLD_PERCENT = 10.0f;
    static constexpr float MAX_LEVEL_PERCENT = 100.0f;
    static constexpr float VOLTAGE_SCALE_FACTOR = 10.0f;
    static constexpr float ALTERNATIVE_PERCENTAGE_SCALE = 200.0f;
}

// ==================== Voltage Constants ====================
namespace voltage {
    static constexpr float MIN_VALID_VOLTAGE = 80.0f;
    static constexpr float MAX_VALID_VOLTAGE = 300.0f;
    static constexpr float EUROPEAN_STANDARD_VOLTAGE = 230.0f;
    static constexpr float AMERICAN_STANDARD_VOLTAGE = 120.0f;
}

// ==================== Default Timer Values ====================
namespace defaults {
    static constexpr int CYBERPOWER_SHUTDOWN_DELAY_SEC = 60;
    static constexpr int CYBERPOWER_STARTUP_DELAY_SEC = 120;
    // EATON_SHUTDOWN_DELAY_SEC/EATON_STARTUP_DELAY_SEC (20/30) sind entfallen
    // (06-02, F-06/D-03): sie waren NUT-Treibervorgaben, keine Geraetewerte,
    // und ersetzten den Rohwert -1 ("kein Countdown") unsichtbar durch einen
    // erfundenen Schein-Countdown. protocol_eaton.cpp liefert seither den
    // Rohwert mit Gueltigkeitsmarke (ConfigData::delay_shutdown_valid/
    // delay_start_valid); die ESP-lokalen Sollwerte fuer shutdown_return()
    // stehen in shutdown_return_vorgaben (shutdown_return.h).
    static constexpr int REBOOT_TIMER_DEFAULT = -10;
    static constexpr uint16_t AUTO_DETECT_VENDOR_ID = 0;
    static constexpr uint16_t AUTO_DETECT_PRODUCT_ID = 0;
}

// ==================== Status Strings ====================
namespace status {
    static constexpr const char* ONLINE = "Online";
    static constexpr const char* ON_BATTERY = "On Battery";
    static constexpr const char* UNKNOWN = "Unknown";
    static constexpr const char* CONNECTED = "Connected";
    static constexpr const char* DISCONNECTED = "Disconnected";
    static constexpr const char* DETECTION_PENDING = "Detection pending";
    static constexpr const char* NONE = "None";
    static constexpr const char* YES = "YES";
    static constexpr const char* NO = "NO";
}

// ==================== Battery Status Strings ====================
namespace battery_status {
    static constexpr const char* CHARGING = "Charging";
    static constexpr const char* DISCHARGING = "Discharging";
    static constexpr const char* FULLY_CHARGED = "Fully Charged";
    static constexpr const char* NOT_CHARGING = "Not Charging";
    static constexpr const char* NORMAL = "Normal";
    static constexpr const char* FULL = "Full";
    static constexpr const char* GOOD = "Good";
    static constexpr const char* LOW = "Low";
    static constexpr const char* CRITICAL = "Critical";
    static constexpr const char* NOT_PRESENT = "Not Present";
    static constexpr const char* FAULT = "Fault";
    static constexpr const char* UNKNOWN = "Unknown";
    
    // Battery status suffixes (append to base status)
    static constexpr const char* TIME_LIMIT_EXPIRED_SUFFIX = " - Time Limit Expired";
    static constexpr const char* REPLACE_BATTERY_SUFFIX = " - Replace Battery";
    static constexpr const char* INTERNAL_FAILURE_SUFFIX = " - Internal Failure";
    static constexpr const char* CHECK_BATTERY_SUFFIX = " - Check Battery";
    static constexpr const char* SHUTDOWN_IMMINENT_SUFFIX = " - Shutdown Imminent";
    static constexpr const char* FAULT_SUFFIX = " - Fault";
}

// ==================== Battery Chemistry Types ====================
namespace battery_chemistry {
    static constexpr const char* ALKALINE = "Alkaline";          // Chemistry code 1
    static constexpr const char* NICD = "NiCd";                  // Chemistry code 2
    static constexpr const char* NIMH = "NiMH";                  // Chemistry code 3
    static constexpr const char* LEAD_ACID = "PbAcid";           // Chemistry code 4 (NUT standard)
    static constexpr const char* LITHIUM_ION = "LiIon";         // Chemistry code 5
    static constexpr const char* LITHIUM_POLYMER = "LiPoly";    // Chemistry code 6
    static constexpr const char* UNKNOWN = battery_status::UNKNOWN;
    
    // Common HID report ID for battery chemistry (used by both APC and CyberPower)
    static constexpr uint8_t REPORT_ID = 0x03;
    
    // Chemistry ID constants (HID standard values)
    static constexpr uint8_t ID_ALKALINE = 1;
    static constexpr uint8_t ID_NICD = 2;
    static constexpr uint8_t ID_NIMH = 3;
    static constexpr uint8_t ID_LEAD_ACID = 4;
    static constexpr uint8_t ID_LITHIUM_ION = 5;
    static constexpr uint8_t ID_LITHIUM_POLYMER = 6;
    
    // Helper function to convert chemistry ID to string
    inline const char* id_to_string(uint8_t chemistry_id) {
        switch (chemistry_id) {
            case ID_ALKALINE: return ALKALINE;
            case ID_NICD: return NICD;
            case ID_NIMH: return NIMH;
            case ID_LEAD_ACID: return LEAD_ACID;
            case ID_LITHIUM_ION: return LITHIUM_ION;
            case ID_LITHIUM_POLYMER: return LITHIUM_POLYMER;
            default: return UNKNOWN;
        }
    }
}

// ==================== Beeper Actions ====================
namespace beeper {
    static constexpr const char* ACTION_ENABLE = "enable";
    static constexpr const char* ACTION_DISABLE = "disable";
    static constexpr const char* ACTION_MUTE = "mute";
    static constexpr const char* ACTION_TEST = "test";
    
    // Beeper control values
    static constexpr uint8_t CONTROL_DISABLE = 0x01;
    static constexpr uint8_t CONTROL_ENABLE = 0x02;
    static constexpr uint8_t CONTROL_MUTE = 0x03;
}

// ==================== Power Cycle Actions (shutdown.return, R1/R6) ====================
namespace power {
    static constexpr const char* ACTION_SHUTDOWN_RETURN = "shutdown_return";
    static constexpr const char* ACTION_CANCEL = "cancel";
}

// ==================== Test Actions ====================
namespace test {
    static constexpr const char* ACTION_BATTERY_QUICK = "battery_quick";
    static constexpr const char* ACTION_BATTERY_DEEP = "battery_deep";
    static constexpr const char* ACTION_BATTERY_STOP = "battery_stop";
    static constexpr const char* ACTION_UPS_TEST = "ups_test";
    static constexpr const char* ACTION_UPS_STOP = "ups_stop";
    
    // Test command values
    static constexpr uint8_t COMMAND_QUICK = 1;
    static constexpr uint8_t COMMAND_DEEP = 2;
    static constexpr uint8_t COMMAND_ABORT = 3;
    
    // Test result status strings (shared by APC and CyberPower)
    static constexpr const char* RESULT_DONE_PASSED = "Done and passed";
    static constexpr const char* RESULT_DONE_WARNING = "Done and warning";
    static constexpr const char* RESULT_DONE_ERROR = "Done and error";
    static constexpr const char* RESULT_ABORTED = "Aborted";
    static constexpr const char* RESULT_IN_PROGRESS = "In progress";
    static constexpr const char* RESULT_NO_TEST = "No test initiated";
    static constexpr const char* RESULT_SCHEDULED = "Test scheduled";
    static constexpr const char* RESULT_ERROR_READING = "Error reading test result";
}

// ==================== Sensor Type Identifiers ====================
namespace sensor_type {
    static constexpr const char* BATTERY_LEVEL = "battery_level";
    static constexpr const char* BATTERY_VOLTAGE = "battery_voltage";
    static constexpr const char* BATTERY_VOLTAGE_NOMINAL = "battery_voltage_nominal";
    static constexpr const char* RUNTIME = "runtime";
    static constexpr const char* INPUT_VOLTAGE = "input_voltage";
    static constexpr const char* INPUT_VOLTAGE_NOMINAL = "input_voltage_nominal";
    static constexpr const char* OUTPUT_VOLTAGE = "output_voltage";
    static constexpr const char* OUTPUT_VOLTAGE_NOMINAL = "output_voltage_nominal";
    static constexpr const char* LOAD_PERCENT = "load_percent";
    static constexpr const char* FREQUENCY = "frequency";
    static constexpr const char* INPUT_TRANSFER_LOW = "input_transfer_low";
    static constexpr const char* INPUT_TRANSFER_HIGH = "input_transfer_high";
    static constexpr const char* BATTERY_RUNTIME_LOW = "battery_runtime_low";
    static constexpr const char* BATTERY_CHARGE_LOW = "battery_charge_low";
    // Gegenprobe zu BATTERY_CHARGE_LOW, Report 0x22 statt 0x08 (D-05 aus
    // 02-CONTEXT.md). Rohwert der Gegenprobe, speist keine bestehende Entity.
    static constexpr const char* BATTERY_CHARGE_LOW_SETTING = "battery_charge_low_setting";
    // Differenz beider Register in Prozentpunkten (0x22 minus 0x08). Ein Wert
    // ungleich null ist die Messung, die die Registerfrage aus D-05 neu eroeffnet.
    static constexpr const char* BATTERY_CHARGE_LOW_DELTA = "battery_charge_low_delta";
    static constexpr const char* UPS_REALPOWER_NOMINAL = "ups_realpower_nominal";
    static constexpr const char* UPS_DELAY_SHUTDOWN = "ups_delay_shutdown";
    static constexpr const char* UPS_DELAY_START = "ups_delay_start";
    static constexpr const char* UPS_DELAY_REBOOT = "ups_delay_reboot";
    static constexpr const char* UPS_TIMER_REBOOT = "ups_timer_reboot";
    static constexpr const char* UPS_TIMER_SHUTDOWN = "ups_timer_shutdown";
    static constexpr const char* UPS_TIMER_START = "ups_timer_start";
    // Diagnose. Diese drei werden nicht aus ups_data_ gespeist, sondern bei jedem
    // update() unmittelbar aus dem Laufzeitzustand -- auch dann, wenn gar nichts
    // mehr gelesen werden kann. Siehe docs/hid-robustheit.md, Messungen M6 und M8.
    static constexpr const char* SECONDS_SINCE_LAST_READ = "seconds_since_last_read";
    static constexpr const char* USB_DEVICES = "usb_devices";
    static constexpr const char* FREE_HEAP_INTERNAL = "free_heap_internal";
    // Zaehler der gefahrenen Port-Power-Zyklen (Erholungsstufe 3) ueber die gesamte
    // Laufzeit. Schritt 11 der Abfolge verlangt ihn ausdruecklich als Entity: der
    // Zyklus ist der einzige Eingriff der Leiter, der den Bus wirklich abschaltet, und
    // wie oft das Geraet zu diesem Mittel greifen musste, gehoert nach aussen sichtbar.
    static constexpr const char* USB_RECOVERY_CYCLES = "usb_recovery_cycles";
    // Zaehler der automatischen Neustarts (Erholungsstufe 4). Er liegt als einziger
    // Zaehler dieser Komponente im NVS und nicht im RAM: ein Zaehler, der genau das
    // Ereignis zaehlen soll, das den RAM loescht, waere im RAM wertlos.
    static constexpr const char* USB_RECOVERY_REBOOTS = "usb_recovery_reboots";
    // Fehlerzaehler je Erholungsstufe (DIAG-01), gespeist aus
    // get_recovery_total_attempts(). An welcher Stufe die Leiter haengenbleibt, war bis
    // hierher nur aus dem Boot-Log zu lesen, das ein Neustart loescht -- genau die Luecke,
    // die den Ausfall vom 2026-08-23 unaufklaerbar gemacht hat.
    static constexpr const char* RECOVERY_ERRORS_STAGE1 = "recovery_errors_stage1";
    static constexpr const char* RECOVERY_ERRORS_STAGE2 = "recovery_errors_stage2";
    // Stufe 3 hatte hier bislang keinen eigenen Fehlerzaehler, mit der Begruendung "sie
    // wird auf dieser Hardware gar nicht gebaut". Diese Praemisse gilt seit Plan
    // 260829-d71, Aufgabe 5b (Commit 1da7663, UPS_HID_ENABLE_PORT_POWER_CYCLE=1) nicht
    // mehr -- der Zweig ist erreichbar, M1 (VBUS bleibt konstant 4,8 V) galt immer nur
    // fuer die Wirkung am USV-Ende, nicht fuer die Stack-Wirkung am ESP32-Ende (siehe
    // ups_hid.h, Kommentar am Schalter). Ihr bestehender Zaehler USB_RECOVERY_CYCLES
    // bleibt unveraendert als Bestandsentity erhalten.
    //
    // T10 (Plan 260829-d71, Aufgabe 10): jetzt DOCH ein eigener Zaehler. Stufe 3 ist seit
    // Aufgabe 5b die einzige Stufe, die den verklemmten EP0-Transfer ohne Neustart
    // raeumen soll -- ohne DIAG-01-Gegenstueck waere ein Scheitern dort unsichtbar, genau
    // die Luecke, die die einkanalige Beobachtbarkeit dieses Projekts nicht vertraegt
    // (.claude/CLAUDE.md). Der interne Zaehler existiert bereits: recovery_stage_begin()/
    // _end() fuehren recovery_[PORT_POWER_CYCLE] wie fuer jede andere Stufe auch (Beleg:
    // die Logzeile "Anlaeufe je Stufe seit dem letzten Erfolg: 1=%u 2=%u 3=%u" liest
    // recovery_[3] direkt, ups_hid.cpp maybe_start_reboot()) -- dies ist nur die
    // Entity-Bindung, kein neuer Zaehler.
    static constexpr const char* RECOVERY_ERRORS_STAGE3 = "recovery_errors_stage3";
    static constexpr const char* RECOVERY_ERRORS_STAGE4 = "recovery_errors_stage4";
    // V4 (Ausfall 2026-08-29): wie lange ist Stufe 4 noch durch das 24-h-Fenster
    // gesperrt? Am 29.08. stand "USB Recovery Given Up" 61 Minuten lang auf ON, ohne
    // dass irgendwo sichtbar war, wann sich das von selbst wieder loest -- diese
    // Entity schliesst genau diese Luecke. Aus publish_diagnostics() veroeffentlicht,
    // nicht aus update_sensors(): sie wird gerade im Ausfall gebraucht, wo
    // update_sensors() nie laeuft.
    static constexpr const char* REBOOT_WINDOW_REMAINING = "reboot_window_remaining";
    // R7/R8/D-04 (06-04): RunTimeToEmpty im Moment des letzten
    // shutdown_return()-Aufrufs, in Sekunden (Pitfall 1: get_runtime_minutes()
    // liefert Minuten, hier wird in Sekunden veroeffentlicht). NAN, solange
    // noch kein Aufruf stattfand oder RunTimeToEmpty dabei unbekannt war.
    static constexpr const char* SHUTDOWN_RETURN_RUNTIME = "shutdown_return_runtime";
}

// ==================== Binary Sensor Type Identifiers ====================
namespace binary_sensor_type {
    static constexpr const char* ONLINE = "online";
    static constexpr const char* ON_BATTERY = "on_battery";
    static constexpr const char* LOW_BATTERY = "low_battery";
    static constexpr const char* OVERLOAD = "overload";
    static constexpr const char* BUCK = "buck";
    static constexpr const char* BOOST = "boost";
    static constexpr const char* CHARGING = "charging";
    static constexpr const char* DISCHARGING = "discharging";
    static constexpr const char* BYPASS_ACTIVE = "bypass_active";
    // Erholungsstufe 4 hat einen faelligen Neustart abgelehnt, weil ihr Budget
    // erschoepft ist. Anders als alle anderen binary_sensor-Typen stammt der Wert nicht
    // aus ups_data_, sondern aus der Erholungsbuchfuehrung -- update_sensors() laesst
    // ihn deshalb ausdruecklich aus.
    static constexpr const char* USB_RECOVERY_GIVEN_UP = "usb_recovery_given_up";
    // R8/D-04 (06-04): Shutdown Delay war beim letzten shutdown_return()-Aufruf
    // >= RunTimeToEmpty -- die Batterie reicht womoeglich nicht bis zur
    // Abschaltung. Wie USB_RECOVERY_GIVEN_UP kein Wert aus ups_data_, sondern
    // Laufzeitzustand von shutdown_return().
    static constexpr const char* SHUTDOWN_RETURN_WARNING = "shutdown_return_warning";
    // D-14 (06-04): der tatsaechliche Ausgangszustand, aus Output Voltage
    // (Report 0x0E, P-12) -- "online" (ONLINE/ON_BATTERY) sagt nichts darueber,
    // ob der Ausgang selbst an ist (F-08, Outlet [1] hat kein eigenes
    // SwitchOnOff im Deskriptor). Anders als ONLINE/ON_BATTERY/LOW_BATTERY/
    // CHARGING kommt der Wert unveraendert aus ups_data_.power, siehe
    // update_sensors().
    static constexpr const char* OUTPUT_ON = "output_on";
}

// ==================== Text Sensor Type Identifiers ====================
namespace text_sensor_type {
    static constexpr const char* MODEL = "model";
    static constexpr const char* MANUFACTURER = "manufacturer";
    static constexpr const char* SERIAL_NUMBER = "serial_number";
    static constexpr const char* FIRMWARE_VERSION = "firmware_version";
    static constexpr const char* BATTERY_STATUS = "battery_status";
    static constexpr const char* UPS_TEST_RESULT = "ups_test_result";
    static constexpr const char* UPS_BEEPER_STATUS = "ups_beeper_status";
    static constexpr const char* INPUT_SENSITIVITY = "input_sensitivity";
    static constexpr const char* STATUS = "status";
    static constexpr const char* PROTOCOL = "protocol";
    static constexpr const char* BATTERY_MFR_DATE = "battery_mfr_date";
    static constexpr const char* UPS_MFR_DATE = "ups_mfr_date";
    static constexpr const char* BATTERY_TYPE = "battery_type";
    static constexpr const char* UPS_FIRMWARE_AUX = "ups_firmware_aux";
    static constexpr const char* USB_STATE = "usb_state";
    // Beweissicherung der Erholungsstufe 4: der Zustand, den die Bruecke unmittelbar vor
    // ihrem letzten automatischen Neustart hatte. Steht im NVS und wird nach dem Boot
    // wieder veroeffentlicht -- ein automatischer Neustart loescht sonst die einzige
    // Spur des Ausfalls, den er beheben soll.
    static constexpr const char* LAST_RECOVERY = "last_recovery";
    // Letzter Fehlergrund einer Erholungsstufe als kurze, stabile Marke (DIAG-02, siehe
    // RecoveryFailureReason weiter oben in dieser Datei). last_recovery traegt den vollen
    // Zustand vor dem letzten Neustart; dieser Sensor traegt die kurze, ueber die Laufzeit
    // stabile Marke, auf die sich eine HA-Automatisierung stuetzen kann.
    static constexpr const char* LAST_RECOVERY_REASON = "last_recovery_reason";
    // D-13 (06-04): Ausloeser des letzten Schreibzugriffs auf den USV-Countdown
    // (auto/boot/manuell/abbruch, "keiner" seit dem Start). Wird VOR dem ersten
    // SET_REPORT veroeffentlicht -- das ESP stirbt mit, sobald der Countdown
    // ablaeuft, und die HA-Entity ist deshalb der einzige Beobachtungskanal (P-15).
    static constexpr const char* SHUTDOWN_RETURN_SOURCE = "shutdown_return_source";
    // R7 (06-04): Ergebnis des letzten shutdown_return()/shutdown_return_cancel()-
    // Aufrufs mit gesendeten Werten und Readback -- auch bei Ablehnung (laufender
    // Countdown, veraltete Daten, E-01-Ablehnung) mit Grund. Wie
    // SHUTDOWN_RETURN_SOURCE vor dem ersten SET_REPORT bzw. sofort danach
    // veroeffentlicht (P-15).
    static constexpr const char* SHUTDOWN_RETURN_RESULT = "shutdown_return_result";
}

// ==================== Veraltungsmarke der Nutzdaten-Entities (V1) ====================
// sensor kennt mit NAN bereits einen "nicht feststellbar"-Wert (publish_diagnostics()
// nutzt ihn), text_sensor nicht -- ein leerer String saehe in der HA-Historie wie
// "nichts gemeldet" aus statt wie ein Befund. Eine einzige Marke statt vieler
// Freitexte, damit eine Automatisierung sie erkennen kann. Siehe
// UpsHidComponent::publish_payload_staleness().
namespace payload_staleness {
    static constexpr const char* STALE_TEXT_MARKER = "veraltet";
}

// ==================== USB Connection Reasons ====================
// Grund des aktuellen USB-Zustands, im Klartext. Wird als text_sensor
// "usb_state" veroeffentlicht -- auch und gerade dann, wenn KEINE Verbindung
// steht. Ohne das sind alle Fehlerpfade aus handle_new_device() von aussen
// ununterscheidbar: die Komponente meldet nur noch "waiting for device", und
// der Grund steht ausschliesslich im Boot-Log, das nach einem Neustart weg ist.
namespace usb_reason {
    static constexpr const char* INITIALIZING = "Initializing USB host";
    static constexpr const char* NO_DEVICE = "No device on bus";
    static constexpr const char* OPEN_FAILED = "Open failed";
    static constexpr const char* INFO_FAILED = "Device info failed";
    static constexpr const char* DESCRIPTOR_FAILED = "Device descriptor read failed";
    static constexpr const char* NOT_HID = "Not a HID device";
    static constexpr const char* CLAIM_FAILED = "HID interface claim failed";
    static constexpr const char* ENDPOINTS_FAILED = "Endpoint discovery failed";
    static constexpr const char* CONNECTED = "Connected";
    static constexpr const char* DISCONNECTED = "Device disconnected";
    static constexpr const char* ALREADY_CONNECTED = "Another device ignored, already connected";
    static constexpr const char* LIST_FAILED = "Device list unreadable";
    static constexpr const char* REOPENING = "Recovery: reopening device";
    static constexpr const char* POWER_CYCLING = "Recovery: root port power cycle";
}

// ==================== Input Sensitivity Values ====================
namespace sensitivity {
    static constexpr const char* HIGH = "high";
    static constexpr const char* NORMAL = "normal";
    static constexpr const char* LOW = "low";
    static constexpr const char* AUTO = "auto";
    static constexpr const char* UNKNOWN = "unknown";
}

// ==================== Protocol Names ====================
namespace protocol {
    static constexpr const char* APC_HID = "APC HID";
    static constexpr const char* CYBERPOWER = "CyberPower";
    static constexpr const char* EATON = "Eaton";
    static constexpr const char* GENERIC = "Generic";
    static constexpr const char* NONE = "None";
}

// ==================== USB/HID Constants ====================
namespace usb {
    // Common vendor IDs
    static constexpr uint16_t VENDOR_ID_APC = 0x051D;
    static constexpr uint16_t VENDOR_ID_CYBERPOWER = 0x0764;
    static constexpr uint16_t VENDOR_ID_EATON = 0x0463;
    
    // Common product IDs
    static constexpr uint16_t PRODUCT_ID_APC_BACK_UPS_ES_700 = 0x0002; // Back-UPS ES 700G (INPUT-ONLY)
    
    // Common HID report IDs used across multiple UPS vendors
    static constexpr uint8_t REPORT_ID_SERIAL_NUMBER = 0x02;  // Serial number string descriptor index
}

// ==================== Log Messages ====================
namespace log_messages {
    static constexpr const char* SETTING_UP = "Setting up UPS HID Component...";
    static constexpr const char* TRANSPORT_INIT_FAILED = "Failed to initialize transport";
    static constexpr const char* SETUP_COMPLETE = "UPS HID Component setup complete - waiting for USB device connection";
    static constexpr const char* WAITING_FOR_DEVICE = "USB transport not connected - waiting for device";
    static constexpr const char* ATTEMPTING_DETECTION = "USB device connected - attempting protocol detection";
    static constexpr const char* PROTOCOL_DETECTED = "UPS protocol detected and configured successfully";
    static constexpr const char* DETECTION_FAILED = "Failed to detect UPS protocol (detect failure #%u, series running %u s)";
    // Der Text sagt bewusst nicht mehr "marking component as failed": die Komponente
    // wird nicht mehr stillgelegt, sie meldet den Fehler nur noch (status_set_error).
    static constexpr const char* TOO_MANY_FAILURES = "Too many consecutive protocol detection failures - reporting error, poller keeps running";
    static constexpr const char* READ_FAILED = "Failed to read UPS data (read failure #%u, series running %u s)";
    static constexpr const char* RESETTING_PROTOCOL = "No successful read for 3 poll intervals - recovery stage 1: re-detecting the last known protocol";
    static constexpr const char* NO_PARENT_COMPONENT = "No UPS HID parent component set";
}

}  // namespace ups_hid
}  // namespace esphome