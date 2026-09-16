#pragma once

#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "esphome/core/preferences.h"

// Forward declarations for optional sensor platforms
#ifdef USE_SENSOR
#include "sensor_numeric.h"
namespace esphome { namespace sensor { class Sensor; } }
#endif

#ifdef USE_BINARY_SENSOR  
#include "sensor_binary.h"
namespace esphome { namespace binary_sensor { class BinarySensor; } }
#endif

#ifdef USE_TEXT_SENSOR
#include "sensor_text.h" 
namespace esphome { namespace text_sensor { class TextSensor; } }
#endif

#include <memory>
#include <vector>
#include <unordered_map>
#include <string>
#include <mutex>
#include <atomic>
#include <cstdarg>

#ifdef USE_ESP32
#include "esp_err.h"
#include "usb/usb_host.h"
#include "usb/usb_types_ch9.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "freertos/portmacro.h"
#include "driver/gpio.h"
#include <set>
#include <map>

// USB HID Class defines
// USB HID Class constant is now defined in hid_constants.h

#endif

// Include the clean refactored architecture
#include "data_composite.h"
#include "transport_interface.h"
#include "protocol_factory.h"
#include "constants_hid.h"
// RecoveryFailureReason (DIAG-02) wird als Membertyp und Parametertyp in dieser Datei
// selbst gebraucht (last_failure_reason_, abandon_recovery_stage()) -- ohne diesen
// Include waere der Typ hier nicht deklariert, auch wenn ups_hid.cpp ihn ohnehin
// einbindet.
#include "constants_ups.h"
// ShutdownReturnAusloeser/ShutdownReturnWerte (06-02) werden als Membertyp und
// Parametertyp in dieser Datei selbst gebraucht (shutdown_return(),
// shutdown_delay_setpoint_s_).
#include "shutdown_return.h"

namespace esphome
{
  namespace ups_hid
  {

    static const char *const TAG = "ups_hid";
    
    // Forward declarations
    class UpsProtocolBase;
    class IUsbTransport;

    // Kompilierzeit-Schalter fuer Erholungsstufe 3 (Root-Port stromlos schalten).
    //
    // V5 (Plan 260829-d71, T5B): seit hier AN. Zwischen 2026-08-23 und 2026-08-29 stand
    // an dieser Stelle "nicht deaktiviert, sondern nicht baubar, weil wirkungslos" --
    // dieser Satz war eine Verwechslung, keine Messung, und genau er hat gefehlt, als
    // Stufe 4 durch das 24-h-Fenster gesperrt war und die Leiter am 29.08. 65 Minuten
    // lang bei 1-2-4 statt 1-2-3-4 stehenblieb.
    //
    // Stufe 3 hat ZWEI Wirkungen, und die Verwechslung war, beide fuer eine zu halten:
    //   (1) am USV-Ende: ein echter VBUS-Abfall, der die USV ein Ausstecken erleben
    //       laesst. Diese Wirkung ist auf dieser Platine tot -- Messung M1, VBUS bleibt
    //       konstant bei 4,8 V (docs/hid-robustheit/pruefung-v3-portpower.md). Dafuer
    //       wurde der Schalter abgeschaltet, und darin hatte M1 recht.
    //   (2) am ESP32-Ende: belegt ist, dass die Erkennung strukturell nicht von
    //       einer externen Spannungsmessung abhaengen kann -- vbusvalid/avalid sind im
    //       Host-Modus fest auf GPIO_MATRIX_CONST_ONE_INPUT verdrahtet (ESP-IDF 5.5.5,
    //       usb/usb_phy.c:171-172), der Controller "sieht" also immer gueltiges VBUS
    //       und die Abwesenheitserkennung haengt ausschliesslich am eigenen
    //       Portregister. Dass das Loeschen von HPRT.prtpwr den Host-Controller das
    //       Geraet daraufhin zuverlaessig als weg ansehen laesst, ist *abgeleitet*,
    //       nicht gemessen -- Beleg ist ein Treiberkommentar (hcd_dwc.c:1233), nicht
    //       das Datenblatt, und die Stufe ist auf dieser Hardware nie gelaufen. Laeuft
    //       das Ereignis, faehrt der Stack EPn_HALT_FLUSH -> EP0_FLUSH -> EP0_DEQUEUE
    //       -> EP0_CLEAR (usbh.c:743-758) und wirft damit den eingereihten
    //       Control-Transfer weg, an dem die Stufen 1 und 2 sonst bis zum naechsten
    //       Neustart haengen (siehe evaluate_recovery() und redetect_protocol_slice()
    //       -- STAGE1_INFLIGHT_WAIT_MS). Diese Wirkung ist es, die M1 faelschlich mit
    //       (1) gleichgesetzt und damit fuer erledigt erklaert hat.
    //   Stufe 3 ist damit nicht "die USV stromlos machen", sondern "den eigenen
    //   USB-Stack den verklemmten Transfer loslassen lassen" -- die Verkabelung der
    //   Platine ist fuer (2) ohne Belang.
    //
    // Das ausschlaggebende Argument, warum diese Aenderung jetzt und nicht erst nach
    // A1/A2 kommt: am 29.08. hat ausschliesslich der Neustart des ESP32 geheilt,
    // waehrend die USV die ganzen 65 Minuten nie Strom verlor und nie angefasst wurde
    // (nach dem Boot sofort 100 %, 50 min, 230 V -- docs/hid-robustheit/
    // ausfall-2026-08-29-bericht.md). Der Defekt sass im ESP32-USB-Stack, nicht in der
    // USV. Eine Massnahme, die genau diesen Stack zuruecksetzt, ohne dafuer neu zu
    // starten, greift damit den belegten Mechanismus an, nicht eine Vermutung.
    //
    // Belegkette: docs/hid-robustheit/pruefung-stufe3-stackwirkung.md -- F1 und F3
    // belegt (reiner Registerzugriff ohne externe Leitung; die Reihenfolge in
    // usbh_process() garantiert num_ctrl_xfers_inflight == 0 vor DEV_GONE), F2
    // strukturell belegt mit einem abgeleiteten Rest (siehe oben).
    //
    // Was ungeprueft bleibt und hier nicht groesser gemacht werden darf, als die
    // Pruefung es hergibt (F4/F5 aus derselben Datei):
    //   - F4, woertlich: "Kommt das Geraet danach zurueck? ... Aus den lokalen Quellen
    //     fuer diese Hardware nicht entscheidbar." Der Bus-Reset laeuft ueber die
    //     Datenleitungen, nicht ueber VBUS -- die USV sollte antworten, aber "sollte"
    //     ist abgeleitet (Espressifs eigener CI-Test mit derselben
    //     VBUS-Festverdrahtung, ein anderes Geraet), nicht gemessen. Der Fehlerfall ist
    //     begrenzt: Timeout -> PortPowerResult::REBOOT_REQUIRED -> Antrag bei Stufe 4,
    //     also genau der heutige Stand (transport_esp32.cpp, WAIT_NEW_DEV). Schlimmer
    //     als der Status quo wird es nicht -- genau diese Begrenztheit traegt die
    //     Freigabe.
    //   - F5: zwei eigene Panik-Pfade (hub.c:435, hub.c:666) auf Asserts, die in diesem
    //     Build scharf sind (CONFIG_COMPILER_OPTIMIZATION_ASSERTION_LEVEL=2). Vermieden
    //     werden sie ausschliesslich durch die Reihenfolge und die Vorbedingungen der
    //     Zustandsmaschine unten -- die bleibt deshalb Zeile fuer Zeile unveraendert.
    //   - Diese Stufe ist seit dieser Aenderung an keinem Geraet gelaufen. Nichts davon
    //     ist gebaut, geflasht oder beobachtet.
    //
    // Wer diesen Schalter das naechste Mal liest und versucht ist, ihn mit derselben
    // Begruendung wie 2026-08-23 wieder abzuschalten ("M1 sagt VBUS faellt nicht"):
    // M1 gilt unveraendert -- fuer Wirkung (1). Wirkung (2) haengt nicht an M1.
#ifndef UPS_HID_ENABLE_PORT_POWER_CYCLE
#define UPS_HID_ENABLE_PORT_POWER_CYCLE 1
#endif

    // ==================== Erholung nach einem USB-Ausfall ====================
    //
    // Die Stufen eskalieren: jede greift tiefer in den USB-Stack ein als die vorige,
    // kostet mehr und wird erst versucht, wenn die billigeren nichts gebracht haben.
    // Der Zahlenwert ist zugleich der Index in UpsHidComponent::recovery_ und in
    // RECOVERY_POLICY -- die Reihenfolge darf deshalb nicht umsortiert werden.
    //
    // Alle vier Stufen sind umgesetzt; Herleitung und genaue Abfolge stehen in
    // docs/hid-robustheit.md, Abschnitt 5.
    enum class RecoveryStage : uint8_t {
      NONE = 0,               // kein Ausfall erkannt, keine Stufe laeuft
      REDETECT_PROTOCOL = 1,  // Protokollobjekt gezielt neu aufbauen (Loop-Task, in Scheiben)
      REOPEN_DEVICE = 2,      // Interface freigeben, Geraet schliessen und neu oeffnen (usb_client_task)
      PORT_POWER_CYCLE = 3,   // Root-Port stromlos schalten und wieder einschalten (usb_lib_task)
      REBOOT = 4,             // App.safe_reboot()
    };
    static constexpr uint8_t RECOVERY_STAGE_COUNT = 5;  // NONE mitgezaehlt

    // Regelwerk je Stufe.
    //
    // cooldown_ms verhindert, dass eine Stufe, die nichts bringt, in einer
    // Endlosschleife laeuft und die naechste damit verdeckt. max_attempts sagt, nach
    // wie vielen erfolglosen Anlaeufen sie zugunsten der naechsten zurueckzutreten hat.
    // backoff_ms ist der Abstand danach: gross, aber nie unendlich -- endgueltiges
    // Aufgeben waere genau der Zustand, den dieser Zyklus beseitigen soll, und solange
    // die hoeheren Stufen noch fehlen, ist der langsame Wiederholversuch das Beste,
    // was zur Verfuegung steht.
    struct RecoveryPolicy {
      uint32_t cooldown_ms;
      uint32_t max_attempts;
      uint32_t backoff_ms;
    };

    // Werte je Stufe, Index == Stufennummer.
    //
    // Stufe 1: 60 s Abstand, hoechstens zwei Anlaeufe. Damit ist die Ausloesebedingung
    //   der Stufe 2 aus docs/hid-robustheit.md ("Stufe 1 zweimal ohne Erfolg") bereits
    //   vorhanden.
    // Stufen 2 bis 4: aus docs/hid-robustheit.md, Abschnitt 5 uebernommen -- Stufe 3
    //   hoechstens ein Zyklus je 10 min, Stufe 4 hoechstens zwei Neustarts mit 10 min
    //   Abstand.
    //
    // Fuer Stufe 4 ist dieser Eintrag die *innere* Schranke und ausdruecklich nicht die
    // tragende: er liegt im RAM und ueberlebt den Neustart nicht, den die Stufe
    // ausloest. Gelesen wird er trotzdem -- maybe_start_reboot() prueft
    // recovery_stage_due(REBOOT) wie jede andere Stufe --, damit hier keine Zeile steht,
    // die wie eine geltende Regel aussieht und keine ist. Die Begrenzung, auf die es
    // ankommt, ist RebootBudget im NVS; siehe dort.
    static constexpr RecoveryPolicy RECOVERY_POLICY[RECOVERY_STAGE_COUNT] = {
        {0, 0, 0},                     // NONE -- Platzhalter, nie benutzt
        {60000, 2, 600000},            // REDETECT_PROTOCOL
        {90000, 2, 600000},            // REOPEN_DEVICE      (Task 5)
        {600000, 2, 3600000},          // PORT_POWER_CYCLE   (Task 6)
        {600000, 2, 86400000},         // REBOOT             (Task 7)
    };

    // Buchfuehrung je Stufe. Getrennt gefuehrt, damit ein Anlauf der einen Stufe die
    // Vorgeschichte der anderen nicht loescht -- genau das war der Fehler des
    // gemeinsamen consecutive_failures_.
    struct RecoveryState {
      uint32_t last_attempt_ms{0};  // millis() des letzten Anlaufs; 0 = noch keiner
      uint32_t attempts{0};         // Anlaeufe seit dem letzten erfolgreichen Read
      uint32_t total_attempts{0};   // ueber die gesamte Laufzeit; reine Historie, wird nie geloescht
    };

    // ==================== Selbstbegrenzung der Stufe 4 ====================
    //
    // Der einzige Zustand dieser Komponente, der einen Neustart ueberlebt -- und er muss
    // es, weil er genau die Neustarts begrenzt. Ein Zaehler im RAM waere wertlos: das
    // Ereignis, das er begrenzen soll, loescht den RAM. Abgelegt wird er ueber
    // ESPHomes Preferences (auf dem ESP32 NVS im Flash), also dieselbe Ablage, die auch
    // `global` mit `restore_value: true` benutzt -- nur ohne den Umweg ueber die YAML,
    // damit die Begrenzung nicht davon abhaengt, dass jemand sie dort verdrahtet.
    //
    // Zeitrechnung ueber Neustarts hinweg: millis() faengt nach jedem Boot bei 0 an, eine
    // Wanduhr hat die Komponente nicht (sie kennt keine time-Quelle, und nach dem Boot
    // steht die Zeit ohnehin erst nach dem ersten SNTP-Paket). Gerechnet wird deshalb in
    // aufsummierter Laufzeit: die tatsaechlich verstrichene Zeit ist immer *groesser*,
    // weil die Bootdauer selbst fehlt. Der Fehler geht damit ausschliesslich in die
    // sichere Richtung -- die Bruecke wartet eher zu lange als zu kurz.
    struct RebootBudget {
      uint32_t magic;         // Erkennungsmarke; unbeschriebenes NVS darf kein Budget vortaeuschen
      uint32_t consecutive;   // automatische Neustarts seit dem letzten erfolgreichen Read
      uint32_t window_ms;     // aufsummierte Laufzeit frueherer Boots im laufenden 24-h-Fenster
      uint32_t window_count;  // automatische Neustarts in diesem Fenster
      uint32_t total;         // ueber die Lebensdauer des Geraets, wird nie zurueckgesetzt
      uint32_t given_up;      // Budget erschoepft, ein faelliger Neustart wurde abgelehnt
      char reason[128];       // Beweissicherung: Zustand unmittelbar vor dem letzten Neustart
    };
    static constexpr uint32_t REBOOT_BUDGET_MAGIC = 0x52425534;  // "RBU4"

    class UpsHidComponent : public PollingComponent
    {
    public:
      UpsHidComponent() = default;
      ~UpsHidComponent() = default;

      void setup() override;
      void update() override;
      void dump_config() override;
      float get_setup_priority() const override { return setup_priority::DATA; }

      // V3 (Ausfall 2026-08-29): traegt die aufgelaufene Fensterzeit ueber jeden
      // geordneten Neustart. Laeuft nur ueber App.safe_reboot()
      // (core/application.cpp) -- das deckt OTA (ota_esphome.cpp) und den
      // Neustart-Knopf (restart_button.cpp) ab, nicht aber Stromausfall, Reset-Taster
      // oder eine Watchdog-Panik. Siehe window_ms_gebucht_ unten fuer die
      // Doppelbuchungssperre gegen den Stufe-4-Buchungspfad.
      void on_safe_shutdown() override;

      // Configuration setters with validation
      void set_simulation_mode(bool simulation_mode) { simulation_mode_ = simulation_mode; }

      // Laufzeitschalter fuer Erholungsstufe 4 (selbstbegrenzter Geraeteneustart,
      // App.safe_reboot()). Er sagt seit der Entkopplung nichts mehr ueber Stufe 3
      // aus -- die ist auf dieser Hardware nicht einmal gebaut (siehe
      // UPS_HID_ENABLE_PORT_POWER_CYCLE oben). Stufe 4 hat eigene Ausloeser
      // (maybe_start_reboot()): die erschoepfte Stufe 2 und ein Zeitauslöser ohne
      // Lesezyklus.
      //
      // Standard ist aus: der automatische Neustart darf nicht stillschweigend zur
      // Voreinstellung werden. Wer diese Konfiguration uebernimmt, ohne den Schalter
      // bewusst zu setzen, soll kein Geraet bekommen, das sich selbst neu startet.
      //
      // Ist der Schalter aus, laeuft Stufe 4 nie an. Ist er an, bleiben die
      // Low-Battery-Sperre und die Budget-Sperre im NVS unveraendert wirksam --
      // dieser Schalter umgeht keine der beiden.
      void set_stage4_auto_reboot(bool aktiv) { stage4_auto_reboot_ = aktiv; }

      // shutdown_return-Automatik (R2-R4, 06-CONTEXT.md D-05/D-06/D-07/D-08):
      // loest bei der steigenden Flanke von (auf Batterie UND Low Battery)
      // automatisch shutdown_return() aus -- Details in
      // evaluate_shutdown_return_trigger_() und shutdown_return.h
      // (ShutdownReturnFlanke).
      //
      // Standard ist aus, aus demselben Grund wie set_stage4_auto_reboot()
      // oben (P-04): ein automatisches Abschalten des USV-Ausgangs darf
      // nicht stillschweigend zur Voreinstellung werden.
      void set_shutdown_return_auto_trigger(bool aktiv) { shutdown_return_auto_trigger_ = aktiv; }

      // D-07 (bewusste Abweichung vom Wortlaut R4): liegt die Bedingung
      // (auf Batterie UND LB) beim Boot bei frischen Daten an und ist 0x09 =
      // -1, loest die Automatik mit Ausloeser "boot" aus. Abschaltbar --
      // dann tut die erste gueltige Beobachtung mit erfuellter Bedingung
      // nichts, bis sie einmal frisch falsch war (siehe
      // ShutdownReturnFlanke::bewerte() Regel 4/6 in shutdown_return.h).
      void set_shutdown_return_trigger_on_boot(bool v) { shutdown_return_flanke_.set_trigger_on_boot(v); }
      void set_usb_vendor_id(uint16_t vendor_id) {
        usb_vendor_id_ = vendor_id; 
      }
      void set_usb_product_id(uint16_t product_id) { 
        usb_product_id_ = product_id; 
      }
      void set_protocol_timeout(uint32_t timeout_ms) { 
        // Bound timeout between 5 seconds and 5 minutes for safety
        protocol_timeout_ms_ = std::max(static_cast<uint32_t>(5000), 
                                       std::min(timeout_ms, static_cast<uint32_t>(300000)));
      }
      void set_protocol_selection(const std::string &protocol) { protocol_selection_ = protocol; }
      void set_fallback_nominal_voltage(float voltage) { fallback_nominal_voltage_ = voltage; }

      // Data getters for sensors (thread-safe)
      UpsData get_ups_data() const { 
        std::lock_guard<std::mutex> lock(data_mutex_);
        return ups_data_; 
      }
      std::string get_protocol_name() const;
      uint32_t get_protocol_timeout() const { return protocol_timeout_ms_; }
      float get_fallback_nominal_voltage() const { return fallback_nominal_voltage_; }

      // Millisekunden seit dem letzten erfolgreichen Lesezyklus. UINT32_MAX, solange es
      // noch keinen gab -- damit ist "nie gelesen" nicht von "gerade gelesen" zu verwechseln.
      uint32_t millis_since_last_read() const;

      // Millisekunden seit dem letzten Schreibzugriff auf den USV-Countdown
      // (shutdown_return()/shutdown_return_cancel()). UINT32_MAX, solange seit
      // dem Start kein einziger Zugriff stattfand (D-13, 06-04) -- damit ist
      // "nie geschrieben" nicht von "gerade geschrieben" zu verwechseln, analog
      // zu millis_since_last_read().
      uint32_t millis_since_shutdown_return() const;

      // Fehlerzaehler einer einzelnen Erholungsstufe, ueber die gesamte Laufzeit (DIAG-01).
      // Liest bewusst total_attempts und nicht attempts: recovery_reset() loescht attempts
      // nach jedem erfolgreichen Lesezyklus, unter state_class: total_increasing waere ein
      // Wert, der zwischendurch auf 0 faellt, unbrauchbar -- HA deutete jeden erfolgreichen
      // Read als Zaehlerneustart. total_attempts steigt monoton und wird nie geloescht.
      // Ohne Lock wie millis_since_last_read(): recovery_[] wird ausschliesslich im
      // Loop-Task geschrieben, dieser Getter laeuft im selben Task.
      uint32_t get_recovery_total_attempts(RecoveryStage stage) const {
        const uint8_t idx = static_cast<uint8_t>(stage);
        return (idx == 0 || idx >= RECOVERY_STAGE_COUNT) ? 0 : recovery_[idx].total_attempts;
      }

      // Convenient state getters for lambda expressions (no sensor entities required)
      bool is_online() const;
      bool is_on_battery() const;  
      bool is_low_battery() const;
      bool is_charging() const;
      bool has_fault() const;
      bool is_overloaded() const;
      float get_battery_level() const;
      float get_input_voltage() const;
      float get_output_voltage() const;
      float get_load_percent() const;
      float get_runtime_minutes() const;
      
      // Test control methods
      bool start_battery_test_quick();
      bool start_battery_test_deep();
      bool stop_battery_test();
      bool start_ups_test();
      bool stop_ups_test();
      
      // Beeper control methods
      bool beeper_enable();
      bool beeper_disable();
      bool beeper_mute();
      bool beeper_test();
      
      // Delay configuration methods
      bool set_shutdown_delay(int seconds);
      bool set_start_delay(int seconds);
      bool set_reboot_delay(int seconds);
      bool set_battery_charge_low(int percent);
      void request_delay_refresh() { /* No-op for now - could trigger update if needed */ }

      // shutdown.return (R1/E-01): schreibt DelayBeforeStartup (0x0A) vor
      // DelayBeforeShutdown (0x09) -- die Reihenfolge ist R1, nicht optional.
      // ausloeser geht nur in Log/Diagnose (R7) ein, nicht in die berechneten Werte.
      bool shutdown_return(ShutdownReturnAusloeser ausloeser);

      // ESP-lokale Sollwerte fuer shutdown_return() (D-01/D-02) -- geklemmt auf
      // 0..shutdown_return_vorgaben::MAX_DELAY_SEC. Die NVS-Ablage macht die
      // Number-Plattform (UpsControlNumber, Aufgabe 3), nicht diese Methoden.
      void set_shutdown_delay_setpoint(int32_t sekunden);
      void set_start_delay_setpoint(int32_t sekunden);
      int32_t get_shutdown_delay_setpoint() const {
        return shutdown_delay_setpoint_s_.load(std::memory_order_relaxed);
      }
      int32_t get_start_delay_setpoint() const {
        return start_delay_setpoint_s_.load(std::memory_order_relaxed);
      }

      // Wendet shutdown_return_berechne() auf die aktuellen Sollwerte an --
      // gemeinsame Berechnungsstelle fuer shutdown_return() und Diagnose (06-06).
      ShutdownReturnWerte get_shutdown_return_werte() const {
        return shutdown_return_berechne(get_shutdown_delay_setpoint(), get_start_delay_setpoint());
      }

      // shutdown.stop-Gegenstueck zu shutdown_return() (R6): schreibt -1 auf
      // 0x09 und 0x0A (beide Versuche, auch wenn der erste scheitert; D-15).
      bool shutdown_return_cancel();

      // true, wenn das aktive Protokoll einen echten Countdown-Readback ohne
      // Vorgabe-Ersatz hat (P-03) -- heute nur Eaton. Wird im Loop-Task nach
      // jedem erfolgreichen Lesezyklus aktualisiert (update()).
      bool shutdown_return_supported() const { return shutdown_return_supported_.load(std::memory_order_relaxed); }

      // true genau dann, wenn ein Abschalt-Countdown laeuft: das Protokoll
      // unterstuetzt den Readback, der zuletzt gelesene Wert ist gueltig und
      // ungleich shutdown_return_vorgaben::KEIN_COUNTDOWN (D-05/D-08).
      bool shutdown_return_countdown_running() const;

      // Sensor registration methods (conditional on platform availability)
#ifdef USE_SENSOR      
      void register_sensor(sensor::Sensor *sens, const std::string &type);
#endif
#ifdef USE_BINARY_SENSOR
      void register_binary_sensor(binary_sensor::BinarySensor *sens, const std::string &type);
#endif
#ifdef USE_TEXT_SENSOR
      void register_text_sensor(text_sensor::TextSensor *sens, const std::string &type);
#endif
      void register_control_number(class UpsControlNumber *number);
      
      // Protocol access for button components
      UpsProtocolBase* get_active_protocol() const { return active_protocol_.get(); }

    protected:
      bool simulation_mode_{false};

      // Siehe set_stage4_auto_reboot(). Aus, bis jemand ihn bewusst setzt.
      bool stage4_auto_reboot_{false};
      uint16_t usb_vendor_id_{0};  // 0 means auto-detect
      uint16_t usb_product_id_{0}; // 0 means auto-detect
      uint32_t protocol_timeout_ms_{10000};
      std::string protocol_selection_{"auto"};
      float fallback_nominal_voltage_{230.0f};  // European standard (230V) for international compatibility

      bool connected_{false};
      // Atomar, weil der Wert seit der Alterspruefung des NUT-Servers und den
      // Diagnose-Entities task-uebergreifend gelesen wird, waehrend update() ihn
      // schreibt. Ein einfaches uint32_t waere hier formal ein Data Race.
      std::atomic<uint32_t> last_successful_read_{0};
      // Zwei Fehlerarten mit gegensaetzlichen Folgen: "Erkennung gescheitert" heisst,
      // es gibt gar kein brauchbares Protokollobjekt; "Lesen gescheitert" heisst, das
      // Objekt steht, aber das Geraet antwortet nicht. Frueher zaehlte ein einziges
      // consecutive_failures_ beides -- und der Protokoll-Reset setzte es auf 0 zurueck.
      // Im Dauerausfall pendelte die Anzeige damit zwischen 0 und 6, statt zu wachsen;
      // wie lange der Ausfall schon lief, war ihr nicht mehr anzusehen. Beide Zaehler
      // werden jetzt ausschliesslich vom jeweils eigenen Erfolg geloescht.
      uint32_t detect_failures_{0};
      uint32_t detect_failure_since_ms_{0};  // millis() der ersten Erkennungsstoerung der Serie
      uint32_t read_failures_{0};
      uint32_t read_failure_since_ms_{0};    // millis() der ersten Lesestoerung der Serie

      // Poll-Zyklen seit dem letzten erfolgreichen Read. Wird ganz oben in update()
      // erhoeht und nur von einem erfolgreichen Read geloescht. Das ist die eine
      // exportierte Groesse, die im Dauerausfall garantiert monoton waechst -- egal, in
      // welchem Zweig update() haengenbleibt. Die beiden Zaehler darueber tun das nur,
      // solange der Ausfall in ihrem eigenen Zweig steckt: schaltet die Erholung von
      // "Lesen" auf "Erkennen" um, steht der eine still und der andere laeuft an.
      uint32_t cycles_since_read_{0};

      uint32_t max_consecutive_failures_{5};  // Limit re-detection attempts

      // Zustand der Erholung. Index == Stufennummer, Eintrag 0 (NONE) bleibt leer.
      // Die Stufen 2 bis 4 (Tasks 5 bis 7) schreiben in dieselben Felder; sie brauchen
      // dafuer nichts als recovery_stage_due()/recovery_stage_begin() und ihren eigenen
      // Eintrag in RECOVERY_POLICY.
      RecoveryState recovery_[RECOVERY_STAGE_COUNT];
      // Stufe, die gerade laeuft. Eine Stufe kann sich ueber mehrere update()-Aufrufe
      // ziehen (Stufe 1 arbeitet in Scheiben), deshalb reicht ein blosser Zeitstempel
      // nicht -- ohne dieses Feld wuesste der naechste Aufruf nicht, dass er mitten in
      // einem Anlauf steckt.
      RecoveryStage recovery_stage_{RecoveryStage::NONE};

      // Letzter Grund, an dem eine Erholungsstufe abgebrochen wurde (DIAG-02), als kurzes
      // Enum neben dem Freitext, den last_recovery traegt. recovery_reset() loescht ihn
      // bewusst nicht -- er ist Historie und beantwortet nach einem ueberstandenen
      // Ausfall, woran es lag; ein Wert, der beim ersten erfolgreichen Read verschwindet,
      // waere in der HA-Historie genau dann weg, wenn man ihn braucht.
      RecoveryFailureReason last_failure_reason_{RecoveryFailureReason::NONE};

      // Name des zuletzt erfolgreich erkannten Protokolls. Der Wiederanlauf baut
      // gezielt dieses Protokoll neu auf, statt die Factory noch einmal suchen zu
      // lassen: create_for_vendor() probiert nach den Vendor-Protokollen die
      // Fallback-Liste, und der einzige Eintrag darin ist Generic HID -- das laeuft auf
      // Eaton-Geraeten in den Task-Watchdog, weil einzelne Report-IDs nie antworten
      // (eaton-ellipse-eco.yaml:66-67). Gesetzt wird der Name erst nach einem
      // vollstaendigen Lesezyklus -- eine blosse Erkennung beweist nur, dass ein Report
      // geantwortet hat. Ein leeres Feld heisst damit ausschliesslich "seit dem
      // Systemstart hat noch kein Lesezyklus geklappt". Es heisst ausdruecklich *nicht*
      // "die Factory darf wieder suchen": ueber einen Verbindungsabriss hinweg bleibt der
      // Name stehen, geleert wird er nur beim Geraetewechsel
      // (discard_protocol_on_device_change()), und die Factory ist im Betrieb ohnehin
      // ueber initial_detect_done_ gesperrt.
      std::string last_good_protocol_name_;

      // USB-Identitaet des Geraets, fuer das last_good_protocol_name_ und
      // active_protocol_ gelten. Sie ist das einzige belastbare Merkmal fuer einen
      // Geraetetausch; der Verbindungsabriss selbst ist keins, denn nach ihm kommt in
      // aller Regel dasselbe Geraet wieder. Gepflegt in
      // discard_protocol_on_device_change().
      uint16_t known_vendor_id_{0};
      uint16_t known_product_id_{0};
      bool device_identity_known_{false};

      // Hat die Factory seit dem Systemstart schon einmal ein Protokoll gefunden? Danach
      // ist der Factory-Zweig in update() gesperrt: er kostet ueber
      // EatonProtocol::detect() bis zu 120 s auf dem Loop-Task und gehoert damit
      // ausschliesslich in den Erststart, nie in einen laufenden Ausfall.
      bool initial_detect_done_{false};

      // Zustand der Ersterkennung. Der Kandidat ueberlebt den Ruecksprung aus update():
      // ohne das finge jede Ersterkennung wieder bei der ersten Report-ID an, und unter
      // dem Zeitbudget kaemen die spaeteren nie an die Reihe -- ein Geraet, das auf
      // Report 0x06 schweigt, aber auf 0x0e antwortet, waere nicht mehr erkennbar.
      // detect_candidate_index_ zeigt in die Kandidatenliste der Factory (Vendor-
      // Protokolle vor der Fallback-Liste); ein Kandidat, der seine Moeglichkeiten
      // ausgeschoepft hat, wird verworfen und der naechste geholt.
      std::unique_ptr<UpsProtocolBase> detect_candidate_;
      size_t detect_candidate_index_{0};

      // ---- Zeitbudget des Loop-Tasks (siehe loop_budget_begin() weiter unten) ----
      //
      // Ein Platz je armierendem Task, nicht ein einziger fuer alle. Ein einzelner
      // Platz waere zwischen zwei Tasks geteilt: wer als zweiter armiert,
      // ueberschriebe den Besitzer, und dem ersten liefe sein Budget lautlos davon --
      // seine Transfer gingen danach wieder mit protocol_timeout (15 s) hinaus, gegen
      // ein Watchdogfenster von 5 s. Heute armiert nur der Loop-Task, aber der
      // NUT-Server-Task ist der offensichtliche naechste Kandidat (sein INSTCMD-Pfad
      // blockiert unter clients_mutex_), und eine Ablage, die bei der naheliegendsten
      // Erweiterung das Geraet neu startet, ist eine Falle.
      //
      // Der Platz wird per compare_exchange belegt; wer keinen bekommt, laeuft
      // ungebudgetiert weiter wie vor diesem Umbau -- und sagt es im Log.
      static constexpr size_t LOOP_BUDGET_SLOTS = 2;

      struct LoopBudgetSlot {
        // Der Task, der diesen Platz haelt, als FreeRTOS-Handle. nullptr heisst frei.
        // Als void* gefuehrt, damit dieser Header keine FreeRTOS-Kopfdatei braucht;
        // gesetzt und verglichen wird ausschliesslich in ups_hid.cpp.
        std::atomic<void *> owner{nullptr};
        // millis() beim Armieren. Nur gueltig, solange owner gesetzt ist.
        std::atomic<uint32_t> start_ms{0};
        // Gehoert dieser Platz dem Lesezyklus aus update()? Nur dessen Abbruch gehoert
        // in die Entity usb_state -- ein Knopfdruck beschreibt keinen Lesezyklus.
        std::atomic<bool> lesezyklus{false};
      };

      LoopBudgetSlot loop_budget_[LOOP_BUDGET_SLOTS];

      // Im zuletzt abgeschlossenen *Lesezyklus* wurde etwas wegen des Budgets
      // abgeschnitten.
      std::atomic<bool> loop_budget_truncated_{false};

      // Zustand der scheibenweisen Neuerkennung (Stufe 1). Der Kandidat wird ueber
      // mehrere update()-Aufrufe hinweg gehalten und erst nach einer erfolgreichen
      // Scheibe nach active_protocol_ uebernommen. Bis dahin bleibt active_protocol_
      // leer -- niemand soll ueber ein halb aufgebautes Protokollobjekt lesen.
      std::unique_ptr<UpsProtocolBase> redetect_protocol_;
      uint8_t redetect_slice_{0};
      // Damit "Protokoll kennt kein Scheibenverfahren" nicht bei jedem Poll im Log
      // steht. Wird von recovery_reset() zurueckgesetzt.
      bool redetect_unsupported_logged_{false};

      // V2: millis(), seit wann Stufe 1 an inflight_control() != 0 haengt -- 0 heisst
      // "noch nicht verschoben". Gesetzt beim ersten Verschieben an einem der beiden
      // Tore (Eintritt in maybe_start_protocol_redetect(), Fortsetzung in
      // redetect_protocol_slice()), zurueckgesetzt von recovery_stage_end() und
      // recovery_reset() -- die Frist gilt je Fehlerserie, nicht je Geraetelaufzeit,
      // sonst liefe sie nach dem ersten Ausfall nie wieder von vorn an.
      uint32_t stage1_inflight_wait_since_ms_{0};

      // Stufe 2 hat an ihrer Vorbedingung aufgegeben: ein Control-Transfer haengt seit
      // ueber recovery::STAGE2_INFLIGHT_WAIT_MS in der Schwebe, und damit ist ein
      // usb_host_device_close() kein Risiko, sondern ein sicherer Absturz
      // (assert(num_ctrl_xfers_inflight == 0), usbh.c:1058).
      //
      // Das ist die Ausstiegsbedingung fuer Stufe 3 (Task 6): einen haengenden
      // EP0-Transfer wird man nur ueber den Port-Power-Zyklus wieder los, und Stufe 2
      // kann in diesem Zustand nichts ausrichten -- sie waere ohne diesen Merker eine
      // Sperre statt einer Stufe. Zurueckgesetzt von recovery_reset() und von einem
      // geglueckten Anlauf der Stufe 2.
      bool reopen_blocked_inflight_{false};

      // ---- Stufe 4: Zustand ----
      //
#if UPS_HID_ENABLE_PORT_POWER_CYCLE
      // Die Flagge, die Stufe 3 aus ihrem Fehlausgang setzt. Sie ist der Grund, warum
      // Stufe 3 nicht mehr selbst neu startet: ein Neustart, der an der Selbstbegrenzung
      // vorbei ausgeloest wird, ist genau die Bootschleife, gegen die sie gebaut ist.
      // Nur relevant, wenn Stufe 3 ueberhaupt gebaut ist (siehe
      // UPS_HID_ENABLE_PORT_POWER_CYCLE) -- ohne den Guard existiert kein Absender, der
      // diese Flagge je setzen koennte.
      bool reboot_requested_{false};
      // Warum Stufe 3 den Neustart verlangt. Zeigt auf ein String-Literal, wird also nie
      // ungueltig; nullptr heisst "kein Auftrag".
      const char *reboot_request_reason_{nullptr};
#endif

      // Budget im NVS, siehe RebootBudget oben. Im RAM gehalten und nur dann geschrieben,
      // wenn sich wirklich etwas geaendert hat -- NVS ist Flash.
      RebootBudget reboot_budget_{};
      ESPPreferenceObject reboot_budget_pref_;
      // millis(), ab dem die Laufzeit dieses Boots auf das 24-h-Fenster zaehlt. Beim Boot
      // 0, nach einem Fensterwechsel der Zeitpunkt des Wechsels.
      uint32_t reboot_window_base_ms_{0};
      // V3: verhindert die Doppelbuchung von window_ms zwischen dem Stufe-4-Buchungspfad
      // (maybe_start_reboot()) und on_safe_shutdown(). Beide koennen im selben Neustart
      // greifen -- maybe_start_reboot() bucht zuerst und ruft danach App.safe_reboot(),
      // das wiederum on_safe_shutdown() aller Komponenten ausloest. Bewusst nur im RAM:
      // App.safe_reboot() kehrt nicht zurueck, ein zweiter Aufruf in diesem Prozess ist
      // ausgeschlossen, und der naechste Boot soll wieder frisch buchen duerfen.
      bool window_ms_gebucht_{false};
      // Zuletzt geloggter Ablehnungsgrund der Stufe 4. Ihre Ausloeser bleiben im
      // Dauerausfall wahr, maybe_start_reboot() lehnt also bei jedem Poll erneut ab --
      // ohne diesen Merker stuende dieselbe Zeile alle 10 s im Log. Verglichen wird der
      // Zeiger, nicht der Text: alle Gruende sind String-Literale.
      const char *reboot_blocked_logged_{nullptr};

      UpsData ups_data_;
      mutable std::mutex data_mutex_;  // Protect ups_data_ access

      // V1: haelt die Flanke von publish_payload_staleness() fest, damit die
      // Veraltungsmarke genau einmal je Fehlerserie geschrieben wird, nicht bei jedem
      // Poll neu -- sonst wuerde ein Ausfall in der Historie wie ein alle 10 s
      // wiederholtes Rauschen aussehen statt wie die eine Kante, die er ist. Von
      // recovery_reset() nicht beruehrt: die Flanke haengt an ups_data_fresh(), nicht
      // an der Erholungsbuchfuehrung, und wird von publish_payload_staleness() selbst
      // zurueckgesetzt, sobald wieder gelesen wird.
      bool payload_stale_published_{false};

      // Fast polling for timer countdown
      bool fast_polling_mode_{false};
      uint32_t last_timer_poll_{0};
      static constexpr uint32_t FAST_POLL_INTERVAL_MS = 2000;  // 2 seconds during countdown
      
      // Error rate limiting to prevent log spam
      struct ErrorRateLimit {
        uint32_t last_error_time{0};
        uint32_t error_count{0};
        uint32_t suppressed_count{0};
        static constexpr uint32_t RATE_LIMIT_MS = 5000;  // 5 seconds between repeated errors
        static constexpr uint32_t MAX_BURST = 3;         // Allow 3 errors before rate limiting
      };
      ErrorRateLimit usb_error_limiter_;
      ErrorRateLimit protocol_error_limiter_;

      // shutdown_return-Sollwerte (D-01/D-02): atomar, weil der NUT-Task (06-03)
      // sie liest, waehrend die Number-Plattform (control_number.cpp) sie im
      // Loop-Task schreibt. Die NVS-Ablage selbst liegt bei der Number, nicht
      // hier -- diese Member sind nur der Laufzeitwert.
      std::atomic<int32_t> shutdown_delay_setpoint_s_{shutdown_return_vorgaben::SHUTDOWN_DELAY_SEC};
      std::atomic<int32_t> start_delay_setpoint_s_{shutdown_return_vorgaben::START_DELAY_SEC};

      // true, sobald active_protocol_->supports_shutdown_return() im letzten
      // erfolgreichen Lesezyklus true war (P-03). Atomar, weil shutdown_return()
      // ueber die Button-/Number-Pfade auch aus einem anderen Task als dem
      // Loop-Task erreichbar sein kann und dabei niemals direkt auf
      // active_protocol_ zugreifen darf (das ist Eigentum des Loop-Tasks).
      std::atomic<bool> shutdown_return_supported_{false};

      // Liest read_delay_countdowns() und uebernimmt das Ergebnis sofort in
      // ups_data_.config (unter data_mutex_) samt Gueltigkeitsmarken und
      // Log-Zeile (R7). anlass geht nur ins Log ein ("shutdown_return"/"cancel").
      void shutdown_return_readback_(const char *anlass);

      // Automatik (R2-R4): reine Flankenzustandsmaschine, ausgewertet aus
      // evaluate_shutdown_return_trigger_() nach jedem erfolgreichen
      // Lesezyklus (update()). Aus, bis set_shutdown_return_auto_trigger()
      // ihn bewusst setzt (P-04).
      ShutdownReturnFlanke shutdown_return_flanke_;
      bool shutdown_return_auto_trigger_{false};

      // Stand des letzten shutdown_return()-Aufrufs (R7/R8, D-04), im
      // Loop-Task geschrieben -- von 06-04 als Diagnose-Entities
      // veroeffentlicht. NAN: RunTimeToEmpty war beim letzten Aufruf
      // unbekannt.
      float shutdown_return_runtime_s_{NAN};
      bool shutdown_return_r8_warnung_{false};

      // D-13 (06-04): Zeitpunkt, Ausloeser und "seit dem Start ueberhaupt
      // schon geschrieben"-Flanke des letzten Schreibzugriffs auf den
      // USV-Countdown. Atomar aus demselben Grund wie
      // shutdown_return_supported_ -- shutdown_return()/shutdown_return_cancel()
      // laufen ueber Button-/Automatik-Pfade, nicht zwingend im Loop-Task.
      // Reiner RAM-Zustand: ein Neustart loescht ihn wieder auf "keiner" --
      // die HA-Historie haelt den vorherigen Stand als Kante fest, das ist die
      // Absicht (docs/hid-robustheit.md § 11), kein NVS-Merker noetig.
      std::atomic<uint32_t> shutdown_return_zeitpunkt_ms_{0};
      std::atomic<bool> shutdown_return_seit_start_{false};
      ShutdownReturnAusloeser shutdown_return_letzter_ausloeser_{ShutdownReturnAusloeser::KEINER};

      // R7 (06-04): Ergebnis des letzten shutdown_return()/shutdown_return_cancel()-
      // Aufrufs als Freitext, gesendete Werte und Readback eingeschlossen -- auch
      // bei Ablehnung mit Grund. Feste Groesse statt std::string: HA begrenzt
      // Textzustaende ohnehin auf 255 Zeichen, ein fester Puffer macht die
      // Obergrenze im Code sichtbar statt implizit bei publish_state().
      char shutdown_return_ergebnis_[192]{"kein Vorgang seit dem Start"};

      // printf-artiger Formatter fuer shutdown_return_ergebnis_ -- vsnprintf in
      // den Puffer, immer nullterminiert, auch bei Abschneiden.
      void setze_shutdown_return_ergebnis_(const char *format, ...);

      // Veroeffentlicht Ausloeser/Zeitpunkt (Aufgabe 1) sowie Ergebnis,
      // Restlaufzeit und R8-Warnung (Aufgabe 2) als Diagnose-Entities.
      // Unbedingt aus update() gerufen (wie publish_recovery_state()), damit
      // nach dem Boot "keiner" in HA steht -- zusaetzlich unmittelbar aus
      // shutdown_return()/shutdown_return_cancel() VOR dem ersten SET_REPORT
      // (P-15): das ESP stirbt mit dem Power-Cycle mit, die Entity muss also
      // laengst draussen sein, bevor der Countdown ablaeuft.
      void publish_shutdown_return_state_();

      // Liest is_on_battery()/is_low_battery()/ups_data_fresh() und den
      // 0x09-Readback, uebergibt sie an shutdown_return_flanke_.bewerte() und
      // stoesst bei einem Ausloeser den eigentlichen Schreibzugriff ueber
      // defer() an (P-05, D-11). Wird aus update() nach
      // check_and_update_timers() gerufen.
      void evaluate_shutdown_return_trigger_();

      // Clean architecture members
      std::unique_ptr<IUsbTransport> transport_;
      std::unique_ptr<UpsProtocolBase> active_protocol_;
      
      // Sensor storage (conditional on platform availability)
#ifdef USE_SENSOR      
      std::unordered_map<std::string, sensor::Sensor *> sensors_;
#endif
#ifdef USE_BINARY_SENSOR
      std::unordered_map<std::string, binary_sensor::BinarySensor *> binary_sensors_;
#endif
#ifdef USE_TEXT_SENSOR
      std::unordered_map<std::string, text_sensor::TextSensor *> text_sensors_;
#endif
      std::vector<class UpsControlNumber *> control_numbers_;

      // Core methods
      bool initialize_transport();
      // Ersterkennung, ein Stueck je update(). Siehe detect_candidate_ und das
      // Zeitbudget des Loop-Tasks.
      bool detect_protocol();
      // Einen erkannten Kandidaten in Betrieb nehmen (initialize(), active_protocol_,
      // detected_protocol). Gemeinsamer Ausgang der beiden Zweige von detect_protocol()
      // -- zwei Kopien waeren die naechste Stelle, an der eine Zuweisung fehlt.
      bool adopt_detected_protocol(std::unique_ptr<UpsProtocolBase> protokoll);
      bool read_ups_data();
      void update_sensors();

      // Veroeffentlicht den USB-Zustand. Bewusst getrennt von update_sensors():
      // das laeuft nur nach einem erfolgreichen Read, also nie im Fehlerfall --
      // genau dann ist der Grund aber interessant.
      void publish_usb_state();

      // Veroeffentlicht die Diagnosewerte (Alter des letzten Reads, vom Host-Stack
      // gefuehrte Geraete, freier interner Heap). Wie publish_usb_state() bewusst
      // unbedingt und getrennt von update_sensors(): genau im Ausfall sind das die
      // einzigen Werte, die die Komponente noch liefern kann.
      void publish_diagnostics();

      // V1 (Ausfall 2026-08-29): das Gegenstueck zu publish_diagnostics() fuer die
      // Nutzdaten-Entities. update_sensors() hat nur zwei Aufrufstellen, beide im
      // Erfolgszweig -- diese Methode ist der fehlende unbedingte Pfad, der sie bei
      // ausbleibendem Lesezyklus veraltet, waehrend die Diagnose-Entities unberuehrt
      // weitermelden. Flankengesteuert ueber payload_stale_published_, nicht je Poll.
      void publish_payload_staleness();

      // Timer polling methods
      void check_and_update_timers();
      bool has_active_timers() const;
      void set_fast_polling_mode(bool enable);
      
      // Verwirft gemerkten Namen und Protokollobjekt, wenn die USB-Identitaet (VID/PID)
      // nicht mehr die ist, fuer die sie gelten. Nur ein solcher Wechsel ist ein
      // Geraetetausch -- ein blosser Verbindungsabriss ist keiner. Ausgewertet wird nur
      // bei bestehender Verbindung: ohne sie sind VID/PID im Transport unzuverlaessig.
      void discard_protocol_on_device_change();

      // Einstieg in die Erholungsleiter. Wird auf jedem Zweig von update() gerufen,
      // damit kein Zweig die Ausloeser der Stufen verdecken kann. Die Tasks 6 und 7
      // haengen ihre Stufen hier an, nicht an einem einzelnen Zweig.
      //
      // true heisst: eine Stufe hat gerade den Bus in der Hand, dieser Poll liest
      // nicht. update() kehrt dann sofort zurueck.
      bool evaluate_recovery();

      // Erholungsstufe 1: prueft die Ausloeser und verwirft bei Bedarf das aktive
      // Protokollobjekt. Die eigentliche Arbeit macht redetect_protocol_slice() in den
      // folgenden update()-Aufrufen.
      void maybe_start_protocol_redetect();

      // Genau eine Scheibe der gezielten Neuerkennung, hoechstens ein Control-Transfer.
      // Liefert erst dann true, wenn active_protocol_ wieder steht.
      bool redetect_protocol_slice();

      // Aufsicht ueber die gerade laufende Stufe, vor allem anderen. Eine Stufe, deren
      // Vorbedingung mitten im Lauf entfaellt, wird hier beendet statt haengenzubleiben:
      // ein steckengebliebenes recovery_stage_ sperrt jede hoehere Stufe fuer immer, und
      // damit waere ausgerechnet die billigste Stufe der Leiter deren Grabstein.
      void supervise_recovery_stage();

      // Gemeinsamer Ausgang fuer jede Stufe, die nicht mehr weiterkommt: raeumt den
      // stufeneigenen Zustand ab, loggt den Grund und meldet den Durchlauf als beendet.
      // Jeder Merker, den eine Stufe setzt, wird genau hier wieder geloescht -- ein
      // zweiter Aufraeumpfad je Stufe waere der naechste, den jemand vergisst.
      //
      // grund bleibt der ausfuehrliche Freitext fuer den bestehenden last_recovery-Sensor
      // (Beweissicherung); grund_enum ist der zusaetzliche, maschinenlesbare Kanal fuer
      // DIAG-02 (last_recovery_reason) -- beide beschreiben denselben Abbruch, keiner
      // ersetzt den anderen.
      void abandon_recovery_stage(RecoveryStage stage, const char *grund, RecoveryFailureReason grund_enum);

      // Erholungsstufe 2: prueft die Ausloeser und beauftragt den Transport, das Geraet
      // zu schliessen und neu zu oeffnen. Hier laeuft kein einziger usb_host_*-Aufruf --
      // die Arbeit macht der usb_client_task, dieser Aufruf setzt nur die Flagge.
      void maybe_start_device_reopen();

      // Holt das Ergebnis eines laufenden Auftrags ab. false heisst "laeuft noch";
      // solange liest dieser Poll nicht, damit der Loop-Task dem Transport nicht in den
      // Wechsel hineinredet und die Vorbedingung ueberhaupt erreichbar bleibt.
      bool poll_device_reopen();

#if UPS_HID_ENABLE_PORT_POWER_CYCLE
      // Erholungsstufe 3: prueft die Ausloeser und beauftragt den Transport, den
      // Root-Port stromlos zu schalten und wieder einzuschalten. Auch hier laeuft kein
      // einziger usb_host_*-Aufruf auf dem Loop-Task -- die gesamte Zustandsmaschine
      // liegt im usb_lib_task, dieser Aufruf setzt nur die Flagge und weckt ihn. Nur
      // gebaut, wenn UPS_HID_ENABLE_PORT_POWER_CYCLE gesetzt ist -- auf dieser
      // Hardware ist das nie der Fall (M1).
      void maybe_start_port_power_cycle();

      // Holt das Ergebnis eines laufenden Zyklus ab. false heisst "laeuft noch".
      bool poll_port_power_cycle();

      // Liefert den Ausloesertext, wenn Stufe 3 einen Neustart beantragt (eigener
      // Fehlausgang, festsitzender Transport, verbrauchte Anlaeufe), sonst nullptr.
      // maybe_start_reboot() ruft dies unbedingt auf und behandelt einen Antrag als
      // eigenen Stufe-4-Ausloeser neben by_stage2_exhausted und by_age.
      const char *stage3_reboot_request() const;
#else
      // Ohne den Guard existiert Stufe 3 nicht -- also auch kein Antrag. Der
      // Inline-Rumpf haelt maybe_start_reboot() unabhaengig vom Guard-Zustand
      // uebersetzbar, ohne dass dort selbst ein #if stehen muesste.
      const char *stage3_reboot_request() const { return nullptr; }
#endif

      // Erholungsstufe 4: der letzte Ausweg, ein Geraeteneustart. Prueft die Ausloeser,
      // die Selbstbegrenzung und die Sperre gegen den Verlust eines echten LB, sichert
      // die Beweise und ruft dann App.safe_reboot(). Laeuft vollstaendig auf dem
      // Loop-Task -- aus einem USB-Task heraus liefe der Abbau der Komponenten in genau
      // den Tasks, die dabei abgebaut werden.
      void maybe_start_reboot();

      // Budget aus dem NVS holen. In setup(), vor allem anderen: ohne das Budget darf
      // Stufe 4 nicht anlaufen, und ein nicht geladenes Budget saehe aus wie ein volles.
      void load_reboot_budget();
      // Ein Budget ablegen. Der Aufrufer entscheidet, ob sofort nach NVS durchgeschrieben
      // wird (vor einem Neustart: ja -- danach gibt es keinen Aufrufer mehr, der es
      // nachholen koennte).
      //
      // Der Rueckgabewert ist nicht schmueckendes Beiwerk: false heisst, die
      // Selbstbegrenzung kann sich selbst nicht mehr garantieren. Vor einem Neustart ist
      // das ein Abbruchgrund -- ein Begrenzer, der bei eigenem Versagen durchlaesst, ist
      // keiner, und das Ergebnis waere genau die Bootschleife, gegen die Stufe 4 gebaut
      // ist.
      bool persist_reboot_budget(const RebootBudget &budget, bool sofort_schreiben);
      // Bequemlichkeit fuer die unkritischen Aufrufer: legt reboot_budget_ ab, ohne
      // durchzuschreiben. Ein Fehlschlag ist dort folgenlos -- das Budget waere beim
      // naechsten Start zu klein und nicht zu gross.
      void save_reboot_budget();
      // Aufsummierte Laufzeit im laufenden 24-h-Fenster; rollt das Fenster weiter, wenn
      // es abgelaufen ist.
      uint32_t reboot_window_elapsed_ms();
      // Darf jetzt ein automatischer Neustart laufen? Bei false steht in *grund, warum
      // nicht -- der Text geht ins Log und in die Entity.
      bool reboot_budget_allows(const char **grund);

      // Alterspruefung wie im NUT-Server (nut_server.cpp, ups_data_fresh()): sind die
      // zuletzt gelesenen Daten jung genug, um eine Aussage ueber den *jetzigen* Zustand
      // der USV zu tragen? Bewusst hier nachgebaut und nicht aus nut_server geholt:
      // ups_hid darf nicht von einem Verbraucher abhaengen, der optional ist.
      bool ups_data_fresh() const;

      // Der vollstaendige Zustand als eine Zeile, fuer Log, NVS und Entity. Ein
      // automatischer Neustart loescht sonst die einzige Spur des Ausfalls, den er
      // beheben soll -- das Log ueberlebt ihn nicht, die HA-Historie schon.
      void build_recovery_evidence(const char *ausloeser, char *out, size_t out_len) const;

      // Veroeffentlicht die Entities der Stufe 4 (Beweissicherung, "aufgegeben",
      // Neustartzaehler). Wie publish_usb_state() unbedingt und getrennt von
      // update_sensors(): genau im Ausfall laeuft update_sensors() nie.
      void publish_recovery_state();

      // Einen gescheiterten Erkennungsversuch verbuchen (Zaehler, Zeitstempel, ab der
      // Schwelle die Fehlermeldung nach aussen).
      void note_detect_failure();

      // ---- Erholung: Buchfuehrung (siehe RecoveryStage oben) ----
      // true, wenn die Stufe jetzt anlaufen darf, also ihre Sperrfrist abgelaufen ist.
      bool recovery_stage_due(RecoveryStage stage) const;
      // Anlauf verbuchen und die Stufe als laufend merken.
      void recovery_stage_begin(RecoveryStage stage);
      // Durchlauf als beendet verbuchen. Ab hier laeuft die Sperrfrist -- sie ist die
      // Pause zwischen zwei Durchlaeufen, nicht die Zeit ab deren Beginn.
      void recovery_stage_end(RecoveryStage stage);
      // Nach einem erfolgreichen Lesezyklus: alle Stufen auf Anfang. total_attempts
      // bleibt stehen, das ist die Historie ueber die gesamte Laufzeit.
      void recovery_reset();

      // Der Platz des *rufenden* Tasks, oder nullptr, wenn er keinen haelt. Eine Quelle
      // fuer alle Budgetfragen -- mehrere getrennte Suchen waeren die naechste Stelle,
      // an der eine von ihnen danebenliegt.
      const LoopBudgetSlot *loop_budget_slot_() const;

      // Restzeit des Budgets fuer den *rufenden* Task. UINT32_MAX heisst "fuer diesen
      // Task ist kein Budget armiert", 0 heisst "aufgebraucht".
      uint32_t loop_budget_rest_ms_() const;

      // Error rate limiting helpers
      bool should_log_error(ErrorRateLimit& limiter);
      void log_suppressed_errors(ErrorRateLimit& limiter);

    public:
      // ---- Zeitbudget des Loop-Tasks ----
      //
      // Warum es das gibt: jeder Control-Transfer wartet auf dem *rufenden* Task
      // (transport_esp32.cpp, xSemaphoreTake(done_sem, pdMS_TO_TICKS(timeout_ms))). Der
      // rufende Task ist hier der Loop-Task, und der ist beim Task-Watchdog angemeldet
      // (5 s, PANIC=y). Ein Lesezyklus setzt 14 Reportanfragen ab, jede mit zwei
      // Versuchen und je protocol_timeout -- konfiguriert 15 s, in Summe also bis zu
      // 420 s. Schon ein einziger stummer Report reicht fuer die Panik.
      //
      // Das Budget wird beim Betreten eines Durchlaufs armiert (LoopBudget) und von
      // hid_get_report()/hid_set_report() ausgewertet: sie kuerzen die Frist des
      // einzelnen Transfers auf die Restzeit und verweigern ihn, wenn nichts mehr uebrig
      // ist. Die Protokolle fragen zusaetzlich selbst (loop_budget_expired()), damit ein
      // abgebrochener Zyklus als solcher erkennbar ist statt als Reihe stummer Reports.
      //
      // **Das Budget gehoert dem Task, der es armiert hat.** Das ist keine Feinheit:
      // der NUT-Server fuehrt INSTCMD (beeper.*, test.*) in seinem eigenen Task aus
      // (nut_server.cpp, server_task -> handle_client -> execute_command), und der geht
      // ueber dieselben hid_set_report()-Wrapper. Ohne die Task-Bindung erbte ein
      // Kommando von dort die Restzeit eines gerade laufenden update() -- oder wuerde
      // rundheraus abgelehnt, weil dessen Budget schon aufgebraucht ist. Ein Kommando,
      // das an einer Frist scheitert, die einem anderen Task gehoert, waere ein Fehler,
      // den niemand mehr erklaeren kann.
      //
      // Fuer einen Task ohne armiertes Budget wird nichts gekuerzt: er ist beim
      // Task-Watchdog nicht angemeldet, die Frist gilt fuer ihn nicht.
      //
      // Belegt einen Platz fuer den rufenden Task und liefert dessen Nummer zurueck.
      // -1 heisst "kein eigener Platz belegt" und hat genau zwei Ursachen: der Task hat
      // schon einen (verschachtelte Klammer -- dann gilt weiter die aeussere Frist, und
      // die innere darf sie weder verlaengern noch beim Verlassen abraeumen), oder alle
      // Plaetze sind belegt. loop_budget_end(-1) tut folgerichtig nichts.
      int loop_budget_begin(bool lesezyklus);
      void loop_budget_end(int platz);
      // true, sobald die Frist des *rufenden* Tasks abgelaufen ist. Ohne armiertes
      // Budget immer false.
      bool loop_budget_expired() const;
      // Haelt der rufende Task ueberhaupt ein Budget? Gleichbedeutend mit "dieser Task
      // steht unter dem Task-Watchdog und darf nicht lange blockieren" -- die Frage,
      // die eine Geraetesequenz mit fester Wartezeit vor dem ersten Schritt stellen
      // muss (EatonProtocol::beeper_test() und die beiden gleichartigen).
      bool loop_budget_armed() const { return loop_budget_slot_() != nullptr; }
      // Die Frist, mit der ein Transfer jetzt noch losgeschickt werden darf:
      // min(wunsch, Restzeit). 0 heisst "gar nicht mehr".
      uint32_t loop_budget_remaining(uint32_t wunsch_ms) const;
      // Wurde im *zuletzt* abgeschlossenen Lesezyklus etwas wegen des Budgets
      // abgeschnitten? Geloescht beim Armieren des Lesezyklus, gelesen von
      // publish_usb_state() -- das laeuft am Anfang des naechsten update() und meldet
      // damit das Ergebnis des vorigen Durchlaufs.
      bool loop_budget_truncated() const { return loop_budget_truncated_.load(std::memory_order_relaxed); }
      // Von den Protokollen zu rufen, wenn sie wegen des Budgets abbrechen. Wirkt nur
      // innerhalb eines Lesezyklus: ein abgeschnittener Knopfdruck meldet sich selbst
      // ueber seinen Rueckgabewert und hat in einer Entity nichts verloren, die den
      // Lesezyklus beschreibt.
      void note_loop_budget_truncation();

      // RAII-Klammer um einen Durchlauf. Von Hand gepflegt waere das Armieren genau der
      // Merker, der eines Tages auf einem neu hinzugekommenen Ruecksprung stehenbleibt
      // -- und ein stehengebliebenes Budget kuerzte danach jeden Transfer auf 0.
      class LoopBudget {
       public:
        // LESEZYKLUS ist der Poll aus update(); nur er beschreibt den Abbruchmerker der
        // Entity usb_state. EINZELAKTION ist alles, was von aussen angestossen wird
        // (Knopf, Number-Entity) -- gleiche Frist, aber keine Aussage ueber den Zustand
        // des Lesepfads.
        enum class Art { LESEZYKLUS, EINZELAKTION };

        LoopBudget(UpsHidComponent *parent, Art art)
            : parent_(parent), platz_(parent->loop_budget_begin(art == Art::LESEZYKLUS)) {}
        LoopBudget(const LoopBudget &) = delete;
        LoopBudget &operator=(const LoopBudget &) = delete;
        ~LoopBudget() { parent_->loop_budget_end(platz_); }

       private:
        UpsHidComponent *parent_;
        int platz_;
      };

      // Transport abstraction methods (accessible by protocol classes)
      esp_err_t hid_get_report(uint8_t report_type, uint8_t report_id,
                             uint8_t* data, size_t* data_len, 
                             uint32_t timeout_ms = 1000);
      esp_err_t hid_set_report(uint8_t report_type, uint8_t report_id,
                             const uint8_t* data, size_t data_len,
                             uint32_t timeout_ms = 1000);
      esp_err_t get_string_descriptor(uint8_t string_index, std::string& result);
      
      // Transport information
      bool is_connected() const;
      uint16_t get_vendor_id() const; 
      uint16_t get_product_id() const;
      
      // Legacy compatibility for protocols
      bool is_device_connected() const { return is_connected(); }
      esp_err_t usb_get_string_descriptor(uint8_t string_index, std::string& result) {
        return get_string_descriptor(string_index, result);
      }
      

    private:
      // Internal helper methods
      void cleanup();
    };

    // Base class for UPS protocols
    class UpsProtocolBase
    {
    public:
      explicit UpsProtocolBase(UpsHidComponent *parent) : parent_(parent) {}
      virtual ~UpsProtocolBase() = default;

      virtual bool detect() = 0;
      virtual bool initialize() = 0;

      // Scheibenweise Erkennung fuer den Wiederanlauf nach einem Ausfall.
      //
      // detect() probiert mehrere Report-IDs am Stueck und blockiert dabei so lange,
      // wie das Geraet braucht. Auf dem Loop-Task ist das im Ausfall toedlich: der
      // Task-Watchdog steht auf 5 s mit PANIC=y (esphome/components/esp32/hal.cpp:47-54)
      // und wird waehrend eines update() von niemandem gefuettert. Deshalb zerlegt der
      // Wiederanlauf die Erkennung in Scheiben und fuehrt je update() genau eine aus.
      //
      // Die Vorgabe meldet ehrlich "kein Scheibenverfahren" (Scheibenzahl 0). Frueher
      // stand hier eine Scheibe, die den vollen detect() rief -- das bildete zwar das
      // alte Verhalten ab, verlegte aber genau die Blockade auf den Loop-Task, die die
      // Scheiben vermeiden sollen: fuer APC, CyberPower und Generic HID sind das
      // Dutzende Sekunden gegen ein 5-s-Watchdogfenster. Ein Protokoll ohne eigene
      // Zerlegung laesst die Erholungsstufe 1 jetzt einfach aus; die teureren Stufen
      // greifen ohnehin unabhaengig davon. Wer die Stufe fuer sein Protokoll haben
      // will, ueberschreibt beides -- EatonProtocol tut es.
      virtual uint8_t detect_slice_count() const { return 0; }
      virtual bool detect_slice(uint8_t /*index*/) { return false; }

      // Hat detect() alle Moeglichkeiten dieses Kandidaten durch?
      //
      // Gebraucht wird das von der Ersterkennung: sie haelt den Kandidaten ueber mehrere
      // update()-Aufrufe hinweg, weil das Zeitbudget des Loop-Tasks nicht fuer alle
      // Report-IDs auf einmal reicht. false heisst "unterbrochen, bitte noch einmal
      // rufen", true heisst "durch, der naechste Kandidat ist dran".
      //
      // Die Vorgabe ist true: wer sich keinen Fortschritt merkt, faengt beim naechsten
      // detect() ohnehin von vorne an, und ihn dann festzuhalten hiesse, ihn fuer immer
      // festzuhalten. Wer die Fortsetzung haben will, merkt sich den Stand und
      // ueberschreibt beides -- EatonProtocol tut es.
      virtual bool detect_exhausted() const { return true; }
      virtual bool read_data(UpsData &data) = 0;
      virtual DeviceInfo::DetectedProtocol get_protocol_type() const = 0;
      virtual std::string get_protocol_name() const = 0;
      
      // Beeper control methods
      virtual bool beeper_enable() { return false; }
      virtual bool beeper_disable() { return false; }
      virtual bool beeper_mute() { return false; }
      virtual bool beeper_test() { return false; }
      
      // UPS and battery test methods
      virtual bool start_battery_test_quick() { return false; }
      virtual bool start_battery_test_deep() { return false; }
      virtual bool stop_battery_test() { return false; }
      virtual bool start_ups_test() { return false; }
      virtual bool stop_ups_test() { return false; }
      
      // Timer polling method for real-time countdown
      virtual bool read_timer_data(UpsData &data) { return false; }
      
      // Delay configuration methods
      virtual bool set_shutdown_delay(int seconds) { return false; }
      virtual bool set_start_delay(int seconds) { return false; }
      virtual bool set_reboot_delay(int seconds) { return false; }

      // shutdown.return (06-02, P-03): nur Protokolle mit einem echten
      // Countdown-Readback ohne Vorgabe-Ersatz duerfen shutdown_return/Cancel/
      // die Automatik (06-04) und die neuen NUT-Werte (06-05) anbieten -- heute
      // nur Eaton. Vorgabe false haelt APC/CyberPower/Generic HID aussen vor.
      virtual bool supports_shutdown_return() const { return false; }
      // Liest 0x09/0x0A als Rohwert (Restsekunden, -1 = kein Countdown).
      // Liefert nur true, wenn BEIDE Werte gelesen werden konnten.
      virtual bool read_delay_countdowns(int32_t &shutdown_s, int32_t &start_s) { return false; }

      // Low battery threshold (NUT: battery.charge.low). Writes to the device,
      // so it belongs behind an explicit control, never in read_data().
      virtual bool set_battery_charge_low(int percent) { return false; }

    protected:
      UpsHidComponent *parent_;

      bool send_command(const std::vector<uint8_t> &cmd, std::vector<uint8_t> &response, uint32_t timeout_ms = 1000);
      std::string bytes_to_string(const std::vector<uint8_t> &data);
    };


  } // namespace ups_hid
} // namespace esphome