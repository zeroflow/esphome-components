#pragma once

#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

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

namespace esphome
{
  namespace ups_hid
  {

    static const char *const TAG = "ups_hid";
    
    // Forward declarations
    class UpsProtocolBase;
    class IUsbTransport;

    // ==================== Erholung nach einem USB-Ausfall ====================
    //
    // Die Stufen eskalieren: jede greift tiefer in den USB-Stack ein als die vorige,
    // kostet mehr und wird erst versucht, wenn die billigeren nichts gebracht haben.
    // Der Zahlenwert ist zugleich der Index in UpsHidComponent::recovery_ und in
    // RECOVERY_POLICY -- die Reihenfolge darf deshalb nicht umsortiert werden.
    //
    // Umgesetzt ist bisher nur Stufe 1. Die Stufen 2 bis 4 stehen hier schon, weil sie
    // dieselbe Buchfuehrung benutzen werden; Herleitung und genaue Abfolge stehen in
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
    //   vorhanden, wenn Task 5 sie braucht.
    // Stufen 2 bis 4: aus docs/hid-robustheit.md, Abschnitt 5 uebernommen -- Stufe 3
    //   hoechstens ein Zyklus je 10 min, Stufe 4 hoechstens zwei Neustarts mit 10 min
    //   Abstand. Sie sind noch nicht in Betrieb; die Tasks 6 und 7 bestaetigen sie.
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

    class UpsHidComponent : public PollingComponent
    {
    public:
      UpsHidComponent() = default;
      ~UpsHidComponent() = default;

      void setup() override;
      void update() override;
      void dump_config() override;
      float get_setup_priority() const override { return setup_priority::DATA; }

      // Configuration setters with validation
      void set_simulation_mode(bool simulation_mode) { simulation_mode_ = simulation_mode; }

      // Schalter fuer Erholungsstufe 3 (Root-Port stromlos schalten). Standard ist aus,
      // und das ist keine Vorsicht auf Verdacht: die Messungen M1 bis M3 aus
      // docs/hid-robustheit.md, Abschnitt 8, sind noch nicht gemacht. Ob DISCONNINT auf
      // dieser Hardware beim Loeschen von PRTPWR ueberhaupt feuert, belegt kein
      // Datenblatt, sondern nur ein Kommentar von Espressif (hcd_dwc.c:1233). Faellt der
      // Zyklus hier durch, laeuft er ins Leere -- und ein Erholungszyklus, der ins Leere
      // laeuft, ist schlimmer als keiner, weil er das Neustart-Budget verbrennt.
      //
      // Ist der Schalter aus, wird der Zyklus nie ausgeloest; die Zustandsmaschine ist
      // gebaut, aber schlafend.
      void set_usb_recovery(bool usb_recovery) { usb_recovery_ = usb_recovery; }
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

      // Siehe set_usb_recovery(). Aus, bis M1 bis M3 am Geraet gemessen sind.
      bool usb_recovery_{false};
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

      // Zustand der scheibenweisen Neuerkennung (Stufe 1). Der Kandidat wird ueber
      // mehrere update()-Aufrufe hinweg gehalten und erst nach einer erfolgreichen
      // Scheibe nach active_protocol_ uebernommen. Bis dahin bleibt active_protocol_
      // leer -- niemand soll ueber ein halb aufgebautes Protokollobjekt lesen.
      std::unique_ptr<UpsProtocolBase> redetect_protocol_;
      uint8_t redetect_slice_{0};
      // Damit "Protokoll kennt kein Scheibenverfahren" nicht bei jedem Poll im Log
      // steht. Wird von recovery_reset() zurueckgesetzt.
      bool redetect_unsupported_logged_{false};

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
      UpsData ups_data_;
      mutable std::mutex data_mutex_;  // Protect ups_data_ access
      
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
      bool detect_protocol();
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
      void abandon_recovery_stage(RecoveryStage stage, const char *grund);

      // Erholungsstufe 2: prueft die Ausloeser und beauftragt den Transport, das Geraet
      // zu schliessen und neu zu oeffnen. Hier laeuft kein einziger usb_host_*-Aufruf --
      // die Arbeit macht der usb_client_task, dieser Aufruf setzt nur die Flagge.
      void maybe_start_device_reopen();

      // Holt das Ergebnis eines laufenden Auftrags ab. false heisst "laeuft noch";
      // solange liest dieser Poll nicht, damit der Loop-Task dem Transport nicht in den
      // Wechsel hineinredet und die Vorbedingung ueberhaupt erreichbar bleibt.
      bool poll_device_reopen();

      // Erholungsstufe 3: prueft die Ausloeser und beauftragt den Transport, den
      // Root-Port stromlos zu schalten und wieder einzuschalten. Auch hier laeuft kein
      // einziger usb_host_*-Aufruf auf dem Loop-Task -- die gesamte Zustandsmaschine
      // liegt im usb_lib_task, dieser Aufruf setzt nur die Flagge und weckt ihn.
      void maybe_start_port_power_cycle();

      // Holt das Ergebnis eines laufenden Zyklus ab. false heisst "laeuft noch".
      bool poll_port_power_cycle();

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

      // Error rate limiting helpers
      bool should_log_error(ErrorRateLimit& limiter);
      void log_suppressed_errors(ErrorRateLimit& limiter);

    public:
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