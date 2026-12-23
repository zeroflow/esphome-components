#include "ups_hid.h"
#include "constants_ups.h"
#include "transport_factory.h"
#include "transport_simulation.h"
#ifdef USE_ESP32
#include "transport_esp32.h"
#endif
#include "protocol_factory.h"
#include "protocol_apc.h"
#include "protocol_cyberpower.h"
#include "protocol_eaton.h"
 
#include "protocol_generic.h"
#ifdef USE_NUMBER
#include "control_number.h"
#endif
#include "esphome/core/log.h"
#include "esphome/core/application.h"
#ifdef USE_ESP32
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#endif
#include <algorithm>
#include <functional>
#include <cmath>
#include <cstdint>
#include <cstdio>

namespace esphome {
namespace ups_hid {

void UpsHidComponent::setup() {
  ESP_LOGCONFIG(TAG, log_messages::SETTING_UP);

  // Anders als reboot_budget_ liegt der letzte Fehlergrund (DIAG-02) nicht im NVS -- ein
  // Neustart loescht die Vorgeschichte legitim mit, denn last_recovery traegt die
  // ausfuehrliche Beweissicherung dieses Neustarts bereits ueber die Grenze hinweg.
  // Explizit statt nur ueber den Default-Initialisierer in ups_hid.h, damit dieser
  // Startzustand hier direkt sichtbar ist.
  last_failure_reason_ = RecoveryFailureReason::NONE;

  // Vor allem anderen, und ausdruecklich vor dem mark_failed() darunter: das Budget der
  // Stufe 4 ist der einzige Zustand, der einen Neustart ueberlebt, und ein nicht
  // geladenes Budget saehe aus wie ein volles. Kommt die Komponente hier gar nicht
  // hoch, ist das Budget zwar folgenlos -- aber die Beweissicherung des letzten
  // Neustarts soll trotzdem nach aussen gehen, und genau dann ist sie am wichtigsten.
  load_reboot_budget();

  if (!initialize_transport()) {
    ESP_LOGE(TAG, log_messages::TRANSPORT_INIT_FAILED);
    mark_failed();
    return;
  }
  
  // Protocol detection is deferred to update() method to handle asynchronous USB enumeration
  ESP_LOGCONFIG(TAG, log_messages::SETUP_COMPLETE);
}

// Dauer der laufenden Fehlerserie in Sekunden. 0 heisst "die Serie faengt gerade
// erst an" und ist von "keine Serie" nicht zu unterscheiden -- das ist gewollt, der
// Wert steht nur neben dem Zaehler im Log.
static uint32_t failure_series_seconds(uint32_t since_ms) {
  return since_ms == 0 ? 0 : (millis() - since_ms) / 1000;
}

void UpsHidComponent::update() {
  // Zuerst und bedingungslos: der USB-Zustand ist gerade dann die einzige
  // Information, wenn unten sofort abgebrochen wird.
  publish_usb_state();

  // V3(b) (Ausfall 2026-08-29): das 24-h-Fenster bisher nur ausgewertet, wenn
  // maybe_start_reboot() ueberhaupt erreicht wurde (hinter dessen eigenem
  // Ausloeser-Check) -- im gesunden Betrieb rollte es nie weiter, egal wie viel
  // Laufzeit verging. Vor publish_diagnostics(), damit Aufgabe 4 den frisch
  // gerollten Wert veroeffentlicht, nicht den vom vorigen Durchlauf. Billig: der
  // einzige Schreibpfad liegt im Ablaufzweig von reboot_window_elapsed_ms() und
  // greift nur, wenn dort ueberhaupt etwas ungleich null steht -- hoechstens einmal
  // je 24 h Laufzeit, nicht bei jedem Poll.
  reboot_window_elapsed_ms();

  publish_diagnostics();
  publish_recovery_state();

  // D-13 (06-04): unbedingt aus update(), wie publish_recovery_state() -- so
  // steht nach dem Boot "keiner" (Ausloeser) statt einer leeren Entity in HA.
  // shutdown_return()/shutdown_return_cancel() rufen dieselbe Methode
  // zusaetzlich unmittelbar selbst, VOR dem ersten SET_REPORT (P-15).
  publish_shutdown_return_state_();

  // V1 (Ausfall 2026-08-29): im selben unbedingten Block wie die drei publish_* oben
  // und aus demselben Grund -- das ist genau der fehlende zweite Aufrufpfad, der die
  // Nutzdaten-Entities bei ausbleibendem Lesezyklus veraltet, waehrend update_sensors()
  // nur im Erfolgszweig laeuft.
  publish_payload_staleness();

  // Erst nach dem Veroeffentlichen erhoehen: so zeigt die Entity im Normalbetrieb
  // stabil 0 und aendert sich nicht bei jedem Poll. Die Erhoehung steht bewusst vor
  // allen Ruecksprungpunkten, damit sie auch den Zweig "Transport getrennt" erfasst --
  // sonst waere ausgerechnet der stille Dauerausfall der einzige, der nicht zaehlt.
  cycles_since_read_++;

  // Ab hier laeuft die Uhr. Alles, was dieser Durchlauf noch am USB-Bus tut -- Lesen,
  // Ersterkennung, Erkennungsscheiben, Timerabfrage --, teilt sich
  // timing::LOOP_BUDGET_MS. Die Klammer steht bewusst *hinter* den vier publish_*:
  // die veroeffentlichen das Ergebnis des vorigen Durchlaufs, einschliesslich seines
  // Abbruchmerkers, und ihn vorher zu loeschen hiesse, ihn nie zu zeigen.
  LoopBudget budget(this, LoopBudget::Art::LESEZYKLUS);

  // Vor der Erholung: gehoeren gemerkter Name und Protokollobjekt ueberhaupt noch zu dem
  // Geraet, das am Bus haengt? Die Antwort steht in der USB-Identitaet, und sie muss vor
  // evaluate_recovery() feststehen -- sonst liefe Stufe 1 mit dem Namen des alten Geraets
  // an und verbrauchte einen Anlauf ihrer Sperrfrist fuer ein Protokoll, das ohnehin
  // gleich verworfen wird. Meldet der Transport keine benutzbare Verbindung, kehrt die
  // Pruefung sofort zurueck -- ohne Verbindung sagen VID/PID nichts ueber das Geraet aus,
  // mit dem geredet wird.
  discard_protocol_on_device_change();

  // Die Ausloeserpruefung der Erholung steht hier: vor jeder Verzweigung und vor jedem
  // Ruecksprung. Frueher stand sie im Lese-Fehlerzweig, und genau der wird im Ausfall
  // unerreichbar -- sobald Stufe 1 active_protocol_ verwirft, nimmt update() den
  // Erkennungszweig und kehrt dort zurueck. Es waere fuer immer bei Stufe 1 geblieben,
  // und die Stufen 2 bis 4 waeren unausloesbar gewesen, egal was die Tasks 5 bis 7
  // bauen. Ein Ausfall ist ausserdem nicht an einen Zweig gebunden: der stille Fall
  // steckt im Zweig "Transport getrennt" darunter, und gerade dort muessen die
  // spaeteren Stufen greifen.
  //
  // Kehrt sie true zurueck, hat eine Stufe gerade den Bus in der Hand -- Stufe 2 laesst
  // den usb_client_task das Geraet schliessen und neu oeffnen. In diesen Zyklen liest
  // update() nicht: waehrend eines Wechsels ist jede Antwort entweder ausgeblieben oder
  // nicht zuzuordnen, und jeder Transfer, den der Loop-Task dazwischenschiebt, haelt die
  // Vorbedingung inflight_control() == 0 laenger unerfuellt. Die Wartezeit ist begrenzt:
  // der Auftrag endet spaetestens nach recovery::STAGE2_INFLIGHT_WAIT_MS, also nach
  // zwei Poll-Intervallen.
  if (evaluate_recovery()) {
    return;
  }

  if (!transport_ || !transport_->is_connected()) {
    // Gemerkter Name und Protokollobjekt bleiben hier bewusst stehen. Der Name wurde an
    // dieser Stelle einmal geleert, damit nach einem Geraetetausch nicht das falsche
    // Protokoll festgenagelt wird. Der Zweck ist richtig, die Stelle war es nicht: ein
    // leerer Name laesst einen laufenden Ausfall fuer update() wie einen Erststart
    // aussehen und macht damit den Factory-Zweig im Betrieb erreichbar. Der geht ueber
    // EatonProtocol::detect() -- vier Report-IDs x zwei Versuche x protocol_timeout
    // (konfiguriert 15 s) = bis zu 120 s Blockade auf dem Loop-Task, gegen ein
    // Watchdogfenster von 5 s mit Panik.
    //
    // Ein Abriss ist ausserdem gar kein Beleg dafuer, dass danach etwas anderes am Bus
    // haengt -- das belegt erst die Identitaet nach der Neu-Enumeration. Genau die prueft
    // discard_protocol_on_device_change() weiter oben, und nur dort werden Name und
    // Protokollobjekt verworfen.

    // Device not connected yet - normal during startup or after disconnection
    ESP_LOGD(TAG, "%s (%s)", log_messages::WAITING_FOR_DEVICE,
             transport_ ? transport_->get_connection_reason().c_str() : "no transport");
    return;
  }
  
  // Check if protocol detection is needed
  if (!active_protocol_) {
    if (!last_good_protocol_name_.empty()) {
      // Wiederanlauf nach einem Ausfall: gezielt das zuletzt erfolgreiche Protokoll,
      // eine Scheibe je Poll. Fehlschlaege verbucht redetect_protocol_slice() selbst.
      if (redetect_protocol_slice()) {
        ESP_LOGI(TAG, log_messages::PROTOCOL_DETECTED);
        detect_failures_ = 0;
        detect_failure_since_ms_ = 0;
        status_clear_error();
      }

      // In jedem Fall zurueck, auch nach einem Treffer. Gelesen wird erst beim
      // naechsten Poll: read_ups_data() arbeitet mit protocol_timeout (konfiguriert
      // sind 15 s) je Report, und das gehoert nicht in denselben update()-Aufruf wie
      // eine Erkennungsscheibe. Nur so bleibt die Zusage dieses Pfades -- hoechstens
      // ein Control-Transfer und damit hoechstens 1 s Blockade je Durchlauf -- fuer
      // den ganzen Durchlauf gueltig und nicht bloss fuer die Scheibe selbst.
      return;
    }

    // Harte Sperre des Factory-Zweigs, sobald die Factory seit dem Systemstart einmal
    // gefuendig war. "Kein Protokollobjekt und kein bewaehrter Name" ist danach kein
    // Erststart mehr, sondern ein laufender Ausfall -- und der darf hier nicht in
    // detect_protocol() laufen: create_for_vendor() ruft EatonProtocol::detect() (vier
    // Report-IDs x zwei Versuche x protocol_timeout 15 s = bis zu 120 s) und probiert
    // danach den Generic-HID-Fallback, der auf Eaton-Geraeten ohnehin in den
    // Task-Watchdog laeuft (eaton-ellipse-eco.yaml:66-67). Beides auf dem Loop-Task,
    // gegen 5 s mit Panik. Die Sperre ist die zweite Haelfte des Fixes: die erste haelt
    // den gemerkten Namen ueber einen Abriss hinweg, diese hier faengt auch den Rest.
    //
    // Hierher fuehrt danach nur noch der Geraetewechsel aus
    // discard_protocol_on_device_change(). Fuer das neue Geraet holt die Ersterkennung
    // der Neustart der Stufe 4 (Task 7) nach -- der laeuft sie aus einem frischen Boot
    // heraus, wo sie hingehoert. Bis dahin steht kein Protokoll bereit, und der
    // NUT-Server meldet ueber die Alterspruefung aus Task 1 DATA-STALE. Das ist die
    // richtige Aussage: ueber ein unbekanntes Geraet ist nichts bekannt.
    if (initial_detect_done_) {
      ESP_LOGD(TAG, "Kein bewaehrtes Protokoll gemerkt -- die Factory bleibt im Betrieb "
                    "gesperrt, die Erholungsstufen uebernehmen");
      return;
    }

    // Erststart: es ist nicht bekannt, was am Bus haengt, also darf die Factory
    // suchen. Nur hier ist der Generic-HID-Fallback ueberhaupt erreichbar -- und nur
    // hier ist er richtig.
    ESP_LOGI(TAG, log_messages::ATTEMPTING_DETECTION);
    if (!detect_protocol()) {
      note_detect_failure();
      return;
    }

    // Ab jetzt ist bekannt, was am Bus haengt; jeder weitere Durchlauf durch diesen
    // Zweig waere ein Ausfall und kein Erststart.
    initial_detect_done_ = true;

    ESP_LOGI(TAG, log_messages::PROTOCOL_DETECTED);
    detect_failures_ = 0;
    detect_failure_since_ms_ = 0;
    // Gegenstueck zu status_set_error(): ohne das bliebe die Fehleranzeige stehen,
    // obwohl die Komponente laengst wieder liest.
    status_clear_error();
  }
  
  // Normal data reading with active protocol
  if (read_ups_data()) {
    update_sensors();

    // shutdown_return (06-02, P-03): das Protokoll gerade jetzt gefragt, nicht
    // gecacht -- ein Protokollwechsel (discard_protocol_on_device_change())
    // soll sofort wirken, nicht erst nach dem naechsten Poll.
    shutdown_return_supported_.store(active_protocol_->supports_shutdown_return(), std::memory_order_relaxed);

    // Erst jetzt gilt das Protokoll als bewaehrt. Frueher stand das in
    // detect_protocol(): eine Erkennung beweist aber nur, dass ein einziger Report
    // geantwortet hat -- dass dieses Protokoll die Daten dieses Geraets auch wirklich
    // lesen kann, beweist erst ein vollstaendiger Lesezyklus. Nur ein so bestaetigter
    // Name darf den Wiederanlauf steuern, sonst nagelt eine Zufallsantwort das falsche
    // Protokoll fest.
    last_good_protocol_name_ = active_protocol_->get_protocol_name();

    read_failures_ = 0;
    read_failure_since_ms_ = 0;
    cycles_since_read_ = 0;
    last_successful_read_.store(millis(), std::memory_order_relaxed);
    recovery_reset();
    status_clear_error();
    
    // Check for timer updates (fast polling during countdowns)
    check_and_update_timers();

    // shutdown_return-Automatik (06-03, R2-R4): letzte Anweisung des
    // Erfolgszweigs, damit sie mit den frischesten Daten dieses Lesezyklus
    // arbeitet (is_on_battery()/is_low_battery()/Readback 0x09).
    evaluate_shutdown_return_trigger_();
  } else {
    if (read_failures_ == 0) {
      read_failure_since_ms_ = millis();
    }
    read_failures_++;
    ESP_LOGW(TAG, log_messages::READ_FAILED, static_cast<unsigned>(read_failures_),
             static_cast<unsigned>(failure_series_seconds(read_failure_since_ms_)));
    
    // Hier stand ein Protokoll-Reset nach sechs Fehlschlaegen, gefolgt von
    // consecutive_failures_ = 0. Der Reset lief ueber die Factory und damit ueber den
    // Generic-HID-Fallback, und das Nullsetzen machte die Anzeige im Dauerausfall
    // unbrauchbar. Beides uebernimmt jetzt die Erholung -- ausgeloest weiter oben in
    // evaluate_recovery(), das auf jedem Zweig von update() erreicht wird und nicht
    // nur auf diesem.
  }
}

void UpsHidComponent::note_detect_failure() {
  if (detect_failures_ == 0) {
    detect_failure_since_ms_ = millis();
  }
  detect_failures_++;
  ESP_LOGW(TAG, log_messages::DETECTION_FAILED, static_cast<unsigned>(detect_failures_),
           static_cast<unsigned>(failure_series_seconds(detect_failure_since_ms_)));

  if (detect_failures_ > max_consecutive_failures_) {
    // Hier stand mark_failed(). Das setzt das Poll-Intervall dauerhaft auf
    // SCHEDULER_DONT_RUN (core/scheduler.h:380-387) -- update() lief danach nie wieder
    // an. Damit war jede Erholung unerreichbar und die Diagnose-Entities froren auf
    // ihrem letzten Wert ein, obwohl genau dann jemand zusieht. status_set_error()
    // meldet denselben Fehler nach aussen (Status-LED, API), laesst den Poller aber
    // weiterlaufen. Der Aufruf ist idempotent: set_status_flag_() kehrt frueh zurueck,
    // wenn das Flag schon steht (component.cpp:294-296), es gibt also keinen Log-Sturm.
    ESP_LOGE(TAG, log_messages::TOO_MANY_FAILURES);
    status_set_error(LOG_STR("UPS-Protokollerkennung scheitert dauerhaft"));
  }
}

void UpsHidComponent::discard_protocol_on_device_change() {
  // Ausgewertet wird nur, solange der Transport eine benutzbare Verbindung meldet. Sonst
  // sagt device_.vendor_id/product_id nichts ueber das Geraet aus, mit dem hier geredet
  // wird: der Transport traegt beide schon aus dem Deskriptor ein
  // (transport_esp32.cpp:962), also *vor* Klassenpruefung, Interface-Claim und
  // Endpunktsuche, und laesst sie nach einem abgewiesenen Geraet stehen
  // (:1008-1029) -- handle_device_gone() raeumt sie danach nicht mehr auf, weil das
  // Handle schon verworfen ist. Ein kurz angestecktes fremdes Geraet oder eine auf halbem
  // Weg gescheiterte Enumeration saehe ohne diese Pruefung wie ein Geraetetausch aus. Die
  // Folge waere der schlimmstmoegliche Zustand: Protokoll und Name verworfen, waehrend
  // initial_detect_done_ gesetzt bleibt -- also keine Erholung mehr bis zum Neustart von
  // Hand. Genau dagegen ist dieser ganze Umbau gebaut.
  if (!transport_ || !transport_->is_connected()) {
    return;
  }

  const uint16_t vendor_id = transport_->get_vendor_id();
  const uint16_t product_id = transport_->get_product_id();

  // Nicht redundant zur Pruefung oben, sondern deren Rennfenster: is_connected() liest
  // Atomics, die beiden Getter greifen danach auf device_mutex_ zu. Dazwischen kann
  // handle_device_gone() gelaufen sein und beide Werte genullt haben
  // (transport_esp32.cpp:1055-1057). 0/0 heisst dann "kein Geraet mehr da" und ist kein
  // Geraetewechsel -- die zuletzt bekannte Identitaet bleibt stehen, sonst saehe die
  // naechste Wiederverbindung wie ein Tausch aus.
  if (vendor_id == 0 && product_id == 0) {
    return;
  }

  if (device_identity_known_ && (vendor_id != known_vendor_id_ || product_id != known_product_id_)) {
    // Jetzt haengt wirklich ein anderes Geraet am Bus als das, fuer das der gemerkte Name
    // und das Protokollobjekt gelten. Nur hier gehoeren beide verworfen: ein
    // Eaton-Protokoll auf einem fremden Geraet wuerde dessen Report 0x01 als
    // Eaton-Statusreport lesen und daraus OL/OB erfinden -- genau die Falschmeldung, die
    // Randbedingung 2 verbietet. Die Ersterkennung fuer das neue Geraet holt der Neustart
    // der Stufe 4 nach; im Betrieb bleibt die Factory gesperrt, siehe update().
    ESP_LOGW(TAG, "Geraetewechsel am Bus: 0x%04X:0x%04X statt 0x%04X:0x%04X -- Protokoll '%s' "
                  "verworfen, Ersterkennung erst nach einem Neustart",
             vendor_id, product_id, known_vendor_id_, known_product_id_,
             last_good_protocol_name_.empty() ? "(keines gemerkt)" : last_good_protocol_name_.c_str());
    last_good_protocol_name_.clear();
    active_protocol_.reset();

    // Ein laufender Scheibendurchgang gilt damit als beendet -- sein Kandidat gehoert zum
    // alten Geraet. recovery_stage_end() wie an jedem anderen Ausgang der Stufe, sonst
    // bliebe recovery_stage_ auf 1 stehen und die usb_state-Entity meldete einen Anlauf,
    // den es nicht mehr gibt.
    if (redetect_protocol_) {
      redetect_protocol_.reset();
      recovery_stage_end(RecoveryStage::REDETECT_PROTOCOL);
    }
    redetect_slice_ = 0;

    // Dasselbe fuer einen halb durchgelaufenen Kandidaten der Ersterkennung: sein Stand
    // gilt fuer das alte Geraet. Bliebe er stehen, setzte die naechste Ersterkennung bei
    // einer Report-ID fort, die fuer das neue Geraet nie geprueft wurde.
    detect_candidate_.reset();
    detect_candidate_index_ = 0;
  }

  known_vendor_id_ = vendor_id;
  known_product_id_ = product_id;
  device_identity_known_ = true;
}

void UpsHidComponent::abandon_recovery_stage(RecoveryStage stage, const char *grund,
                                              RecoveryFailureReason grund_enum) {
  // Der eine Ausgang fuer jede Stufe, die nicht mehr weiterkommt. Jede Stufe raeumt hier
  // ihren eigenen Zustand ab; ein zweiter Aufraeumpfad je Stufe waere genau der, den
  // beim naechsten Umbau jemand vergisst.
  switch (stage) {
    case RecoveryStage::REDETECT_PROTOCOL:
      // Der halb gepruefte Kandidat gehoert zu einem Durchgang, der nicht zu Ende gefuehrt
      // wird. active_protocol_ bleibt leer -- der naechste Durchgang faengt von vorn an.
      redetect_protocol_.reset();
      redetect_slice_ = 0;
      break;

    case RecoveryStage::REOPEN_DEVICE:
      // Den Auftrag beim Transport ausdruecklich zurueckziehen, sonst bliebe
      // reopen_result() fuer immer PENDING und jeder weitere Auftrag wuerde abgelehnt.
      if (transport_ != nullptr) {
        transport_->abandon_device_reopen();
      }
      // Ein abgebrochener Durchlauf beweist nichts ueber einen haengenden Transfer. Bliebe
      // der Merker stehen, uebersprunge Stufe 3 die billigere Stufe 2 auf Dauer.
      reopen_blocked_inflight_ = false;
      break;

    case RecoveryStage::PORT_POWER_CYCLE:
      // Bis Plan 260829-d71, Aufgabe 5b stand hier: "ohne UPS_HID_ENABLE_PORT_POWER_CYCLE
      // setzt recovery_stage_ ihn nie -- dieser Zweig ist auf dieser Hardware
      // unerreichbar." Das gilt seit Commit 1da7663 nicht mehr: der Guard steht auf 1,
      // maybe_start_port_power_cycle() (hinter demselben Guard) kann recovery_stage_
      // jetzt tatsaechlich auf PORT_POWER_CYCLE setzen, und dieser Zweig laeuft damit im
      // echten Betrieb. Der Aufraeumpfad selbst war immer richtig -- nur nie erreicht.
      //
      // Denselben Weg zurueck wie Stufe 2: den Auftrag beim Transport ausdruecklich
      // zurueckziehen. Der Aufruf raeumt dort die Auftragsflagge, die Stufenvariable der
      // Zustandsmaschine *und* all_free_seen_ ab -- letzteres setzt sonst niemand
      // zurueck, und ein stehengebliebenes all_free_seen_ liesse den naechsten Zyklus in
      // Schritt 6 ein altes Ereignis sehen und sofort weiterlaufen.
      //
      // Laeuft die Zustandsmaschine wirklich noch am Port, bleibt der Auftrag dort
      // stehen und wird von ihren eigenen Fristen beendet. Das ist Absicht: einen Port
      // mitten im Zyklus zurueckzulassen, weil eine Aufsicht von aussen die Geduld
      // verliert, waere schlimmer als der Ausfall.
      if (transport_ != nullptr) {
        transport_->abandon_port_power_cycle();
      }
      break;

    case RecoveryStage::REBOOT:
      // Kein stufeneigener Zustand zum Abraeumen: Stufe 4 haelt nichts, was zwischen zwei
      // Polls stehenbleiben koennte. Ihr Budget liegt im NVS und gehoert ausdruecklich
      // *nicht* hierher -- es beschreibt die Vorgeschichte und nicht den abgebrochenen
      // Durchlauf; ein Abbruch, der das Budget zuruecksetzt, waere die Bootschleife.
      //
      // Der case steht trotzdem, und er ist erreichbar: zwischen recovery_stage_begin()
      // und App.safe_reboot() liegen Beweissicherung und NVS-Schreibvorgang. Kaeme der
      // Neustart dort nicht zustande, faenge der Zeitdeckel in supervise_recovery_stage()
      // die Stufe hier ab, statt recovery_stage_ fuer immer auf 4 stehenzulassen.
      break;

    default:
      break;
  }

  ESP_LOGW(TAG, "Erholung Stufe %u abgebrochen: %s", static_cast<unsigned>(stage), grund);
  // DIAG-02: der maschinenlesbare Kanal neben dem Freitext oben. Wird hier und nur hier
  // gesetzt -- diese Funktion ist der eine Ausgang jeder gescheiterten Stufe.
  last_failure_reason_ = grund_enum;
  recovery_stage_end(stage);
}

void UpsHidComponent::supervise_recovery_stage() {
  const RecoveryStage stage = recovery_stage_;
  if (stage == RecoveryStage::NONE) {
    return;
  }

  // Stufenspezifisch: kann die laufende Stufe ueberhaupt noch vorankommen?
  //
  // Stufe 1 arbeitet in Scheiben, und ihre Scheiben liegen in update() *hinter* dem
  // Ruecksprung "Transport meldet getrennt". Faellt die Verbindung mitten im Durchgang
  // weg, wird nie wieder eine Scheibe gefahren: recovery_stage_ bliebe auf 1 stehen, und
  // maybe_start_device_reopen() lehnte jeden Anlauf ab, weil eine Stufe laeuft. Die
  // billigste Stufe der Leiter wuerde dauerhaft die naechste blockieren -- und zwar
  // ausgerechnet in dem Zustand, fuer den die naechste gebaut ist.
  if (stage == RecoveryStage::REDETECT_PROTOCOL && (!transport_ || !transport_->is_connected())) {
    abandon_recovery_stage(stage, "Transport meldet getrennt, es kommt keine Scheibe mehr",
                            RecoveryFailureReason::TRANSPORT_DISCONNECTED);
    return;
  }

  // Stufe 3 laeuft vollstaendig im usb_lib_task und hat fuer jede ihrer vier
  // Wartephasen eine eigene Frist -- die stufenspezifische Aufsicht liegt also dort und
  // nicht hier; die Notbremse der Komponente steht in poll_port_power_cycle(). Was hier
  // bleibt, ist die eine Vorbedingung, die die Komponente selbst pruefen kann: ohne
  // Transport kommt nie wieder ein Ergebnis, und ohne Ergebnis stuende recovery_stage_
  // fuer immer auf 3.
  //
  // Bis Plan 260829-d71, Aufgabe 5b stand hier: "ohne UPS_HID_ENABLE_PORT_POWER_CYCLE ist
  // dieser Zweig unerreichbar -- stage steht nie auf PORT_POWER_CYCLE, weil nichts diese
  // Stufe je startet." Das gilt seit Commit 1da7663 nicht mehr: der Guard steht auf 1,
  // und sobald maybe_start_port_power_cycle() die Stufe startet, laeuft diese Pruefung
  // im echten Betrieb mit.
  if (stage == RecoveryStage::PORT_POWER_CYCLE && !transport_) {
    abandon_recovery_stage(stage, "kein Transport mehr, der den Zyklus beantworten koennte",
                            RecoveryFailureReason::NO_TRANSPORT);
    return;
  }

  // Stufe 4 braucht keinen eigenen Zweig: sie haelt keinen Zustand, der zwischen zwei
  // Polls stehenbleiben kann, und zwischen ihrem recovery_stage_begin() und dem
  // App.safe_reboot() liegt nur die Beweissicherung. Bleibt sie dort wider Erwarten
  // stehen, faengt sie der Zeitdeckel darunter ab -- das ist genau der Fall, fuer den
  // er da ist.

  // Der Deckel darueber, unabhaengig von jedem Grund, an den jemand gedacht hat. Er muss
  // den laengsten regulaeren Durchlauf ueberdauern -- Stufe 1 sind acht Scheiben zu je
  // einem Poll --, deshalb zusaetzlich gegen das tatsaechliche Poll-Intervall gerechnet.
  const uint8_t idx = static_cast<uint8_t>(stage);
  const uint32_t running_ms = millis() - recovery_[idx].last_attempt_ms;
  const uint32_t limit_ms = std::max(recovery::STAGE_RUNTIME_LIMIT_MS, 16 * get_update_interval());
  if (running_ms > limit_ms) {
    abandon_recovery_stage(stage, "Zeitdeckel ueberschritten, die Stufe kommt nicht zum Ende",
                        RecoveryFailureReason::TIME_BUDGET_EXCEEDED);
  }
}

bool UpsHidComponent::evaluate_recovery() {
  // Einstieg in die Erholungsleiter. Wird auf jedem Zweig von update() erreicht -- das
  // ist der ganze Zweck dieser Funktion, siehe die Begruendung an der Aufrufstelle.
  //
  // Zuerst und bedingungslos die Aufsicht: eine Stufe, die haengt, muss beendet werden,
  // bevor irgendetwas anderes entschieden wird. Sie steht vor der Abkuerzung darunter,
  // damit sie auch dann laeuft, wenn gerade wieder gelesen wird.
  supervise_recovery_stage();

  // Billige gemeinsame Vorbedingung: gab es gerade eben noch einen erfolgreichen Read,
  // ist nichts zu erholen. cycles_since_read_ ist unmittelbar vorher erhoeht worden,
  // steht hier also auf 1, solange alles laeuft.
  if (cycles_since_read_ <= 1) {
    return false;
  }

  // Laeuft Stufe 2 schon, ist nur ihr Ergebnis abzuholen. Sie ist die erste Stufe, die
  // in einem fremden Task arbeitet: bis der usb_client_task den Auftrag erledigt hat,
  // gibt es hier nichts zu entscheiden, und ein Anlauf einer anderen Stufe traefe ein
  // Geraet, das gerade geschlossen wird.
  if (recovery_stage_ == RecoveryStage::REOPEN_DEVICE) {
    return !poll_device_reopen();
  }

#if UPS_HID_ENABLE_PORT_POWER_CYCLE
  // Dasselbe fuer Stufe 3, und aus demselben Grund: sie zieht sich ueber mehrere Polls
  // und arbeitet im usb_lib_task. Solange der Root-Port stromlos ist oder das Geraet
  // gerade neu enumeriert wird, gibt es hier nichts zu entscheiden und erst recht nichts
  // zu lesen. Dieser ganze Zweig existiert nur, wenn UPS_HID_ENABLE_PORT_POWER_CYCLE
  // gesetzt ist -- auf dieser Hardware ist das nie der Fall.
  if (recovery_stage_ == RecoveryStage::PORT_POWER_CYCLE) {
    if (!poll_port_power_cycle()) {
      return true;  // laeuft noch
    }

    // Meldet Stufe 3 REBOOT_REQUIRED, hat sie nur eine Flagge gesetzt -- ausgeloest wird
    // der Neustart ausschliesslich in Stufe 4, sonst ginge er an der Selbstbegrenzung
    // vorbei. Er wird hier sofort versucht und nicht erst im naechsten Poll: der Bus ist
    // an dieser Stelle nachweislich tot, und read_ups_data() haette dort protocol_timeout
    // (konfiguriert 15 s) je Report gegen ein Watchdogfenster von 5 s. Das waere ein
    // Panik-Neustart -- also ausgerechnet der eine Neustart, der jedes Budget umgeht.
    //
    // Auch wenn Stufe 4 ablehnt (Budget erschoepft, LB gesperrt), liest dieser Poll aus
    // demselben Grund nicht mehr.
    if (reboot_requested_) {
      maybe_start_reboot();
      return true;
    }
    return false;
  }
#endif

  // Die Stufen in aufsteigender Reihenfolge. Jede prueft ihren eigenen Ausloeser und
  // ihre eigene Sperrfrist ueber recovery_stage_due(); dass eine Stufe anlaeuft, sperrt
  // die hoeheren nicht -- das erledigt deren eigener, spaeterer Ausloeser.
  //
  maybe_start_protocol_redetect();
  maybe_start_device_reopen();
#if UPS_HID_ENABLE_PORT_POWER_CYCLE
  maybe_start_port_power_cycle();
#endif
  maybe_start_reboot();

  // Hat Stufe 2 (oder, mit dem Guard, Stufe 3) gerade angesetzt, liest dieser Poll
  // nicht mehr. Ohne den Guard ist RecoveryStage::PORT_POWER_CYCLE nie der aktuelle
  // recovery_stage_ -- niemand setzt ihn.
  return recovery_stage_ == RecoveryStage::REOPEN_DEVICE
#if UPS_HID_ENABLE_PORT_POWER_CYCLE
         || recovery_stage_ == RecoveryStage::PORT_POWER_CYCLE
#endif
      ;
}

void UpsHidComponent::maybe_start_device_reopen() {
  if (!transport_) {
    return;
  }

  // Eine andere Stufe laeuft -- Stufe 1 zieht sich ueber acht Polls. Zwei Stufen
  // gleichzeitig am selben Geraet waeren im Nachhinein nicht mehr auseinanderzuhalten:
  // welche gewirkt hat, saehe man nicht, und ein Scheibendurchgang liefe in ein Geraet
  // hinein, das gerade geschlossen wird.
  if (recovery_stage_ != RecoveryStage::NONE) {
    return;
  }

  // Ausloeser 1: 9 x update_interval ohne erfolgreichen Read. cycles_since_read_ statt
  // millis_since_last_read(), weil "noch nie gelesen" als Alter UINT32_MAX liefert und
  // die Stufe sonst schon kurz nach dem Booten anliefe.
  const bool by_age = cycles_since_read_ >= recovery::STAGE2_TRIGGER_INTERVALS;

  // Ausloeser 2: Stufe 1 hat ihre Anlaeufe verbraucht. Ab max_attempts gilt fuer sie
  // backoff_ms statt cooldown_ms -- sie tritt also von sich aus zurueck, und genau das
  // ist der Zeitpunkt, ab dem Stufe 2 nicht mehr warten muss.
  const uint8_t stage1 = static_cast<uint8_t>(RecoveryStage::REDETECT_PROTOCOL);
  const bool by_stage1 = recovery_[stage1].attempts >= RECOVERY_POLICY[stage1].max_attempts;

  if (!by_age && !by_stage1) {
    return;
  }

  if (!recovery_stage_due(RecoveryStage::REOPEN_DEVICE)) {
    return;
  }

  // Bewusst *keine* Vorpruefung auf inflight_control() == 0 an dieser Stelle. Die
  // Vorbedingung ist hart, aber sie gehoert in den Task, der schliesst, und in denselben
  // Sperrabschnitt: hier gelesen waere sie bis zum Close laengst wieder ueberholt. Vor
  // allem aber waere sie hier schaedlich. Kommt der eingereihte Transfer nie zurueck --
  // der verkeilte Bus, gegen den Stufe 3 gebaut wird --, faende diese Pruefung nie eine
  // 0 vor; die Stufe liefe nie an, meldete nie einen Misserfolg, und die Leiter kaeme
  // still zum Stehen. So laeuft sie an, scheitert an der Vorbedingung im richtigen Task
  // und hinterlaesst mit reopen_blocked_inflight_ genau die Aussage, die Stufe 3 braucht.
  if (!transport_->request_device_reopen()) {
    ESP_LOGD(TAG, "Erholung Stufe 2 entfaellt: der Transport nimmt keinen Auftrag an");
    return;
  }

  recovery_stage_begin(RecoveryStage::REOPEN_DEVICE);
  ESP_LOGW(TAG, "Erholung Stufe 2: Geraet schliessen und neu oeffnen (Stack fuehrt %d Geraet(e), "
                "Transport meldet %s, ausgeloest durch %s)",
           transport_->device_count(), transport_->is_connected() ? "verbunden" : "getrennt",
           by_age ? "Alter" : "Stufe 1");
}

bool UpsHidComponent::poll_device_reopen() {
  if (!transport_) {
    abandon_recovery_stage(RecoveryStage::REOPEN_DEVICE, "kein Transport mehr",
                        RecoveryFailureReason::NO_TRANSPORT);
    return true;
  }

  const ReopenResult result = transport_->reopen_result();

  // Eine einzige Zuweisung statt eines Merkers, der in jedem Zweig einzeln gepflegt
  // werden muesste. Genau so ein Zweig war es, der den Merker bisher nur bei SUCCESS
  // loeschte: nach einem einmaligen BLOCKED_INFLIGHT stand er fuer immer, und Stufe 3
  // uebersprunge die billigere Stufe 2 auf Dauer. Der Merker beschreibt ausschliesslich
  // das Ergebnis, das gerade abgeholt wird -- er kann gar nicht veralten.
  if (result != ReopenResult::PENDING) {
    reopen_blocked_inflight_ = (result == ReopenResult::BLOCKED_INFLIGHT);
  }

  switch (result) {
    case ReopenResult::PENDING: {
      // Laeuft noch. Der usb_client_task wartet auf inflight_control() == 0 und gibt
      // spaetestens nach recovery::STAGE2_INFLIGHT_WAIT_MS selbst auf.
      //
      // Die zweite Frist hier ist die Notbremse fuer den Fall, dass er das nicht mehr
      // tut -- ein Task, der nicht mehr laeuft, beantwortet den Auftrag nie. Ohne sie
      // stuende recovery_stage_ fuer immer auf 2, update() kehrte in jedem Poll vor dem
      // Lesen zurueck, und die Stufe, die einen Dauerausfall beheben soll, waere selbst
      // einer. Doppelte Frist, damit im Normalfall immer der usb_client_task antwortet
      // und diese Bremse nicht in ein regulaeres Aufgeben hineingreift.
      const uint8_t idx = static_cast<uint8_t>(RecoveryStage::REOPEN_DEVICE);
      const uint32_t running_ms = millis() - recovery_[idx].last_attempt_ms;
      if (running_ms <= 2 * recovery::STAGE2_INFLIGHT_WAIT_MS) {
        ESP_LOGD(TAG, "Erholung Stufe 2 laeuft noch (%u ms)", static_cast<unsigned>(running_ms));
        return false;
      }
      ESP_LOGE(TAG, "Erholung Stufe 2 antwortet seit %u ms nicht -- der usb_client_task "
                    "arbeitet den Auftrag nicht ab",
               static_cast<unsigned>(running_ms));
      // Ueber den gemeinsamen Ausgang, nicht ueber recovery_stage_end() allein: nur er
      // zieht auch den Auftrag beim Transport zurueck. Ohne das bliebe reopen_result()
      // fuer immer PENDING, jeder weitere Auftrag wuerde abgelehnt, und Stufe 3 bekaeme
      // nie das Signal, dass diese Stufe fertig ist.
      abandon_recovery_stage(RecoveryStage::REOPEN_DEVICE, "der usb_client_task antwortet nicht",
                          RecoveryFailureReason::CLIENT_TASK_UNRESPONSIVE);
      return true;
    }

    case ReopenResult::SUCCESS:
      // Erfolg heisst hier "das Geraet ist wieder offen und beansprucht" -- nicht "der
      // Ausfall ist behoben". Das entscheidet erst der naechste Lesezyklus, und nur der
      // ruft recovery_reset(). Die Anlaeufe der Stufe bleiben so lange stehen.
      ESP_LOGI(TAG, "Erholung Stufe 2: Geraet neu geoeffnet, der naechste Poll liest wieder");
      break;

    case ReopenResult::BLOCKED_INFLIGHT:
      // Der Ausstieg, den Stufe 3 abfragt. Ein Control-Transfer haengt und kommt nicht
      // zurueck; ein Close waere in diesem Zustand kein Risiko, sondern ein sicherer
      // Absturz. Loskommen kann man davon nur ueber den Port-Power-Zyklus.
      ESP_LOGW(TAG, "Erholung Stufe 2 kommt nicht zum Zug: ein Control-Transfer haengt "
                    "dauerhaft -- das loest erst Stufe 3");
      break;

    default:
      // FAILED, UNSUPPORTED und (theoretisch) IDLE. Kein erneuter Anlauf von hier aus:
      // fuehrt der Stack das Geraet gar nicht mehr, gibt es nichts zu oeffnen, und
      // Wiederholen verdeckte nur die naechste Stufe. Die Sperrfrist entscheidet.
      ESP_LOGW(TAG, "Erholung Stufe 2 ohne Erfolg (Stack fuehrt %d Geraet(e))",
               transport_->device_count());
      break;
  }

  recovery_stage_end(RecoveryStage::REOPEN_DEVICE);
  return true;
}

#if UPS_HID_ENABLE_PORT_POWER_CYCLE
void UpsHidComponent::maybe_start_port_power_cycle() {
  if (!transport_) {
    return;
  }

  // Kein Laufzeitschalter mehr noetig: dass diese Funktion ueberhaupt existiert, setzt
  // bereits UPS_HID_ENABLE_PORT_POWER_CYCLE voraus (siehe ups_hid.h). Auf dieser
  // Hardware ist das nie der Fall -- Messung M1 hat VBUS als konstant 4,8 V belegt,
  // docs/hid-robustheit/pruefung-v3-portpower.md. Faellt der Zyklus auf einer Platine
  // mit dem Guard durch, laeuft er ins Leere und verbrennt dabei ueber Schritt 7 und
  // 10 das Neustart-Budget -- schlimmer als kein Erholungszyklus.

  // Eine andere Stufe laeuft. Zwei Stufen gleichzeitig am selben Bus waeren im
  // Nachhinein nicht auseinanderzuhalten -- und ein Abschalten mitten in einen
  // laufenden Neu-Oeffnen-Versuch hinein traefe genau den Zustand, in dem der Stack
  // kein Geraet mehr fuehrt (Panik-Pfad hub.c:435).
  if (recovery_stage_ != RecoveryStage::NONE) {
    return;
  }

  // Ausloeser 1: 15 x update_interval ohne erfolgreichen Read. Der zeitbasierte
  // Ausloeser steht bewusst *vor* jeder Aussage ueber Stufe 2 und haengt an nichts, was
  // Stufe 2 tut. Bleibt der usb_client_task wirklich verkeilt, nimmt Stufe 2 keinen
  // Auftrag mehr an, verbucht damit auch keinen Anlauf, und ein Ausloeser, der auf ihre
  // Anlaeufe wartet, wartet fuer immer: die kaputte Vorstufe blockierte genau die Stufe,
  // die den Schaden beheben soll.
  const bool by_age = cycles_since_read_ >= recovery::STAGE3_TRIGGER_INTERVALS;

  // Ausloeser 2: Stufe 2 ist an ihrer Vorbedingung gescheitert -- ein Control-Transfer
  // haengt dauerhaft. Genau dafuer gibt es diese Stufe: der Port-Zyklus ist der einzige
  // oeffentliche Weg, einen eingereihten EP0-Transfer wieder loszuwerden
  // (usb_host_endpoint_halt/_flush/_clear lehnen Adresse 0 ab, usbh.c:197-207). Auf
  // Stufe 2 zu warten hiesse hier, auf etwas zu warten, das nachweislich nicht wirken
  // kann.
  const bool by_blocked = reopen_blocked_inflight_;

  // Ausloeser 3: Stufe 2 steht dauerhaft auf PENDING. Die Komponente hat ihre
  // Buchfuehrung ueber die Notbremse laengst freigegeben (sonst waere recovery_stage_
  // oben nicht NONE), aber der Transport haelt den Auftrag weiter -- der
  // usb_client_task haengt also mitten in einem USB-Aufruf. Dann nimmt er auch nie
  // wieder einen Auftrag an, und ohne diesen Ausloeser kaeme die Leiter still zum
  // Stehen.
  // Bezeichner bewusst nicht "by_stuck" -- der Name ist mit der Entkopplung in
  // maybe_start_reboot() frei geworden, dort aber fuer einen anderen Sachverhalt
  // (Stufe 3 haengt im Transport fest, nicht Stufe 2). Zwei verschiedene Sachverhalte
  // unter demselben Bezeichner in derselben Datei waeren gerade die Verwechslungsgefahr,
  // gegen die die Entkopplung antritt.
  const bool by_stage2_stuck = transport_->reopen_result() == ReopenResult::PENDING;

  // Ausloeser 4: Stufe 2 hat ihre Anlaeufe verbraucht und ist von sich aus in den
  // Backoff getreten.
  const uint8_t stage2 = static_cast<uint8_t>(RecoveryStage::REOPEN_DEVICE);
  const bool by_stage2 = recovery_[stage2].attempts >= RECOVERY_POLICY[stage2].max_attempts;

  if (!by_age && !by_blocked && !by_stage2_stuck && !by_stage2) {
    return;
  }

  // Schritt 11: hoechstens ein Zyklus je 10 Minuten. Die Sperrfrist steht in
  // RECOVERY_POLICY[PORT_POWER_CYCLE].cooldown_ms; ohne sie liefe ein wirkungsloser
  // Zyklus in einer Endlosschleife und schaltete den Bus im Minutentakt ab.
  if (!recovery_stage_due(RecoveryStage::PORT_POWER_CYCLE)) {
    return;
  }

  // Bewusst *keine* Vorpruefung auf inflight_control() == 0: anders als Stufe 2 ist
  // dieser Zyklus gerade der Weg, einen haengenden Transfer aufzuloesen. Er raeumt
  // eingereihte Transfers sauber ab (Callback mit USB_TRANSFER_STATUS_NO_DEVICE,
  // hcd_dwc.c:1807/1820), und num_ctrl_xfers_inflight steht auf 0, bevor DEV_GONE beim
  // Client ankommt. Eine Wartebedingung auf 0 waere hier dieselbe Falle wie bei Stufe 2,
  // nur ohne Ausweg.
  //
  // Die Vorbedingung, die wirklich zaehlt -- genau ein enumeriertes Geraet --, prueft
  // der usb_lib_task unmittelbar vor dem Abschalten (Schritt 2). Hier gelesen waere sie
  // bis dahin laengst ueberholt.
  if (!transport_->request_port_power_cycle()) {
    ESP_LOGD(TAG, "Erholung Stufe 3 entfaellt: der Transport nimmt keinen Auftrag an");
    // Auch der abgelehnte Anlauf stempelt die Sperrfrist. Ohne das wiederholte sich der
    // Fehlversuch bei *jedem* Poll statt einmal je Sperrfrist -- und die haeufigsten
    // Ablehnungsgruende (Tasks stehen nicht, ein Auftrag laeuft noch) aendern sich in
    // Sekunden ohnehin nicht. recovery_stage_end() und nicht recovery_stage_begin():
    // gezaehlt werden soll nur, was wirklich angelaufen ist.
    recovery_stage_end(RecoveryStage::PORT_POWER_CYCLE);
    return;
  }

  recovery_stage_begin(RecoveryStage::PORT_POWER_CYCLE);
  ESP_LOGW(TAG, "Erholung Stufe 3: Root-Port stromlos schalten (Stack fuehrt %d Geraet(e), "
                "Transport meldet %s, ausgeloest durch %s)",
           transport_->device_count(), transport_->is_connected() ? "verbunden" : "getrennt",
           by_blocked ? "haengenden Transfer"
                      : (by_stage2_stuck ? "verkeilte Stufe 2" : (by_stage2 ? "Stufe 2" : "Alter")));
}

bool UpsHidComponent::poll_port_power_cycle() {
  if (!transport_) {
    abandon_recovery_stage(RecoveryStage::PORT_POWER_CYCLE, "kein Transport mehr",
                        RecoveryFailureReason::NO_TRANSPORT);
    return true;
  }

  const PortPowerResult result = transport_->port_power_result();

  switch (result) {
    case PortPowerResult::PENDING: {
      // Laeuft noch. Die eigentlichen Fristen liegen im usb_lib_task, je Wartephase eine
      // eigene; zusammen sind das rund 13 s. Diese zweite Frist hier ist die Notbremse
      // fuer den Fall, dass der Lib-Task selbst nicht mehr antwortet -- ein Task, der
      // nicht mehr laeuft, beantwortet den Auftrag nie. Ohne sie stuende recovery_stage_
      // fuer immer auf 3 und die Stufe, die einen Dauerausfall beheben soll, waere selbst
      // einer.
      const uint8_t idx = static_cast<uint8_t>(RecoveryStage::PORT_POWER_CYCLE);
      const uint32_t running_ms = millis() - recovery_[idx].last_attempt_ms;
      if (running_ms <= recovery::PORT_POWER_TOTAL_LIMIT_MS) {
        ESP_LOGD(TAG, "Erholung Stufe 3 laeuft noch (%u ms)", static_cast<unsigned>(running_ms));
        return false;
      }
      ESP_LOGE(TAG, "Erholung Stufe 3 antwortet seit %u ms nicht -- der usb_lib_task "
                    "arbeitet den Zyklus nicht ab",
               static_cast<unsigned>(running_ms));
      // Ueber den gemeinsamen Ausgang: nur er zieht den Auftrag beim Transport zurueck
      // und setzt dort all_free_seen_ mit.
      abandon_recovery_stage(RecoveryStage::PORT_POWER_CYCLE, "der usb_lib_task antwortet nicht",
                          RecoveryFailureReason::LIB_TASK_UNRESPONSIVE);
      return true;
    }

    case PortPowerResult::SUCCESS:
      // Der Bus ist wieder da. Ob der Ausfall damit behoben ist, entscheidet erst der
      // naechste Lesezyklus -- nur der ruft recovery_reset().
      ESP_LOGI(TAG, "Erholung Stufe 3: Geraet nach dem Port-Zyklus zurueck, der naechste Poll "
                    "liest wieder");
      break;

    case PortPowerResult::SKIPPED:
      // Schritt 2 hat abgebrochen: der Stack fuehrt nicht genau ein Geraet. Das ist kein
      // Fehler, sondern die Vorbedingung, die den Panik-Pfad hub.c:435 verhindert --
      // ohne enumeriertes Geraet liefert dev_tree_node_dev_gone() ESP_ERR_NOT_FOUND in
      // ein ESP_ERROR_CHECK. Die Sperrfrist laeuft trotzdem an: erst ein spaeterer
      // Anlauf kann eine andere Lage vorfinden.
      ESP_LOGW(TAG, "Erholung Stufe 3 nicht ausgeloest: Vorbedingung nicht erfuellt "
                    "(Stack fuehrt %d Geraet(e))",
               transport_->device_count());
      break;

    case PortPowerResult::REBOOT_REQUIRED:
      // Schritte 7 und 10. Der Zyklus ist gefahren, aber der Bus ist nicht
      // zurueckgekommen: entweder blieb nach dem Abschalten das ALL_FREE aus -- dann hat
      // der Client nicht geschlossen, es kommt nie zur Port-Recovery
      // (hcd_dwc.c:1553-1555), und der Port bleibt stromlos --, oder das Geraet hat sich
      // nach dem Einschalten nicht neu gemeldet. Beides ist der leise Fehlausgang: kein
      // Absturz, kein Log, nur ein toter Bus.
      //
      // Ausdruecklich *nicht*: erneut abschalten (der zweite Power-OFF ist der Weg in
      // hub.c:435) und nicht usb_host_uninstall() (strikt schlechter, drei zusaetzliche
      // abort()-Stellen: hub.c:666, hub.c:618, hcd_dwc.c:1437-1441).
      //
      // Der Neustart wird hier *nicht* ausgeloest, sondern bei Stufe 4 beantragt. Der
      // Unterschied ist nicht kosmetisch: Sperrfrist und max_attempts dieser Stufe liegen
      // im RAM und ueberleben den Neustart nicht. Ein direkter
      // safe_reboot() an dieser Stelle waere im Dauerausfall eine Bootschleife mit rund
      // drei Minuten Periode -- ~150 s bis Stufe 3, Zyklus, kein Geraet, Neustart.
      // Stufe 4 haelt ihr Budget im NVS und ist damit der einzige Ort, an dem ein
      // automatischer Neustart entstehen darf; dort steht auch die Begruendung fuer
      // App.safe_reboot() statt esp_restart() und fuer den Loop-Task als Aufrufort.
      //
      // Eine Falschmeldung nach aussen entsteht dabei nicht. Die 150 s des ersten
      // Ausloesers sind dabei nicht das Argument -- die anderen drei koennen frueher
      // greifen. Massgeblich ist, dass jeder von ihnen Stufe 2 voraussetzt und die
      // fruehestens nach 90 s ohne erfolgreichen Read anlaeuft: an dieser Stelle gibt es
      // also in jedem Fall seit Minuten keine frischen Statusdaten mehr, die ein echtes
      // LB tragen koennten -- der NUT-Server meldet ueber die Alterspruefung ehrlich
      // DATA-STALE. Stufe 4 prueft das ihrerseits noch einmal ausdruecklich.
      ESP_LOGE(TAG, "Erholung Stufe 3 ohne Rueckkehr des Geraets -- Neustart beantragt");
      reboot_requested_ = true;
      reboot_request_reason_ = "Stufe 3 ohne Rueckkehr des Geraets";
      recovery_stage_end(RecoveryStage::PORT_POWER_CYCLE);
      return true;

    default:
      // FAILED, UNSUPPORTED und (theoretisch) IDLE. Kein erneuter Anlauf von hier aus;
      // die Sperrfrist entscheidet ueber den naechsten.
      ESP_LOGW(TAG, "Erholung Stufe 3 ohne Erfolg (Stack fuehrt %d Geraet(e))",
               transport_->device_count());
      break;
  }

  recovery_stage_end(RecoveryStage::PORT_POWER_CYCLE);
  return true;
}
#endif  // UPS_HID_ENABLE_PORT_POWER_CYCLE

// ==================== Erholungsstufe 4: Geraeteneustart ====================
//
// Der letzte Ausweg der Leiter, und der einzige, der auch dann noch wirkt, wenn kein
// USB-Task mehr laeuft -- er stellt die Tasks naemlich selbst wieder her. Genau deshalb
// ist er auch der gefaehrlichste: er loescht den RAM, und damit jede Buchfuehrung, die
// ihn begrenzen soll. Ohne die Selbstbegrenzung darunter ist die ganze Leiter nicht
// einschaltbar.

uint32_t UpsHidComponent::reboot_window_elapsed_ms() {
  // Laufzeit dieses Boots, die auf das laufende 24-h-Fenster zaehlt.
  const uint32_t seit_basis = millis() - reboot_window_base_ms_;

  // In zwei Schritten geprueft, damit die Summe nicht ueberlaufen kann: seit_basis ist
  // nach oben unbegrenzt (millis() laeuft bis zum Umlauf nach 49 Tagen), window_ms ist
  // durch dieselbe Pruefung auf hoechstens 24 h begrenzt.
  const bool abgelaufen = seit_basis >= recovery::REBOOT_WINDOW_MS ||
                          (seit_basis + reboot_budget_.window_ms) >= recovery::REBOOT_WINDOW_MS;
  if (!abgelaufen) {
    return reboot_budget_.window_ms + seit_basis;
  }

  if (reboot_budget_.window_count != 0 || reboot_budget_.window_ms != 0 || reboot_budget_.given_up != 0) {
    ESP_LOGI(TAG, "Erholung Stufe 4: das 24-h-Fenster ist abgelaufen, das Neustart-Budget "
                  "faengt von vorn an (%u Neustarts im abgelaufenen Fenster)",
             static_cast<unsigned>(reboot_budget_.window_count));
    reboot_budget_.window_ms = 0;
    reboot_budget_.window_count = 0;
    // Eine Ablehnung, die nur am abgelaufenen Fenster hing, gilt nicht mehr. Steht die
    // Serie je Ausfall noch, setzt die naechste Ablehnung das Kennzeichen sofort wieder.
    reboot_budget_.given_up = 0;
    save_reboot_budget();
  }
  reboot_window_base_ms_ = millis();
  return 0;
}

void UpsHidComponent::on_safe_shutdown() {
  // V3(a) (Ausfall 2026-08-29): window_ms wurde bisher ausschliesslich vom
  // Stufe-4-Buchungspfad geschrieben (maybe_start_reboot()) -- jeder andere geordnete
  // Neustart (OTA, Neustart-Knopf) verwarf die aufgelaufene Fensterlaufzeit
  // stillschweigend, seit_basis fing bei 0 wieder an. Mitschnitt: das Fenster stand
  // 60 h 05 min durchgehend geschlossen, weil die vielen OTA-Flashes der Phase 02 die
  // dazwischen aufgelaufene Laufzeit jeweils vernichtet haben.
  //
  // Doppelbuchung ausgeschlossen: hat der Stufe-4-Buchungspfad in diesem Prozess
  // bereits gebucht (window_ms_gebucht_), kehrt dieser Hook frueh zurueck -- sonst
  // schriebe er dieselbe Laufzeit ein zweites Mal, und das Fenster liefe nach jedem
  // automatischen Neustart zu frueh ab. Genau die Bootschleife, gegen die es gebaut ist.
  if (window_ms_gebucht_) {
    return;
  }

  // reboot_window_elapsed_ms() benutzen statt einer eigenen Rechnung: sie rollt das
  // Fenster bei Ablauf korrekt weiter, setzt window_count zurueck und faengt den
  // Ueberlauf ab. Eine zweite Rechnung daneben wuerde genau daran vorbeilaufen.
  reboot_budget_.window_ms = reboot_window_elapsed_ms();

  // Sofort schreiben: ein verzoegerter Preferences-Sync ueberlebt den unmittelbar
  // folgenden Neustart nicht (siehe persist_reboot_budget()).
  persist_reboot_budget(reboot_budget_, true);
}

bool UpsHidComponent::reboot_budget_allows(const char **grund) {
  // Zuerst das Fenster fortschreiben: alles Weitere liest daraus.
  reboot_window_elapsed_ms();

  // Grenze 1: hoechstens zwei Neustarts je Ausfall. Der Vorfall vom 2026-08-23 wurde erst
  // vom *zweiten* Neustart behoben -- einer genuegt also nicht --, und drei in Folge sind
  // eine Bootschleife. Geloescht wird der Zaehler ausschliesslich von einem erfolgreichen
  // Lesezyklus (recovery_reset()), also von dem Ereignis, das den Ausfall wirklich
  // beendet, und nicht von einem blossen Zeitablauf.
  if (reboot_budget_.consecutive >= recovery::REBOOT_MAX_CONSECUTIVE) {
    *grund = "das Budget von zwei automatischen Neustarts je Ausfall ist verbraucht";
    return false;
  }

  // Grenze 2: hoechstens drei je 24 h. Sie faengt den Fall ab, dass zwischen zwei
  // Neustarts jeweils ein einzelner Lesezyklus glueckt und Grenze 1 damit immer wieder
  // zurueckgesetzt wird -- eine langsame Bootschleife ist auch eine.
  if (reboot_budget_.window_count >= recovery::REBOOT_MAX_PER_WINDOW) {
    *grund = "drei automatische Neustarts in den letzten 24 h";
    return false;
  }

  // Grenze 3: 10 min Abstand. Gemessen wird die Laufzeit dieses Boots. Das ist zulaessig,
  // weil ein automatischer Neustart genau damit endet, dass das Geraet wieder hochkommt:
  // millis() ist der Abstand seit dem letzten Neustart, abzueglich der Bootdauer. Der
  // Fehler geht damit ausschliesslich in die sichere Richtung -- die Bruecke wartet eher
  // zu lange als zu kurz.
  //
  // Die Frist gilt nur nach einem *automatischen* Neustart, erkennbar an consecutive > 0.
  // Sonst haette die Leiter nach jedem gewollten Neustart und nach jedem Stromausfall die
  // ersten 10 Minuten ihre letzte Stufe nicht.
  if (reboot_budget_.consecutive > 0 && millis() < recovery::REBOOT_MIN_SPACING_MS) {
    *grund = "der letzte automatische Neustart liegt keine 10 min zurueck";
    return false;
  }

  return true;
}

bool UpsHidComponent::ups_data_fresh() const {
  // Dieselbe Regel wie im NUT-Server (nut_server.cpp, ups_data_fresh()): drei verpasste
  // Zyklen sind ein Ausfall, kein Aussetzer, Untergrenze 30 s. Bewusst hier nachgebaut
  // und nicht von dort geholt -- ups_hid darf nicht von einem Verbraucher abhaengen, der
  // optional ist.
  //
  // Ein Unterschied ist Absicht: die Verbindungspruefung des NUT-Servers fehlt hier. Was
  // Stufe 4 wissen will, ist ausschliesslich, ob die zuletzt gelesenen Werte noch etwas
  // ueber den *jetzigen* Zustand der USV aussagen. Das beantwortet das Alter, und nur das.
  const uint32_t max_age_ms = std::max(get_update_interval() * 3, static_cast<uint32_t>(30000));
  return millis_since_last_read() <= max_age_ms;
}

void UpsHidComponent::build_recovery_evidence(const char *ausloeser, char *out, size_t out_len) const {
  const uint32_t age_ms = millis_since_last_read();
  char age[16];
  if (age_ms == UINT32_MAX) {
    snprintf(age, sizeof(age), "nie");
  } else {
    snprintf(age, sizeof(age), "%us", static_cast<unsigned>(age_ms / 1000));
  }

#ifdef USE_ESP32
  const unsigned heap = static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
#else
  const unsigned heap = 0;
#endif

  snprintf(out, out_len,
           "ausl=%s | cyc=%u rd=%u det=%u conn=%d proto=%d dev=%d age=%s heap=%u lb=%d frisch=%d",
           ausloeser,
           static_cast<unsigned>(cycles_since_read_),
           static_cast<unsigned>(read_failures_),
           static_cast<unsigned>(detect_failures_),
           (transport_ && transport_->is_connected()) ? 1 : 0,
           active_protocol_ ? 1 : 0,
           transport_ ? transport_->device_count() : -1,
           age, heap,
           is_low_battery() ? 1 : 0,
           ups_data_fresh() ? 1 : 0);
}

#if UPS_HID_ENABLE_PORT_POWER_CYCLE
// Liefert den Ausloesertext, wenn Stufe 3 einen Neustart beantragt, sonst nullptr.
// Buendelt die drei fruehen Ausloeser -- eigener Fehlausgang, festsitzender Transport,
// verbrauchte Anlaeufe -- an einer Stelle, die nur existiert, wenn Stufe 3 ueberhaupt
// gebaut ist (siehe UPS_HID_ENABLE_PORT_POWER_CYCLE).
const char *UpsHidComponent::stage3_reboot_request() const {
  // Stufe 3 ist gefahren und hat den Bus nicht zurueckgebracht; sie loest den Neustart
  // nicht mehr selbst aus, sondern beantragt ihn hier -- siehe die Begruendung in
  // poll_port_power_cycle().
  const bool antrag_gestellt = reboot_requested_;
  if (antrag_gestellt) {
    return reboot_request_reason_ != nullptr ? reboot_request_reason_ : "Stufe 3 ohne Erfolg";
  }

  // Stufe 3 sitzt im Transport fest. Ist der usb_lib_task wirklich tot, bleibt
  // port_power_result() fuer immer PENDING (transport_esp32.cpp,
  // abandon_port_power_cycle()), und der Transport lehnt ab jetzt jeden weiteren
  // Auftrag ab -- Stufe 3 ist bis zum Neustart nicht mehr beauftragbar. Das ist bewusst
  // so gebaut: ein Auftrag darf nicht an dem Task vorbei quittiert werden, der ihn faehrt.
  // Der Ausweg ist deshalb diese Stufe und nicht eine weitere Frist in Stufe 3 -- die
  // stiesse einen Port-Zyklus an, den kein Task mehr faehrt.
  const bool transport_verkeilt =
      transport_ && transport_->port_power_result() == PortPowerResult::PENDING;
  if (transport_verkeilt) {
    return "Stufe 3 sitzt im Transport fest";
  }

  // Stufe 3 hat ihre Anlaeufe verbraucht und ist von sich aus in den Backoff getreten.
  const uint8_t stage3 = static_cast<uint8_t>(RecoveryStage::PORT_POWER_CYCLE);
  const bool anlaeufe_verbraucht =
      recovery_[stage3].attempts >= RECOVERY_POLICY[stage3].max_attempts;
  if (anlaeufe_verbraucht) {
    return "Stufe 3 ohne Erfolg";
  }

  return nullptr;
}
#endif

void UpsHidComponent::maybe_start_reboot() {
  // Eigener Schalter, seit der Entkopplung unabhaengig von Stufe 3 (siehe
  // set_stage4_auto_reboot()). Er sagt nichts mehr ueber Stufe 3 aus -- die ist auf
  // dieser Hardware nicht einmal gebaut. Aus, bis jemand ihn bewusst setzt.
  if (!stage4_auto_reboot_) {
    return;
  }

  // Eine andere Stufe laeuft. Einen Neustart mitten in einen laufenden Port-Zyklus oder
  // ein laufendes Neu-Oeffnen zu setzen, hiesse die billigere Massnahme abzuschneiden,
  // bevor man weiss, ob sie gewirkt haette.
  if (recovery_stage_ != RecoveryStage::NONE) {
    return;
  }

  // Ausloeser 1: Stufe 2 (Geraet schliessen und neu oeffnen) ist erschoepft (D-04).
  // Sie startet nach STAGE2_TRIGGER_INTERVALS = 9 Intervallen -- bei update_interval:
  // 10s rund 90 s --, der zweite Anlauf folgt nach ihrem eigenen cooldown_ms von
  // ebenfalls 90 s, also nach insgesamt rund 180 s. Stufe 4 laeuft damit nach rund 3
  // bis 4 Minuten ohne Lesezyklus an, nicht erst nach 30. Der Core Value stellt einen
  // kurzen Aussetzer ueber einen Haenger; was eine Neustartschleife verhindert, ist das
  // RebootBudget im NVS weiter unten, nicht eine lange Wartefrist.
  const uint8_t stage2 = static_cast<uint8_t>(RecoveryStage::REOPEN_DEVICE);
  const bool by_stage2_exhausted =
      recovery_[stage2].attempts >= RECOVERY_POLICY[stage2].max_attempts;

  // Ausloeser 2: 30 min ohne einen erfolgreichen Lesezyklus. Faengt den Fall ab, in dem
  // Stufe 2 gar nicht erst anlaeuft. In Wanduhrzeit gerechnet, weil die Frist einen
  // Neustart begruendet; die Zyklenzahl steht daneben, weil ein "Alter" nicht existiert,
  // solange seit dem Booten noch nie gelesen wurde -- dann zaehlt die Laufzeit selbst.
  const uint32_t age_ms = millis_since_last_read();
  const uint32_t ohne_read_ms = (age_ms == UINT32_MAX) ? millis() : age_ms;
  const bool by_age = cycles_since_read_ >= recovery::STAGE4_TRIGGER_INTERVALS &&
                      ohne_read_ms >= recovery::STAGE4_TRIGGER_MS;

  // Optionaler Antrag aus Stufe 3, falls ueberhaupt gebaut (M1: auf dieser Hardware nie
  // der Fall). stage3_reboot_request() liefert den Ausloesertext oder nullptr; ohne den
  // Guard liefert der #else-Rumpf in ups_hid.h immer nullptr, Stufe 4 wartet also nie
  // auf einen Antrag, den es gar nicht geben kann.
  const char *stage3_grund = stage3_reboot_request();

  if (stage3_grund == nullptr && !by_stage2_exhausted && !by_age) {
    return;
  }

  // Die innere, RAM-seitige Schranke: dieselbe Sperrfrist-Buchfuehrung wie bei jeder
  // anderen Stufe (RECOVERY_POLICY[REBOOT]). Sie ueberlebt den Neustart nicht und ist
  // deshalb nicht die tragende Begrenzung -- die liegt im NVS --, aber sie wird
  // ausgewertet: eine Zeile in RECOVERY_POLICY, die wie eine geltende Regel aussieht und
  // keine ist, waere schlimmer als keine. Innerhalb eines Boots deckelt sie zusaetzlich
  // auf einen Anlauf je 10 min. Stumm wie bei den anderen Stufen.
  if (!recovery_stage_due(RecoveryStage::REBOOT)) {
    return;
  }

  const char *ausloeser =
      stage3_grund != nullptr
          ? stage3_grund
          : (by_stage2_exhausted ? "Stufe 2 erschoepft, kein Lesezyklus" : "30 min ohne Lesezyklus");

  // ---- Sperre 1: ein echtes LB darf nicht verlorengehen ----
  //
  // Traegt die USV gerade LB, laeuft auf dem angeschlossenen Rechner wahrscheinlich schon
  // ein Shutdown. Ein Neustart der Bruecke nimmt ihm dabei fuer rund 20 s den NUT-Server
  // weg, und upsmon faehrt auf einen Verbindungsverlust hin gerade *nicht* herunter --
  // der Neustart koennte ein gueltiges LB also verschlucken.
  //
  // Massgeblich ist die Alterspruefung, nicht der blosse Statuswert: ups_data_ haelt nach
  // einem Abriss die letzten guten Werte weiter, und ein LB daraus zu lesen hiesse, auf
  // einem Zustand zu sperren, den es womoeglich seit Stunden nicht mehr gibt.
  //
  // Bei den heutigen Ausloeseschwellen ist der frische Zweig praktisch unerreichbar --
  // Stufe 4 laeuft fruehestens an, wenn seit Minuten nichts mehr gelesen wurde, und dann
  // sind die Daten per Definition veraltet. Das ist kein Argument gegen die Pruefung,
  // sondern ihr Ergebnis: sind die Daten veraltet, meldet der NUT-Server ueber dieselbe
  // Alterspruefung ohnehin DATA-STALE und traegt gar kein LB mehr nach aussen -- es kann
  // also keines verlorengehen. Die Pruefung wird in dem Augenblick tragend, in dem jemand
  // eine Ausloeseschwelle senkt. Mit dem neuen, deutlich frueheren Ausloeser
  // (by_stage2_exhausted, rund 3-4 min statt 30) rueckt der Zweig mit frischen Daten
  // naeher an die Praxis -- die Pruefung ist also nicht mehr nur vorsorglich.
  //
  // Abweichungsvermerk: RECOV-05 in .planning/REQUIREMENTS.md verlangt woertlich eine
  // Sperre auch bei reinem Batteriebetrieb; D-07 in 01-CONTEXT.md setzt bewusst nur
  // diese LB-Sperre. D-07 ist massgeblich, die Wortlautkorrektur in REQUIREMENTS.md
  // wird beim Phasenuebergang nachgezogen.
  if (ups_data_fresh() && is_low_battery()) {
    const char *grund = "die USV meldet gerade LB, auf dem angeschlossenen Rechner laeuft "
                        "wahrscheinlich ein Shutdown";
    if (reboot_blocked_logged_ != grund) {
      reboot_blocked_logged_ = grund;
      ESP_LOGE(TAG, "Erholung Stufe 4 gesperrt (%s): %s", ausloeser, grund);
    }
    return;
  }

  // ---- Sperre 2: die Selbstbegrenzung ----
  const char *grund = nullptr;
  if (!reboot_budget_allows(&grund)) {
    // "Aufgegeben": die Leiter ist zu Ende, und niemand wird mehr etwas versuchen. Das
    // gehoert als eigener Zustand nach aussen -- ohne ihn ist von aussen nicht zu
    // unterscheiden, ob die Erholung noch arbeitet oder laengst aufgegeben hat.
    if (reboot_budget_.given_up == 0) {
      reboot_budget_.given_up = 1;
      save_reboot_budget();
    }
    if (reboot_blocked_logged_ != grund) {
      reboot_blocked_logged_ = grund;
      ESP_LOGE(TAG, "Erholung Stufe 4 aufgegeben (%s): %s -- ab hier hilft nur noch ein "
                    "Eingriff von Hand (Neustart-Knopf oder Umstecken)",
               ausloeser, grund);
      publish_recovery_state();
    }
    return;
  }

  // ---- Ab hier wird neu gestartet, sofern sich der Neustart buchen laesst ----
  //
  // Die Buchfuehrung wird in einer *Kopie* fortgeschrieben und erst uebernommen, wenn
  // sie wirklich im NVS steht. Sonst gaebe es einen Pfad, auf dem der Zaehler nur im RAM
  // steigt, der Neustart aber trotzdem stattfindet -- und nach dem Neustart waere das
  // alte Budget zurueck. Das ist die Drei-Minuten-Bootschleife, gegen die diese Stufe
  // gebaut ist, nur mit einem Umweg.
  //
  // Die bis hierher aufgelaufene Laufzeit des Fensters *vor* den Zaehlern lesen. Der
  // Aufruf rollt das Fenster gegebenenfalls weiter und setzt window_count dabei auf 0 --
  // umgekehrte Reihenfolge, und ein Fenster, das genau zwischen den beiden Zeilen
  // ablaeuft, verschluckte den gerade gebuchten Neustart.
  const uint32_t fenster_ms = reboot_window_elapsed_ms();
  RebootBudget neu = reboot_budget_;
  neu.consecutive++;
  neu.window_count++;
  neu.total++;
  neu.given_up = 0;
  // Nach dem Neustart faengt millis() bei 0 an; das Fenster rechnet dann von diesem
  // Stand aus weiter.
  neu.window_ms = fenster_ms;
  build_recovery_evidence(ausloeser, neu.reason, sizeof(neu.reason));

  // Erst buchen, dann neu starten -- und bei Misserfolg gar nicht.
  //
  // Ein Begrenzer, der bei eigenem Versagen durchlaesst, ist keiner. Scheitert das
  // Schreiben, ist der naechste Start wieder ein Start mit vollem Budget, und der
  // Ausfall besteht ja fort: das ergaebe die Bootschleife unmittelbar. Ein Ausfall des
  // NVS ist zudem selbst ein Grund, dem Geraet keinen Selbstneustart mehr zuzutrauen.
  if (!persist_reboot_budget(neu, true)) {
    const char *grund = "das Neustart-Budget liess sich nicht ins NVS schreiben -- ohne "
                        "belastbare Buchfuehrung wird nicht neu gestartet";
    // Nur im RAM: die Entity soll es sagen, auch wenn das Ablegen gerade nicht geht.
    reboot_budget_.given_up = 1;
    if (reboot_blocked_logged_ != grund) {
      reboot_blocked_logged_ = grund;
      ESP_LOGE(TAG, "Erholung Stufe 4 abgebrochen (%s): %s", ausloeser, grund);
      // Der Zustand geht wenigstens nach aussen -- er ist hier sogar wichtiger als
      // sonst, weil ihn kein Neustart und kein NVS mehr weitertraegt.
      ESP_LOGE(TAG, "  Zustand: %s", neu.reason);
      publish_recovery_state();
    }
    return;
  }
  reboot_budget_ = neu;
  // V3: window_ms ist fuer diesen Neustart bereits gebucht. App.safe_reboot() unten
  // ruft run_safe_shutdown_hooks() und damit auch on_safe_shutdown() dieser
  // Komponente -- ohne diese Sperre schriebe der Hook dieselbe Laufzeit ein zweites
  // Mal, und das Fenster liefe nach jedem automatischen Neustart zu frueh ab. Bleibt
  // bis zum naechsten Boot stehen (RAM, kein NVS-Feld): App.safe_reboot() kehrt nicht
  // zurueck, ein zweiter Aufruf in diesem Prozess ist ausgeschlossen.
  window_ms_gebucht_ = true;
  recovery_stage_begin(RecoveryStage::REBOOT);

  // ---- Beweissicherung ----
  //
  // Ein automatischer Neustart loescht die einzige Spur des Ausfalls, den er beheben soll.
  // Der Zustand geht deshalb dreifach hinaus: ins Log (ueberlebt den Neustart nicht, ist
  // aber am ausfuehrlichsten), ins NVS (ueberlebt ihn sicher und wird nach dem Boot wieder
  // veroeffentlicht) und in die Entities (deren Historie in Home Assistant ihn behaelt).
  ESP_LOGE(TAG, "Erholung Stufe 4: automatischer Neustart. %s", reboot_budget_.reason);
  ESP_LOGE(TAG, "  Budget danach: %u/%u je Ausfall, %u/%u je 24 h, %u insgesamt",
           static_cast<unsigned>(reboot_budget_.consecutive),
           static_cast<unsigned>(recovery::REBOOT_MAX_CONSECUTIVE),
           static_cast<unsigned>(reboot_budget_.window_count),
           static_cast<unsigned>(recovery::REBOOT_MAX_PER_WINDOW),
           static_cast<unsigned>(reboot_budget_.total));
  ESP_LOGE(TAG, "  Anlaeufe je Stufe seit dem letzten Erfolg: 1=%u 2=%u 3=%u (insgesamt %u/%u/%u)",
           static_cast<unsigned>(recovery_[1].attempts), static_cast<unsigned>(recovery_[2].attempts),
           static_cast<unsigned>(recovery_[3].attempts),
           static_cast<unsigned>(recovery_[1].total_attempts),
           static_cast<unsigned>(recovery_[2].total_attempts),
           static_cast<unsigned>(recovery_[3].total_attempts));
  ESP_LOGE(TAG, "  USB-Zustand: %s, haengender Transfer: %s, Protokoll zuletzt: %s",
           transport_ ? transport_->get_connection_reason().c_str() : "kein Transport",
           reopen_blocked_inflight_ ? "ja" : "nein",
           last_good_protocol_name_.empty() ? "keins" : last_good_protocol_name_.c_str());

  // Das Budget steht bereits im NVS -- es zu schreiben war die Bedingung dafuer,
  // ueberhaupt hierherzukommen.
  //
  // Danach die Entities. Sie gehen ueber die API hinaus, solange safe_reboot() die
  // Verbindungen geordnet abbaut; sicher ist aber nur der Weg ueber das NVS, und der
  // laeuft nach dem Boot ueber publish_recovery_state() erneut.
  publish_usb_state();
  publish_diagnostics();
  publish_recovery_state();

  // App.safe_reboot() und nicht esp_restart(): nur das faehrt die Shutdown-Hooks und
  // schliesst API-, OTA- und Socket-Verbindungen geordnet. Kehrt nicht zurueck.
  App.safe_reboot();
}

void UpsHidComponent::load_reboot_budget() {
  reboot_budget_pref_ = global_preferences->make_preference<RebootBudget>(fnv1_hash("ups_hid_reboot_budget"));

  RebootBudget gelesen{};
  if (!reboot_budget_pref_.load(&gelesen) || gelesen.magic != REBOOT_BUDGET_MAGIC) {
    // Kein oder kein brauchbarer Eintrag. Die Erkennungsmarke ist noetig, weil ein
    // unbeschriebener oder aus einer aelteren Fassung stammender Block sonst als volles
    // Budget durchginge -- und ein falsch volles Budget ist genau die Bootschleife.
    reboot_budget_ = RebootBudget{};
    reboot_budget_.magic = REBOOT_BUDGET_MAGIC;
    ESP_LOGD(TAG, "Erholung Stufe 4: kein abgelegtes Neustart-Budget, es faengt bei null an");
    return;
  }

  // Fremde Daten werden nie ungeprueft als String benutzt.
  gelesen.reason[sizeof(gelesen.reason) - 1] = '\0';
  reboot_budget_ = gelesen;
  reboot_window_base_ms_ = 0;

  if (reboot_budget_.consecutive > 0) {
    // Die eine Zeile, wegen der es das NVS-Feld gibt: sie sagt dem naechsten Leser, dass
    // dieser Start kein gewollter war, und warum.
    ESP_LOGW(TAG, "Dieser Start folgt auf einen automatischen Neustart der Erholungsstufe 4 "
                  "(%u je Ausfall, %u je 24 h, %u insgesamt). Zustand davor: %s",
             static_cast<unsigned>(reboot_budget_.consecutive),
             static_cast<unsigned>(reboot_budget_.window_count),
             static_cast<unsigned>(reboot_budget_.total), reboot_budget_.reason);
  }

  // Ist das Budget schon beim Booten erschoepft, sagt die Entity das ab sofort und nicht
  // erst, wenn der naechste Ausloeser greift. Ein erfolgreicher Lesezyklus nimmt es ueber
  // recovery_reset() zurueck.
  const bool erschoepft = reboot_budget_.consecutive >= recovery::REBOOT_MAX_CONSECUTIVE ||
                          reboot_budget_.window_count >= recovery::REBOOT_MAX_PER_WINDOW;
  if (erschoepft && reboot_budget_.given_up == 0) {
    reboot_budget_.given_up = 1;
  }
}

bool UpsHidComponent::persist_reboot_budget(const RebootBudget &budget, bool sofort_schreiben) {
  RebootBudget ablage = budget;
  ablage.magic = REBOOT_BUDGET_MAGIC;

  if (!reboot_budget_pref_.save(&ablage)) {
    ESP_LOGE(TAG, "Erholung Stufe 4: das Neustart-Budget liess sich nicht ablegen -- die "
                  "Selbstbegrenzung ueberlebt den naechsten Neustart dann nicht");
    return false;
  }
  if (!sofort_schreiben) {
    return true;
  }

  // ESPHome sammelt Preferences im RAM und schreibt sie im Minutentakt oder beim
  // Herunterfahren (components/preferences/syncer.h). Vor einem Neustart wird darauf
  // nicht vertraut: genau dieses Budget begrenzt den Neustart, und ein Budget, das der
  // Neustart mitnimmt, begrenzt gar nichts.
  //
  // Ein gescheitertes sync() ist ausdruecklich ein Misserfolg und keine Warnung:
  // ESP32Preferences::sync() leert die Warteschlange auch im Fehlerfall, der Eintrag ist
  // danach also weg. Ob er im Flash gelandet ist, weiss hier niemand mehr -- und wer es
  // nicht weiss, darf nicht neu starten.
  if (!global_preferences->sync()) {
    ESP_LOGE(TAG, "Erholung Stufe 4: das Neustart-Budget liess sich nicht ins NVS schreiben");
    return false;
  }
  return true;
}

void UpsHidComponent::save_reboot_budget() {
  // Ohne Durchschreiben, und der Rueckgabewert wird bewusst verworfen: an den
  // unkritischen Stellen (erfolgreicher Read, Fensterwechsel, "aufgegeben") ist ein
  // Fehlschlag folgenlos -- das Budget waere beim naechsten Start zu klein und nicht zu
  // gross. Geloggt hat persist_reboot_budget() ihn ohnehin.
  (void) persist_reboot_budget(reboot_budget_, false);
}

void UpsHidComponent::publish_recovery_state() {
#ifdef USE_TEXT_SENSOR
  auto it = text_sensors_.find(text_sensor_type::LAST_RECOVERY);
  if (it != text_sensors_.end() && it->second != nullptr && reboot_budget_.reason[0] != '\0') {
    char zeile[sizeof(reboot_budget_.reason) + 64];
    snprintf(zeile, sizeof(zeile), "#%u (%u je Ausfall, %u je 24 h) | %s",
             static_cast<unsigned>(reboot_budget_.total),
             static_cast<unsigned>(reboot_budget_.consecutive),
             static_cast<unsigned>(reboot_budget_.window_count), reboot_budget_.reason);
    const std::string state(zeile);
    // Nur bei Aenderung senden -- der Text bewegt sich zwischen zwei Neustarts nicht.
    if (!it->second->has_state() || it->second->state != state) {
      it->second->publish_state(state);
    }
  }
#endif

#ifdef USE_BINARY_SENSOR
  auto bit = binary_sensors_.find(binary_sensor_type::USB_RECOVERY_GIVEN_UP);
  if (bit != binary_sensors_.end() && bit->second != nullptr) {
    const bool aufgegeben = reboot_budget_.given_up != 0;
    if (!bit->second->has_state() || bit->second->state != aufgegeben) {
      bit->second->publish_state(aufgegeben);
    }
  }
#endif
}

// R7 (06-04): printf-artiger Formatter fuer shutdown_return_ergebnis_.
// vsnprintf schreibt immer nullterminiert, auch wenn der Puffer nicht reicht
// (HA begrenzt Textzustaende ohnehin auf 255 Zeichen).
void UpsHidComponent::setze_shutdown_return_ergebnis_(const char *format, ...) {
  va_list args;
  va_start(args, format);
  vsnprintf(shutdown_return_ergebnis_, sizeof(shutdown_return_ergebnis_), format, args);
  va_end(args);
}

// D-13/R7 (06-04): Diagnose-Entities des Power-Cycles. Gerufen unbedingt aus
// update() (nach dem Boot steht "keiner"/"kein Vorgang seit dem Start" in HA)
// und zusaetzlich unmittelbar aus shutdown_return()/shutdown_return_cancel()
// VOR dem ersten SET_REPORT bzw. sofort danach (P-15) -- das ESP stirbt mit
// dem Power-Cycle mit, die Entities muessen also laengst draussen sein.
void UpsHidComponent::publish_shutdown_return_state_() {
#ifdef USE_TEXT_SENSOR
  auto quelle_it = text_sensors_.find(text_sensor_type::SHUTDOWN_RETURN_SOURCE);
  if (quelle_it != text_sensors_.end() && quelle_it->second != nullptr) {
    const std::string state(shutdown_return_ausloeser_marke(shutdown_return_letzter_ausloeser_));
    // Nur bei Aenderung senden, dasselbe Muster wie publish_recovery_state().
    if (!quelle_it->second->has_state() || quelle_it->second->state != state) {
      quelle_it->second->publish_state(state);
    }
  }

  auto ergebnis_it = text_sensors_.find(text_sensor_type::SHUTDOWN_RETURN_RESULT);
  if (ergebnis_it != text_sensors_.end() && ergebnis_it->second != nullptr) {
    const std::string state(shutdown_return_ergebnis_);
    if (!ergebnis_it->second->has_state() || ergebnis_it->second->state != state) {
      ergebnis_it->second->publish_state(state);
    }
  }
#endif

#ifdef USE_SENSOR
  auto runtime_it = sensors_.find(sensor_type::SHUTDOWN_RETURN_RUNTIME);
  if (runtime_it != sensors_.end() && runtime_it->second != nullptr && !std::isnan(shutdown_return_runtime_s_)) {
    // Nur bei Aenderung senden -- NAN bleibt unveroeffentlicht (kein
    // erfundener Messwert vor dem ersten Aufruf), dasselbe Muster wie oben.
    if (!runtime_it->second->has_state() || runtime_it->second->state != shutdown_return_runtime_s_) {
      runtime_it->second->publish_state(shutdown_return_runtime_s_);
    }
  }
#endif

#ifdef USE_BINARY_SENSOR
  auto warnung_it = binary_sensors_.find(binary_sensor_type::SHUTDOWN_RETURN_WARNING);
  if (warnung_it != binary_sensors_.end() && warnung_it->second != nullptr) {
    // !has_state() greift beim allerersten Aufruf aus update() nach dem Boot --
    // damit steht "false" in HA, statt dass die Entity unbekannt bleibt.
    if (!warnung_it->second->has_state() || warnung_it->second->state != shutdown_return_r8_warnung_) {
      warnung_it->second->publish_state(shutdown_return_r8_warnung_);
    }
  }
#endif
}

void UpsHidComponent::maybe_start_protocol_redetect() {
  // Laeuft schon ein Durchlauf, ist hier nichts zu tun. Ohne diese Sperre wuerde die
  // Pruefung -- die jetzt bei jedem Poll laeuft -- einen laufenden Durchlauf nach
  // Ablauf der Sperrfrist mitten drin neu starten.
  if (redetect_protocol_) {
    return;
  }

  // Ausloeser 1: 3 x update_interval ohne erfolgreichen Read. Zwei Bedingungen, weil
  // "noch nie gelesen" als Alter UINT32_MAX liefert und die Stufe sonst schon beim
  // ersten Fehlschlag nach dem Booten anliefe; die Zyklenzahl deckt genau diesen Fall.
  if (cycles_since_read_ < recovery::STAGE1_TRIGGER_INTERVALS) {
    return;
  }
  const uint32_t age_ms = millis_since_last_read();
  const uint32_t trigger_ms = recovery::STAGE1_TRIGGER_INTERVALS * get_update_interval();
  if (age_ms != UINT32_MAX && age_ms < trigger_ms) {
    return;
  }

  // Ausloeser 2: der Transport meldet verbunden. Meldet er getrennt, ist Stufe 1
  // wirkungslos -- ein frisches Protokollobjekt haette niemanden, mit dem es redet.
  // Fuer diesen Fall sind die hoeheren Stufen da.
  if (!transport_ || !transport_->is_connected()) {
    return;
  }

  // Ausloeser 3 (V2, Ausfall 2026-08-29): ein eingereihter EP0-Transfer sagt, dass der
  // Bus haengt. Anders als bei Stufe 2 ist das fuer Stufe 1 aber keine echte
  // Vorbedingung -- sie baut nur ein Protokollobjekt neu auf und schliesst kein Geraet,
  // kann den Close-Assert (assert(num_ctrl_xfers_inflight == 0), usbh.c:1058) also gar
  // nicht ausloesen. Ohne Frist wartete sie trotzdem fristlos: 367 Stichproben, streng
  // monoton 4 auf 371, kein einziger Rueckgang, weil inflight_control() bei verkeiltem
  // EP0 per Software nie wieder auf 0 faellt. STAGE1_INFLIGHT_WAIT_MS begrenzt das
  // Warten; die Pruefung wiederholt sich vor jeder einzelnen Scheibe in
  // redetect_protocol_slice() mit derselben Frist und derselben Zeitbasis.
  const int inflight = transport_->inflight_control();
  if (inflight != 0) {
    if (stage1_inflight_wait_since_ms_ == 0) {
      stage1_inflight_wait_since_ms_ = millis();
    }
    if ((millis() - stage1_inflight_wait_since_ms_) < recovery::STAGE1_INFLIGHT_WAIT_MS) {
      ESP_LOGD(TAG, "Erholung Stufe 1 verschoben: %d Control-Transfer(s) noch in der Schwebe", inflight);
      return;
    }
    // Frist abgelaufen: die Stufe laeuft trotz haengendem Transfer an. "Laeuft und
    // hilft nicht" ist der diagnostisch bessere Zustand als "laeuft nie" -- ihre
    // eigenen Erkennungsscheiben reihen dabei eigene Control-Transfer ein, die
    // ebenfalls in Timeouts laufen koennen; das LoopBudget und max_attempts der Stufe
    // begrenzen den Preis dafuer.
    ESP_LOGW(TAG, "Erholung Stufe 1 laeuft trotz %d in der Schwebe befindlichen "
                  "Control-Transfer(n) an -- Frist von %u ms abgelaufen",
             inflight, static_cast<unsigned>(recovery::STAGE1_INFLIGHT_WAIT_MS));
  }

  if (last_good_protocol_name_.empty()) {
    // Kein durch einen vollstaendigen Lesezyklus bewaehrter Name -- die Stufe hat nichts,
    // was sie gezielt neu aufbauen koennte. Sie entfaellt hier ersatzlos; die hoeheren
    // Stufen sind fuer diesen Fall da.
    //
    // Das laufende Protokollobjekt bleibt dabei ausdruecklich stehen. Hier wurde es
    // frueher verworfen, in der Annahme, ein leerer Name heisse "Geraet neu enumeriert,
    // die Factory muss suchen". Das war die einzige Stelle, an der der blockierende
    // Factory-Zweig im laufenden Betrieb erreichbar wurde. Ein leerer Name heisst
    // seitdem nur noch "seit dem Systemstart hat noch kein Lesezyklus geklappt" -- der
    // Geraetewechsel wird an der Identitaet erkannt, nicht am leeren Namen. Und solange
    // ein Protokollobjekt steht, liest update() bei jedem Poll weiter; der erste
    // geglueckte Lesezyklus setzt den Namen und macht die Stufe damit verfuegbar.
    ESP_LOGD(TAG, "Erholung Stufe 1 entfaellt: noch kein durch einen Lesezyklus "
                  "bewaehrtes Protokoll gemerkt");
    return;
  }

  // Kann das laufende Protokoll ueberhaupt scheibenweise erkannt werden? Wenn nicht,
  // darf active_protocol_ nicht verworfen werden: aufbauen liesse es sich dann nur ueber
  // den vollen detect(), und der blockiert den Loop-Task weit ueber das 5-s-Fenster des
  // Task-Watchdogs hinaus. Die Stufe entfaellt in dem Fall ersatzlos -- ehrlich
  // gemeldet statt heimlich blockierend -- und die Stufen 2 bis 4 uebernehmen.
  if (active_protocol_ && active_protocol_->detect_slice_count() == 0) {
    if (!redetect_unsupported_logged_) {
      redetect_unsupported_logged_ = true;
      ESP_LOGW(TAG, "Erholung Stufe 1 entfaellt: '%s' kennt kein Scheibenverfahren",
               active_protocol_->get_protocol_name().c_str());
    }
    return;
  }

  // Sperrfrist der Stufe. Hier nur vorgeprueft, damit nicht umsonst ein
  // funktionsfaehiges Protokollobjekt verworfen wird; verbucht wird der Anlauf in
  // redetect_protocol_slice(), wenn der Durchgang wirklich beginnt.
  if (!recovery_stage_due(RecoveryStage::REDETECT_PROTOCOL)) {
    return;
  }

  ESP_LOGW(TAG, log_messages::RESETTING_PROTOCOL);
  active_protocol_.reset();
  redetect_protocol_.reset();
  redetect_slice_ = 0;
}

bool UpsHidComponent::redetect_protocol_slice() {
  // Vorbedingung vor jeder einzelnen Scheibe, nicht nur einmal je Ausfall: ein
  // eingereihter EP0-Transfer heisst, dass der Bus haengt, und eine weitere Scheibe
  // wuerde sich nur dahinter einreihen. Vor Ablauf von STAGE1_INFLIGHT_WAIT_MS wird ein
  // laufender Durchgang deshalb abgebrochen statt angehalten -- so greift die
  // Sperrfrist, und die Stufe haengt nicht unbegrenzt in der Schwebe. Dieselbe Frist,
  // dieselbe Zeitbasis wie am Eintritt in maybe_start_protocol_redetect() (V2): zwei
  // Fristen an derselben Bedingung waeren genau der Zustand, der den Ausfall vom
  // 2026-08-29 erzeugt hat.
  if (transport_ && transport_->inflight_control() != 0) {
    if (stage1_inflight_wait_since_ms_ == 0) {
      stage1_inflight_wait_since_ms_ = millis();
    }
    if ((millis() - stage1_inflight_wait_since_ms_) < recovery::STAGE1_INFLIGHT_WAIT_MS) {
      ESP_LOGD(TAG, "Wiederanlauf: %d Control-Transfer(s) in der Schwebe, Durchgang abgebrochen",
               transport_->inflight_control());
      if (redetect_protocol_) {
        redetect_protocol_.reset();
        redetect_slice_ = 0;
        recovery_stage_end(RecoveryStage::REDETECT_PROTOCOL);
      }
      return false;
    }
    // Frist abgelaufen: ein laufender Durchgang wird jetzt fortgesetzt statt
    // abgebrochen, und ein neuer darf trotz des haengenden Transfers beginnen.
    ESP_LOGW(TAG, "Wiederanlauf: %d Control-Transfer(s) weiterhin in der Schwebe, aber "
                  "Frist abgelaufen -- Durchgang laeuft weiter",
             transport_->inflight_control());
  }

  if (!redetect_protocol_) {
    // Anfang eines Durchgangs. Erst die Sperrfrist fragen: ohne sie liefe der
    // Wiederanlauf ohne Pause im Kreis und verdeckte die hoeheren Stufen.
    if (!recovery_stage_due(RecoveryStage::REDETECT_PROTOCOL)) {
      return false;
    }
    recovery_stage_begin(RecoveryStage::REDETECT_PROTOCOL);

    auto candidate = ProtocolFactory::create_by_name(last_good_protocol_name_, this);
    if (!candidate) {
      ESP_LOGE(TAG, "Wiederanlauf: Protokoll '%s' laesst sich nicht neu anlegen",
               last_good_protocol_name_.c_str());
      note_detect_failure();
      recovery_stage_end(RecoveryStage::REDETECT_PROTOCOL);
      return false;
    }

    // create_by_name() sucht ueber Namensteile und faellt am Ende auf die
    // Fallback-Liste zurueck -- deren einziger Eintrag ist Generic HID. Der harte
    // Namensvergleich schliesst das aus: was nicht exakt das zuletzt bewaehrte
    // Protokoll ist, wird verworfen. Damit ist der Generic-HID-Fallback auf dem
    // Wiederanlaufpfad nicht erreichbar, egal wie sich die Registry noch entwickelt.
    if (candidate->get_protocol_name() != last_good_protocol_name_) {
      ESP_LOGE(TAG, "Wiederanlauf: Factory lieferte '%s' statt '%s' -- verworfen",
               candidate->get_protocol_name().c_str(), last_good_protocol_name_.c_str());
      note_detect_failure();
      recovery_stage_end(RecoveryStage::REDETECT_PROTOCOL);
      return false;
    }

    // Zweite Stelle derselben Pruefung wie in maybe_start_protocol_redetect(): dort
    // wird das laufende Objekt gefragt, hier der frische Kandidat. Beide sind von
    // derselben Klasse, aber active_protocol_ kann inzwischen leer sein.
    if (candidate->detect_slice_count() == 0) {
      ESP_LOGW(TAG, "Wiederanlauf: '%s' kennt kein Scheibenverfahren -- Stufe 1 entfaellt",
               last_good_protocol_name_.c_str());
      recovery_stage_end(RecoveryStage::REDETECT_PROTOCOL);
      return false;
    }

    redetect_protocol_ = std::move(candidate);
    redetect_slice_ = 0;
    ESP_LOGI(TAG, "Wiederanlauf: erkenne '%s' in %u Scheiben neu (eine je Poll)",
             last_good_protocol_name_.c_str(),
             static_cast<unsigned>(redetect_protocol_->detect_slice_count()));
  }

  const uint8_t slices = redetect_protocol_->detect_slice_count();
  const uint8_t slice = redetect_slice_;
  redetect_slice_++;

  // Genau eine Scheibe. Mehr darf es nicht sein: der Loop-Task ist am Task-Watchdog
  // angemeldet (5 s, PANIC=y) und wird waehrend eines update() nicht gefuettert.
  if (redetect_protocol_->detect_slice(slice)) {
    if (!redetect_protocol_->initialize()) {
      ESP_LOGE(TAG, "Wiederanlauf: Initialisierung von '%s' gescheitert",
               last_good_protocol_name_.c_str());
      redetect_protocol_.reset();
      redetect_slice_ = 0;
      note_detect_failure();
      recovery_stage_end(RecoveryStage::REDETECT_PROTOCOL);
      return false;
    }

    active_protocol_ = std::move(redetect_protocol_);
    redetect_slice_ = 0;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      ups_data_.device.detected_protocol = active_protocol_->get_protocol_type();
    }
    ESP_LOGI(TAG, "Wiederanlauf: '%s' in Scheibe %u wieder erkannt",
             last_good_protocol_name_.c_str(), static_cast<unsigned>(slice));
    // Der Durchgang ist zu Ende. Erst jetzt laeuft die Sperrfrist an -- als Erkennung
    // gelungen gilt der Wiederanlauf hier, als bewaehrt erst nach dem naechsten
    // erfolgreichen Read, der recovery_reset() ruft.
    recovery_stage_end(RecoveryStage::REDETECT_PROTOCOL);
    return true;
  }

  if (redetect_slice_ >= slices) {
    // Durchgang ohne Treffer. Kandidat verwerfen; der naechste Durchgang startet erst
    // nach der Sperrfrist der Stufe, gerechnet ab diesem Zeitpunkt.
    //
    // Ehrliche Erwartung: EatonProtocol haelt praktisch keinen Zustand -- ein
    // verdorbenes Protokollobjekt ist fuer die beobachteten Ausfaelle die
    // unwahrscheinlichste Erklaerung. Diese Stufe steht nur deshalb zuerst, weil sie
    // fast nichts kostet und nichts kaputtmachen kann. Bringt sie nichts, ist das der
    // Normalfall und kein Fehler in ihr; dann sind die Stufen 2 bis 4 an der Reihe.
    ESP_LOGW(TAG, "Wiederanlauf: '%s' hat in keiner der %u Scheiben geantwortet",
             last_good_protocol_name_.c_str(), static_cast<unsigned>(slices));
    redetect_protocol_.reset();
    redetect_slice_ = 0;
    note_detect_failure();
    recovery_stage_end(RecoveryStage::REDETECT_PROTOCOL);
  }

  return false;
}

bool UpsHidComponent::recovery_stage_due(RecoveryStage stage) const {
  const uint8_t idx = static_cast<uint8_t>(stage);
  if (idx == 0 || idx >= RECOVERY_STAGE_COUNT) {
    return false;  // NONE ist keine Stufe, die anlaufen koennte.
  }

  const RecoveryPolicy &policy = RECOVERY_POLICY[idx];
  const RecoveryState &state = recovery_[idx];

  if (state.last_attempt_ms == 0) {
    return true;  // noch nie versucht
  }

  // Nach max_attempts erfolglosen Anlaeufen tritt die Stufe zurueck: sie versucht es
  // weiter, aber im grossen Abstand, damit die naechste Stufe zum Zug kommt und der
  // Bus nicht dauerhaft mit wirkungslosen Anlaeufen belegt wird.
  const uint32_t wait = state.attempts >= policy.max_attempts ? policy.backoff_ms : policy.cooldown_ms;

  // Vorzeichenlose Subtraktion, damit der Ueberlauf von millis() nach 49 Tagen die
  // Sperrfrist nicht dauerhaft blockiert.
  return (millis() - state.last_attempt_ms) >= wait;
}

void UpsHidComponent::recovery_stage_begin(RecoveryStage stage) {
  const uint8_t idx = static_cast<uint8_t>(stage);
  if (idx == 0 || idx >= RECOVERY_STAGE_COUNT) {
    return;
  }

  RecoveryState &state = recovery_[idx];
  // Der Zeitstempel wird hier gesetzt, damit eine Stufe, die nie ein Ende meldet --
  // etwa weil sie in einem fremden Task haengt --, trotzdem gesperrt ist. Massgeblich
  // fuer die Sperrfrist ist aber der Stempel aus recovery_stage_end(); siehe dort.
  state.last_attempt_ms = millis();
  state.attempts++;
  state.total_attempts++;
  recovery_stage_ = stage;

  ESP_LOGW(TAG, "Erholung Stufe %u laeuft an (Anlauf %u seit dem letzten Erfolg, %u insgesamt)",
           static_cast<unsigned>(idx), static_cast<unsigned>(state.attempts),
           static_cast<unsigned>(state.total_attempts));
}

void UpsHidComponent::recovery_stage_end(RecoveryStage stage) {
  const uint8_t idx = static_cast<uint8_t>(stage);
  if (idx == 0 || idx >= RECOVERY_STAGE_COUNT) {
    return;
  }

  // Der Zeitstempel wird bewusst ein zweites Mal gesetzt. cooldown_ms ist als Pause
  // *zwischen* zwei Durchlaeufen gemeint; wird nur beim Beginn gestempelt, gibt es sie
  // bei einer mehrteiligen Stufe faktisch nicht. Stufe 1 rechnet das vor: ein
  // Durchgang sind acht Scheiben zu je einem Poll, also 80 s, cooldown_ms sind 60 s --
  // die Frist waere abgelaufen, bevor der Durchgang ueberhaupt zu Ende ist. Fuer eine
  // einschrittige Stufe fallen Beginn und Ende zusammen, der zweite Stempel ist dann
  // folgenlos.
  recovery_[idx].last_attempt_ms = millis();

  if (recovery_stage_ == stage) {
    recovery_stage_ = RecoveryStage::NONE;
  }

  // V2: Stufe 1 hat einen echten Anlauf beendet (Treffer, Fehlschlag oder Abbruch
  // wegen der Frist) -- die Deckelung fuer den naechsten Anlauf faengt wieder bei 0
  // an. Bewusst an den `stage`-Parameter gebunden, nicht an eine globale Zeile in
  // dieser Funktion: recovery_stage_end() bedient alle vier Stufen, und ein Anlauf der
  // Stufe 2 oder 4 hat mit dem Schwebe-Zaehler der Stufe 1 nichts zu tun.
  if (stage == RecoveryStage::REDETECT_PROTOCOL) {
    stage1_inflight_wait_since_ms_ = 0;
  }
}

void UpsHidComponent::recovery_reset() {
  if (recovery_stage_ != RecoveryStage::NONE) {
    ESP_LOGI(TAG, "Erholung beendet: Stufe %u hat gewirkt", static_cast<unsigned>(recovery_stage_));
  }
  recovery_stage_ = RecoveryStage::NONE;

  // attempts und last_attempt_ms zuruecksetzen, total_attempts bewusst nicht: nur so
  // bleibt in der Historie sichtbar, wie oft die Erholung ueber die Laufzeit
  // ueberhaupt gebraucht wurde.
  for (uint8_t idx = 0; idx < RECOVERY_STAGE_COUNT; idx++) {
    recovery_[idx].attempts = 0;
    recovery_[idx].last_attempt_ms = 0;
  }

  // Die Meldung "kennt kein Scheibenverfahren" darf beim naechsten Ausfall wieder
  // erscheinen -- sie gilt fuer das dann aktive Protokoll, das ein anderes sein kann.
  redetect_unsupported_logged_ = false;

  // V2: der erfolgreiche Lesezyklus beendet die Fehlerserie, fuer die die Frist der
  // Stufe 1 galt. Ohne diesen Reset wuerde eine lange zurueckliegende, laengst
  // aufgeloeste Blockade beim naechsten, ganz anderen Ausfall sofort als "abgelaufen"
  // zaehlen -- die Frist gilt je Fehlerserie, nicht je Geraetelaufzeit.
  stage1_inflight_wait_since_ms_ = 0;

  // Der haengende Transfer ist mit dem erfolgreichen Read erwiesenermassen weg. Bliebe
  // der Merker stehen, uebersprunge Stufe 3 beim naechsten, ganz anderen Ausfall die
  // billigere Stufe 2 ohne Grund.
  reopen_blocked_inflight_ = false;

  // Stufe 4: der erfolgreiche Lesezyklus ist das Ereignis, das den Ausfall wirklich
  // beendet -- und damit das einzige, das die Serie automatischer Neustarts loeschen
  // darf. Ein blosser Zeitablauf darf es nicht: genau der wuerde aus zwei erlaubten
  // Neustarts unbegrenzt viele machen.
#if UPS_HID_ENABLE_PORT_POWER_CYCLE
  reboot_requested_ = false;
  reboot_request_reason_ = nullptr;
#endif
  reboot_blocked_logged_ = nullptr;
  // window_count bleibt ausdruecklich stehen. Es ist die Grenze *ueber* Ausfaelle hinweg
  // und faengt genau den Fall ab, dass zwischen zwei Neustarts jeweils ein einzelner
  // Lesezyklus glueckt -- eine langsame Bootschleife ist auch eine.
  if (reboot_budget_.consecutive != 0 || reboot_budget_.given_up != 0) {
    reboot_budget_.consecutive = 0;
    reboot_budget_.given_up = 0;
    // Ohne sofortiges Durchschreiben: NVS ist Flash, und recovery_reset() laeuft nach
    // jedem erfolgreichen Lesezyklus. Der Minutentakt des Preferences-Syncers genuegt
    // hier -- geht diese Aenderung bei einem Stromausfall verloren, ist das Budget beim
    // naechsten Start zu klein und nicht zu gross.
    save_reboot_budget();
  }
}

void UpsHidComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "UPS HID Component:");
  ESP_LOGCONFIG(TAG, "  Simulation Mode: %s", simulation_mode_ ? status::YES : status::NO);
  // Sichtbar machen, ob die tiefste Eingriffsstufe der Leiter scharf ist -- ein
  // Geraeteneustart ist der eingriffsstaerkste Schritt der ganzen Leiter.
  ESP_LOGCONFIG(TAG, "  Erholungsstufe 4 (automatischer Neustart): %s",
                stage4_auto_reboot_ ? status::YES : status::NO);
  // Stufe 3 ist keine Konfigurationsfrage mehr: sie ist auf dieser Hardware nicht
  // gebaut, weil Messung M1 den Root-Port als nicht stromlos schaltbar belegt hat --
  // VBUS bleibt konstant bei 4,8 V (docs/hid-robustheit/pruefung-v3-portpower.md).
  // Diese Zeile steht bewusst ausserhalb jedes Guards, damit sie in jedem Build
  // erscheint.
#if UPS_HID_ENABLE_PORT_POWER_CYCLE
  ESP_LOGCONFIG(TAG, "  Erholungsstufe 3 (Root-Port-Zyklus): gebaut (UPS_HID_ENABLE_PORT_POWER_CYCLE=1)");
#else
  ESP_LOGCONFIG(TAG, "  Erholungsstufe 3 (Root-Port-Zyklus): auf dieser Hardware nicht gebaut, M1 widerlegt");
#endif
  // Das Neustart-Budget der Stufe 4 gehoert in die Startausgabe: es ist der einzige
  // Zustand, der einen Neustart ueberlebt, und der einzige Grund, aus dem die Leiter
  // nach einem Ausfall gar nichts mehr tut.
  ESP_LOGCONFIG(TAG, "  Neustart-Budget (Stufe 4): %u/%u je Ausfall, %u/%u je 24 h, %u insgesamt%s",
                static_cast<unsigned>(reboot_budget_.consecutive),
                static_cast<unsigned>(recovery::REBOOT_MAX_CONSECUTIVE),
                static_cast<unsigned>(reboot_budget_.window_count),
                static_cast<unsigned>(recovery::REBOOT_MAX_PER_WINDOW),
                static_cast<unsigned>(reboot_budget_.total),
                reboot_budget_.given_up != 0 ? " -- AUFGEGEBEN" : "");
  if (reboot_budget_.reason[0] != '\0') {
    ESP_LOGCONFIG(TAG, "  Zustand vor dem letzten automatischen Neustart: %s", reboot_budget_.reason);
  }
  
  if (transport_ && transport_->is_connected()) {
    ESP_LOGCONFIG(TAG, "  USB Vendor ID: 0x%04X", transport_->get_vendor_id());
    ESP_LOGCONFIG(TAG, "  USB Product ID: 0x%04X", transport_->get_product_id());
  }
  
  ESP_LOGCONFIG(TAG, "  Protocol Timeout: %u ms", protocol_timeout_ms_);
  ESP_LOGCONFIG(TAG, "  Protocol Selection: %s", protocol_selection_.c_str());
  ESP_LOGCONFIG(TAG, "  Update Interval: %u ms", get_update_interval());

  if (transport_ && transport_->is_connected()) {
    ESP_LOGCONFIG(TAG, "  Status: %s", status::CONNECTED);
    if (active_protocol_) {
      ESP_LOGCONFIG(TAG, "  Active Protocol: %s", 
                   active_protocol_->get_protocol_name().c_str());
    } else {
      ESP_LOGCONFIG(TAG, "  Protocol Status: %s", status::DETECTION_PENDING);
    }
  } else {
    ESP_LOGCONFIG(TAG, "  Status: %s", status::DISCONNECTED);
  }

#ifdef USE_SENSOR
  ESP_LOGCONFIG(TAG, "  Registered Sensors: %zu", sensors_.size());
#endif
#ifdef USE_BINARY_SENSOR
  ESP_LOGCONFIG(TAG, "  Registered Binary Sensors: %zu", binary_sensors_.size());
#endif
#ifdef USE_TEXT_SENSOR
  ESP_LOGCONFIG(TAG, "  Registered Text Sensors: %zu", text_sensors_.size());
#endif

  // shutdown_return-Automatik (06-03, R2-R4): sichtbar machen, ob sie scharf
  // ist, welche E-01-Variante diese Firmware schreibt, und die aktuellen
  // Sollwerte -- dieselben drei Angaben, die evaluate_shutdown_return_trigger_()
  // auch verwendet.
  ESP_LOGCONFIG(TAG, "  shutdown_return automatische Ausloesung: %s",
                shutdown_return_auto_trigger_ ? status::YES : status::NO);
  ESP_LOGCONFIG(TAG, "  shutdown_return trigger_on_boot: %s",
                shutdown_return_flanke_.trigger_on_boot() ? status::YES : status::NO);
  ESP_LOGCONFIG(TAG, "  shutdown_return E-01-Variante: %s", shutdown_return_vorgaben::VARIANTE);
  ESP_LOGCONFIG(TAG, "  shutdown_return Sollwerte: Shutdown Delay=%d s, Start Delay=%d s",
                static_cast<int>(get_shutdown_delay_setpoint()), static_cast<int>(get_start_delay_setpoint()));
}

// ---- Zeitbudget des Loop-Tasks ----

// Das Handle des rufenden Tasks, als void*. Nur diese Uebersetzungseinheit kennt
// FreeRTOS; der Header kommt ohne aus.
static void *aktueller_task() {
#ifdef USE_ESP32
  return static_cast<void *>(xTaskGetCurrentTaskHandle());
#else
  // Ohne FreeRTOS gibt es nur einen Ausfuehrungsstrang. Ein fester Wert ungleich
  // nullptr macht die Besitzerpruefung unten zu einer wahren Aussage statt zu einer
  // Ausnahme.
  static int einziger_strang = 0;
  return &einziger_strang;
#endif
}

int UpsHidComponent::loop_budget_begin(bool lesezyklus) {
  void *ich = aktueller_task();

  // Schon ein Platz fuer diesen Task? Dann ist das hier eine verschachtelte Klammer.
  // Sie bekommt ausdruecklich *keinen* eigenen Platz: ein zweiter Start setzte die Uhr
  // zurueck und verlaengerte damit genau die Frist, die begrenzt werden soll, und ihr
  // Verlassen raeumte das aeussere Budget ab. Die aeussere Klammer gilt weiter.
  for (auto &platz : loop_budget_) {
    if (platz.owner.load(std::memory_order_acquire) == ich) {
      return -1;
    }
  }

  for (size_t i = 0; i < LOOP_BUDGET_SLOTS; i++) {
    void *frei = nullptr;
    // compare_exchange und nicht store: zwei Tasks duerfen sich nicht denselben Platz
    // greifen. Der Verlierer probiert den naechsten.
    if (!loop_budget_[i].owner.compare_exchange_strong(frei, ich, std::memory_order_acq_rel,
                                                       std::memory_order_acquire)) {
      continue;
    }
    // Erst nach dem Belegen beschreiben: vorher koennte ein fremder Leser die Felder
    // eines Platzes sehen, den er noch fuer frei haelt.
    loop_budget_[i].start_ms.store(millis(), std::memory_order_relaxed);
    loop_budget_[i].lesezyklus.store(lesezyklus, std::memory_order_relaxed);
    if (lesezyklus) {
      // Erst hier loeschen, nicht am Ende des Durchlaufs: publish_usb_state() laeuft am
      // Anfang des naechsten update() und soll das Ergebnis des *vorigen* Lesezyklus
      // melden. Ein Merker, der am Ende geloescht wird, waere nie zu sehen.
      loop_budget_truncated_.store(false, std::memory_order_relaxed);
    }
    return static_cast<int>(i);
  }

  // Kein Platz frei. Der Durchlauf laeuft ungebudgetiert weiter -- also so, wie vor
  // diesem Umbau die ganze Firmware lief. Das ist kein guter Zustand, aber ein
  // ehrlicher; wer hier landet, hat einen dritten armierenden Task hinzugefuegt und
  // muss LOOP_BUDGET_SLOTS mitziehen.
  ESP_LOGE(TAG, "Zeitbudget: alle %u Plaetze belegt -- dieser Durchlauf laeuft ohne Frist",
           static_cast<unsigned>(LOOP_BUDGET_SLOTS));
  return -1;
}

void UpsHidComponent::loop_budget_end(int platz) {
  if (platz < 0) {
    return;  // verschachtelte Klammer oder kein Platz bekommen -- nichts abzuraeumen
  }
  loop_budget_[platz].lesezyklus.store(false, std::memory_order_relaxed);
  loop_budget_[platz].owner.store(nullptr, std::memory_order_release);
}

// Der Platz des rufenden Tasks, oder nullptr. Ein Task, der nicht armiert hat, faellt
// hier heraus -- die Begruendung steht bei loop_budget_begin() im Header.
const UpsHidComponent::LoopBudgetSlot *UpsHidComponent::loop_budget_slot_() const {
  void *ich = aktueller_task();
  for (const auto &platz : loop_budget_) {
    if (platz.owner.load(std::memory_order_acquire) == ich) {
      return &platz;
    }
  }
  return nullptr;
}

// Restzeit in Millisekunden, oder UINT32_MAX, wenn fuer den rufenden Task gar kein
// Budget armiert ist.
uint32_t UpsHidComponent::loop_budget_rest_ms_() const {
  const LoopBudgetSlot *platz = loop_budget_slot_();
  if (platz == nullptr) {
    return UINT32_MAX;
  }
  // Modulo-Subtraktion, damit die Differenz auch ueber den 49-Tage-Umlauf von millis()
  // hinweg stimmt -- dieselbe Rechnung wie in millis_since_last_read().
  const uint32_t verbraucht = millis() - platz->start_ms.load(std::memory_order_relaxed);
  if (verbraucht >= timing::LOOP_BUDGET_MS) {
    return 0;
  }
  return timing::LOOP_BUDGET_MS - verbraucht;
}

void UpsHidComponent::note_loop_budget_truncation() {
  const LoopBudgetSlot *platz = loop_budget_slot_();
  // Nur der Lesezyklus schreibt den Merker. Ein Knopfdruck, dem das Budget ausgeht,
  // meldet sich ueber seinen Rueckgabewert; setzte er trunc=1, behauptete die Entity
  // einen gekuerzten Lesezyklus, den es nie gab -- und loeschte spaeter, beim naechsten
  // Poll, den echten Merker des vorigen. Ein Diagnosefeld, das von der Bedienung
  // abhaengt, ist schlimmer als keines.
  if (platz != nullptr && platz->lesezyklus.load(std::memory_order_relaxed)) {
    loop_budget_truncated_.store(true, std::memory_order_relaxed);
  }
}

bool UpsHidComponent::loop_budget_expired() const { return loop_budget_rest_ms_() == 0; }

uint32_t UpsHidComponent::loop_budget_remaining(uint32_t wunsch_ms) const {
  const uint32_t rest = loop_budget_rest_ms_();
  return rest == UINT32_MAX ? wunsch_ms : std::min(wunsch_ms, rest);
}

// Transport abstraction methods
esp_err_t UpsHidComponent::hid_get_report(uint8_t report_type, uint8_t report_id,
                                         uint8_t* data, size_t* data_len,
                                         uint32_t timeout_ms) {
  if (!transport_) {
    return ESP_ERR_INVALID_STATE;
  }
  // Die Frist des einzelnen Transfers wird auf die Restzeit des Durchlaufs gekuerzt.
  // Das ist die Stelle, an der die Zusage "der Loop-Task blockiert nie laenger als
  // LOOP_BUDGET_MS am Stueck" wirklich haelt: der Aufrufer wartet in
  // xSemaphoreTake(done_sem, pdMS_TO_TICKS(frist)), und niemand sonst kuerzt diese
  // Wartezeit. Eine Pruefung, die nur die *Summe* begrenzt, liefe genau am Vorfall
  // vorbei -- ein einziger stummer Report kostete sonst protocol_timeout (15 s) am
  // Stueck und damit die Watchdog-Panik, gegen die dieser ganze Umbau gebaut ist.
  // Ausserhalb eines armierten Budgets bleibt timeout_ms unveraendert.
  const uint32_t frist = loop_budget_remaining(timeout_ms);
  if (frist == 0) {
    note_loop_budget_truncation();
    ESP_LOGD(TAG, "Zeitbudget aufgebraucht -- Report 0x%02X (Typ 0x%02X) wird nicht mehr angefragt",
             report_id, report_type);
    return ESP_ERR_TIMEOUT;
  }
  return transport_->hid_get_report(report_type, report_id, data, data_len, frist);
}

esp_err_t UpsHidComponent::hid_set_report(uint8_t report_type, uint8_t report_id,
                                         const uint8_t* data, size_t data_len,
                                         uint32_t timeout_ms) {
  if (!transport_) {
    return ESP_ERR_INVALID_STATE;
  }
  // Gleiche Kuerzung wie in hid_get_report(), gleicher Grund. Ein Schreibzugriff kommt
  // heute nur ueber eine Entity (Summer, Verzoegerungen, Abschaltschwelle) -- und der
  // laeuft ebenfalls auf dem Loop-Task.
  const uint32_t frist = loop_budget_remaining(timeout_ms);
  if (frist == 0) {
    note_loop_budget_truncation();
    ESP_LOGD(TAG, "Zeitbudget aufgebraucht -- Report 0x%02X (Typ 0x%02X) wird nicht mehr geschrieben",
             report_id, report_type);
    return ESP_ERR_TIMEOUT;
  }
  return transport_->hid_set_report(report_type, report_id, data, data_len, frist);
}

esp_err_t UpsHidComponent::get_string_descriptor(uint8_t string_index, std::string& result) {
  if (!transport_) {
    return ESP_ERR_INVALID_STATE;
  }
  // Der Weg zu den Geraetetexten ist derselbe wie bei einem Report: ein Control-Transfer,
  // auf den der rufende Task wartet. Report 0x10 loest bis zu sieben davon aus (Chemie,
  // Hersteller, Modell, Produkt, Referenz, Seriennummer, Version) -- unbegrenzt waeren
  // das 7 s auf dem Loop-Task, allein fuer Texte, die sich nie aendern.
  //
  // Anders als hid_get_report() kann diese Frist nicht gekuerzt werden: der Transport
  // wartet fest mit timing::USB_SEMAPHORE_TIMEOUT_MS, und dafuer die
  // Transportschnittstelle umzubauen verlangt dieser Task nicht. Stattdessen wird der
  // Transfer nur begonnen, wenn die volle Frist noch ins Budget passt. Damit bleibt die
  // Summe eingehalten, ohne dass irgendwo eine halbe Wartezeit entsteht.
  if (loop_budget_remaining(timing::USB_SEMAPHORE_TIMEOUT_MS) < timing::USB_SEMAPHORE_TIMEOUT_MS) {
    note_loop_budget_truncation();
    ESP_LOGD(TAG, "Zeitbudget reicht nicht mehr fuer den Textdeskriptor %u", string_index);
    result.clear();
    return ESP_ERR_TIMEOUT;
  }
  return transport_->get_string_descriptor(string_index, result);
}

uint32_t UpsHidComponent::millis_since_last_read() const {
  // Genau ein Ladevorgang: bei zwei Zugriffen koennte update() dazwischenschreiben
  // und die Pruefung gaelte fuer einen anderen Wert als die Subtraktion.
  const uint32_t last = last_successful_read_.load(std::memory_order_relaxed);
  if (last == 0) {
    // Noch kein einziger erfolgreicher Zyklus. Ein Alter von 0 waere hier eine
    // Luege -- der NUT-Server duerfte die Daten dann fuer frisch halten.
    return UINT32_MAX;
  }
  // Vorsatz, nicht Versehen: die Subtraktion zweier uint32_t rechnet modulo 2^32,
  // damit stimmt die Differenz auch ueber den 49-Tage-Umlauf von millis() hinweg.
  return millis() - last;
}

// D-13 (06-04): Millisekunden seit dem letzten Schreibzugriff auf den
// USV-Countdown. shutdown_return_seit_start_ statt "0 heisst nie" (wie bei
// millis_since_last_read()), weil millis() selbst frueh im Boot durchaus 0
// sein kann und ein Schreibzugriff in genau dieser Millisekunde sonst als
// "nie" missgedeutet wuerde.
uint32_t UpsHidComponent::millis_since_shutdown_return() const {
  if (!shutdown_return_seit_start_.load(std::memory_order_relaxed)) {
    return UINT32_MAX;
  }
  // Modulo-Arithmetik wie millis_since_last_read(): die Subtraktion zweier
  // uint32_t stimmt auch ueber den 49-Tage-Umlauf von millis() hinweg.
  return millis() - shutdown_return_zeitpunkt_ms_.load(std::memory_order_relaxed);
}

bool UpsHidComponent::is_connected() const {
  return transport_ && transport_->is_connected();
}

uint16_t UpsHidComponent::get_vendor_id() const {
  return transport_ ? transport_->get_vendor_id() : defaults::AUTO_DETECT_VENDOR_ID;
}

uint16_t UpsHidComponent::get_product_id() const {
  return transport_ ? transport_->get_product_id() : defaults::AUTO_DETECT_PRODUCT_ID;
}

// Core implementation methods
bool UpsHidComponent::initialize_transport() {
  ESP_LOGD(TAG, "Initializing transport layer");
  
  // Create appropriate transport
  auto transport_type = simulation_mode_ ? 
    UsbTransportFactory::SIMULATION : 
    UsbTransportFactory::ESP32_HARDWARE;
    
  transport_ = UsbTransportFactory::create(transport_type, simulation_mode_);
  
  if (!transport_) {
    ESP_LOGE(TAG, "Failed to create transport instance");
    return false;
  }
  
  esp_err_t ret = transport_->initialize();
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Transport initialization failed: %s", transport_->get_last_error().c_str());
    transport_.reset();
    return false;
  }
  
  connected_ = transport_->is_connected();
  
  ESP_LOGI(TAG, "Transport initialized successfully (VID=0x%04X, PID=0x%04X)", 
           transport_->get_vendor_id(), transport_->get_product_id());
  
  return true;
}

bool UpsHidComponent::adopt_detected_protocol(std::unique_ptr<UpsProtocolBase> protokoll) {
  ESP_LOGI(TAG, "Successfully created protocol: %s", protokoll->get_protocol_name().c_str());

  if (!protokoll->initialize()) {
    ESP_LOGE(TAG, "Protocol initialization failed");
    return false;
  }

  active_protocol_ = std::move(protokoll);

  ESP_LOGI(TAG, "Protocol initialized: %s",
           active_protocol_->get_protocol_name().c_str());

  // Set the detected protocol in ups_data_ after successful detection
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    ups_data_.device.detected_protocol = active_protocol_->get_protocol_type();
  }

  return true;
}

bool UpsHidComponent::detect_protocol() {
  if (!transport_ || !transport_->is_connected()) {
    ESP_LOGE(TAG, "Cannot detect protocol - transport not connected");
    return false;
  }

  const uint16_t vendor_id = transport_->get_vendor_id();

  if (protocol_selection_ != "auto") {
    // Handverdrahtet: hier wird ueberhaupt nichts erkannt, create_by_name() ruft kein
    // detect(). Das war schon vorher so und bleibt es -- wer das Protokoll nennt, will
    // keine Suche.
    ESP_LOGD(TAG, "Using manually selected protocol: %s", protocol_selection_.c_str());
    auto protokoll = ProtocolFactory::create_by_name(protocol_selection_, this);
    if (!protokoll) {
      ESP_LOGE(TAG, "Failed to create protocol (selection: %s, vendor: 0x%04X)",
               protocol_selection_.c_str(), vendor_id);
      return false;
    }
    return adopt_detected_protocol(std::move(protokoll));
  }

  // Hier stand create_for_vendor(). Das ruft detect() jedes Kandidaten selbst und legt
  // damit den gesamten Erkennungsbaum in einen einzigen update()-Aufruf: fuer Eaton vier
  // Report-IDs x zwei Versuche, danach der Generic-HID-Fallback mit seiner eigenen
  // Liste. Mit protocol_timeout (konfiguriert 15 s) sind das Minuten auf dem Loop-Task,
  // gegen ein Watchdogfenster von 5 s mit Panik -- und das ausgerechnet beim Start, also
  // in genau dem Zustand, in dem ein stummes Geraet die Bruecke in eine Neustartschleife
  // schickt, aus der sie nie herausfindet.
  //
  // Stattdessen holt die Ersterkennung die Kandidatenliste selbst (dieselbe Reihenfolge:
  // Vendor-Protokolle nach Prioritaet, danach die Fallback-Liste) und arbeitet sie unter
  // dem Zeitbudget des Loop-Tasks ab. Der Kandidat ueberlebt den Ruecksprung aus
  // update(); reicht das Budget nicht, macht der naechste Poll dort weiter, wo dieser
  // aufgehoert hat.
  if (!detect_candidate_) {
    auto kandidaten = ProtocolFactory::get_protocols_for_vendor(vendor_id);
    if (kandidaten.empty()) {
      ESP_LOGE(TAG, "Kein Protokollkandidat fuer Vendor 0x%04X registriert", vendor_id);
      detect_candidate_index_ = 0;
      return false;
    }
    if (detect_candidate_index_ >= kandidaten.size()) {
      // Alle Kandidaten waren durch. Von vorn -- ein Geraet, das beim ersten Durchgang
      // schwieg, kann beim naechsten antworten; genau darauf wartet dieser Zweig.
      detect_candidate_index_ = 0;
    }
    detect_candidate_ = kandidaten[detect_candidate_index_].creator(this);
    if (!detect_candidate_) {
      ESP_LOGE(TAG, "Ersterkennung: Kandidat '%s' laesst sich nicht anlegen",
               kandidaten[detect_candidate_index_].name.c_str());
      detect_candidate_index_ = 0;
      return false;
    }
    ESP_LOGD(TAG, "Ersterkennung: Kandidat %u von %u ('%s') fuer Vendor 0x%04X",
             static_cast<unsigned>(detect_candidate_index_ + 1),
             static_cast<unsigned>(kandidaten.size()),
             detect_candidate_->get_protocol_name().c_str(), vendor_id);
  }

  if (detect_candidate_->detect()) {
    auto protokoll = std::move(detect_candidate_);
    detect_candidate_.reset();
    if (adopt_detected_protocol(std::move(protokoll))) {
      detect_candidate_index_ = 0;
      return true;
    }
    // Erkannt, aber initialize() hat abgelehnt. Der Index darf hier *nicht* auf 0
    // stehenbleiben: der naechste Poll legte denselben Kandidaten wieder an, er
    // erkennte wieder, und initialize() lehnte wieder ab -- derselbe Kandidat fuer
    // immer, und die uebrigen kaemen nie an die Reihe. Weiter zum naechsten; ist die
    // Liste durch, faengt sie oben wieder von vorn an, dann aber nach einem vollen
    // Durchgang statt sofort.
    ESP_LOGW(TAG, "Ersterkennung: Kandidat %u erkannt, aber nicht in Betrieb zu nehmen -- naechster",
             static_cast<unsigned>(detect_candidate_index_ + 1));
    detect_candidate_index_++;
    return false;
  }

  if (!detect_candidate_->detect_exhausted()) {
    // Unterbrochen, nicht gescheitert: das Budget war alle, der Kandidat hat noch
    // Moeglichkeiten. Er bleibt stehen und macht beim naechsten Poll weiter. Kein
    // note_detect_failure() von hier -- das verbucht update() ohnehin fuer den ganzen
    // Aufruf, und ein zweiter Zaehler an dieser Stelle machte die Anzeige unbrauchbar.
    ESP_LOGD(TAG, "Ersterkennung: '%s' unterbrochen, Fortsetzung beim naechsten Poll",
             detect_candidate_->get_protocol_name().c_str());
    return false;
  }

  ESP_LOGD(TAG, "Ersterkennung: '%s' hat auf keine seiner Report-IDs geantwortet",
           detect_candidate_->get_protocol_name().c_str());
  detect_candidate_.reset();
  detect_candidate_index_++;
  return false;
}

bool UpsHidComponent::read_ups_data() {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for reading data");
    return false;
  }
  
  // Preserve the detected protocol before reset
  DeviceInfo::DetectedProtocol current_protocol;
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    current_protocol = ups_data_.device.detected_protocol;
  }

  // Es wird in eine lokale Kopie gelesen statt in ups_data_. Frueher wurde ups_data_
  // vor dem Lesen geleert; scheiterte der Zyklus, standen die Nichtdaten weiter drin
  // und der NUT-Server las sie live als echte Werte. Jetzt bleiben bei Misserfolg die
  // letzten guten Daten stehen -- ihr Alter meldet millis_since_last_read().
  // Ein frisch angelegtes UpsData ist mit dem Ergebnis von reset() identisch, weil
  // jedes reset() die Komponente auf ihren Default-Zustand zurueckdreht.
  UpsData fresh_data;

  // Restore the detected protocol after reset
  fresh_data.device.detected_protocol = current_protocol;

  // The USB IDs come from the transport, not from a protocol report, so they
  // have to be restored after every reset. Without this the fields stayed 0
  // and consumers such as the NUT server could not report ups.vendorid /
  // ups.productid even though the values were known all along.
  if (transport_) {
    fresh_data.device.usb_vendor_id = transport_->get_vendor_id();
    fresh_data.device.usb_product_id = transport_->get_product_id();
  }
  
  // Read data through protocol
  // Die Sperre wird hier bewusst nicht gehalten: read_data() haengt am USB-Bus und
  // wuerde die Sensorpfade ueber die gesamte Lesedauer blockieren.
  bool success = active_protocol_->read_data(fresh_data);
  
  if (success) {
    // Nur bei Erfolg uebernehmen -- das ist der Kern dieser Aenderung.
    std::lock_guard<std::mutex> lock(data_mutex_);
    // CR-01: ein vom Zeitbudget uebersprungenes 0x09/0x0A loescht den Countdown nicht.
    fresh_data.config.uebernimm_countdown(ups_data_.config);
    ups_data_ = fresh_data;
    ESP_LOGV(TAG, "Successfully read UPS data");
  } else {
    ESP_LOGW(TAG, "Failed to read UPS data via protocol");
  }
  
  return success;
}

void UpsHidComponent::publish_usb_state() {
#ifdef USE_TEXT_SENSOR
  auto it = text_sensors_.find(text_sensor_type::USB_STATE);
  if (it == text_sensors_.end() || it->second == nullptr) {
    return;  // Entity nicht konfiguriert -- nichts zu tun.
  }

  const std::string reason = transport_ ? transport_->get_connection_reason() : "No transport";

  // Messung M5: der Begruendungstext allein laesst offen, welcher Zweig von update()
  // im Ausfall gelaufen ist -- "Transport meldet getrennt" oder "Transport meldet
  // verbunden, das Lesen scheitert". Genau diese Unterscheidung entscheidet, welche
  // Erholungsstufe ueberhaupt greifen kann. Angehaengt wird sie deshalb in stabiler,
  // maschinell lesbarer Form; der bestehende Text davor bleibt unveraendert, er ist
  // die Information, die im letzten Ausfall gefehlt hat.
  //
  // conn meldet bewusst den Transportzustand und nicht das Mitglied connected_.
  // connected_ wird im Betrieb genau einmal beschrieben, unmittelbar nach
  // transport_->initialize() (initialize_transport()) -- also eine einzige Momentaufnahme
  // aus der Sekunde des Systemstarts. Ob sie true oder false zeigt, haengt allein daran,
  // ob zufaellig schon ein Geraet enumeriert war, als Esp32UsbTransport::initialize()
  // seine open_enumerated_devices() lief; in aller Regel meldet sich das Geraet erst
  // spaeter ueber USB_HOST_CLIENT_EVENT_NEW_DEV, und diesen Uebergang sieht connected_
  // nie. Es ist damit kein ungesetztes Feld, sondern ein Altwert, der nach dem Start nie
  // wieder nachgefuehrt wird -- und deshalb hier nicht benutzt. Die einzige weitere
  // Zuweisung steht in cleanup(), und cleanup() hat im ganzen Projekt keinen Aufrufer.
  // is_connected() des Transports ist die Bedingung, an der update() oben tatsaechlich
  // abbiegt -- und nur die beantwortet M5.
  // rd und det sind die beiden getrennten Fehlerzaehler: rd zaehlt gescheiterte
  // Lesezyklen, det gescheiterte Protokollerkennungen. Getrennt, weil beide Arten
  // gegensaetzliche Folgen haben und ein gemeinsamer Zaehler im Ausfall zwischen
  // 0 und 6 pendelte. cyc ist die Zahl der Polls seit dem letzten erfolgreichen
  // Read -- die Groesse, die im Dauerausfall monoton waechst, egal wo es klemmt.
  // rec meldet "laufende Erholungsstufe / Anlaeufe der Stufe 1 / Stufe 2 / Stufe 3 /
  // automatische Neustarts der Stufe 4", die hinteren vier ueber die gesamte Laufzeit.
  // Der fuenfte Wert kommt als einziger aus dem NVS und nicht aus dem RAM -- er zaehlt
  // genau das Ereignis, das den RAM loescht. Die beiden hinteren Werte werden nie
  // zurueckgesetzt und beantworten damit die Frage, ob sich das Geraet schon einmal von
  // selbst gefangen hat -- und auf welcher Stufe. Ein angehaengtes "!" heisst: Stufe 2
  // ist an ihrer Vorbedingung gescheitert, ein Control-Transfer haengt dauerhaft. Das
  // ist der Zustand, den ohne Port-Power-Zyklus (Stufe 3) nichts mehr aufloest, und er
  // gehoert nach aussen sichtbar -- im letzten Ausfall hat genau diese Unterscheidung
  // gefehlt.
  //
  // Ein angehaengtes "?" heisst: Stufe 4 hat aufgegeben, das Neustart-Budget ist
  // erschoepft und die Leiter versucht nichts mehr.
  //
  // trunc meldet, ob der *vorige* Durchlauf wegen des Zeitbudgets abgebrochen wurde
  // (timing::LOOP_BUDGET_MS). Das gehoert nach aussen, weil ein abgebrochener Zyklus
  // trotzdem ein Erfolg sein kann -- er hat dann den Pflichtreport gelesen und nur die
  // Nebenwerte liegenlassen. Ohne dieses Feld saehe eine Reihe von Zyklen mit fehlenden
  // Messwerten wie ein Geraetefehler aus, obwohl es die eigene Bremse war.
  //
  // Zur Puffergroesse: der laengste Suffix ist
  // " | conn=1 proto=1 rd=4294967295 det=4294967295 cyc=4294967295 trunc=1 rec=4/4294967295/4294967295/4294967295/4294967295!?"
  // = 122 Zeichen plus Null.
  char suffix[160];
  snprintf(suffix, sizeof(suffix), " | conn=%d proto=%d rd=%u det=%u cyc=%u trunc=%d rec=%u/%u/%u/%u/%u%s%s",
           (transport_ && transport_->is_connected()) ? 1 : 0,
           active_protocol_ ? 1 : 0,
           static_cast<unsigned>(read_failures_),
           static_cast<unsigned>(detect_failures_),
           static_cast<unsigned>(cycles_since_read_),
           loop_budget_truncated() ? 1 : 0,
           static_cast<unsigned>(recovery_stage_),
           static_cast<unsigned>(recovery_[static_cast<uint8_t>(RecoveryStage::REDETECT_PROTOCOL)].total_attempts),
           static_cast<unsigned>(recovery_[static_cast<uint8_t>(RecoveryStage::REOPEN_DEVICE)].total_attempts),
           static_cast<unsigned>(recovery_[static_cast<uint8_t>(RecoveryStage::PORT_POWER_CYCLE)].total_attempts),
           static_cast<unsigned>(reboot_budget_.total),
           reopen_blocked_inflight_ ? "!" : "",
           reboot_budget_.given_up != 0 ? "?" : "");
  const std::string state = reason + suffix;

  // Nur bei Aenderung senden. Der Grund steht sonst alle 10 s unveraendert neu
  // in Log und Recorder, obwohl er sich ueber Stunden nicht bewegt.
  if (!it->second->has_state() || it->second->state != state) {
    it->second->publish_state(state);
  }
#endif
}

void UpsHidComponent::publish_diagnostics() {
#ifdef USE_SENSOR
  auto publish = [this](const char *type, float value) {
    auto it = sensors_.find(type);
    if (it == sensors_.end() || it->second == nullptr) {
      return;  // Entity nicht konfiguriert -- nichts zu tun.
    }
    it->second->publish_state(value);
  };

  // Alter des letzten erfolgreichen Lesezyklus. Kein Saegezahn: publish_diagnostics()
  // laeuft ganz am Anfang von update() (als zweites, direkt hinter publish_usb_state())
  // und damit *vor* dem Lesen, der veroeffentlichte Wert
  // ist also immer der von unmittelbar vor dem naechsten Read. Im Normalbetrieb ist das
  // eine nahezu konstante Linie knapp unter update_interval, die nie 0 erreicht. Was den
  // Wert brauchbar macht, ist der Ausfall: dann wird daraus eine gerade Rampe, an der
  // sich der Zeitpunkt des Abrisses noch Tage spaeter aus der Historie ablesen laesst.
  //
  // UINT32_MAX heisst "noch nie gelesen". Daraus 4294967 s zu machen waere ein
  // Messwert, den es nie gab; NAN laesst die Entity stattdessen unbekannt bleiben.
  const uint32_t age_ms = millis_since_last_read();
  publish(sensor_type::SECONDS_SINCE_LAST_READ,
          age_ms == UINT32_MAX ? NAN : static_cast<float>(age_ms / 1000));

  // Messung M8. -1 heisst "nicht feststellbar" und ist ein anderer Befund als
  // "null Geraete" -- es darf in der Historie nicht so aussehen.
  const int devices = transport_ ? transport_->device_count() : -1;
  publish(sensor_type::USB_DEVICES, devices < 0 ? NAN : static_cast<float>(devices));

  // V4 (Ausfall 2026-08-29): wie lange ist Stufe 4 noch durch das 24-h-Fenster
  // gesperrt? update() ruft reboot_window_elapsed_ms() unbedingt in seinem Kopf, vor
  // diesem Aufruf hier (V3(b)) -- der Wert ist also immer der frisch gerollte. Unten
  // auf 0 begrenzt, weil elapsed_ms() das Fenster selbst schon bei Ablauf zuruecksetzt
  // und die Subtraktion sonst nur bei einem Rundungsrest im letzten Sekundenbruchteil
  // negativ wuerde. Unbedingt veroeffentlicht, auch wenn das Budget gar nicht
  // erschoepft ist -- dann sagt der Wert, wann der Zaehler ohnehin von vorn anfaengt,
  // und das ist ebenfalls eine Aussage.
  const uint32_t fenster_elapsed_ms = reboot_window_elapsed_ms();
  const uint32_t fenster_rest_ms =
      fenster_elapsed_ms >= recovery::REBOOT_WINDOW_MS ? 0 : recovery::REBOOT_WINDOW_MS - fenster_elapsed_ms;
  publish(sensor_type::REBOOT_WINDOW_REMAINING, static_cast<float>(fenster_rest_ms / 1000));

  // Messung M6: Stufen von ~300 B je versuchtem Report belegen haengengebliebene
  // Transfers unmittelbar, ein flacher Verlauf widerlegt sie.
#ifdef USE_ESP32
  publish(sensor_type::FREE_HEAP_INTERNAL,
          static_cast<float>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL)));
#else
  publish(sensor_type::FREE_HEAP_INTERNAL, NAN);
#endif

  // Schritt 11 der Abfolge aus docs/hid-robustheit.md, Abschnitt 5: der Zaehler der
  // gefahrenen Port-Power-Zyklen gehoert als Entity nach aussen. total_attempts wird nie
  // zurueckgesetzt -- die Historie in Home Assistant beantwortet damit die Frage, ob das
  // Geraet je zu diesem Mittel greifen musste und wie oft, auch ueber Neustarts hinweg.
  publish(sensor_type::USB_RECOVERY_CYCLES,
          static_cast<float>(recovery_[static_cast<uint8_t>(RecoveryStage::PORT_POWER_CYCLE)]
                                 .total_attempts));

  // Stufe 4: wie oft hat sich die Bruecke selbst neu gestartet? Der Wert kommt als
  // einziger Zaehler dieser Komponente aus dem NVS -- ein Zaehler im RAM koennte genau
  // das Ereignis nicht zaehlen, das er beschreibt.
  publish(sensor_type::USB_RECOVERY_REBOOTS, static_cast<float>(reboot_budget_.total));

  // Fehlerzaehler je Erholungsstufe (DIAG-01): an welcher Stufe die Leiter haengenbleibt,
  // war bisher nur aus dem Boot-Log zu lesen, das ein Neustart loescht. Stufe 3 fehlte
  // hier bis Plan 260829-d71 bewusst -- sie wurde auf dieser Hardware gar nicht gebaut.
  // Seit Aufgabe 5b (Commit 1da7663) ist sie die einzige Stufe, die den verklemmten
  // EP0-Transfer ohne Neustart raeumen soll, und traegt deshalb (Aufgabe 10) denselben
  // Zaehler wie die anderen drei -- kein neuer Zaehler, get_recovery_total_attempts()
  // liest recovery_[PORT_POWER_CYCLE], das recovery_stage_begin()/_end() schon seit
  // Einfuehrung der Stufe fuehren (siehe RECOVERY_ERRORS_STAGE3-Kommentar in
  // constants_ups.h).
  //
  // Bewusst nicht hinter #if UPS_HID_ENABLE_PORT_POWER_CYCLE: ihr Geschwister
  // USB_RECOVERY_CYCLES (unten) ist es auch nicht und bleibt auf einem Build ohne die
  // Stufe als "Bestandsentity" bei 0 stehen -- ein guter, ehrlicher Zustand ("diese
  // Stufe lief nie"), kein Fehler. Ein Guard hier waere zudem unnoetig: recovery_[] ist
  // ein fester Array ueber alle Stufen und get_recovery_total_attempts() liest ihn
  // unbedingt; ohne den Schalter bliebe recovery_[PORT_POWER_CYCLE] einfach immer 0, weil
  // nichts recovery_stage_begin() fuer diese Stufe je ruft.
  publish(sensor_type::RECOVERY_ERRORS_STAGE1,
          static_cast<float>(get_recovery_total_attempts(RecoveryStage::REDETECT_PROTOCOL)));
  publish(sensor_type::RECOVERY_ERRORS_STAGE2,
          static_cast<float>(get_recovery_total_attempts(RecoveryStage::REOPEN_DEVICE)));
  publish(sensor_type::RECOVERY_ERRORS_STAGE3,
          static_cast<float>(get_recovery_total_attempts(RecoveryStage::PORT_POWER_CYCLE)));
  publish(sensor_type::RECOVERY_ERRORS_STAGE4,
          static_cast<float>(get_recovery_total_attempts(RecoveryStage::REBOOT)));
#endif  // USE_SENSOR

#ifdef USE_TEXT_SENSOR
  // Letzter Fehlergrund einer Erholungsstufe als kurze, stabile Marke (DIAG-02). Eigener
  // Block hinter dem USE_SENSOR-Block, weil dies ein text_sensor ist, kein sensor -- die
  // beiden Entity-Arten haben getrennte Registries (text_sensors_ statt sensors_). Nur
  // bei Aenderung senden, dasselbe Muster wie publish_recovery_state().
  auto reason_it = text_sensors_.find(text_sensor_type::LAST_RECOVERY_REASON);
  if (reason_it != text_sensors_.end() && reason_it->second != nullptr) {
    const std::string state(recovery_failure_reason_token(last_failure_reason_));
    if (!reason_it->second->has_state() || reason_it->second->state != state) {
      reason_it->second->publish_state(state);
    }
  }
#endif  // USE_TEXT_SENSOR
}

namespace {

// V1 (Ausfall 2026-08-29): die Klassifikationstabelle fuer
// UpsHidComponent::publish_payload_staleness(). sensors_/binary_sensors_/text_sensors_
// tragen Nutzdaten- UND Diagnose-Entities in derselben Registry, und die
// Diagnose-Entities waren am 29.08. die einzige korrekte Meldung -- ein pauschaler
// Durchlauf ueber die Registries haette sie stummgeschaltet. Deshalb je Entity-Art eine
// ausdrueckliche Zuordnung statt einer Iteration ohne Unterscheidung.
//
// Vorgabe: alles, was hier nicht ausdruecklich genannt ist, ist Gruppe M (Messwerte,
// werden ungueltig). Ein neuer Typ muss also bewusst ausgenommen werden, nicht bewusst
// aufgenommen -- ein vergessener Eintrag soll in die sichere Richtung irren.
//
// Vorwaertsdeklariert, Koerper mit den einzelnen Typnamen stehen hinter
// publish_payload_staleness() -- so bleibt diese Definitionsstelle als Ganzes lesbar,
// ohne dass die lange Namensliste dazwischen steht.
enum class PayloadGroup : uint8_t { MESSWERT, IDENTITAET, DIAGNOSE };
PayloadGroup klassifiziere_sensor(const std::string &type);
PayloadGroup klassifiziere_binary_sensor(const std::string &type);
PayloadGroup klassifiziere_text_sensor(const std::string &type);

}  // namespace

void UpsHidComponent::publish_payload_staleness() {
  // Flankengesteuert, nicht je Poll: ups_data_fresh() bleibt fuer die gesamte Dauer
  // eines Ausfalls durchgehend false. Ohne die Flanke schriebe dieser Pfad alle 10 s
  // einen unbekannten Wert in den Recorder -- der Ausfall soll eine Kante in der
  // Historie sein, kein Rauschen. Nicht is_connected() ergaenzen und nicht die
  // strengere NUT-Fassung nachbauen: am 29.08. blieb conn=1 durchgehend true, ein
  // Kriterium, das an der Verbindung haengt, haette diesen Ausfall genau verfehlt
  // (siehe ups_data_fresh() oben).
  if (ups_data_fresh()) {
    // Nichts zu veroeffentlichen: die echten Werte kommen beim naechsten geglueckten
    // Lesezyklus ohnehin ueber update_sensors() zurueck. Nur die Flanke faellt, damit
    // ein erneuter Ausfall wieder als Kante erscheint statt als Fortsetzung dieser.
    payload_stale_published_ = false;
    return;
  }
  if (payload_stale_published_) {
    return;
  }
  payload_stale_published_ = true;

  ESP_LOGW(TAG, "Nutzdaten-Entities veralten: kein gueltiger Lesezyklus seit %us",
           static_cast<unsigned>(millis_since_last_read() / 1000));

#ifdef USE_SENSOR
  // Invalidierungswert wie publish_diagnostics() ihn fuer "nicht feststellbar" bereits
  // nutzt -- NAN sieht in der Historie nicht wie ein gemessener Wert aus.
  for (auto &eintrag : sensors_) {
    if (eintrag.second == nullptr || klassifiziere_sensor(eintrag.first) != PayloadGroup::MESSWERT) {
      continue;
    }
    eintrag.second->publish_state(NAN);
  }
#endif

#ifdef USE_TEXT_SENSOR
  // Nur bei Aenderung senden, dasselbe Muster wie publish_recovery_state(): die Marke
  // bewegt sich innerhalb eines Ausfalls nicht.
  const std::string marke(payload_staleness::STALE_TEXT_MARKER);
  for (auto &eintrag : text_sensors_) {
    if (eintrag.second == nullptr || klassifiziere_text_sensor(eintrag.first) != PayloadGroup::MESSWERT) {
      continue;
    }
    if (!eintrag.second->has_state() || eintrag.second->state != marke) {
      eintrag.second->publish_state(marke);
    }
  }
#endif

  // binary_sensor bewusst ausgelassen: die Klasse fuehrt einen bool
  // (binary_sensor.h:33 StatefulEntityBase<bool>, :44 publish_state(bool)) und kennt
  // keinen unbekannten Zustand -- es gibt keinen Weg, eine Entity dieser Art von hier
  // aus ungueltig zu machen. Die vier Nutz-Binaersensoren (online, on_battery,
  // low_battery, charging) behalten deshalb im Ausfall ihren letzten Wert. Das ist die
  // Grenze der API, kein Versehen; ein Ersatz oder eine Kruecke dafuer ist nicht
  // freigegeben (siehe docs/hid-robustheit.md, Abschnitt 11, Aufgabe 6 dieses Plans).
}

namespace {

// Gruppe I: Identitaet und Geraetekonfiguration. Diese Werte beschreiben das Geraet,
// nicht seinen Moment -- eine Nennspannung wird nicht falsch, weil der Bus haengt, und
// sie ungueltig zu machen waere Rauschen, kein Befund.
PayloadGroup klassifiziere_sensor(const std::string &type) {
  // UPS_DELAY_SHUTDOWN/UPS_DELAY_START sind seit 06-02 (P-13) hier bewusst
  // NICHT mehr aufgefuehrt: sie zeigen den Countdown-Readback (Rohwert inkl.
  // -1), also einen laufenden Messwert, keine Geraetekonfiguration mehr.
  // UPS_DELAY_REBOOT bleibt -- er hat seit 06-02 Aufgabe 3 keinen Verbraucher
  // mehr und ist unveraendert eine Konfigurationsgroesse.
  if (type == sensor_type::BATTERY_VOLTAGE_NOMINAL || type == sensor_type::INPUT_VOLTAGE_NOMINAL ||
      type == sensor_type::OUTPUT_VOLTAGE_NOMINAL || type == sensor_type::INPUT_TRANSFER_LOW ||
      type == sensor_type::INPUT_TRANSFER_HIGH || type == sensor_type::BATTERY_RUNTIME_LOW ||
      type == sensor_type::BATTERY_CHARGE_LOW || type == sensor_type::BATTERY_CHARGE_LOW_SETTING ||
      type == sensor_type::BATTERY_CHARGE_LOW_DELTA || type == sensor_type::UPS_REALPOWER_NOMINAL ||
      type == sensor_type::UPS_DELAY_REBOOT) {
    return PayloadGroup::IDENTITAET;
  }
  // Gruppe D: lief am 29.08. richtig und darf durch diese Aenderung nicht verstummen.
  // REBOOT_WINDOW_REMAINING (V4, Aufgabe 4) steht hier aus demselben Grund: sie wird
  // gerade im Ausfall gebraucht und darf nicht mit den Nutzdaten-Entities veralten.
  // RECOVERY_ERRORS_STAGE3 (Aufgabe 10) gehoert bewusst hierher und nicht in die Vorgabe
  // Messwert: sie ist wie ihre drei Geschwister eine Diagnose-Entity, die gerade im
  // Ausfall den Befund traegt, an welcher Stufe die Leiter haengt -- die Vorgabe "nicht
  // eingetragen = Messwert" wuerde sie sonst ausgerechnet dann veralten lassen, wenn sie
  // gebraucht wird.
  // SHUTDOWN_RETURN_RUNTIME (D-13, 06-04) gehoert aus demselben Grund hierher:
  // publish_shutdown_return_state_() veroeffentlicht sie eigenstaendig, nicht
  // update_sensors() -- ein Ausfall darf diese Diagnose-Entity nicht veralten.
  if (type == sensor_type::SECONDS_SINCE_LAST_READ || type == sensor_type::USB_DEVICES ||
      type == sensor_type::FREE_HEAP_INTERNAL || type == sensor_type::USB_RECOVERY_CYCLES ||
      type == sensor_type::USB_RECOVERY_REBOOTS || type == sensor_type::RECOVERY_ERRORS_STAGE1 ||
      type == sensor_type::RECOVERY_ERRORS_STAGE2 || type == sensor_type::RECOVERY_ERRORS_STAGE3 ||
      type == sensor_type::RECOVERY_ERRORS_STAGE4 || type == sensor_type::REBOOT_WINDOW_REMAINING ||
      type == sensor_type::SHUTDOWN_RETURN_RUNTIME) {
    return PayloadGroup::DIAGNOSE;
  }
  return PayloadGroup::MESSWERT;
}

// binary_sensor kennt -- anders als sensor und text_sensor -- keinen unbekannten
// Zustand (siehe publish_payload_staleness() oben) und wird deshalb nie nach dieser
// Tabelle invalidiert. Sie bleibt trotzdem stehen: die Vorgabe dieser Aufgabe ist eine
// Tabelle je Entity-Art, und USB_RECOVERY_GIVEN_UP als Gruppe D festzuhalten ist die
// einzige Stelle, die diese Absicht fuer binary_sensor ueberhaupt dokumentiert.
[[maybe_unused]] PayloadGroup klassifiziere_binary_sensor(const std::string &type) {
  // SHUTDOWN_RETURN_WARNING (R8, 06-04) gehoert wie USB_RECOVERY_GIVEN_UP
  // hierher: publish_shutdown_return_state_() veroeffentlicht sie
  // eigenstaendig, nicht update_sensors(). OUTPUT_ON bleibt bewusst aussen
  // vor -- sie ist ein echter Momentanwert aus ups_data_ (D-14), keine
  // Diagnose ueber die Komponente selbst.
  if (type == binary_sensor_type::USB_RECOVERY_GIVEN_UP || type == binary_sensor_type::SHUTDOWN_RETURN_WARNING) {
    return PayloadGroup::DIAGNOSE;
  }
  return PayloadGroup::MESSWERT;
}

PayloadGroup klassifiziere_text_sensor(const std::string &type) {
  if (type == text_sensor_type::MODEL || type == text_sensor_type::MANUFACTURER ||
      type == text_sensor_type::SERIAL_NUMBER || type == text_sensor_type::FIRMWARE_VERSION ||
      type == text_sensor_type::UPS_BEEPER_STATUS || type == text_sensor_type::INPUT_SENSITIVITY ||
      type == text_sensor_type::BATTERY_MFR_DATE || type == text_sensor_type::UPS_MFR_DATE ||
      type == text_sensor_type::BATTERY_TYPE || type == text_sensor_type::UPS_FIRMWARE_AUX) {
    return PayloadGroup::IDENTITAET;
  }
  // Gruppe D: der Protokollname (PROTOCOL) sagt etwas ueber die Erkennung, nicht ueber
  // den jetzigen Zustand der USV; die uebrigen sind bereits Diagnose-Entities.
  // SHUTDOWN_RETURN_SOURCE (D-13, 06-04) ist Komponentenzustand ohne Report-Bezug --
  // wie USB_STATE muss sie gerade im Ausfall/nach dem Boot ablesbar bleiben, statt mit
  // den Nutzdaten-Entities zu veralten.
  if (type == text_sensor_type::USB_STATE || type == text_sensor_type::LAST_RECOVERY ||
      type == text_sensor_type::LAST_RECOVERY_REASON || type == text_sensor_type::PROTOCOL ||
      type == text_sensor_type::SHUTDOWN_RETURN_SOURCE || type == text_sensor_type::SHUTDOWN_RETURN_RESULT) {
    return PayloadGroup::DIAGNOSE;
  }
  return PayloadGroup::MESSWERT;
}

}  // namespace

void UpsHidComponent::update_sensors() {
  std::lock_guard<std::mutex> lock(data_mutex_);
  
  // Check if any sensors are registered - if not, skip sensor updates
  size_t total_sensors = 0;
#ifdef USE_SENSOR
  total_sensors += sensors_.size();
#endif
#ifdef USE_BINARY_SENSOR
  total_sensors += binary_sensors_.size();
#endif
#ifdef USE_TEXT_SENSOR
  total_sensors += text_sensors_.size();
#endif
  
  if (total_sensors == 0) {
    // Data provider mode - no sensor entities, just providing data for direct access
    ESP_LOGVV(TAG, "Data provider mode: no sensors registered, data available via direct access methods");
    return;
  }
  
  ESP_LOGVV(TAG, "Updating %zu registered sensor entities", total_sensors);
  
  // Update all registered sensors with current data
#ifdef USE_SENSOR  
  for (auto& sensor_pair : sensors_) {
    const std::string& type = sensor_pair.first;
    sensor::Sensor* sensor = sensor_pair.second;
    
    // Extract appropriate value based on sensor type
    float value = NAN;
    
    if (type == sensor_type::BATTERY_LEVEL && ups_data_.battery.is_valid()) {
      value = ups_data_.battery.level;
    } else if (type == sensor_type::BATTERY_VOLTAGE && !std::isnan(ups_data_.battery.voltage)) {
      value = ups_data_.battery.voltage;
    } else if (type == sensor_type::BATTERY_VOLTAGE_NOMINAL && !std::isnan(ups_data_.battery.voltage_nominal)) {
      value = ups_data_.battery.voltage_nominal;
    } else if (type == sensor_type::RUNTIME && !std::isnan(ups_data_.battery.runtime_minutes)) {
      value = ups_data_.battery.runtime_minutes;
    } else if (type == sensor_type::INPUT_VOLTAGE && !std::isnan(ups_data_.power.input_voltage)) {
      value = ups_data_.power.input_voltage;
    } else if (type == sensor_type::INPUT_VOLTAGE_NOMINAL && !std::isnan(ups_data_.power.input_voltage_nominal)) {
      value = ups_data_.power.input_voltage_nominal;
    } else if (type == sensor_type::OUTPUT_VOLTAGE && !std::isnan(ups_data_.power.output_voltage)) {
      value = ups_data_.power.output_voltage;
    } else if (type == sensor_type::OUTPUT_VOLTAGE_NOMINAL && !std::isnan(ups_data_.power.output_voltage_nominal)) {
      value = ups_data_.power.output_voltage_nominal;
    } else if (type == sensor_type::LOAD_PERCENT && !std::isnan(ups_data_.power.load_percent)) {
      value = ups_data_.power.load_percent;
    } else if (type == sensor_type::FREQUENCY && !std::isnan(ups_data_.power.frequency)) {
      value = ups_data_.power.frequency;
    } else if (type == sensor_type::INPUT_TRANSFER_LOW && !std::isnan(ups_data_.power.input_transfer_low)) {
      value = ups_data_.power.input_transfer_low;
    } else if (type == sensor_type::INPUT_TRANSFER_HIGH && !std::isnan(ups_data_.power.input_transfer_high)) {
      value = ups_data_.power.input_transfer_high;
    } else if (type == sensor_type::BATTERY_CHARGE_LOW && !std::isnan(ups_data_.battery.charge_low)) {
      // sensor.py has always offered this type, but update_sensors() had no
      // branch for it, so the entity never left "NA".
      value = ups_data_.battery.charge_low;
    } else if (type == sensor_type::BATTERY_CHARGE_LOW_SETTING &&
               !std::isnan(ups_data_.battery.charge_low_setting)) {
      // Gegenprobe zu Report 0x08 (D-05 aus 02-CONTEXT.md). Bleibt ohne Wert, solange
      // Report 0x22 nie geantwortet hat -- kein erfundener Messwert.
      value = ups_data_.battery.charge_low_setting;
    } else if (type == sensor_type::BATTERY_CHARGE_LOW_DELTA &&
               !std::isnan(ups_data_.battery.charge_low_setting) && !std::isnan(ups_data_.battery.charge_low)) {
      // Differenz beider Register. Fehlt eines der beiden, bleibt die Entity ohne
      // Wert -- eine Differenz gegen einen unbekannten Summanden waere eine
      // erfundene Messung.
      value = ups_data_.battery.charge_low_setting - ups_data_.battery.charge_low;
    } else if (type == sensor_type::BATTERY_RUNTIME_LOW && !std::isnan(ups_data_.battery.runtime_low)) {
      value = ups_data_.battery.runtime_low;
    } else if (type == sensor_type::UPS_REALPOWER_NOMINAL && !std::isnan(ups_data_.power.realpower_nominal)) {
      value = ups_data_.power.realpower_nominal;
    } else if (type == sensor_type::UPS_DELAY_SHUTDOWN && ups_data_.config.delay_shutdown_valid) {
      // Rohwert inkl. -1 (P-13, D-03): der Sensor zeigt den Countdown-Readback,
      // keine Vorgabe-Ersetzung mehr -- siehe protocol_eaton.cpp parse_delay_shutdown_report().
      value = ups_data_.config.delay_shutdown;
    } else if (type == sensor_type::UPS_DELAY_START && ups_data_.config.delay_start_valid) {
      value = ups_data_.config.delay_start;
    } else if (type == sensor_type::UPS_DELAY_REBOOT && !std::isnan(ups_data_.config.delay_reboot)) {
      value = ups_data_.config.delay_reboot;
    } else if (type == sensor_type::UPS_TIMER_REBOOT && ups_data_.test.timer_reboot != -1) {
      value = ups_data_.test.timer_reboot;
    } else if (type == sensor_type::UPS_TIMER_SHUTDOWN && ups_data_.test.timer_shutdown != -1) {
      value = ups_data_.test.timer_shutdown;
    } else if (type == sensor_type::UPS_TIMER_START && ups_data_.test.timer_start != -1) {
      value = ups_data_.test.timer_start;
    }
    
    if (!std::isnan(value)) {
      sensor->publish_state(value);
    }
  }
#endif
  
  // Update binary sensors
#ifdef USE_BINARY_SENSOR
  for (auto& sensor_pair : binary_sensors_) {
    const std::string& type = sensor_pair.first;
    binary_sensor::BinarySensor* sensor = sensor_pair.second;
    
    bool state = false;
    
    if (type == binary_sensor_type::ONLINE && ups_data_.power.input_voltage_valid()) {
      state = true;
    } else if (type == binary_sensor_type::ON_BATTERY) {
      state = !ups_data_.power.input_voltage_valid();
    } else if (type == binary_sensor_type::LOW_BATTERY) {
      state = ups_data_.battery.is_low();
    } else if (type == binary_sensor_type::CHARGING) {
      state = ups_data_.battery.status == battery_status::CHARGING;
    } else if (type == binary_sensor_type::USB_RECOVERY_GIVEN_UP) {
      // Auslassen, nicht durchfallen lassen. Dieser Zweig veroeffentlicht sonst den
      // Vorgabewert false -- und zwar bei jedem erfolgreichen Lesezyklus. Der Zustand
      // "aufgegeben" stammt nicht aus ups_data_, sondern aus der Erholungsbuchfuehrung
      // und wird ausschliesslich von publish_recovery_state() gefuehrt.
      continue;
    } else if (type == binary_sensor_type::SHUTDOWN_RETURN_WARNING) {
      // Wie USB_RECOVERY_GIVEN_UP: der Wert stammt aus dem letzten
      // shutdown_return()-Aufruf, nicht aus ups_data_, und wird ausschliesslich
      // von publish_shutdown_return_state_() gefuehrt (R8, 06-04).
      continue;
    } else if (type == binary_sensor_type::OUTPUT_ON) {
      // D-14: der tatsaechliche Ausgangszustand aus Output Voltage (Report
      // 0x0E, P-12). Kein NAN-Zustand fuer binary_sensor (siehe
      // publish_payload_staleness()) -- deshalb hier ausdruecklich auslassen,
      // solange noch nie eine Ausgangsspannung gelesen wurde, statt
      // faelschlich "aus" zu veroeffentlichen.
      if (std::isnan(ups_data_.power.output_voltage)) {
        continue;
      }
      state = ups_data_.power.output_voltage_valid();
    }

    sensor->publish_state(state);
  }
#endif
  
  // Update text sensors
#ifdef USE_TEXT_SENSOR  
  for (auto& sensor_pair : text_sensors_) {
    const std::string& type = sensor_pair.first;
    text_sensor::TextSensor* sensor = sensor_pair.second;
    
    std::string value = "";
    
    if (type == text_sensor_type::MODEL && !ups_data_.device.model.empty()) {
      value = ups_data_.device.model;
    } else if (type == text_sensor_type::MANUFACTURER && !ups_data_.device.manufacturer.empty()) {
      value = ups_data_.device.manufacturer;
    } else if (type == text_sensor_type::SERIAL_NUMBER && !ups_data_.device.serial_number.empty()) {
      value = ups_data_.device.serial_number;
    } else if (type == text_sensor_type::FIRMWARE_VERSION && !ups_data_.device.firmware_version.empty()) {
      value = ups_data_.device.firmware_version;
    } else if (type == text_sensor_type::BATTERY_STATUS && !ups_data_.battery.status.empty()) {
      value = ups_data_.battery.status;
    } else if (type == text_sensor_type::UPS_TEST_RESULT && !ups_data_.test.ups_test_result.empty()) {
      value = ups_data_.test.ups_test_result;
    } else if (type == text_sensor_type::UPS_BEEPER_STATUS && !ups_data_.config.beeper_status.empty()) {
      value = ups_data_.config.beeper_status;
    } else if (type == text_sensor_type::INPUT_SENSITIVITY && !ups_data_.config.input_sensitivity.empty()) {
      value = ups_data_.config.input_sensitivity;
    } else if (type == text_sensor_type::STATUS && !ups_data_.power.status.empty()) {
      value = ups_data_.power.status;
    } else if (type == text_sensor_type::PROTOCOL) {
      value = get_protocol_name();
    } else if (type == text_sensor_type::BATTERY_MFR_DATE && !ups_data_.battery.mfr_date.empty()) {
      value = ups_data_.battery.mfr_date;
    } else if (type == text_sensor_type::UPS_MFR_DATE && !ups_data_.device.mfr_date.empty()) {
      value = ups_data_.device.mfr_date;
    } else if (type == text_sensor_type::BATTERY_TYPE && !ups_data_.battery.type.empty()) {
      value = ups_data_.battery.type;
    } else if (type == text_sensor_type::UPS_FIRMWARE_AUX && !ups_data_.device.firmware_aux.empty()) {
      value = ups_data_.device.firmware_aux;
    }
    
    if (!value.empty()) {
      sensor->publish_state(value);
    }
  }
#endif
  
  // Update control number components. Dieser Loop spiegelte frueher auch die
  // drei Delay-Numbers aus dem Readback zurueck -- seit 06-02 (D-01/D-02/P-10)
  // sind shutdown/start/reboot ESP-lokale Sollwerte im NVS, kein Abbild eines
  // Geraetewerts mehr. Der Countdown-Rohwert steht seither ausschliesslich im
  // Sensor "UPS Delay Shutdown"/"UPS Delay Start" (update_sensors() oben).
  // Nur NUMBER_BATTERY_CHARGE_LOW ist weiterhin ein echter USB-Schreibwert und
  // bekommt seinen Readback hier.
#ifdef USE_NUMBER
  for (auto* control_number : control_numbers_) {
    if (control_number == nullptr) {
      continue;
    }
    switch (control_number->get_number_type()) {
      case NUMBER_DELAY_SHUTDOWN:
      case NUMBER_DELAY_START:
      case NUMBER_DELAY_REBOOT:
        // ESP-lokaler Sollwert, kein Readback (P-10).
        break;
      case NUMBER_BATTERY_CHARGE_LOW:
        control_number->update_value(ups_data_.battery.charge_low);
        break;
    }
  }
#endif
  
  // Log sensor counts (conditional on platform availability)
#ifdef USE_SENSOR
  size_t sensor_count = sensors_.size();
#else
  size_t sensor_count = 0;
#endif
#ifdef USE_BINARY_SENSOR
  size_t binary_sensor_count = binary_sensors_.size(); 
#else
  size_t binary_sensor_count = 0;
#endif
#ifdef USE_TEXT_SENSOR
  size_t text_sensor_count = text_sensors_.size();
#else
  size_t text_sensor_count = 0;
#endif
  
  ESP_LOGV(TAG, "Updated %zu sensors, %zu binary sensors, %zu text sensors", 
           sensor_count, binary_sensor_count, text_sensor_count);
}

// Sensor registration methods (conditional on platform availability)
#ifdef USE_SENSOR
void UpsHidComponent::register_sensor(sensor::Sensor *sens, const std::string &type) {
  sensors_[type] = sens;
  ESP_LOGD(TAG, "Registered sensor: %s", type.c_str());
}
#endif

#ifdef USE_BINARY_SENSOR
void UpsHidComponent::register_binary_sensor(binary_sensor::BinarySensor *sens, const std::string &type) {
  binary_sensors_[type] = sens;
  ESP_LOGD(TAG, "Registered binary sensor: %s", type.c_str());
}
#endif

#ifdef USE_TEXT_SENSOR
void UpsHidComponent::register_text_sensor(text_sensor::TextSensor *sens, const std::string &type) {
  text_sensors_[type] = sens;
  ESP_LOGD(TAG, "Registered text sensor: %s", type.c_str());
}
#endif

void UpsHidComponent::register_control_number(UpsControlNumber *number) {
  control_numbers_.push_back(number);
  ESP_LOGD(TAG, "Registered delay number component");
}

// Test control methods
bool UpsHidComponent::start_battery_test_quick() {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for battery test");
    return false;
  }
  return active_protocol_->start_battery_test_quick();
}

bool UpsHidComponent::start_battery_test_deep() {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for battery test");
    return false;
  }
  return active_protocol_->start_battery_test_deep();
}

bool UpsHidComponent::stop_battery_test() {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for battery test");
    return false;
  }
  return active_protocol_->stop_battery_test();
}

bool UpsHidComponent::start_ups_test() {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for UPS test");
    return false;
  }
  return active_protocol_->start_ups_test();
}

bool UpsHidComponent::stop_ups_test() {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for UPS test");
    return false;
  }
  return active_protocol_->stop_ups_test();
}

// Beeper control methods
bool UpsHidComponent::beeper_enable() {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for beeper control");
    return false;
  }
  return active_protocol_->beeper_enable();
}

bool UpsHidComponent::beeper_disable() {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for beeper control");
    return false;
  }
  return active_protocol_->beeper_disable();
}

bool UpsHidComponent::beeper_mute() {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for beeper control");
    return false;
  }
  return active_protocol_->beeper_mute();
}

bool UpsHidComponent::beeper_test() {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for beeper control");
    return false;
  }
  return active_protocol_->beeper_test();
}

// Delay configuration methods
bool UpsHidComponent::set_shutdown_delay(int seconds) {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for delay configuration");
    return false;
  }
  return active_protocol_->set_shutdown_delay(seconds);
}

bool UpsHidComponent::set_battery_charge_low(int percent) {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for setting battery charge low threshold");
    return false;
  }
  return active_protocol_->set_battery_charge_low(percent);
}

bool UpsHidComponent::set_start_delay(int seconds) {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for delay configuration");
    return false;
  }
  return active_protocol_->set_start_delay(seconds);
}

bool UpsHidComponent::set_reboot_delay(int seconds) {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "No active protocol for delay configuration");
    return false;
  }
  return active_protocol_->set_reboot_delay(seconds);
}

void UpsHidComponent::set_shutdown_delay_setpoint(int32_t sekunden) {
  if (sekunden < 0) {
    sekunden = 0;
  } else if (sekunden > shutdown_return_vorgaben::MAX_DELAY_SEC) {
    sekunden = shutdown_return_vorgaben::MAX_DELAY_SEC;
  }
  shutdown_delay_setpoint_s_.store(sekunden, std::memory_order_relaxed);
}

void UpsHidComponent::set_start_delay_setpoint(int32_t sekunden) {
  if (sekunden < 0) {
    sekunden = 0;
  } else if (sekunden > shutdown_return_vorgaben::MAX_DELAY_SEC) {
    sekunden = shutdown_return_vorgaben::MAX_DELAY_SEC;
  }
  start_delay_setpoint_s_.store(sekunden, std::memory_order_relaxed);
}

// shutdown.return (R1, E-01): die Reihenfolge ist keine Feinheit -- die USV
// startet den Abschalt-Countdown erst mit dem Schreiben von 0x09, das ESP
// stirbt mit, sobald der Countdown ablaeuft. 0x0A (DelayBeforeStartup) muss
// deshalb VOR 0x09 (DelayBeforeShutdown) geschrieben sein, sonst liefe der
// Countdown mit der falschen (oder gar keiner) Startverzoegerung an.
bool UpsHidComponent::shutdown_return(ShutdownReturnAusloeser ausloeser) {
  const char *marke = shutdown_return_ausloeser_marke(ausloeser);

  if (!active_protocol_ || !is_connected()) {
    ESP_LOGW(TAG, "shutdown_return (%s): kein aktives Protokoll oder nicht verbunden", marke);
    setze_shutdown_return_ergebnis_("abgelehnt (%s): kein aktives Protokoll oder nicht verbunden", marke);
    publish_shutdown_return_state_();
    return false;
  }

  // Sperren (06-02, Aufgabe 2), in dieser Reihenfolge, alle vor der Berechnung:
  // nur unterstuetzte Protokolle (P-03), nur frische Daten (P-02), und nur
  // ohne bereits laufenden Countdown (D-05) -- sonst schriebe ein zweiter
  // Tastendruck mitten in einen laufenden Countdown hinein.
  if (!shutdown_return_supported()) {
    ESP_LOGW(TAG, "shutdown_return (%s): Protokoll unterstuetzt keinen Countdown-Readback (P-03)", marke);
    setze_shutdown_return_ergebnis_("abgelehnt (%s): Protokoll unterstuetzt keinen Countdown-Readback (P-03)",
                                     marke);
    publish_shutdown_return_state_();
    return false;
  }

  if (!ups_data_fresh()) {
    ESP_LOGW(TAG, "shutdown_return (%s): Daten veraltet", marke);
    setze_shutdown_return_ergebnis_("abgelehnt (%s): Daten veraltet", marke);
    publish_shutdown_return_state_();
    return false;
  }

  int16_t readback_delay_shutdown;
  bool readback_delay_shutdown_valid;
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    readback_delay_shutdown = ups_data_.config.delay_shutdown;
    // Schreiben nur auf einen in diesem Zyklus gelesenen Wert hin (CR-01).
    readback_delay_shutdown_valid = ups_data_.config.delay_shutdown_frisch_gelesen();
  }

  if (!readback_delay_shutdown_valid) {
    ESP_LOGW(TAG, "shutdown_return (%s): Readback 0x09 unbekannt", marke);
    setze_shutdown_return_ergebnis_("abgelehnt (%s): Readback 0x09 unbekannt", marke);
    publish_shutdown_return_state_();
    return false;
  }
  if (readback_delay_shutdown != shutdown_return_vorgaben::KEIN_COUNTDOWN) {
    ESP_LOGW(TAG,
             "shutdown_return (%s): Countdown laeuft bereits (0x09=%d s) -- es wird nichts geschrieben (D-05)",
             marke, readback_delay_shutdown);
    setze_shutdown_return_ergebnis_("abgelehnt (%s): Countdown laeuft bereits (0x09=%d s)", marke,
                                     readback_delay_shutdown);
    publish_shutdown_return_state_();
    return false;
  }

  ShutdownReturnWerte werte = get_shutdown_return_werte();
  if (werte.ablehnung) {
    ESP_LOGE(TAG, "shutdown_return (%s) abgelehnt: %s", marke, werte.ablehnung);
    setze_shutdown_return_ergebnis_("abgelehnt (%s): %s", marke, werte.ablehnung);
    publish_shutdown_return_state_();
    return false;
  }
  if (werte.warnung) {
    ESP_LOGW(TAG, "shutdown_return (%s): %s", marke, werte.warnung);
  }

  // R7/R8/D-04: Stand vor dem ersten Schreibzugriff festhalten -- Pitfall 1
  // (06-RESEARCH.md): get_runtime_minutes() liefert Minuten, werte.wert_0x09
  // Sekunden, shutdown_return_r8_warnung() rechnet das um.
  const float runtime_min = get_runtime_minutes();
  shutdown_return_runtime_s_ = std::isnan(runtime_min) ? NAN : runtime_min * 60.0f;
  shutdown_return_r8_warnung_ = shutdown_return_r8_warnung(werte.wert_0x09, runtime_min);

  if (std::isnan(shutdown_return_runtime_s_)) {
    ESP_LOGW(TAG,
             "shutdown_return (%s): schreibe DelayBeforeStartup 0x0A=%d s, danach DelayBeforeShutdown "
             "0x09=%d s (E-01 %s), RunTimeToEmpty=unbekannt",
             marke, werte.wert_0x0a, werte.wert_0x09, shutdown_return_vorgaben::VARIANTE);
  } else {
    ESP_LOGW(TAG,
             "shutdown_return (%s): schreibe DelayBeforeStartup 0x0A=%d s, danach DelayBeforeShutdown "
             "0x09=%d s (E-01 %s), RunTimeToEmpty=%.0f s",
             marke, werte.wert_0x0a, werte.wert_0x09, shutdown_return_vorgaben::VARIANTE,
             shutdown_return_runtime_s_);
  }
  if (shutdown_return_r8_warnung_) {
    ESP_LOGW(TAG,
             "shutdown_return (%s): R8-Warnung: Shutdown Delay %d s >= RunTimeToEmpty %.0f s -- die Batterie "
             "reicht womoeglich nicht bis zur Abschaltung; der Countdown wird trotzdem gesetzt (D-04)",
             marke, werte.wert_0x09, shutdown_return_runtime_s_);
  }

  // D-13/P-15: Ausloeser und Zeitpunkt VOR dem ersten SET_REPORT festhalten
  // und veroeffentlichen -- alles, was update() sonst noch tut, laeuft erst
  // wieder nach diesem Aufruf, und das ESP kann mit dem Power-Cycle mit
  // sterben, bevor ein spaeterer Aufruf die Entity je erreichte.
  shutdown_return_zeitpunkt_ms_.store(millis(), std::memory_order_relaxed);
  shutdown_return_seit_start_.store(true, std::memory_order_relaxed);
  shutdown_return_letzter_ausloeser_ = ausloeser;
  publish_shutdown_return_state_();

  bool erfolg = true;
  const char *fehlerschritt = nullptr;
  if (!active_protocol_->set_start_delay(werte.wert_0x0a)) {
    ESP_LOGE(TAG, "shutdown_return (%s): Schreiben von DelayBeforeStartup 0x0A fehlgeschlagen -- nichts weiter "
                  "geschrieben",
             marke);
    fehlerschritt = "Schreiben von DelayBeforeStartup 0x0A fehlgeschlagen";
    erfolg = false;
  } else if (!active_protocol_->set_shutdown_delay(werte.wert_0x09)) {
    ESP_LOGE(TAG, "shutdown_return (%s): Schreiben von DelayBeforeShutdown 0x09 fehlgeschlagen -- nehme "
                  "DelayBeforeStartup 0x0A zurueck (P-06)",
             marke);
    if (!active_protocol_->set_start_delay(shutdown_return_vorgaben::KEIN_COUNTDOWN)) {
      ESP_LOGW(TAG, "shutdown_return (%s): Ruecknahme von DelayBeforeStartup 0x0A ebenfalls fehlgeschlagen",
               marke);
    }
    fehlerschritt = "Schreiben von DelayBeforeShutdown 0x09 fehlgeschlagen, DelayBeforeStartup 0x0A zurueckgenommen";
    erfolg = false;
  }

  // Sofortiger Readback (R7) -- im Erfolgs- und im Fehlerfall, damit Sperre,
  // FSD (06-03) und Sensoren den neuen Stand sehen, ohne den naechsten Poll
  // abzuwarten.
  shutdown_return_readback_("shutdown_return");

  // R7: Ergebnis mit gesendeten Werten und Readback -- erst jetzt gebaut, weil
  // shutdown_return_readback_() oben die aktuellen Readback-Werte erst
  // schreibt. "?" statt einer Zahl, wenn der Readback selbst nicht lesbar war.
  int16_t rb_shutdown;
  int16_t rb_start;
  bool rb_shutdown_valid;
  bool rb_start_valid;
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    rb_shutdown = ups_data_.config.delay_shutdown;
    rb_start = ups_data_.config.delay_start;
    rb_shutdown_valid = ups_data_.config.delay_shutdown_valid;
    rb_start_valid = ups_data_.config.delay_start_valid;
  }
  char rb_shutdown_teil[8];
  char rb_start_teil[8];
  if (rb_shutdown_valid) {
    snprintf(rb_shutdown_teil, sizeof(rb_shutdown_teil), "%d", rb_shutdown);
  } else {
    snprintf(rb_shutdown_teil, sizeof(rb_shutdown_teil), "?");
  }
  if (rb_start_valid) {
    snprintf(rb_start_teil, sizeof(rb_start_teil), "%d", rb_start);
  } else {
    snprintf(rb_start_teil, sizeof(rb_start_teil), "?");
  }
  char readback_teil[40];
  snprintf(readback_teil, sizeof(readback_teil), "0x09=%s, 0x0A=%s", rb_shutdown_teil, rb_start_teil);
  char runtime_teil[24];
  if (std::isnan(shutdown_return_runtime_s_)) {
    snprintf(runtime_teil, sizeof(runtime_teil), "unbekannt");
  } else {
    snprintf(runtime_teil, sizeof(runtime_teil), "%.0f s", shutdown_return_runtime_s_);
  }

  if (!erfolg) {
    setze_shutdown_return_ergebnis_("fehlgeschlagen (%s): %s; Readback %s", marke, fehlerschritt, readback_teil);
    publish_shutdown_return_state_();
    return false;
  }

  setze_shutdown_return_ergebnis_("ok (%s): 0x0A=%d s, 0x09=%d s gesendet; Readback %s; RunTimeToEmpty %s%s",
                                   marke, werte.wert_0x0a, werte.wert_0x09, readback_teil, runtime_teil,
                                   shutdown_return_r8_warnung_ ? "; R8-Warnung" : "");
  publish_shutdown_return_state_();

  ESP_LOGW(TAG, "shutdown_return (%s): erfolgreich geschrieben (0x0A=%d s, 0x09=%d s)", marke, werte.wert_0x0a,
           werte.wert_0x09);
  return true;
}

bool UpsHidComponent::shutdown_return_cancel() {
  if (!shutdown_return_supported() || !active_protocol_ || !is_connected()) {
    ESP_LOGW(TAG, "shutdown_return_cancel: kein aktives Protokoll, nicht verbunden oder Protokoll ohne "
                  "Countdown-Readback (P-03)");
    setze_shutdown_return_ergebnis_(
        "abgelehnt (abbruch): kein aktives Protokoll, nicht verbunden oder Protokoll ohne Countdown-Readback");
    publish_shutdown_return_state_();
    return false;
  }

  // P-07: nur pruefen, wenn die Daten frisch genug sind, um eine Aussage zu
  // tragen -- ohne frische Daten waere die Ablehnung selbst unbegruendet.
  if (ups_data_fresh()) {
    bool ablehnen;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      ablehnen = ups_data_.config.delay_shutdown_valid && ups_data_.config.delay_start_valid &&
                 ups_data_.config.delay_shutdown == shutdown_return_vorgaben::KEIN_COUNTDOWN &&
                 ups_data_.config.delay_start != shutdown_return_vorgaben::KEIN_COUNTDOWN &&
                 !ups_data_.power.output_voltage_valid();
    }
    if (ablehnen) {
      ESP_LOGE(TAG, "shutdown_return_cancel: Abbruch abgelehnt: der Ausgang ist aus und wartet auf das "
                    "Wiedereinschalten -- -1 auf 0x0A liesse ihn aus (P-07)");
      setze_shutdown_return_ergebnis_(
          "abgelehnt (abbruch): Ausgang aus, wartet auf Wiedereinschalten (P-07)");
      publish_shutdown_return_state_();
      return false;
    }
  }

  // D-13/P-15: wie in shutdown_return() -- Ausloeser und Zeitpunkt VOR dem
  // ersten SET_REPORT festhalten und veroeffentlichen.
  shutdown_return_zeitpunkt_ms_.store(millis(), std::memory_order_relaxed);
  shutdown_return_seit_start_.store(true, std::memory_order_relaxed);
  shutdown_return_letzter_ausloeser_ = ShutdownReturnAusloeser::ABBRUCH;
  publish_shutdown_return_state_();

  // Reihenfolge 0x09 zuerst, weil der Abschalt-Countdown zuerst gestoppt
  // werden muss; NUT shutdown.stop schreibt ebenfalls zuerst 0x09.
  ESP_LOGW(TAG, "shutdown_return_cancel: schreibe -1 nach 0x09 und 0x0A");
  bool ok_shutdown = active_protocol_->set_shutdown_delay(shutdown_return_vorgaben::KEIN_COUNTDOWN);
  bool ok_start = active_protocol_->set_start_delay(shutdown_return_vorgaben::KEIN_COUNTDOWN);
  shutdown_return_readback_("cancel");

  // R7: Ergebnis mit Readback -- wie in shutdown_return(), erst nach dem
  // Readback gebaut, "?" bei nicht lesbaren Feldern.
  int16_t rb_shutdown_c;
  int16_t rb_start_c;
  bool rb_shutdown_valid_c;
  bool rb_start_valid_c;
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    rb_shutdown_c = ups_data_.config.delay_shutdown;
    rb_start_c = ups_data_.config.delay_start;
    rb_shutdown_valid_c = ups_data_.config.delay_shutdown_valid;
    rb_start_valid_c = ups_data_.config.delay_start_valid;
  }
  char rb_shutdown_teil_c[8];
  char rb_start_teil_c[8];
  if (rb_shutdown_valid_c) {
    snprintf(rb_shutdown_teil_c, sizeof(rb_shutdown_teil_c), "%d", rb_shutdown_c);
  } else {
    snprintf(rb_shutdown_teil_c, sizeof(rb_shutdown_teil_c), "?");
  }
  if (rb_start_valid_c) {
    snprintf(rb_start_teil_c, sizeof(rb_start_teil_c), "%d", rb_start_c);
  } else {
    snprintf(rb_start_teil_c, sizeof(rb_start_teil_c), "?");
  }
  char readback_teil_c[40];
  snprintf(readback_teil_c, sizeof(readback_teil_c), "0x09=%s, 0x0A=%s", rb_shutdown_teil_c, rb_start_teil_c);

  if (ok_shutdown && ok_start) {
    ESP_LOGW(TAG, "shutdown_return_cancel: erfolgreich abgebrochen (0x09=-1, 0x0A=-1)");
    setze_shutdown_return_ergebnis_("ok (abbruch): -1 gesendet; Readback %s", readback_teil_c);
  } else {
    ESP_LOGE(TAG, "shutdown_return_cancel: Schreiben von 0x09 und/oder 0x0A fehlgeschlagen (0x09 ok=%d, 0x0A "
                  "ok=%d)",
             ok_shutdown, ok_start);
    setze_shutdown_return_ergebnis_(
        "fehlgeschlagen (abbruch): Schreiben von 0x09 und/oder 0x0A fehlgeschlagen (0x09 ok=%d, 0x0A ok=%d); "
        "Readback %s",
        ok_shutdown, ok_start, readback_teil_c);
  }
  publish_shutdown_return_state_();
  return ok_shutdown && ok_start;
}

bool UpsHidComponent::shutdown_return_countdown_running() const {
  if (!shutdown_return_supported()) {
    return false;
  }
  std::lock_guard<std::mutex> lock(data_mutex_);
  return ups_data_.config.delay_shutdown_valid &&
         ups_data_.config.delay_shutdown != shutdown_return_vorgaben::KEIN_COUNTDOWN;
}

void UpsHidComponent::shutdown_return_readback_(const char *anlass) {
  if (!active_protocol_) {
    ESP_LOGW(TAG, "shutdown_return_readback_ (%s): kein aktives Protokoll", anlass);
    return;
  }

  int32_t shutdown_s = 0;
  int32_t start_s = 0;
  if (!active_protocol_->read_delay_countdowns(shutdown_s, start_s)) {
    ESP_LOGW(TAG, "shutdown_return_readback_ (%s): Readback fehlgeschlagen", anlass);
    return;
  }

  // Wie in den Parsern (protocol_eaton.cpp parse_delay_*_report()): auf
  // int16_t geklemmt, Gueltigkeitsfeld nur bei Wert im erwarteten Bereich.
  bool shutdown_valid = (shutdown_s >= -1 && shutdown_s <= 32767);
  bool start_valid = (start_s >= -1 && start_s <= 32767);
  int16_t shutdown_clamped;
  int16_t start_clamped;

  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (shutdown_valid) {
      ups_data_.config.delay_shutdown = static_cast<int16_t>(shutdown_s);
      ups_data_.config.delay_shutdown_valid = true;
      ups_data_.config.delay_shutdown_uebernahmen = 0;
    }
    if (start_valid) {
      ups_data_.config.delay_start = static_cast<int16_t>(start_s);
      ups_data_.config.delay_start_valid = true;
      ups_data_.config.delay_start_uebernahmen = 0;
    }
    shutdown_clamped = ups_data_.config.delay_shutdown;
    start_clamped = ups_data_.config.delay_start;
  }

  ESP_LOGI(TAG, "Readback nach %s: 0x09=%d s, 0x0A=%d s", anlass, shutdown_clamped, start_clamped);
}

// shutdown_return-Automatik (06-03, R2-R4): wird aus update() nach jedem
// erfolgreichen Lesezyklus gerufen. Liest nur die aktuellen Zustaende und
// uebergibt sie an shutdown_return_flanke_ -- die Zustandsmaschine selbst
// (D-05/D-06/D-07/D-08) lebt vollstaendig in shutdown_return.h.
void UpsHidComponent::evaluate_shutdown_return_trigger_() {
  if (!shutdown_return_auto_trigger_ || !shutdown_return_supported()) {
    return;
  }

  // is_on_battery()/is_low_battery()/ups_data_fresh() sperren data_mutex_
  // selbst (siehe Interface-Hinweis 06-03-PLAN.md) -- nicht unter einer
  // bereits gehaltenen Sperre aufrufen.
  const bool auf_batterie = is_on_battery();
  const bool lb = is_low_battery();
  const bool frisch = ups_data_fresh();

  int16_t delay_shutdown;
  bool delay_shutdown_valid;
  // Plausibilitaetszeugen aus demselben Lesezyklus (Fehlausloesung 2026-10-21,
  // .planning/debug/shutdown-return-fehlausloesung.md): die Rohbits des Statusreports
  // gegen Ladung, Abschaltgrenze und Last aus den uebrigen Reports.
  ShutdownReturnZeugen zeugen{};
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    delay_shutdown = ups_data_.config.delay_shutdown;
    // Ein uebernommener Wert (CR-01) ist keine Beobachtung: weder wahr noch falsch.
    delay_shutdown_valid = ups_data_.config.delay_shutdown_frisch_gelesen();
    const PresentStatusBits &bits = ups_data_.power.present_status;
    zeugen.status_bits_gelesen = bits.gelesen;
    zeugen.ac_present = bits.ac_present;
    zeugen.charging = bits.charging;
    zeugen.below_remaining_capacity_limit = bits.below_remaining_capacity_limit;
    zeugen.overload = bits.overload;
    zeugen.ladung_prozent = ups_data_.battery.level;
    zeugen.ladegrenze_prozent = ups_data_.battery.charge_low;
    zeugen.last_prozent = ups_data_.power.load_percent;
  }
  const char *widerspruch = shutdown_return_widerspruch(zeugen);

  ShutdownReturnBeobachtung b{};
  b.frisch = frisch;
  b.countdown_bekannt = delay_shutdown_valid;
  b.auf_batterie = auf_batterie;
  b.low_battery = lb;
  b.countdown_shutdown_s =
      delay_shutdown_valid ? static_cast<int32_t>(delay_shutdown) : shutdown_return_vorgaben::KEIN_COUNTDOWN;
  b.plausibel = widerspruch == nullptr;

  const ShutdownReturnAusloeser ausloeser = shutdown_return_flanke_.bewerte(b);
  if (ausloeser == ShutdownReturnAusloeser::KEINER) {
    const bool bedingung = auf_batterie && lb;
    if (bedingung && frisch && delay_shutdown_valid && widerspruch != nullptr) {
      // Wie eine veraltete Beobachtung behandelt: weder wahr noch falsch.
      ESP_LOGW(TAG,
               "shutdown_return: Beobachtung \"auf Batterie, LB\" unplausibel, nicht gewertet -- %s "
               "(Ladung %.0f %%, Grenze %.0f %%, Last %.0f %%)",
               widerspruch, zeugen.ladung_prozent, zeugen.ladegrenze_prozent, zeugen.last_prozent);
    } else if (bedingung && widerspruch == nullptr && shutdown_return_flanke_.wahr_in_folge() == 1 &&
               shutdown_return_flanke_.scharf()) {
      ESP_LOGW(TAG,
               "shutdown_return: \"auf Batterie, LB\" erstmals gesehen -- Ausloesung erst nach Bestaetigung "
               "im naechsten Lesezyklus (1/%u)",
               static_cast<unsigned>(shutdown_return_vorgaben::BESTAETIGUNGEN));
    }
    return;
  }

  const char *marke = shutdown_return_ausloeser_marke(ausloeser);
  const float runtime_s = get_runtime_minutes() * 60.0f;
  if (ausloeser == ShutdownReturnAusloeser::BOOT) {
    ESP_LOGW(TAG,
             "shutdown_return automatisch ausgeloest (%s): beim Start ausgeloest, Bedingung lag bereits an "
             "(D-07), RunTimeToEmpty=%.0f s",
             marke, runtime_s);
  } else if (shutdown_return_flanke_.versuche() > 1) {
    ESP_LOGW(TAG,
             "shutdown_return automatisch ausgeloest (%s): Wiederholung %u/%u nach fehlgeschlagenem "
             "Schreibzugriff (P-06), RunTimeToEmpty=%.0f s",
             marke, static_cast<unsigned>(shutdown_return_flanke_.versuche()),
             static_cast<unsigned>(shutdown_return_vorgaben::MAX_VERSUCHE), runtime_s);
  } else {
    ESP_LOGW(TAG, "shutdown_return automatisch ausgeloest (%s): auf Batterie, LB, 0x09=-1, RunTimeToEmpty=%.0f s",
             marke, runtime_s);
  }

  // P-05: das 2,5-s-Budget dieses Lesezyklus (LOOP_BUDGET_MS) ist an dieser
  // Stelle weitgehend verbraucht. defer() schiebt den eigentlichen
  // Schreibzugriff (zwei Control-Transfer + Readback, shutdown_return())
  // in den naechsten Loop-Durchlauf, unter einer eigenen LoopBudget-Klammer
  // EINZELAKTION -- keine Wartezeit auf den Router (D-11): der Shutdown
  // Delay selbst ist dessen Halt-Zeit.
  this->defer("shutdown_return", [this, ausloeser]() {
    UpsHidComponent::LoopBudget budget(this, UpsHidComponent::LoopBudget::Art::EINZELAKTION);
    // D-05: der Readback von 0x09 in shutdown_return() ist der einzige
    // Merker "bereits ausgeloest" -- kein NVS-Merker (P-08). melde_ergebnis()
    // schaltet die Flanke danach ab.
    const bool ok = this->shutdown_return(ausloeser);
    this->shutdown_return_flanke_.melde_ergebnis(ok);
  });
}

// D-09 (06-03, Aufgabe 2 -- geprueft, nicht geaendert): Zusammenspiel der
// shutdown_return-Automatik mit der LB-Sperre der Erholungsstufe 4
// (maybe_start_reboot(), siehe deren Kommentarblock "Sperre 1").
// (1) Die Automatik braucht frische Daten (ups_data_fresh()); dieselbe
//     Sperre haelt maybe_start_reboot() bei frischem LB von jedem
//     automatischen Neustart ab -- beide greifen also nie gegeneinander.
// (2) Veralten die Daten waehrend eines laufenden Countdowns und startet
//     Stufe 4 (safe_reboot()) neu, verhindert der Readback 0x09 != -1 nach
//     dem Boot jeden erneuten Schreibzugriff der Automatik (D-05, T4) --
//     ShutdownReturnFlanke::bewerte() sieht als erste Beobachtung nach dem
//     Neustart einen laufenden Countdown und wird nicht scharf (Regel 4).
// (3) Der Stromverlust am Ende des Countdowns (USV schaltet den Ausgang ab)
//     ist kein Stufe-4-Neustart und belastet das RebootBudget im NVS nicht
//     -- maybe_start_reboot() sieht davon nichts, weil das ESP dabei nicht
//     neu bootet, sondern mit dem USV-Ausgang mit stirbt.

// Additional protocol access method
std::string UpsHidComponent::get_protocol_name() const {
  if (active_protocol_) {
    return active_protocol_->get_protocol_name();
  }
  return protocol::NONE;
}


// Error rate limiting helpers
bool UpsHidComponent::should_log_error(ErrorRateLimit& limiter) {
  uint32_t now = millis();
  
  if (limiter.error_count < ErrorRateLimit::MAX_BURST) {
    limiter.error_count++;
    limiter.last_error_time = now;
    return true;
  }
  
  if (now - limiter.last_error_time > ErrorRateLimit::RATE_LIMIT_MS) {
    limiter.error_count = 1;
    limiter.suppressed_count = 0;
    limiter.last_error_time = now;
    return true;
  }
  
  limiter.suppressed_count++;
  return false;
}

void UpsHidComponent::log_suppressed_errors(ErrorRateLimit& limiter) {
  if (limiter.suppressed_count > 0) {
    ESP_LOGW(TAG, "Suppressed %u similar errors in the last %u ms", 
             limiter.suppressed_count, ErrorRateLimit::RATE_LIMIT_MS);
    limiter.suppressed_count = 0;
  }
}

void UpsHidComponent::cleanup() {
  if (transport_) {
    transport_->deinitialize();
    transport_.reset();
  }
  
  active_protocol_.reset();
  connected_ = false;
  
  ESP_LOGD(TAG, "Component cleanup completed");
}

// Timer polling implementation
void UpsHidComponent::check_and_update_timers() {
  if (!active_protocol_) return;
  
  uint32_t now = millis();
  
  // Check if we need to poll timers
  bool should_poll_timers = false;
  
  if (fast_polling_mode_) {
    // In fast polling mode, check every 2 seconds
    if (now - last_timer_poll_ >= FAST_POLL_INTERVAL_MS) {
      should_poll_timers = true;
    }
  } else {
    // Check if any timers might be active (less frequent check)
    if (now - last_timer_poll_ >= get_update_interval()) {
      should_poll_timers = true;
    }
  }
  
  if (should_poll_timers) {
    last_timer_poll_ = now;
    
    // Try to read timer data
    UpsData timer_data = ups_data_;  // Copy current data
    if (active_protocol_->read_timer_data(timer_data)) {
      // Update only timer-related fields
      {
        std::lock_guard<std::mutex> lock(data_mutex_);
        ups_data_.test.timer_shutdown = timer_data.test.timer_shutdown;
        ups_data_.test.timer_start = timer_data.test.timer_start;
        ups_data_.test.timer_reboot = timer_data.test.timer_reboot;
      }
      
      // Update fast polling mode based on timer activity
      bool timers_active = has_active_timers();
      if (timers_active != fast_polling_mode_) {
        set_fast_polling_mode(timers_active);
      }
      
      // Update timer sensors immediately when values change
      update_sensors();
    }
  }
}

bool UpsHidComponent::has_active_timers() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  return (ups_data_.test.timer_shutdown > 0 || 
          ups_data_.test.timer_start > 0 || 
          ups_data_.test.timer_reboot > 0);
}

void UpsHidComponent::set_fast_polling_mode(bool enable) {
  if (enable != fast_polling_mode_) {
    fast_polling_mode_ = enable;
    if (enable) {
      ESP_LOGI(TAG, "Enabled fast polling for timer countdown");
    } else {
      ESP_LOGI(TAG, "Disabled fast polling, returning to normal interval");
    }
  }
}

// Convenient state getters for lambda expressions (no sensor entities required)
bool UpsHidComponent::is_online() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  // UPS is online when input voltage is valid (same logic as binary sensor update)
  return ups_data_.power.input_voltage_valid();
}

bool UpsHidComponent::is_on_battery() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  // UPS is on battery when NOT online (opposite of online state)
  return !ups_data_.power.input_voltage_valid();
}

bool UpsHidComponent::is_low_battery() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  // Use battery's built-in low battery detection
  return ups_data_.battery.is_low();
}

bool UpsHidComponent::is_charging() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  // Dieselbe Quelle wie der binary_sensor "charging" verwenden (siehe update(),
  // binary_sensor_type::CHARGING), damit beide nie auseinanderlaufen.
  return ups_data_.battery.status == battery_status::CHARGING;
}

bool UpsHidComponent::has_fault() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  // Check for various fault conditions based on available data
  return ups_data_.power.is_input_out_of_range() || 
         (!ups_data_.power.is_valid() && !ups_data_.battery.is_valid());
}

bool UpsHidComponent::is_overloaded() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  // Use power's built-in overload detection
  return ups_data_.power.is_overloaded();
}

float UpsHidComponent::get_battery_level() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  return ups_data_.battery.is_valid() ? ups_data_.battery.level : NAN;
}

float UpsHidComponent::get_input_voltage() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  return ups_data_.power.input_voltage;
}

float UpsHidComponent::get_output_voltage() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  return ups_data_.power.output_voltage;
}

float UpsHidComponent::get_load_percent() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  return ups_data_.power.load_percent;
}

float UpsHidComponent::get_runtime_minutes() const {
  std::lock_guard<std::mutex> lock(data_mutex_);
  return ups_data_.battery.runtime_minutes;
}


} // namespace ups_hid
} // namespace esphome