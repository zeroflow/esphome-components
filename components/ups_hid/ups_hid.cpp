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
  publish_diagnostics();

  // Erst nach dem Veroeffentlichen erhoehen: so zeigt die Entity im Normalbetrieb
  // stabil 0 und aendert sich nicht bei jedem Poll. Die Erhoehung steht bewusst vor
  // allen Ruecksprungpunkten, damit sie auch den Zweig "Transport getrennt" erfasst --
  // sonst waere ausgerechnet der stille Dauerausfall der einzige, der nicht zaehlt.
  cycles_since_read_++;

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
  }

  known_vendor_id_ = vendor_id;
  known_product_id_ = product_id;
  device_identity_known_ = true;
}

void UpsHidComponent::abandon_recovery_stage(RecoveryStage stage, const char *grund) {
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

    default:
      break;
  }

  ESP_LOGW(TAG, "Erholung Stufe %u abgebrochen: %s", static_cast<unsigned>(stage), grund);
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
    abandon_recovery_stage(stage, "Transport meldet getrennt, es kommt keine Scheibe mehr");
    return;
  }

  // Stufe 3 laeuft vollstaendig im usb_lib_task und hat fuer jede ihrer vier
  // Wartephasen eine eigene Frist -- die stufenspezifische Aufsicht liegt also dort und
  // nicht hier; die Notbremse der Komponente steht in poll_port_power_cycle(). Was hier
  // bleibt, ist die eine Vorbedingung, die die Komponente selbst pruefen kann: ohne
  // Transport kommt nie wieder ein Ergebnis, und ohne Ergebnis stuende recovery_stage_
  // fuer immer auf 3.
  if (stage == RecoveryStage::PORT_POWER_CYCLE && !transport_) {
    abandon_recovery_stage(stage, "kein Transport mehr, der den Zyklus beantworten koennte");
    return;
  }

  // Der Deckel darueber, unabhaengig von jedem Grund, an den jemand gedacht hat. Er muss
  // den laengsten regulaeren Durchlauf ueberdauern -- Stufe 1 sind acht Scheiben zu je
  // einem Poll --, deshalb zusaetzlich gegen das tatsaechliche Poll-Intervall gerechnet.
  const uint8_t idx = static_cast<uint8_t>(stage);
  const uint32_t running_ms = millis() - recovery_[idx].last_attempt_ms;
  const uint32_t limit_ms = std::max(recovery::STAGE_RUNTIME_LIMIT_MS, 16 * get_update_interval());
  if (running_ms > limit_ms) {
    abandon_recovery_stage(stage, "Zeitdeckel ueberschritten, die Stufe kommt nicht zum Ende");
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

  // Dasselbe fuer Stufe 3, und aus demselben Grund: sie zieht sich ueber mehrere Polls
  // und arbeitet im usb_lib_task. Solange der Root-Port stromlos ist oder das Geraet
  // gerade neu enumeriert wird, gibt es hier nichts zu entscheiden und erst recht nichts
  // zu lesen.
  if (recovery_stage_ == RecoveryStage::PORT_POWER_CYCLE) {
    return !poll_port_power_cycle();
  }

  // Die Stufen in aufsteigender Reihenfolge. Jede prueft ihren eigenen Ausloeser und
  // ihre eigene Sperrfrist ueber recovery_stage_due(); dass eine Stufe anlaeuft, sperrt
  // die hoeheren nicht -- das erledigt deren eigener, spaeterer Ausloeser.
  //
  // Hier haengt Task 7 seine Stufe an:
  //   Task 7 -> maybe_start_reboot()            (RecoveryStage::REBOOT)
  maybe_start_protocol_redetect();
  maybe_start_device_reopen();
  maybe_start_port_power_cycle();

  // Hat Stufe 2 oder 3 gerade angesetzt, liest dieser Poll nicht mehr.
  return recovery_stage_ == RecoveryStage::REOPEN_DEVICE ||
         recovery_stage_ == RecoveryStage::PORT_POWER_CYCLE;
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
    abandon_recovery_stage(RecoveryStage::REOPEN_DEVICE, "kein Transport mehr");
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
      abandon_recovery_stage(RecoveryStage::REOPEN_DEVICE, "der usb_client_task antwortet nicht");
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

void UpsHidComponent::maybe_start_port_power_cycle() {
  if (!transport_) {
    return;
  }

  // Der Schalter, und er steht standardmaessig auf aus. Die Messungen M1 bis M3 aus
  // docs/hid-robustheit.md, Abschnitt 8, sind noch nicht gemacht: dass DISCONNINT beim
  // Loeschen von PRTPWR feuert, belegt kein Datenblatt, sondern nur ein Kommentar von
  // Espressif (hcd_dwc.c:1233), und VBUS faellt auf dieser Hardware ohnehin nicht
  // (usb_phy.c:129-131, :168-172). Faellt der Zyklus hier durch, laeuft er ins Leere und
  // verbrennt dabei ueber Schritt 7 und 10 das Neustart-Budget -- schlimmer als kein
  // Erholungszyklus. Die Zustandsmaschine ist gebaut, aber sie schlaeft, bis jemand am
  // Geraet gemessen hat.
  if (!usb_recovery_) {
    return;
  }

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
  const bool by_stuck = transport_->reopen_result() == ReopenResult::PENDING;

  // Ausloeser 4: Stufe 2 hat ihre Anlaeufe verbraucht und ist von sich aus in den
  // Backoff getreten.
  const uint8_t stage2 = static_cast<uint8_t>(RecoveryStage::REOPEN_DEVICE);
  const bool by_stage2 = recovery_[stage2].attempts >= RECOVERY_POLICY[stage2].max_attempts;

  if (!by_age && !by_blocked && !by_stuck && !by_stage2) {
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
                      : (by_stuck ? "verkeilte Stufe 2" : (by_stage2 ? "Stufe 2" : "Alter")));
}

bool UpsHidComponent::poll_port_power_cycle() {
  if (!transport_) {
    abandon_recovery_stage(RecoveryStage::PORT_POWER_CYCLE, "kein Transport mehr");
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
      abandon_recovery_stage(RecoveryStage::PORT_POWER_CYCLE, "der usb_lib_task antwortet nicht");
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
      // App.safe_reboot() und nicht esp_restart(): nur das faehrt die Shutdown-Hooks und
      // schliesst API-, OTA- und Socket-Verbindungen geordnet. Der Aufruf steht hier und
      // damit auf dem Loop-Task -- aus einem USB-Task heraus liefe der Abbau der
      // Komponenten in genau den Tasks, die dabei abgebaut werden.
      //
      // Eine Falschmeldung nach aussen entsteht dabei nicht. Die 150 s des ersten
      // Ausloesers sind dabei nicht das Argument -- die anderen drei koennen frueher
      // greifen. Massgeblich ist, dass jeder von ihnen Stufe 2 voraussetzt und die
      // fruehestens nach 90 s ohne erfolgreichen Read anlaeuft: an dieser Stelle gibt es
      // also in jedem Fall seit Minuten keine frischen Statusdaten mehr, die ein echtes
      // LB tragen koennten -- der NUT-Server meldet ueber die Alterspruefung ehrlich
      // DATA-STALE.
      //
      // ACHTUNG Task 7: die Selbstbegrenzung des automatischen Neustarts gehoert dorthin
      // (hoechstens zwei Neustarts mit 10 min Abstand, hoechstens drei je 24 h, gezaehlt
      // in einem global mit restore_value: true, plus die Sperre gegen den Verlust eines
      // echten LB). Bis dahin begrenzt nur die Sperrfrist dieser Stufe -- und die
      // ueberlebt den Neustart nicht.
      ESP_LOGE(TAG, "Erholung Stufe 3 ohne Rueckkehr des Geraets -- Neustart");
      recovery_stage_end(RecoveryStage::PORT_POWER_CYCLE);
      App.safe_reboot();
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

  // Ausloeser 3: kein Control-Transfer in der Schwebe. Ein eingereihter EP0-Transfer
  // sagt, dass der Bus haengt -- dann ist ein neues Protokollobjekt die falsche
  // Antwort. Die Pruefung wiederholt sich vor jeder einzelnen Scheibe, siehe
  // redetect_protocol_slice(); hier faengt sie den Fall ab, bevor ein noch
  // funktionsfaehiges Protokollobjekt verworfen wird.
  const int inflight = transport_->inflight_control();
  if (inflight != 0) {
    ESP_LOGD(TAG, "Erholung Stufe 1 verschoben: %d Control-Transfer(s) noch in der Schwebe", inflight);
    return;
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
  // wuerde sich nur dahinter einreihen. Ein laufender Durchgang wird dann abgebrochen
  // statt angehalten -- so greift die Sperrfrist, und die Stufe haengt nicht unbegrenzt
  // in der Schwebe. Kommt der Transfer nie zurueck, ist ohnehin Stufe 3 die Antwort.
  if (transport_ && transport_->inflight_control() != 0) {
    ESP_LOGD(TAG, "Wiederanlauf: %d Control-Transfer(s) in der Schwebe, Durchgang abgebrochen",
             transport_->inflight_control());
    if (redetect_protocol_) {
      redetect_protocol_.reset();
      redetect_slice_ = 0;
      recovery_stage_end(RecoveryStage::REDETECT_PROTOCOL);
    }
    return false;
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

  // Der haengende Transfer ist mit dem erfolgreichen Read erwiesenermassen weg. Bliebe
  // der Merker stehen, uebersprunge Stufe 3 beim naechsten, ganz anderen Ausfall die
  // billigere Stufe 2 ohne Grund.
  reopen_blocked_inflight_ = false;
}

void UpsHidComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "UPS HID Component:");
  ESP_LOGCONFIG(TAG, "  Simulation Mode: %s", simulation_mode_ ? status::YES : status::NO);
  // Sichtbar machen, ob die Rettungsmassnahme ueberhaupt scharf ist. Sie ist der einzige
  // Eingriff der Leiter, der den Bus wirklich abschaltet, und sie steht bis zu den
  // Messungen M1 bis M3 standardmaessig still.
  ESP_LOGCONFIG(TAG, "  USB Recovery (Stufe 3): %s", usb_recovery_ ? status::YES : status::NO);
  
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
}

// Transport abstraction methods
esp_err_t UpsHidComponent::hid_get_report(uint8_t report_type, uint8_t report_id, 
                                         uint8_t* data, size_t* data_len, 
                                         uint32_t timeout_ms) {
  if (!transport_) {
    return ESP_ERR_INVALID_STATE;
  }
  return transport_->hid_get_report(report_type, report_id, data, data_len, timeout_ms);
}

esp_err_t UpsHidComponent::hid_set_report(uint8_t report_type, uint8_t report_id,
                                         const uint8_t* data, size_t data_len,
                                         uint32_t timeout_ms) {
  if (!transport_) {
    return ESP_ERR_INVALID_STATE;
  }
  return transport_->hid_set_report(report_type, report_id, data, data_len, timeout_ms);
}

esp_err_t UpsHidComponent::get_string_descriptor(uint8_t string_index, std::string& result) {
  if (!transport_) {
    return ESP_ERR_INVALID_STATE;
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

bool UpsHidComponent::detect_protocol() {
  if (!transport_ || !transport_->is_connected()) {
    ESP_LOGE(TAG, "Cannot detect protocol - transport not connected");
    return false;
  }
  
  uint16_t vendor_id = transport_->get_vendor_id();
  
  if (protocol_selection_ == "auto") {
    // Automatic protocol detection based on vendor ID
    ESP_LOGD(TAG, "Auto-detecting protocol for vendor 0x%04X using factory", vendor_id);
    active_protocol_ = ProtocolFactory::create_for_vendor(vendor_id, this);
  } else {
    // Manual protocol selection via factory
    ESP_LOGD(TAG, "Using manually selected protocol: %s", protocol_selection_.c_str());
    active_protocol_ = ProtocolFactory::create_by_name(protocol_selection_, this);
  }
  
  if (!active_protocol_) {
    ESP_LOGE(TAG, "Failed to create protocol (selection: %s, vendor: 0x%04X)", 
             protocol_selection_.c_str(), vendor_id);
    return false;
  }
  
  ESP_LOGI(TAG, "Successfully created protocol: %s", active_protocol_->get_protocol_name().c_str());
  
  // Initialize the protocol (detection already done by factory)
  if (!active_protocol_->initialize()) {
    ESP_LOGE(TAG, "Protocol initialization failed");
    active_protocol_.reset();
    return false;
  }
  
  ESP_LOGI(TAG, "Protocol initialized: %s", 
           active_protocol_->get_protocol_name().c_str());
  
  // Set the detected protocol in ups_data_ after successful detection
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    ups_data_.device.detected_protocol = active_protocol_->get_protocol_type();
  }

  return true;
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
  // conn meldet bewusst den Transportzustand und nicht das Mitglied connected_:
  // das wird nirgends auf true gesetzt (nur in cleanup() auf false) und stuende
  // dauerhaft auf 0. is_connected() des Transports ist die Bedingung, an der
  // update() oben tatsaechlich abbiegt -- und nur die beantwortet M5.
  // rd und det sind die beiden getrennten Fehlerzaehler: rd zaehlt gescheiterte
  // Lesezyklen, det gescheiterte Protokollerkennungen. Getrennt, weil beide Arten
  // gegensaetzliche Folgen haben und ein gemeinsamer Zaehler im Ausfall zwischen
  // 0 und 6 pendelte. cyc ist die Zahl der Polls seit dem letzten erfolgreichen
  // Read -- die Groesse, die im Dauerausfall monoton waechst, egal wo es klemmt.
  // rec meldet "laufende Erholungsstufe / Anlaeufe der Stufe 1 / Stufe 2 / Stufe 3",
  // beide ueber die gesamte Laufzeit. Die beiden hinteren Werte werden nie
  // zurueckgesetzt und beantworten damit die Frage, ob sich das Geraet schon einmal von
  // selbst gefangen hat -- und auf welcher Stufe. Ein angehaengtes "!" heisst: Stufe 2
  // ist an ihrer Vorbedingung gescheitert, ein Control-Transfer haengt dauerhaft. Das
  // ist der Zustand, den ohne Port-Power-Zyklus (Stufe 3) nichts mehr aufloest, und er
  // gehoert nach aussen sichtbar -- im letzten Ausfall hat genau diese Unterscheidung
  // gefehlt.
  //
  // Zur Puffergroesse: der laengste Suffix ist
  // " | conn=1 proto=1 rd=4294967295 det=4294967295 cyc=4294967295 rec=4/4294967295/4294967295/4294967295!"
  // = 101 Zeichen plus Null.
  char suffix[128];
  snprintf(suffix, sizeof(suffix), " | conn=%d proto=%d rd=%u det=%u cyc=%u rec=%u/%u/%u/%u%s",
           (transport_ && transport_->is_connected()) ? 1 : 0,
           active_protocol_ ? 1 : 0,
           static_cast<unsigned>(read_failures_),
           static_cast<unsigned>(detect_failures_),
           static_cast<unsigned>(cycles_since_read_),
           static_cast<unsigned>(recovery_stage_),
           static_cast<unsigned>(recovery_[static_cast<uint8_t>(RecoveryStage::REDETECT_PROTOCOL)].total_attempts),
           static_cast<unsigned>(recovery_[static_cast<uint8_t>(RecoveryStage::REOPEN_DEVICE)].total_attempts),
           static_cast<unsigned>(recovery_[static_cast<uint8_t>(RecoveryStage::PORT_POWER_CYCLE)].total_attempts),
           reopen_blocked_inflight_ ? "!" : "");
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

  // Alter des letzten erfolgreichen Lesezyklus. Normalbetrieb: Saegezahn zwischen 0
  // und update_interval. Ausfall: eine gerade Rampe, an der sich der Zeitpunkt des
  // Abrisses noch Tage spaeter aus der Historie ablesen laesst.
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
#endif  // USE_SENSOR
}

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
    } else if (type == sensor_type::BATTERY_RUNTIME_LOW && !std::isnan(ups_data_.battery.runtime_low)) {
      value = ups_data_.battery.runtime_low;
    } else if (type == sensor_type::UPS_REALPOWER_NOMINAL && !std::isnan(ups_data_.power.realpower_nominal)) {
      value = ups_data_.power.realpower_nominal;
    } else if (type == sensor_type::UPS_DELAY_SHUTDOWN && !std::isnan(ups_data_.config.delay_shutdown)) {
      value = ups_data_.config.delay_shutdown;
    } else if (type == sensor_type::UPS_DELAY_START && !std::isnan(ups_data_.config.delay_start)) {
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
  
  // Update control number components. This loop used to be empty, so the
  // entities never showed the value the device actually holds - only whatever
  // the user last wrote.
#ifdef USE_NUMBER
  for (auto* control_number : control_numbers_) {
    if (control_number == nullptr) {
      continue;
    }
    switch (control_number->get_number_type()) {
      case NUMBER_DELAY_SHUTDOWN:
        control_number->update_value(ups_data_.config.delay_shutdown);
        break;
      case NUMBER_DELAY_START:
        control_number->update_value(ups_data_.config.delay_start);
        break;
      case NUMBER_DELAY_REBOOT:
        control_number->update_value(ups_data_.config.delay_reboot);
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
  // Charging when online AND battery level is not 100%
  return ups_data_.power.input_voltage_valid() && 
         ups_data_.battery.is_valid() && 
         !std::isnan(ups_data_.battery.level) && 
         ups_data_.battery.level < 100.0f;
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