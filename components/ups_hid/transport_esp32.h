#pragma once

#include "transport_interface.h"
#include "constants_ups.h"

#ifdef USE_ESP32
#include "usb/usb_host.h"
#include "usb/usb_types_ch9.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <mutex>
#include <set>
#include <atomic>

namespace esphome {
namespace ups_hid {

/**
 * ESP32 USB Transport Implementation
 * 
 * Concrete implementation using ESP-IDF USB Host API
 * Handles all ESP32-specific USB communication details
 */
class Esp32UsbTransport : public IUsbTransport {
public:
    Esp32UsbTransport();
    ~Esp32UsbTransport() override;
    
    // IUsbTransport implementation
    esp_err_t initialize() override;
    esp_err_t deinitialize() override;
    
    bool is_connected() const override;
    uint16_t get_vendor_id() const override;
    uint16_t get_product_id() const override;
    
    esp_err_t hid_get_report(uint8_t report_type, uint8_t report_id, 
                           uint8_t* data, size_t* data_len, 
                           uint32_t timeout_ms = 1000) override;
    
    esp_err_t hid_set_report(uint8_t report_type, uint8_t report_id,
                           const uint8_t* data, size_t data_len,
                           uint32_t timeout_ms = 1000) override;
    
    esp_err_t get_string_descriptor(uint8_t string_index, 
                                  std::string& result) override;
    
    std::string get_last_error() const override;
    std::string get_connection_reason() const override;
    int device_count() const override;
    
    // Anzahl der beim Host-Stack eingereihten, noch nicht abgeschlossenen
    // Control-Transfers. Ein usb_host_device_close() mit eingereihtem EP0-Transfer
    // laeuft sicher in assert(num_ctrl_xfers_inflight == 0) (usbh.c:1058) -- der
    // Zaehler ist die Vorbedingung fuer jedes Schliessen im Erholungspfad.
    int inflight_control() const override { return inflight_control_.load(std::memory_order_acquire); }

    bool request_device_reopen() override;
    ReopenResult reopen_result() const override { return reopen_result_.load(std::memory_order_acquire); }
    void abandon_device_reopen() override;

    bool request_port_power_cycle() override;
    PortPowerResult port_power_result() const override { return port_power_result_.load(std::memory_order_acquire); }
    void abandon_port_power_cycle() override;

private:
    // Wartephasen des Port-Power-Zyklus (Erholungsstufe 3). Geschrieben wird das Feld
    // ausschliesslich im usb_lib_task -- die gesamte Zustandsmaschine laeuft dort, jeder
    // andere Task setzt nur eine Flagge. Atomar ist es trotzdem, weil
    // abandon_port_power_cycle() vom Loop-Task aus daran ablesen muss, ob der Zyklus
    // wirklich laeuft.
    //
    // Die Reihenfolge der Phasen ist keine Stilfrage, sondern die ganze Sache: sie
    // vermeidet die beiden Panik-Pfade des Port-Zyklus (hub.c:435, hub.c:666).
    // Herleitung in docs/hid-robustheit.md, Abschnitt 5, "Stufe 3".
    enum class PortPowerStage : uint8_t {
        IDLE = 0,       // kein Zyklus unterwegs
        STARTING,       // Auftrag angenommen, Vorbedingung wird geprueft (Schritte 2, 3)
        WAIT_GONE,      // Port ist stromlos, es fehlt das ALL_FREE (Schritte 4 bis 7)
        WAIT_POWER_ON,  // ALL_FREE gesehen, Einschalten laeuft ggf. mit Wiederholung (Schritt 8)
        WAIT_NEW_DEV,   // Port ist wieder bestromt, es fehlt die Neu-Enumeration (Schritte 9, 10)
    };
    // USB device structure
    struct UsbDevice {
        usb_host_client_handle_t client_hdl{nullptr};
        usb_device_handle_t dev_hdl{nullptr};
        uint8_t address{0};
        uint8_t interface_num{0};
        uint8_t ep_in{0};
        uint8_t ep_out{0};
        uint16_t vendor_id{0};
        uint16_t product_id{0};
        uint16_t max_packet_size_in{0};
        uint16_t max_packet_size_out{0};
        usb_speed_t speed{USB_SPEED_LOW};
    };
    
    UsbDevice device_;
    mutable std::mutex device_mutex_;
    std::atomic<bool> connected_{false};
    std::atomic<bool> initialized_{false};
    
    // USB Host Library management
    TaskHandle_t usb_lib_task_handle_{nullptr};
    TaskHandle_t usb_client_task_handle_{nullptr};
    std::atomic<bool> usb_tasks_running_{false};
    
    // Haelt fest, dass der usb_lib_task ein USB_HOST_LIB_EVENT_FLAGS_ALL_FREE
    // gesehen hat. Das Flag steht nur fuer einen Durchlauf der Ereignisschleife an;
    // der Erholungszyklus laeuft aber ueber mehrere Durchlaeufe und braucht es
    // spaeter. Wird hier nur gesetzt -- gelesen und zurueckgesetzt wird es dort.
    std::atomic<bool> all_free_seen_{false};

    // Zwischengespeicherte Geraetezahl des Host-Stacks, gepflegt vom usb_client_task.
    //
    // Sie liegt hier und wird nicht mehr auf dem Loop-Task erhoben, weil
    // usb_host_lib_info() ueber usbh_devs_num() mux_lock mit portMAX_DELAY nimmt
    // (usbh.c:796) -- und dieselbe Sperre wird an anderer Stelle ueber einen
    // unbegrenzten Wartepunkt gehalten: handle_epn_halt_flush() (usbh.c:523-534) haelt
    // sie ueber hcd_pipe_command(HALT), und dessen _pipe_cmd_halt() wartet in
    // _internal_pipe_event_wait() mit ulTaskNotifyTake(portMAX_DELAY)
    // (hcd_dwc.c:1785 -> :710-723). Der Loop-Task ist beim Task-Watchdog angemeldet
    // (5 s, PANIC=y) -- eine Watchdog-Panik dort ist ein Neustart, der an der
    // Selbstbegrenzung der Erholungsstufe 4 vorbeigeht, weil er kein safe_reboot() ist
    // und in keinem Budget zaehlt. Genau die Bootschleife also, gegen die Stufe 4
    // gebaut ist.
    //
    // Der Wert ist reine Diagnose: keine Entscheidung der Erholungsleiter haengt an ihm.
    // Die eine Vorbedingung, die wirklich zaehlt (genau ein enumeriertes Geraet vor dem
    // Abschalten), erhebt der usb_lib_task unmittelbar davor selbst und direkt.
    std::atomic<int> device_count_cached_{-1};
    // Tick-Stempel der letzten Auffrischung; 0 heisst "noch nie". Ohne ihn waere ein
    // stehengebliebener Zaehlerstand von einem gueltigen nicht zu unterscheiden.
    std::atomic<TickType_t> device_count_stamp_{0};
    
    // Buchfuehrung ueber eingereihte Control-Transfers. Hochgezaehlt, *bevor* der
    // Aufrufer device_.dev_hdl unter device_mutex_ kopiert (ControlTransferReservation),
    // heruntergezaehlt im Completion-Callback -- oder, wenn es gar nicht zum Submit kam,
    // beim Verlassen der Transferfunktion.
    //
    // Die Reihenfolge ist Absicht und darf nicht "aufgeraeumt" werden: jedes spaetere
    // Inkrement liesse ein Fenster offen, in dem der Aufrufer ein gueltiges Handle haelt
    // oder der Transfer bereits eingereiht ist, der Zaehler aber noch 0 meldet. Ein
    // Leser duerfte darin schliessen und liefe in
    // assert(num_ctrl_xfers_inflight == 0) (usbh.c:1058). So herum ist der Zaehler
    // konservativ (nie zu niedrig) und die Vorbedingung inflight_control() == 0 ist
    // belastbar -- das ist die Grundlage der Erholungsstufe 2.
    std::atomic<int> inflight_control_{0};
    
    // Auftragsflagge und Ergebnis der Erholungsstufe 2. Ein einziges Feld fuer beides:
    // PENDING ist die Flagge, jeder andere Wert das Ergebnis des letzten Auftrags.
    // Gesetzt wird PENDING vom Loop-Task, alle Endzustaende vom usb_client_task.
    std::atomic<ReopenResult> reopen_result_{ReopenResult::IDLE};
    // Tick-Stempel des Auftrags. Er begrenzt, wie lange die Stufe auf
    // inflight_control() == 0 wartet: heruntergezaehlt wird der Zaehler nur vom
    // Completion-Callback, und bei verkeiltem Bus kommt der nie -- ohne Frist bliebe
    // die Stufe fuer immer haengen und mit ihr die ganze Erholungsleiter.
    std::atomic<TickType_t> reopen_requested_tick_{0};
    // Steht, solange service_reopen_request() wirklich am Geraet arbeitet. Nur dann
    // darf abandon_device_reopen() den Auftrag *nicht* fuer verloren erklaeren -- das
    // Ergebnis des Tasks, der gerade schliesst und oeffnet, ist naeher an der Wahrheit
    // als jede Vermutung von aussen.
    std::atomic<bool> reopen_busy_{false};

    // Auftragsflagge der Stufe 3, gesetzt vom Loop-Task, abgeholt vom usb_lib_task.
    // Getrennt vom Ergebnisfeld, weil der Lib-Task sie mit exchange(false) genau einmal
    // konsumiert -- der Zyklus soll auch dann nur einmal anlaufen, wenn der Task in
    // derselben Runde mehrfach durch die Ereignisschleife kommt.
    std::atomic<bool> port_power_requested_{false};
    // Ergebnis des zuletzt gestellten Auftrags. PENDING heisst "der Zyklus laeuft".
    std::atomic<PortPowerResult> port_power_result_{PortPowerResult::IDLE};
    // Laufende Wartephase; siehe PortPowerStage.
    std::atomic<PortPowerStage> port_power_stage_{PortPowerStage::IDLE};
    // Tick-Stempel, gegen den die Frist der laufenden Wartephase gerechnet wird. Nur im
    // usb_lib_task angefasst.
    TickType_t port_power_phase_start_{0};
    // Versuche, den Port wieder einzuschalten. _port_cmd_power_on() verlangt
    // HCD_PORT_STATE_NOT_POWERED (hcd_dwc.c:1210-1223); steht der HCD-Port noch in
    // RECOVERY, kommt ESP_ERR_INVALID_STATE zurueck, ohne dass etwas passiert waere.
    // Ohne Wiederholung bliebe der Port dauerhaft stromlos -- die stille Falle des
    // Einschaltens.
    //
    // Der Zaehler begrenzt nichts, er dokumentiert nur: die Frist laeuft ueber
    // port_power_phase_start_ in Wanduhrzeit, weil eine Schleifenrunde beliebig kurz
    // sein kann. Nur im usb_lib_task angefasst.
    uint8_t port_power_on_attempts_{0};
    // Tick-Stempel des letzten Einschaltversuchs. Er haelt den Abstand zwischen zwei
    // Versuchen bei rund PORT_POWER_POLL_MS -- ohne ihn wuerde die Zustandsmaschine in
    // genau den Runden, die *nicht* in den Timeout laufen (anliegendes Ereignis,
    // Fehlerzweig), das Port-Kommando in einer Warteschleife absetzen. Nur im
    // usb_lib_task angefasst.
    TickType_t port_power_last_on_attempt_{0};

    // Error handling
    mutable std::mutex error_mutex_;
    std::string last_error_;

    // Grund des aktuellen Verbindungszustands. Eigenes Mutex, weil er auch aus
    // dem usb_client_task heraus geschrieben wird, waehrend update() liest.
    mutable std::mutex reason_mutex_;
    std::string connection_reason_{usb_reason::INITIALIZING};
    
    // Private methods
    static void usb_lib_task(void* arg);
    static void usb_client_task(void* arg);
    static void usb_client_event_callback(const usb_host_client_event_msg_t* event_msg, void* arg);
    
    void handle_new_device(uint8_t dev_addr);
    void handle_device_gone(usb_device_handle_t dev_hdl);

    // Interface freigeben und Geraet schliessen -- in genau dieser Reihenfolge und mit
    // geprueften Rueckgaben. Die Abfolge stand dreimal wortgleich im Code
    // (handle_device_gone(), der Fehlerpfad von handle_new_device(), teardown_usb_host());
    // die Erholungsstufe 2 waere die vierte Kopie geworden. Genau diese Sorte Dopplung
    // hat in handle_new_device() das fehlende usb_host_interface_release() so lange
    // verdeckt.
    //
    // Erwartet device_mutex_ als gehalten -- sie schuetzt device_.dev_hdl gegen die
    // Transferpfade, die sich das Handle unter derselben Sperre kopieren.
    // release_interface == false ist fuer den Fall, dass der Claim gar nicht stand.
    esp_err_t release_and_close_device_locked(bool release_interface = true);

    // Die am Bus enumerierten Geraete auflisten und handle_new_device() uebergeben.
    // Zweite Haelfte der Erholungsstufe 2 und zugleich das, was beim Start einmal
    // laeuft.
    //
    // Erwartet, dass device_mutex_ NICHT gehalten wird: handle_new_device() nimmt sie
    // selbst, und sie ist nicht rekursiv (esp-idf pthread.c:650 legt fuer
    // PTHREAD_MUTEX_NORMAL xSemaphoreCreateMutex() an; ein zweites Nehmen aus demselben
    // Task blockiert mit portMAX_DELAY endgueltig).
    esp_err_t open_enumerated_devices();

    // Arbeitet einen Auftrag aus request_device_reopen() ab. Gehoert ausschliesslich in
    // den usb_client_task und dort zwischen zwei usb_host_client_handle_events():
    // usb_host_interface_release(), usb_host_device_close() und usb_host_device_open()
    // nehmen alle mux_lock mit portMAX_DELAY, und der Release legt bei noch nicht
    // abgearbeiteten Endpunkt-Ereignissen zusaetzlich vTaskDelay(10) ein
    // (usb_host.c:1490-1494).
    void service_reopen_request();

    // Frischt device_count_cached_ auf. Gehoert ausschliesslich in den usb_client_task:
    // usb_host_lib_info() nimmt mux_lock mit portMAX_DELAY, und diese Sperre wird an
    // anderer Stelle ueber einen unbegrenzten Wartepunkt gehalten (siehe
    // device_count_cached_). Auf dem Loop-Task waere das ein Griff nach dem
    // Task-Watchdog; hier ist es hoechstens eine Verzoegerung ohne Folgen.
    void refresh_device_count();

    // Ein Schritt der Zustandsmaschine des Port-Power-Zyklus (Erholungsstufe 3).
    // Gehoert ausschliesslich in den usb_lib_task und dort unmittelbar hinter die
    // Rueckkehr aus usb_host_lib_handle_events(): dort ist die Ereignisschleife gerade
    // geleert, event_pending also mit hoher Wahrscheinlichkeit 0, und nur dann fuehrt
    // hcd_port_command() das Kommando ueberhaupt aus (hcd_dwc.c:1457). Andernfalls
    // liefert es ESP_ERR_INVALID_STATE, und hub_root_stop() haelt das fuer unmoeglich:
    // assert(ret == ESP_OK) (hub.c:666), auf diesem Build scharf.
    //
    // Die Funktion kehrt in jeder Phase sofort zurueck; gewartet wird ueber die
    // Ereignisschleife, nie mit vTaskDelay.
    void service_port_power_cycle();

    // Schritt 3: Vorbedingung pruefen und den Port stromlos schalten. Getrennt, weil
    // genau hier die beiden Panik-Pfade entschieden werden.
    void begin_port_power_cycle();

    // Zyklus beenden und die Zustandsmaschine auf Anfang stellen. Der eine Ausgang --
    // ein zweiter waere der, den beim naechsten Umbau jemand vergisst.
    void finish_port_power_cycle(PortPowerResult result, const char *grund);

    esp_err_t setup_usb_host();
    esp_err_t teardown_usb_host();

    // Den USB-Client anmelden. Hiess frueher find_and_open_device() und rief am Ende
    // selbst open_enumerated_devices() -- das war eine Selbstverklemmung: initialize()
    // haelt device_mutex_ ueber den ganzen Aufruf, und open_enumerated_devices() geht
    // ueber handle_new_device(), das dieselbe nicht-rekursive Sperre erneut nimmt. Steht
    // beim Start schon ein Geraet enumeriert bereit, blockiert der Loop-Task dort
    // endgueltig -- mit Watchdog-Panik als Folge. Der Name sagt jetzt, was die Funktion
    // tut; das Oeffnen ruft initialize() selbst, ausserhalb des Sperrabschnitts.
    //
    // Erwartet device_mutex_ als gehalten: sie schreibt device_.client_hdl. Mehr nicht --
    // die Anlauf-Wartezeit danach steht in initialize(), ausserhalb der Sperre.
    esp_err_t register_usb_client();
    esp_err_t claim_interface();
    esp_err_t find_endpoints();
    
    void set_last_error(const std::string& error);
    void set_connection_reason(const std::string& reason);
    esp_err_t submit_control_transfer(uint8_t bmRequestType, uint8_t bRequest,
                                    uint16_t wValue, uint16_t wIndex,
                                    uint8_t* data, size_t data_len,
                                    uint32_t timeout_ms);
};

} // namespace ups_hid
} // namespace esphome

#endif // USE_ESP32