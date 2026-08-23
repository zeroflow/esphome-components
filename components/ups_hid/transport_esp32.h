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

private:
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
    
    esp_err_t setup_usb_host();
    esp_err_t teardown_usb_host();
    esp_err_t find_and_open_device();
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