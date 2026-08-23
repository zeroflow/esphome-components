#pragma once

#include "esp_err.h"
#include <string>
#include <vector>
#include <cstdint>
#include <memory>

namespace esphome {
namespace ups_hid {

/**
 * Abstract USB Transport Interface
 * 
 * Provides a clean abstraction over USB communication, allowing for
 * different implementations (ESP32 hardware, simulation, etc.)
 * 
 * Design Pattern: Strategy Pattern for transport selection
 */
// Ergebnis eines Auftrags "Geraet schliessen und neu oeffnen" (Erholungsstufe 2).
//
// Der Auftrag wird vom Loop-Task gestellt und von dem Task abgearbeitet, dem die
// USB-Aufrufe gehoeren; das Ergebnis holt der Loop-Task hier wieder ab. Ein
// Endzustand bleibt stehen, bis der naechste Auftrag gestellt wird -- Stufe 3 liest
// daran ab, ob Stufe 2 an ihrer Vorbedingung gescheitert ist und uebersprungen
// werden muss.
enum class ReopenResult : uint8_t {
    IDLE = 0,          // seit dem Systemstart wurde kein Auftrag gestellt
    PENDING,           // Auftrag angenommen, noch nicht abgearbeitet
    SUCCESS,           // Geraet ist wieder offen, Interface beansprucht
    FAILED,            // Durchlauf beendet, aber keine benutzbare Verbindung
    BLOCKED_INFLIGHT,  // Frist abgelaufen, ohne dass inflight_control() auf 0 fiel
    UNSUPPORTED,       // dieser Transport kennt die Stufe nicht
};

class IUsbTransport {
public:
    virtual ~IUsbTransport() = default;
    
    // Transport lifecycle
    virtual esp_err_t initialize() = 0;
    virtual esp_err_t deinitialize() = 0;
    
    // Device management
    virtual bool is_connected() const = 0;
    virtual uint16_t get_vendor_id() const = 0;
    virtual uint16_t get_product_id() const = 0;
    
    // HID communication
    virtual esp_err_t hid_get_report(uint8_t report_type, uint8_t report_id, 
                                   uint8_t* data, size_t* data_len, 
                                   uint32_t timeout_ms = 1000) = 0;
    
    virtual esp_err_t hid_set_report(uint8_t report_type, uint8_t report_id,
                                   const uint8_t* data, size_t data_len,
                                   uint32_t timeout_ms = 1000) = 0;
    
    // String descriptors
    virtual esp_err_t get_string_descriptor(uint8_t string_index, 
                                          std::string& result) = 0;
    
    // Error information
    virtual std::string get_last_error() const = 0;

    // Grund des aktuellen Verbindungszustands im Klartext (z. B. "Connected",
    // "No device on bus", "HID interface claim failed"). Anders als
    // get_last_error() ist das auch dann gesetzt, wenn gar keine Verbindung
    // zustande kam, und beschreibt genau den Zweig, der dazu gefuehrt hat.
    virtual std::string get_connection_reason() const = 0;

    // Anzahl der Geraete, die der USB-Host-Stack derzeit fuehrt; -1, wenn sie
    // nicht zu ermitteln ist. Das ist Messung M8 und die Unterscheidung, die im
    // letzten Ausfall gefehlt hat: meldet is_connected() false, waehrend der
    // Stack weiter ein Geraet fuehrt (1), sitzt der Fehler oberhalb des Stacks
    // und die billige Erholungsstufe genuegt. Bei 0 ist das Geraet auch fuer den
    // Stack weg, dann hilft nur der Port-Zyklus.
    virtual int device_count() const = 0;

    // Anzahl der beim Host-Stack eingereihten, noch nicht abgeschlossenen
    // Control-Transfers. Vorbedingung jeder Erholungsstufe, die am Geraet oder am
    // Port ruettelt: ein usb_host_device_close() mit eingereihtem EP0-Transfer
    // laeuft sicher in assert(num_ctrl_xfers_inflight == 0) (usbh.c:1058).
    // Steht hier in der Schnittstelle und nicht nur in Esp32UsbTransport, weil der
    // Ausloeser der Erholung in der Komponente sitzt und die nur die Schnittstelle
    // kennt.
    virtual int inflight_control() const = 0;

    // Erholungsstufe 2, angestossen aus dem Loop-Task: Interface freigeben, Geraet
    // schliessen, Geraeteliste fuellen, Geraet neu oeffnen. Der Aufruf setzt nur eine
    // Auftragsflagge und kehrt sofort zurueck -- die USB-Aufrufe selbst nehmen
    // mux_lock mit portMAX_DELAY und gehoeren deshalb nicht auf den Loop-Task, der am
    // Task-Watchdog (5 s, PANIC=y) haengt.
    //
    // true heisst "Auftrag angenommen", nicht "gelungen". false heisst, dass dieser
    // Transport die Stufe nicht kennt oder schon einen Auftrag abarbeitet.
    virtual bool request_device_reopen() = 0;

    // Ergebnis des zuletzt gestellten Auftrags. PENDING, solange er laeuft.
    virtual ReopenResult reopen_result() const = 0;

    // Einen Auftrag aufgeben, den niemand mehr abarbeitet. Ohne diesen Weg bliebe
    // reopen_result() fuer immer PENDING: jeder weitere Auftrag wuerde abgelehnt, und
    // die naechste Stufe bekaeme nie das Signal, dass diese hier fertig ist. Jeder
    // Merker, der gesetzt wird, braucht einen Pfad, der ihn wieder loescht -- auch
    // wenn alles schiefgeht.
    //
    // Arbeitet der zustaendige Task gerade wirklich an dem Auftrag, bleibt der Aufruf
    // wirkungslos: sein Ergebnis ist naeher an der Wahrheit als jede Vermutung von
    // aussen, und es kommt ohnehin.
    virtual void abandon_device_reopen() = 0;
};

// Forward declaration - implementation in usb_transport_factory.h
class UsbTransportFactory;

} // namespace ups_hid
} // namespace esphome