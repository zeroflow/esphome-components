#pragma once

#include <cstdint>

// Reine, geraetefreie Logik fuer shutdown.return (R1/R6/E-01, siehe
// 06-UNTERSUCHUNGSBERICHT.md). Absichtlich frei von ESPHome-Abhaengigkeiten und
// jeglichem Logging -- diese Datei laeuft im Host-Test
// (tests/shutdown_return_host_test.cpp) ausserhalb eines ESP32-Builds und wird
// von tests/static_init_no_logging_test.sh mitgeprueft: ein ESP_LOG* hier waere
// vor App.setup() erreichbar, sobald ein Aufrufer sie aus einer statischen
// Initialisierung heraus benutzt.

namespace esphome {
namespace ups_hid {

// Ausloeser eines shutdown_return-Vorgangs, fuer Log- und Diagnosezwecke
// (R7/06-06). KEINER ist der Ruhezustand, kein Vorgang laeuft/lief.
enum class ShutdownReturnAusloeser : uint8_t {
  KEINER = 0,
  AUTO,
  BOOT,
  MANUELL,
  ABBRUCH,
};

// Kurze, stabile Marke je Ausloeser -- wie recovery_failure_reason_token() in
// constants_ups.h wird sie Teil der HA-Historie und darf spaeter nicht mehr
// umbenannt werden.
inline const char *shutdown_return_ausloeser_marke(ShutdownReturnAusloeser ausloeser) {
  switch (ausloeser) {
    case ShutdownReturnAusloeser::AUTO:
      return "auto";
    case ShutdownReturnAusloeser::BOOT:
      return "boot";
    case ShutdownReturnAusloeser::MANUELL:
      return "manuell";
    case ShutdownReturnAusloeser::ABBRUCH:
      return "abbruch";
    case ShutdownReturnAusloeser::KEINER:
    default:
      return "keiner";
  }
}

// Vorgaben fuer die shutdown_return-Formel. VARIANTE dokumentiert, welche der
// drei in 06-UNTERSUCHUNGSBERICHT.md (Entscheidung E-01) beschriebenen
// Varianten diese Datei implementiert -- aktuell "pause" (Anwenderentscheidung
// 2026-09-16, 06-CONTEXT.md D-19): Start Delay ist die Pause nach dem
// Abschalten, DelayBeforeStartup (0x0A) traegt die Summe aus Shutdown Delay und
// Start Delay. Eine Fehlkonfiguration "Start kleiner als Shutdown" ist dadurch
// strukturell ausgeschlossen.
namespace shutdown_return_vorgaben {
static constexpr const char *VARIANTE = "pause";
static constexpr int32_t SHUTDOWN_DELAY_SEC = 60;  // R8
static constexpr int32_t START_DELAY_SEC = 30;     // D-01, Variante "pause"
static constexpr int32_t MAX_DELAY_SEC = 600;       // Bereich von set_shutdown_delay()/set_start_delay()
static constexpr int32_t KEIN_COUNTDOWN = -1;
}  // namespace shutdown_return_vorgaben

// Ergebnis der shutdown_return-Berechnung: die beiden zu schreibenden
// Report-Werte, oder eine Ablehnung/Warnung als Freitext (nullptr = kein
// Befund). ablehnung != nullptr heisst: nichts schreiben, wert_0x09/wert_0x0a
// sind fuer den Aufrufer nicht verwertbar.
struct ShutdownReturnWerte {
  int32_t wert_0x09{0};
  int32_t wert_0x0a{0};
  const char *ablehnung{nullptr};
  const char *warnung{nullptr};
};

// Berechnet die beiden shutdown_return-Report-Werte aus den ESP-lokalen
// Sollwerten (Numbers "Shutdown Delay"/"Start Delay"). Reihenfolge des
// Schreibens (0x0A vor 0x09, R1) ist nicht Teil dieser Funktion -- sie liegt
// im Aufrufer (UpsHidComponent::shutdown_return()).
//
// NUT-Referenz (drivers/mge-hid.c, drivers/usbhid-ups.c instcmd()):
// shutdown.return schreibt zuerst ondelay (DelayBeforeStartup, 0x0A), dann
// offdelay (DelayBeforeShutdown, 0x09). Die usbhid-ups-Manpage warnt bei
// ondelay < offdelay ("must be greater than offdelay") -- Variante "pause"
// schliesst das strukturell aus, weil 0x0A immer die Summe traegt.
inline ShutdownReturnWerte shutdown_return_berechne(int32_t shutdown_delay_s, int32_t start_delay_s) {
  ShutdownReturnWerte werte{};
  werte.wert_0x09 = shutdown_delay_s;

  if (shutdown_delay_s < 0 || start_delay_s < 0 || shutdown_delay_s > shutdown_return_vorgaben::MAX_DELAY_SEC) {
    werte.ablehnung = "Sollwert ausserhalb 0..600 s";
    werte.wert_0x0a = shutdown_delay_s + start_delay_s;
    return werte;
  }

  werte.wert_0x0a = shutdown_delay_s + start_delay_s;
  if (werte.wert_0x0a > shutdown_return_vorgaben::MAX_DELAY_SEC) {
    werte.ablehnung = "Shutdown Delay + Start Delay ueber 600 s";
  }
  return werte;
}

}  // namespace ups_hid
}  // namespace esphome
