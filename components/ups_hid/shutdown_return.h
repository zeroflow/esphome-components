#pragma once

#include <cmath>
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
// P-06: hoechstens drei Schreibversuche je Ereignis, bevor die Automatik
// aufgibt (T-06-36). Ein SET_REPORT-Fehler setzt keinen Countdown -- R3
// meint den gesetzten Countdown, nicht den blossen Versuch.
static constexpr uint8_t MAX_VERSUCHE = 3;
// Entprellung (Fehlausloesung 2026-10-21, .planning/debug/shutdown-return-fehlausloesung.md):
// so viele aufeinanderfolgende gueltige Beobachtungen mit wahrer Bedingung braucht ein
// Ausloeser -- zwei unabhaengige Lesezyklen statt eines einzelnen Rahmens. Kostet eine
// echte Ausloesung ein Poll-Intervall (~10 s); an LB bleiben Minuten Restlaufzeit, und
// der Shutdown Delay selbst ist 60 s.
static constexpr uint8_t BESTAETIGUNGEN = 2;
// Plausibilitaet (shutdown_return_widerspruch()): um so viele Prozentpunkte darf die
// Ladung ueber der Abschaltgrenze liegen, bevor ein gesetztes
// BelowRemainingCapacityLimit als Widerspruch gilt. Deckt den zeitlichen Versatz der
// Reports 0x01/0x06 innerhalb eines Zyklus ab; am Geraet kam LB bei 85 % gegen 85 %.
static constexpr float LB_SPIELRAUM_PROZENT = 5.0f;
// Plausibilitaet: unterhalb dieser gemessenen Last gilt ein gesetztes Overload-Bit als
// Widerspruch. Ueberlast heisst Last ueber Nennleistung; 50 % ist bewusst grosszuegig.
static constexpr float OVERLOAD_MIN_LAST_PROZENT = 50.0f;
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

// Eine einzelne Beobachtung fuer ShutdownReturnFlanke::bewerte() (06-03,
// D-06/D-08). frisch/countdown_bekannt kommen aus ups_data_fresh() bzw. der
// Gueltigkeitsmarke des 0x09-Readbacks (delay_shutdown_valid) -- ohne beide
// ist die Beobachtung fuer die Flanke wertlos (P-02). countdown_shutdown_s
// ist der Rohwert-Readback von 0x09 (KEIN_COUNTDOWN = -1, kein Countdown).
//
// plausibel kommt aus shutdown_return_widerspruch() (nullptr == plausibel). Es ist ein
// Veto nur gegen eine WAHRE Bedingung: eine unplausible wahre Beobachtung zaehlt wie
// eine veraltete -- weder wahr noch falsch. Eine falsche Bedingung braucht keine
// Plausibilitaet, sie darf immer scharf schalten.
struct ShutdownReturnBeobachtung {
  bool frisch{false};
  bool countdown_bekannt{false};
  bool auf_batterie{false};
  bool low_battery{false};
  int32_t countdown_shutdown_s{shutdown_return_vorgaben::KEIN_COUNTDOWN};
  bool plausibel{true};
};

// Zeugen fuer shutdown_return_widerspruch(): die Rohbits des Statusreports und die
// Messwerte der uebrigen Reports desselben Lesezyklus. NAN heisst "in diesem Zyklus
// nicht gelesen" -- dann entfaellt die Pruefung, die ihn braucht.
struct ShutdownReturnZeugen {
  bool status_bits_gelesen{false};
  bool ac_present{false};
  bool charging{false};
  bool below_remaining_capacity_limit{false};
  bool overload{false};
  float ladung_prozent{NAN};       // RemainingCapacity (Eaton 0x06)
  float ladegrenze_prozent{NAN};   // RemainingCapacityLimit (Eaton 0x08)
  float last_prozent{NAN};         // PercentLoad (Eaton 0x07)
};

// Sucht Widersprueche, die ein echter Rahmen nicht enthalten kann. nullptr = keiner
// gefunden; sonst eine kurze Begruendung fuer Log und Diagnose. Nur Widersprueche, die
// physikalisch oder per HID-PDC-Definition ausgeschlossen sind -- bewusst KEINE Schwelle
// auf RunTimeToEmpty (echte Ausloesungen am Geraet kamen bei 2550 s und 2700 s) und KEINE
// Pruefung von ShutdownImminent (darf die USV unabhaengig von der Ladung setzen).
//
// Der Rahmen vom 2026-10-21 (raw 0xE6, Ladung 100 %, Grenze 20 %, Last 8 %) verletzt
// alle drei Pruefungen.
inline const char *shutdown_return_widerspruch(const ShutdownReturnZeugen &z) {
  if (!z.status_bits_gelesen) {
    return nullptr;
  }
  // Das Ladegeraet laeuft am Netz. Am Geraet belegt: im Batteriebetrieb meldet es "OB"
  // ohne "CHRG" (docs/shutdown-return-geraetetests.md, T3).
  if (z.charging && !z.ac_present) {
    return "Charging-Bit ohne ACPresent";
  }
  // HID PDC: BelowRemainingCapacityLimit heisst RemainingCapacity < RemainingCapacityLimit.
  if (z.below_remaining_capacity_limit && !std::isnan(z.ladung_prozent) && !std::isnan(z.ladegrenze_prozent) &&
      z.ladung_prozent > z.ladegrenze_prozent + shutdown_return_vorgaben::LB_SPIELRAUM_PROZENT) {
    return "BelowRemainingCapacityLimit bei Ladung ueber der Grenze";
  }
  if (z.overload && !std::isnan(z.last_prozent) && z.last_prozent < shutdown_return_vorgaben::OVERLOAD_MIN_LAST_PROZENT) {
    return "Overload-Bit bei niedriger Last";
  }
  return nullptr;
}

// Reine Zustandsmaschine fuer die shutdown_return-Automatik (R2-R4). Kennt
// weder ESPHome noch die USV -- bewerte() bekommt jede Beobachtung von
// aussen (UpsHidComponent::evaluate_shutdown_return_trigger_()) und liefert
// hoechstens einen Ausloeser pro Aufruf zurueck. Kein NVS-Merker (D-05/P-08):
// der Readback von 0x09 (countdown_shutdown_s) ist die einzige Quelle der
// Wahrheit fuer "Countdown laeuft", scharf_/ausstehend_/versuche_ leben nur
// im RAM und sind nach einem ESP-Neustart wieder UNBEKANNT -- der Boot-Fall
// (D-07) ist genau deshalb ein Sonderfall der ersten Beobachtung, kein
// eigener Zustand.
class ShutdownReturnFlanke {
 public:
  // D-07: abschaltbar per YAML (trigger_on_boot). Default true.
  void set_trigger_on_boot(bool aktiv) { trigger_on_boot_ = aktiv; }
  bool trigger_on_boot() const { return trigger_on_boot_; }

  // Wertet genau eine frische oder veraltete Beobachtung aus und liefert
  // hoechstens einen Ausloeser. Reihenfolge der Regeln ist verbindlich
  // (06-03-PLAN.md Aufgabe 1) -- sie ist keine Optimierung, sondern die
  // Spezifikation selbst.
  ShutdownReturnAusloeser bewerte(const ShutdownReturnBeobachtung &b) {
    // 1: ein Schreibzugriff ist unterwegs (defer()) -- bis melde_ergebnis()
    // zurueckmeldet, wird nichts Neues ausgeloest.
    if (ausstehend_) {
      return ShutdownReturnAusloeser::KEINER;
    }

    // 2: veraltete Daten oder ein unbekannter Readback sind weder "wahr"
    // noch "falsch" (D-06). Zustand bleibt unangetastet.
    if (!b.frisch || !b.countdown_bekannt) {
      return ShutdownReturnAusloeser::KEINER;
    }

    const bool bedingung = b.auf_batterie && b.low_battery;
    const bool laeuft = b.countdown_shutdown_s != shutdown_return_vorgaben::KEIN_COUNTDOWN;

    // 3: Plausibilitaet -- Veto nur gegen eine wahre Bedingung. Eine unplausible
    // wahre Beobachtung zaehlt wie eine veraltete (Regel 2): weder wahr noch
    // falsch, auch die Entprellung bleibt stehen. Ein Fehlveto kann damit
    // hoechstens verzoegern, nie scharf oder unscharf schalten.
    if (bedingung && !b.plausibel) {
      return ShutdownReturnAusloeser::KEINER;
    }

    // 3a: Entprellung. Jede gueltige wahre Beobachtung zaehlt hoch, jede gueltige
    // falsche setzt zurueck; Regel 2/3 lassen den Zaehler stehen. bestaetigt erst
    // ab BESTAETIGUNGEN in Folge -- ein einzelner Rahmen loest nie aus.
    if (bedingung) {
      if (wahr_in_folge_ < UINT8_MAX) {
        wahr_in_folge_++;
      }
    } else {
      wahr_in_folge_ = 0;
    }
    const bool bestaetigt = bedingung && wahr_in_folge_ >= shutdown_return_vorgaben::BESTAETIGUNGEN;

    // 4: erste gueltige Beobachtung seit dem Start (bzw. seit der letzten
    // Neuinitialisierung) -- der Boot-Fall (D-07). Eine wahre, aber noch nicht
    // bestaetigte Bedingung laesst den Stand UNBEKANNT: erst die Bestaetigung
    // (oder eine falsche Beobachtung) legt ihn fest.
    //
    // Ein laufender Countdown braucht keine Bestaetigung: geschrieben wird dann
    // ohnehin nichts (D-05), und der Stand muss sofort WAHR werden -- sonst loeste
    // nach einem manuellen Abbruch (0x09 wieder -1) die naechste wahre
    // Beobachtung doch noch aus, entgegen der Betriebsregel "Abbruch heisst
    // Abbruch" (docs/shutdown-return-geraetetests.md, T3).
    if (stand_ == Stand::UNBEKANNT) {
      if (!bedingung) {
        stand_ = Stand::FALSCH;
        return ShutdownReturnAusloeser::KEINER;
      }
      if (!bestaetigt && !laeuft) {
        return ShutdownReturnAusloeser::KEINER;
      }
      stand_ = Stand::WAHR;
      if (laeuft || !trigger_on_boot_) {
        // Ein Countdown laeuft bereits (D-05), oder der Boot-Ausloeser ist
        // abgeschaltet (R4-Abweichung, D-07): nicht scharf, bis die
        // Bedingung einmal frisch falsch war.
        scharf_ = false;
        return ShutdownReturnAusloeser::KEINER;
      }
      ausstehend_ = true;
      versuche_ = 1;
      letzter_ausloeser_ = ShutdownReturnAusloeser::BOOT;
      return ShutdownReturnAusloeser::BOOT;
    }

    // 5: ab hier gab es schon eine gueltige Beobachtung -- vorher haelt den
    // Zustand VOR dieser Aktualisierung fest, fuer die Flankenerkennung in
    // Regel 10. stand_ ist der entprellte Zustand: WAHR erst mit Bestaetigung
    // oder bei laufendem Countdown (siehe Regel 4), eine unbestaetigte wahre
    // Beobachtung ohne Countdown laesst ihn, wie er war.
    const Stand vorher = stand_;
    if (!bedingung) {
      stand_ = Stand::FALSCH;
    } else if (bestaetigt || laeuft) {
      stand_ = Stand::WAHR;
    }

    // 6: Bedingung frisch falsch und kein Countdown -- neu scharf (D-08).
    if (!bedingung && !laeuft) {
      scharf_ = true;
      versuche_ = 0;
      wiederholung_offen_ = false;
      return ShutdownReturnAusloeser::KEINER;
    }

    // 7: Bedingung falsch (aber ein Countdown laeuft noch) -- nicht neu
    // scharf, kein Ausloeser.
    if (!bedingung) {
      return ShutdownReturnAusloeser::KEINER;
    }

    // 8: ein Countdown laeuft bereits -- nichts schreiben (D-05), egal ob
    // Flanke oder nicht.
    if (laeuft) {
      wiederholung_offen_ = false;
      return ShutdownReturnAusloeser::KEINER;
    }

    // 9: nicht scharf (bereits ausgeloest, noch nicht neu scharf geworden).
    if (!scharf_) {
      return ShutdownReturnAusloeser::KEINER;
    }

    // 9a: Bedingung wahr, aber noch nicht bestaetigt (Regel 3a) -- warten.
    if (!bestaetigt) {
      return ShutdownReturnAusloeser::KEINER;
    }

    // 10: steigende Flanke, oder ein vorheriger Schreibversuch ist
    // fehlgeschlagen und darf erneut versucht werden (P-06, Aufgabe 2).
    if (vorher == Stand::FALSCH || wiederholung_offen_) {
      ausstehend_ = true;
      versuche_++;
      if (vorher == Stand::FALSCH) {
        letzter_ausloeser_ = ShutdownReturnAusloeser::AUTO;
      }
      wiederholung_offen_ = false;
      return letzter_ausloeser_;
    }

    // 11: kein Sonderfall zutreffend.
    return ShutdownReturnAusloeser::KEINER;
  }

  // Rueckmeldung des Aufrufers nach dem Schreibzugriff aus Regel 4/10.
  // geschrieben == true: das Ereignis ist erledigt, nicht mehr scharf, bis
  // Regel 6 neu scharf schaltet. geschrieben == false (P-06): ein
  // SET_REPORT-Fehler setzt keinen Countdown -- solange versuche_ unter
  // MAX_VERSUCHE bleibt, merkt wiederholung_offen_ vor, dass die naechste
  // frische Beobachtung erneut versuchen darf (Regel 10); danach ist das
  // Ereignis aufgegeben (kein stiller Dauerversuch, T-06-36) und wird erst
  // durch Regel 6 (Bedingung frisch falsch und kein Countdown) neu scharf.
  void melde_ergebnis(bool geschrieben) {
    ausstehend_ = false;
    if (geschrieben) {
      scharf_ = false;
      wiederholung_offen_ = false;
      return;
    }
    if (versuche_ < shutdown_return_vorgaben::MAX_VERSUCHE) {
      wiederholung_offen_ = true;
    } else {
      scharf_ = false;
      wiederholung_offen_ = false;
    }
  }

  bool scharf() const { return scharf_; }
  bool ausstehend() const { return ausstehend_; }
  uint8_t versuche() const { return versuche_; }
  // Gueltige wahre Beobachtungen in Folge (Regel 3a), fuer die Logzeile des Aufrufers.
  uint8_t wahr_in_folge() const { return wahr_in_folge_; }

 private:
  enum class Stand : uint8_t { UNBEKANNT, FALSCH, WAHR };

  Stand stand_{Stand::UNBEKANNT};
  bool scharf_{true};
  bool ausstehend_{false};
  bool wiederholung_offen_{false};
  uint8_t versuche_{0};
  uint8_t wahr_in_folge_{0};
  bool trigger_on_boot_{true};
  ShutdownReturnAusloeser letzter_ausloeser_{ShutdownReturnAusloeser::KEINER};
};

// R8/D-04: Ist der geschriebene Shutdown-Wert (0x09, Sekunden) groesser oder
// gleich RunTimeToEmpty (Minuten -- Pitfall 1 aus 06-RESEARCH.md: die Einheiten
// unterscheiden sich, ein direkter Vergleich waere falsch), reicht die
// Batterie womoeglich nicht bis zur Abschaltung. Nur eine Warnung: der
// Countdown wird trotzdem gesetzt. NAN (RunTimeToEmpty unbekannt) warnt nie
// -- ohne Referenzwert ist keine Aussage moeglich.
inline bool shutdown_return_r8_warnung(int32_t wert_0x09, float runtime_minutes) {
  if (std::isnan(runtime_minutes)) {
    return false;
  }
  return static_cast<float>(wert_0x09) >= runtime_minutes * 60.0f;
}

}  // namespace ups_hid
}  // namespace esphome
