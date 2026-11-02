#pragma once

#include <cstddef>
#include <cstdint>

// Reine, geraetefreie Pruefung einer GET_REPORT-Antwort, bevor ein Parser sie zu sehen
// bekommt. Absichtlich frei von ESPHome-Abhaengigkeiten und jeglichem Logging -- wie
// shutdown_return.h laeuft diese Datei im Host-Test (tests/hid_antwort_host_test.cpp)
// und wird von tests/static_init_no_logging_test.sh mitgeprueft. Geloggt wird beim
// Aufrufer (EatonProtocol::read_hid_report()).
//
// Anlass: Fehlausloesung von shutdown_return am 2026-10-21 23:13:05
// (.planning/debug/shutdown-return-fehlausloesung.md). Nach einem haengenden
// Control-Transfer auf Report 0x12 beantwortete die USV die naechste Anfrage nach 0x01
// einmalig mit einem fremden 6-Byte-Rahmen (sonst immer 4 Byte). Uebernommen wurde er
// ungeprueft, und aus Byte 1 = 0xE6 wurde "auf Batterie, LB, Overload, Shutdown
// Imminent". Der Host-Stack ist dafuer nicht verantwortlich -- jeder URB hat seinen
// eigenen Puffer, die Byte-Anzahl stammt aus der Datenphase eben dieser Anfrage. Den
// fremden Rahmen hat das Geraet selbst geschickt; abstellen laesst sich das hier nicht,
// nur erkennen.
//
// Zwei Pruefungen, beide rein strukturell:
//
// 1. Byte 0 muss die angefragte Report-ID sein. Ein Geraet mit Report-IDs stellt sie
//    jeder GET_REPORT-Antwort voran (HID 1.11, 7.2.1); alle Parser dieser Komponente
//    setzen das ohnehin voraus und lesen ab data[1].
//
// 2. Die Laenge muss die fuer (Typ, ID) gelernte sein. Ein HID-Report hat laut
//    Deskriptor eine feste Groesse, und angefragt wird immer mit wLength 64 -- die
//    Antwort ist also bei jedem Abruf gleich lang. Belegt am Geraet: ueber ~1.900
//    Lesezyklen in drei Mitschnitten hat jede (Typ, ID) genau eine Laenge, einzige
//    Ausnahme ist der eine fremde Rahmen. Die Laenge wird gelernt statt vorgegeben,
//    damit die Pruefung ohne Modelltabelle auch fuer andere Eaton-Geraete gilt.
//
// Umlernen: Weicht die Laenge UMLERNEN_NACH-mal in Folge auf denselben neuen Wert ab,
// gilt der neue Wert. Ohne das saesse ein Report fuer immer fest, wenn ausgerechnet
// sein erster Rahmen der fremde war -- fuer 0x09 hiesse das "Countdown nie bekannt",
// und die shutdown_return-Automatik waere stillschweigend abgeschaltet. Ein dazwischen
// passender Rahmen setzt die Zaehlung zurueck, abwechselnde Laengen lernen also nie um.
// Ein Rahmen mit fremder ID zaehlt weder fuer noch gegen das Umlernen: er sagt ueber
// die Laenge des angefragten Reports nichts aus.

namespace esphome {
namespace ups_hid {

enum class HidAntwortBefund : uint8_t {
  GUELTIG = 0,        // ID passt, Laenge wie gelernt
  GELERNT,            // ID passt, erste Antwort dieser (Typ, ID) -- Laenge gemerkt
  UMGELERNT,          // ID passt, neue Laenge zum UMLERNEN_NACH-ten Mal in Folge -- uebernommen
  LEER,               // keine Daten
  FREMDE_ID,          // Byte 0 ist nicht die angefragte Report-ID
  LAENGE_ABWEICHEND,  // ID passt, Laenge weicht von der gelernten ab
};

// true: der Rahmen darf an den Parser.
inline bool hid_antwort_angenommen(HidAntwortBefund befund) {
  return befund == HidAntwortBefund::GUELTIG || befund == HidAntwortBefund::GELERNT ||
         befund == HidAntwortBefund::UMGELERNT;
}

// Kurze, stabile Marke je Befund fuer die Logzeile des Aufrufers.
inline const char *hid_antwort_befund_marke(HidAntwortBefund befund) {
  switch (befund) {
    case HidAntwortBefund::GUELTIG:
      return "gueltig";
    case HidAntwortBefund::GELERNT:
      return "gelernt";
    case HidAntwortBefund::UMGELERNT:
      return "umgelernt";
    case HidAntwortBefund::LEER:
      return "leer";
    case HidAntwortBefund::FREMDE_ID:
      return "fremde Report-ID";
    case HidAntwortBefund::LAENGE_ABWEICHEND:
    default:
      return "Laenge abweichend";
  }
}

namespace hid_antwort_vorgaben {
static constexpr uint8_t UMLERNEN_NACH = 3;
// Report-Typ wie in wValue von GET_REPORT (HID 1.11, 7.2.1); identisch mit
// HID_REPORT_TYPE_FEATURE aus constants_hid.h, hier nur wiederholt, damit der
// Host-Test ohne ESPHome-Header auskommt.
static constexpr uint8_t TYP_FEATURE = 0x03;
}  // namespace hid_antwort_vorgaben

class HidAntwortPruefung {
 public:
  // Prueft eine Antwort auf GET_REPORT(typ, report_id) und lernt dabei die Laenge.
  // Input- und Feature-Report derselben ID werden getrennt gefuehrt: der Deskriptor
  // darf sie verschieden lang deklarieren.
  HidAntwortBefund pruefe(uint8_t typ, uint8_t report_id, const uint8_t *daten, size_t laenge) {
    if (daten == nullptr || laenge == 0) {
      return HidAntwortBefund::LEER;
    }
    if (daten[0] != report_id) {
      return HidAntwortBefund::FREMDE_ID;
    }
    if (laenge > 0xFF) {
      // Kann bei 64-Byte-Puffern nicht vorkommen; gelernt wird so etwas nicht.
      return HidAntwortBefund::LAENGE_ABWEICHEND;
    }
    const uint8_t l = static_cast<uint8_t>(laenge);
    Eintrag &e = eintrag_(typ, report_id);

    if (e.gelernt == 0) {
      e.gelernt = l;
      e.kandidat = 0;
      e.folge = 0;
      return HidAntwortBefund::GELERNT;
    }
    if (e.gelernt == l) {
      e.kandidat = 0;
      e.folge = 0;
      return HidAntwortBefund::GUELTIG;
    }

    if (e.kandidat == l) {
      e.folge++;
    } else {
      e.kandidat = l;
      e.folge = 1;
    }
    if (e.folge >= hid_antwort_vorgaben::UMLERNEN_NACH) {
      e.gelernt = l;
      e.kandidat = 0;
      e.folge = 0;
      return HidAntwortBefund::UMGELERNT;
    }
    return HidAntwortBefund::LAENGE_ABWEICHEND;
  }

  // 0 = fuer diese (Typ, ID) noch nichts gelernt.
  uint8_t gelernte_laenge(uint8_t typ, uint8_t report_id) const {
    return tabelle_[index_(typ)][report_id].gelernt;
  }

 private:
  struct Eintrag {
    uint8_t gelernt{0};
    uint8_t kandidat{0};
    uint8_t folge{0};
  };

  static uint8_t index_(uint8_t typ) { return typ == hid_antwort_vorgaben::TYP_FEATURE ? 1 : 0; }
  Eintrag &eintrag_(uint8_t typ, uint8_t report_id) { return tabelle_[index_(typ)][report_id]; }

  // [0] = Input (und jeder andere Typ), [1] = Feature; je 256 IDs x 3 Byte.
  Eintrag tabelle_[2][256]{};
};

}  // namespace ups_hid
}  // namespace esphome
