# UPS HID Component for ESPHome

A ESPHome component for monitoring UPS devices via USB connection on ESP32-S3. Direct USB HID communication with support for APC, CyberPower, and generic HID UPS devices.

## Features

- 🔋 **Real-time UPS monitoring**: Battery level, voltages, load, runtime, status
- 🧪 **UPS self-test control**: Battery tests (quick/deep), panel tests, with real-time result monitoring
- 🔊 **Beeper control**: Enable/disable/mute/test UPS audible alarms via HID write operations
- ⏱️ **Delay configuration**: ESP-local setpoints for shutdown/start/reboot delay (see `shutdown_return:` below for the Eaton power-cycle path that actually writes them to the UPS)
- 🌈 **Visual status indicator**: RGB LED with customizable status colors
- 🏠 **Home Assistant integration**: Automatic entity discovery via ESPHome API
- 🔌 **Multi-protocol support**: APC HID, CyberPower HID, Generic HID
- 🎯 **Auto-detection**: Intelligent protocol detection based on USB vendor IDs
- 🔧 **Robust USB handling**: ESP-IDF v5.4 compatible with 3-tier reconnection recovery
- 🧪 **Simulation mode**: Test integration without physical UPS device

## Quick Start

### Hardware Requirements

- **ESP32-S3-DevKitC-1 v1.1** with USB OTG support
- **UPS device** with USB monitoring port
- **USB cable** (UPS to ESP32-S3)

### Minimal Configuration

```yaml
# Quick start example - see configs/README.md for complete modular configurations
external_components:
  - source: github://bullshit/esphome-components
    components: [ ups_hid ]  # Add more components as needed

# Use modular configuration packages for maintainable setup
packages:
  base_ups: !include configs/base_ups.yaml           # Hardware, network, LED
  essential: !include configs/essential_sensors.yaml  # Core 7 sensors
  
# Optional: Add more features
# controls: !include configs/ups_controls.yaml        # Beeper/test buttons  
# extended: !include configs/extended_sensors.yaml    # 17+ additional sensors
# device: !include configs/device_types/apc_backups_es.yaml  # Device-specific optimizations
```

> **📦 For complete configuration options, examples, and device-specific setups, see [`configs/README.md`](../../configs/README.md)**

## Hardware Setup

### ESP32-S3 USB OTG Connection

```
UPS USB Port (Type-B)  ←→  USB Cable  ←→  ESP32-S3 USB OTG Port
```

### LED Status Indicators (Optional RGB LED on GPIO48)

- 🟢 **Green Breathing**: UPS online, normal operation
- 🟠 **Orange Fade**: UPS running on battery power  
- 🟡 **Yellow Double-Blink**: Battery charging
- 🔴 **Red Strobe**: Critical conditions - low battery, fault, overload
- 🔵 **Blue Fade**: System offline/unknown

## Supported UPS Devices

### Tested Compatible Models

| Vendor | Models | Protocol | Vendor ID | Beeper Control |
|--------|--------|----------|-----------|----------------|
| **APC** | Back-UPS ES Series, Smart-UPS | APC HID | 0x051D | ✅ Confirmed |
| **CyberPower** | CP1500EPFCLCD, CP1000PFCLCD | CyberPower HID | 0x0764 | ✅ Confirmed |
| **Tripp Lite** | SMART1500LCDT, UPS series | Generic HID | 0x09AE | ⚠️ Limited |
| **Eaton/MGE** | Ellipse, Evolution series | Generic HID | 0x06DA | ⚠️ Limited |
| **Belkin** | Older USB UPS models | Generic HID | 0x050D | ⚠️ Limited |

**Beeper Control Legend:**
- ✅ **Confirmed**: Full beeper control tested and working (enable/disable/mute/test)
- ⚠️ **Limited**: Basic support via generic HID (device-dependent functionality)

### Protocol Compatibility Matrix

| Protocol | Communication | Auto-Detection | Read Features | Write Features |
|----------|---------------|----------------|---------------|----------------|
| **APC HID** | USB HID reports | ✅ | Battery, voltage, status | ✅ Beeper control |
| **CyberPower HID** | Vendor-specific HID | ✅ | Extended sensors, config | ✅ Beeper control |
| **Generic HID** | Standard HID-PDC | ✅ | Basic monitoring | ⚠️ Limited writes |

## Configuration Reference

### Sensor Overview

| Sensor Package | Count | Description |
|----------------|-------|-------------|
| **Essential Monitoring** | 7 sensors | Basic UPS monitoring (battery, voltage, load, status) |
| **Extended Features** | 17+ sensors | Advanced metrics (timers, thresholds, device info) |
| **Status Indicators** | 6 binary sensors | Online, battery, fault, charging states |
| **Device Controls** | 10 buttons | Beeper control, battery/panel testing |
| **Configuration** | 3 number entities | ESP-local delay setpoints (shutdown/start/reboot, see `shutdown_return:` below) |

### Component Configuration

```yaml
ups_hid:
  id: ups_monitor                # Required component ID
  update_interval: 30s           # Polling interval (5s-60s)
  protocol: auto                 # Protocol: auto, apc, cyberpower, generic
  simulation_mode: false         # Testing without UPS hardware
  stage4_auto_reboot: false      # Stufe 4 der Erholung: selbstbegrenzter Neustart
```

#### `stage4_auto_reboot` — selbstbegrenzter Neustart (Standard: `false`)

Schaltet die letzte, eingriffsstaerkste Stufe der Erholungsleiter frei: einen
`App.safe_reboot()` des ESP32, ausschliesslich fuer diese Stufe.

Die Stufen 1 (Protokoll neu erkennen, 60 s Sperrfrist, hoechstens zwei Anlaeufe) und 2
(Geraet schliessen und neu oeffnen, 90 s Sperrfrist, hoechstens zwei Anlaeufe) laufen
unabhaengig von diesem Schalter und sind immer aktiv (`RECOVERY_POLICY` in `ups_hid.h`).

**Stufe 3** ist seit der Entkopplung (edb5a03) **kein YAML-Schluessel mehr**, sondern der
Compile-Zeit-Guard `UPS_HID_ENABLE_PORT_POWER_CYCLE` in `ups_hid.h` (aktuell `1`, gesetzt
in 1da7663) — kein YAML-Feld und kein `cg.add_define()` kann ihn setzen. Sie schaltet den
USB-Root-Port ab und wieder ein und wirkt damit **am ESP32-Ende, nicht an der USV**: das
Loeschen von `HPRT.prtpwr` laesst den eigenen Host-Controller das Geraet als weg ansehen,
der Stack raeumt darauf den festsitzenden EP0-Transfer weg (`EPn_HALT_FLUSH → EP0_FLUSH →
EP0_DEQUEUE → EP0_CLEAR`, siehe `docs/hid-robustheit/pruefung-stufe3-stackwirkung.md` im
Projekt-Repo `zeroflow/eaton-ellipse-eco-hid`). Einen echten VBUS-Abfall am Root-Port gibt
es auf dieser Hardware **nicht**: Messung M1 ist durchgefuehrt und durchgefallen, VBUS
bleibt konstant bei 4,8 V. Restrisiko F4 bleibt offen: ob die USV nach dem
Wiedereinschalten sauber zurueckkommt, ist aus den lokalen Quellen fuer diese Hardware
nicht entscheidbar; der Fehlausgang ist aber belegt harmlos (Timeout → Antrag bei Stufe 4,
kein eigener Neustart).

**Stufe 4** haengt allein an `stage4_auto_reboot` und ist von Stufe 3 unabhaengig. Sie
laeuft an bei:
- erschoepfter Stufe 2 (zwei Anlaeufe zu je 90 s, rund 3-4 min ohne Lesezyklus),
- einem Antrag von Stufe 3 ueber `stage3_reboot_request()` — nur moeglich, wenn der Guard
  oben gesetzt ist,
- oder 30 min ohne einen erfolgreichen Lesezyklus (`STAGE4_TRIGGER_MS`/
  `STAGE4_TRIGGER_INTERVALS`, unabhaengig von Stufe 2 und 3).

Der Standard bleibt trotzdem `false`: es ist der eingriffsstaerkste Schritt der ganzen
Leiter, bewusst pro Installation einzuschalten und nicht stillschweigend Voreinstellung.

#### Die Selbstbegrenzung der Stufe 4

Ein automatischer Neustart loescht den RAM — und damit jede Buchfuehrung, die ihn
begrenzen soll. Die Sperrfristen und `max_attempts` der Stufen ueberleben ihn nicht.
Ohne eine Begrenzung, die ihn ueberlebt, waere ein fortbestehender Ausfall eine
**Bootschleife mit rund drei Minuten Periode**.

Stufe 4 fuehrt ihr Budget deshalb im NVS (ueber ESPHomes Preferences, dieselbe Ablage wie
`globals` mit `restore_value: true`):

| Grenze | Wert | Zurueckgesetzt von |
|---|---|---|
| Neustarts je Ausfall | 2 | einem erfolgreichen Lesezyklus |
| Abstand zwischen zwei Neustarts | 10 min | — |
| Neustarts je 24 h | 3 | dem Ablauf des Fensters |

Zwei sind das Minimum, kein Kompromiss: der dokumentierte Vorfall wurde erst vom
**zweiten** Neustart behoben. Drei in Folge sind eine Bootschleife.

Gerechnet wird in aufsummierter Laufzeit statt in Wanduhrzeit — die Komponente hat keine
Zeitquelle, und nach einem Neustart faengt `millis()` bei 0 an. Die tatsaechlich
verstrichene Zeit ist damit immer **groesser** als die gemessene (die Bootdauer fehlt),
der Fehler geht also ausschliesslich in die sichere Richtung.

Das 24-h-Fenster wird bei **jedem Poll** neu berechnet — auch im gesunden Betrieb, nicht
erst im Ausfall — und ueberlebt jeden geordneten Neustart (OTA, Neustart-Knopf): der Hook
`on_safe_shutdown()` schreibt die aufgelaufene Fensterzeit vor `App.safe_reboot()` ins
NVS. Ungeordnete Neustarts (Stromausfall, Reset-Taster, eine Watchdog-Panik) gehen daran
vorbei und verwerfen die Fensterlaufzeit — die Reichweite des Hooks, keine Nachlaessigkeit.

**Zwei Sperren stehen vor dem Neustart:**

- **Ein echtes `LB` darf nicht verlorengehen.** Meldet die USV gerade Low Battery, laeuft
  auf dem angeschlossenen Rechner wahrscheinlich schon ein Shutdown; ein Neustart der
  Bruecke nimmt ihm den NUT-Server weg, und `upsmon` faehrt auf einen Verbindungsverlust
  hin gerade *nicht* herunter. Massgeblich ist dabei die **Alterspruefung**, nicht der
  blosse Statuswert: nach einem Abriss stehen die letzten guten Werte weiter in
  `ups_data_`, und daraus ein `LB` zu lesen hiesse, auf einem Zustand zu sperren, den es
  womoeglich seit Stunden nicht mehr gibt.
- **Das Budget.** Ist es erschoepft, geht die Komponente in den Zustand „aufgegeben" und
  versucht nichts mehr. Ab dort hilft nur ein Eingriff von Hand.

**Beweissicherung.** Vor dem Neustart geht der vollstaendige Zustand dreifach hinaus: ins
Log (am ausfuehrlichsten, ueberlebt den Neustart nicht), ins NVS (ueberlebt ihn sicher und
wird nach dem Boot wieder veroeffentlicht) und in die Entities, deren Historie in Home
Assistant ihn behaelt. Der Ausfall vom 2026-08-23 war nur aus einem Boot-Log zu
rekonstruieren, das nach dem Neustart weg war — genau das soll nicht wieder passieren.

#### `shutdown_return:` — gesteuerter Power-Cycle bei Low Battery (nur Eaton, Phase 6)

```yaml
ups_hid:
  id: ups_monitor
  shutdown_return:
    auto_trigger: false    # Automatik ein/aus, Vorgabe (CONF_AUTO_TRIGGER default=False, D-06/D-08)
    trigger_on_boot: true  # Liegt die Bedingung schon beim Boot an, dennoch ausloesen (Vorgabe an, D-07)
```

**Schutz vor Fehlausloesung** (seit der Fehlausloesung vom 2026-10-21: ein einzelner fremder
Statusrahmen der USV fuehrte zu einem Power-Cycle bei anliegendem Netz). Drei Schichten:

1. *Antwortpruefung* (`hid_antwort.h`, im Eaton-Protokoll): jeder GET_REPORT-Rahmen muss in
   Byte 0 die angefragte Report-ID tragen und so lang sein wie die fuer (Typ, ID) gelernte
   Laenge. Umgelernt wird erst nach drei gleichen Abweichungen in Folge. Ein verworfener Rahmen
   wird mit Hexdump geloggt (`Antwort verworfen`) und faellt fuer diesen Zyklus aus — ist es
   0x01, bleiben die letzten guten Daten stehen.
2. *Entprellung*: die Automatik loest erst aus, wenn "auf Batterie UND LB" in **zwei**
   aufeinanderfolgenden gueltigen Lesezyklen anliegt (auch beim Boot). Kostet eine echte
   Ausloesung ein Poll-Intervall.
3. *Plausibilitaet*: eine wahre Bedingung wird nicht gewertet, wenn der Statusrahmen sich selbst
   oder den uebrigen Reports desselben Zyklus widerspricht — Charging ohne ACPresent,
   BelowRemainingCapacityLimit bei Ladung mehr als 5 Punkte ueber der Grenze, Overload bei unter
   50 % Last. Logzeile `unplausibel, nicht gewertet`.

Nur Protokolle mit echtem Countdown-Readback ohne Vorgabe-Ersatz unterstuetzen
`shutdown_return`/`cancel`, die Automatik und die neuen Diagnose-Entities darunter
(`supports_shutdown_return()`, P-03) — heute ausschliesslich **Eaton**. Bei APC/CyberPower/
Generic bleiben Button, Automatik und diese Entities wirkungslos bzw. unveroeffentlicht.

**Button-Plattform** (`power_action`, neu neben `beeper_action`/`test_action`):

```yaml
button:
  - platform: ups_hid
    ups_hid_id: ups_monitor
    power_action: shutdown_return   # schreibt DelayBeforeStartup (0x0A), danach DelayBeforeShutdown (0x09)
    name: "Shutdown Return"
  - platform: ups_hid
    ups_hid_id: ups_monitor
    power_action: cancel            # schreibt -1 auf 0x09 und 0x0A (Abbruch)
    name: "Shutdown Return Cancel"
```

`shutdown_return` schreibt in fester Reihenfolge zuerst DelayBeforeStartup (0x0A), dann
DelayBeforeShutdown (0x09) — erst mit dem zweiten Schreibzugriff beginnt der Countdown in der
USV. `cancel` schreibt -1 (kein Countdown) auf beide Reports, 0x09 zuerst.

**Number-Plattform, Semantik seit dieser Aenderung (D-01/D-02):** die Typen `shutdown`, `start`
und `reboot` sind **ESP-lokale Sollwerte** (`restore_value: true`, eigener `initial_value`),
geklemmt auf `0..600` Sekunden. Sie schreiben **nicht mehr direkt in die USV** — nur der
`shutdown_return`-Button (bzw. die Automatik) liest sie im Moment des Auslösens und schreibt sie
dann. Vorher war jede Aenderung ein scharfer, unmittelbarer Schreibzugriff auf die USV.

**Sensor-Plattform, Semantik der Delay-Werte:** `ups_delay_shutdown`/`ups_delay_start` zeigen den
**Rohwert-Readback** aus der USV (Sekunden bis zum Ablauf, `-1` = kein Countdown), keine
Vorgabe-Ersetzung mehr. Neu: `shutdown_return_runtime` (RunTimeToEmpty im Moment des letzten
`shutdown_return`-Aufrufs, R7/R8).

**Binary-Sensor-Plattform, neu:** `shutdown_return_warning` (R8 — Shutdown Delay war beim letzten
Aufruf `>=` RunTimeToEmpty, Countdown wurde trotzdem gesetzt) und `output_on` (D-14 — der
tatsaechliche Ausgangszustand aus Output Voltage, weil `online` nichts ueber den Ausgang selbst
sagt).

**Text-Sensor-Plattform, neu:** `shutdown_return_source` (Ausloeser des letzten Schreibzugriffs:
`auto`/`boot`/`manuell`/`abbruch`, `keiner` seit dem Start) und `shutdown_return_result`
(Ergebnis mit gesendeten Werten und Readback, auch bei Ablehnung mit Grund).

Details und Betriebsdokumentation: `docs/shutdown-return.md` im Eltern-Repo.

#### Beobachtbarkeit der Erholung

| Entity | Typ | Was sie sagt |
|---|---|---|
| `usb_state` | `text_sensor` | Grund des USB-Zustands im Klartext, dazu `conn= proto= rd= det= cyc= rec=<Stufe>/<1>/<2>/<3>/<Neustarts>`. Ein `!` heisst „ein Control-Transfer haengt dauerhaft", ein `?` heisst „Stufe 4 hat aufgegeben" |
| `last_recovery` | `text_sensor` | Der Zustand unmittelbar vor dem letzten automatischen Neustart. Kommt aus dem NVS und ueberlebt ihn |
| `last_recovery_reason` | `text_sensor` | Kurze, stabile Marke desselben Fehlergrunds fuer HA-Automatisierungen: `transport_disconnected`, `no_transport`, `time_budget`, `client_task_stuck`, `lib_task_stuck` oder `none`. `last_recovery` traegt den vollen Freitext, dieser Wortlaut aendert sich nicht mehr |
| `usb_recovery_given_up` | `binary_sensor` | Stufe 4 wollte neu starten und durfte nicht — die Leiter ist zu Ende. Der richtige Ort fuer eine Benachrichtigung |
| `usb_recovery_cycles` | `sensor` | Wie oft Stufe 3 den Root-Port abgeschaltet und wieder eingeschaltet hat — die Wirkung liegt im ESP32-Host-Stack (siehe oben), nicht in einem VBUS-Abfall |
| `usb_recovery_reboots` | `sensor` | Wie oft sich die Bruecke selbst neu gestartet hat. Der einzige Zaehler der Komponente aus dem NVS — ein Zaehler im RAM koennte genau dieses Ereignis nicht zaehlen |
| `recovery_errors_stage1` | `sensor` | Anlaeufe der Stufe 1 (Protokoll neu erkennen) seit dem Boot, `total_increasing` |
| `recovery_errors_stage2` | `sensor` | Anlaeufe der Stufe 2 (Geraet schliessen und neu oeffnen), `total_increasing` |
| `recovery_errors_stage3` | `sensor` | Anlaeufe der Stufe 3 (Root-Port-Zyklus), `total_increasing` — zaehlt auch einen *erfolgreichen* Zyklus mit, nicht nur einen Fehlschlag |
| `recovery_errors_stage4` | `sensor` | Anlaeufe der Stufe 4 (Neustart), `total_increasing` |
| `reboot_window_remaining` | `sensor` | Sekunden bis zum Ablauf des 24-h-Neustart-Fensters. Faellt bei jedem Poll, springt beim Fensterablauf zurueck auf 86400 s — deshalb `measurement`, nicht `total_increasing` |
| `seconds_since_last_read` | `sensor` | Alter des letzten erfolgreichen Lesezyklus. Die Zeitachse, auf der sich alles andere auf ein Ereignis beziehen laesst |
| `usb_devices` | `sensor` | Fuehrt der Host-Stack das Geraet noch? (Messung M8). Erhoben wird der Wert im `usb_client_task`, der Loop-Task liest nur einen zwischengespeicherten Stand — `usb_host_lib_info()` nimmt `mux_lock` mit `portMAX_DELAY`, und diese Sperre wird andernorts ueber einen unbegrenzten Wartepunkt gehalten. Unbekannt (`NAN`) heisst deshalb auch: der `usb_client_task` frischt nicht mehr auf |
| `free_heap_internal` | `sensor` | Stufen von rund 300 B je versuchtem Report belegen haengende Transfers (Messung M6) |
| `battery_charge_low_setting` | `sensor` | Gegenprobe zu `battery_charge_low`: derselbe Schwellenwert, gelesen aus Report 0x22 statt 0x08 |
| `battery_charge_low_delta` | `sensor` | Differenz `battery_charge_low_setting` minus `battery_charge_low` in Prozentpunkten — kein `device_class`, eine Differenz ist kein Ladezustand |

Bleibt der Lesezyklus aus, veralten die Nutzdaten-Entities: `sensor`-Werte gehen auf
`NAN`, `text_sensor`-Werte auf die Marke `veraltet`, `binary_sensor` bleibt an seinem
letzten Wert stehen (die Klasse kennt keinen unbekannten Zustand). Die Diagnose-Entities
aus dieser Tabelle sind davon ausgenommen und werden unbedingt weiter veroeffentlicht —
sie sollen gerade im Ausfall sichtbar bleiben.

### Platform Types

**Sensor Platform**: `battery_level`, `input_voltage`, `output_voltage`, `load_percent`, `runtime`, `frequency` + extended sensors + `seconds_since_last_read`, `usb_devices`, `free_heap_internal`, `usb_recovery_cycles`, `usb_recovery_reboots`, `recovery_errors_stage1`, `recovery_errors_stage2`, `recovery_errors_stage3`, `recovery_errors_stage4`, `reboot_window_remaining`, `battery_charge_low_setting`, `battery_charge_low_delta`, `shutdown_return_runtime` (Diagnose)

**Binary Sensor Platform**: `online`, `on_battery`, `low_battery`, `charging`, `fault`, `overload`, `output_on` + `usb_recovery_given_up`, `shutdown_return_warning` (Diagnose)

**Text Sensor Platform**: `manufacturer`, `model`, `status`, `protocol`, `serial_number`, `firmware_version` + `usb_state`, `last_recovery`, `last_recovery_reason`, `shutdown_return_source`, `shutdown_return_result` (Diagnose)

**Button Platform**: Beeper control (`enable`, `disable`, `mute`, `test`) + UPS testing (`battery_quick`, `battery_deep`, `ups_test`) + power-cycle control (`power_action: shutdown_return | cancel`, Eaton only, see `shutdown_return:` below)

**Number Platform**: ESP-local delay setpoints (`shutdown`, `start`, `reboot`) — do not write to the UPS directly, see `shutdown_return:` below

> **📦 Complete configuration examples with all platforms are available in [`configs/README.md`](../../configs/README.md)**

## Advanced Configuration

### Protocol Selection

You can now manually select which UPS protocol to use instead of relying on auto-detection:

```yaml
ups_hid:
  protocol: auto                 # Default: automatic selection based on USB vendor ID
  # protocol: apc                # Force APC HID protocol
  # protocol: cyberpower         # Force CyberPower HID protocol  
  # protocol: generic            # Force Generic HID protocol
```

**Protocol Options:**

- **`auto`** (default): Automatically select protocol based on USB vendor ID
  - APC devices (0x051D): Uses APC HID Protocol
  - CyberPower (0x0764): Uses CyberPower HID Protocol
  - Unknown devices: Falls back to Generic HID Protocol

- **`apc`**: Force APC HID Protocol
  - Use for APC devices: Back-UPS ES, Smart-UPS series
  - Comprehensive sensor support with 20+ HID reports
  - Battery and beeper testing (device-dependent)

- **`cyberpower`**: Force CyberPower HID Protocol
  - Use for CyberPower CP series devices
  - Enhanced sensor support with 12+ additional sensors
  - Runtime scaling and advanced thresholds

- **`generic`**: Force Generic HID Protocol
  - Universal fallback for unknown UPS brands
  - Basic 5-sensor support with intelligent detection
  - Limited beeper/testing functionality

**When to use manual selection:**
- Testing different protocols on the same device
- Troubleshooting protocol detection issues
- Using non-standard USB vendor/product IDs
- Forcing generic protocol for maximum compatibility

### Performance Tuning

```yaml
ups_hid:
  id: ups_monitor
  update_interval: 10s           # Faster polling (minimum 5s recommended)
  protocol_timeout: 5s           # Faster timeout for responsive networks
  
# Individual sensor update intervals are controlled by the component
```

### Simulation Mode

For testing without physical UPS:

```yaml
ups_hid:
  id: ups_monitor
  simulation_mode: true          # Enables realistic simulated data
  update_interval: 5s            # Faster updates to see simulation changes
  
logger:
  level: DEBUG                   # See simulation data changes
```

## Troubleshooting

### Common Issues

#### 1. No UPS devices found
- Verify USB cable connection (UPS ↔ ESP32-S3)
- Ensure UPS is powered on and USB monitoring enabled
- Try different USB cable

#### 2. Protocol detection failed
- Check if your UPS model is supported (see device compatibility table)
- Enable debug logging: `logger: level: DEBUG`
- Try manual protocol: `protocol: generic`
- Check how many protocols were actually linked into the firmware. On the
  first detection attempt the factory logs:

  ```
  [I][ups_hid.factory]: Protocol registry: 2 vendor-specific, 1 fallback
  ```

  If that reports `0 vendor-specific, 0 fallback`, no protocol
  implementation is present in the binary and no device can ever be
  detected — the symptom is `Trying 0 fallback protocols` followed by
  `No suitable protocol found`. See *Adding New Protocols* in
  `CONTRIBUTING.md` for why a protocol can be compiled but not linked.

#### 3. USB communication errors
- Increase timeout: `protocol_timeout: 15s`
- Restart ESP32-S3 device
- Verify stable power supply

#### 4. Beeper control not working
- Verify UPS model supports write operations (check compatibility table)
- Test during actual power outage for mute functionality
- Some UPS models have hardware beeper disable switches

### Debug Logging

```yaml
logger:
  level: DEBUG
  logs:
    ups_hid: DEBUG
    ups_hid.apc: DEBUG
    ups_hid.cyberpower: DEBUG
```

**Normal Operation**: Protocol detection < 500ms, consistent update intervals
**USB Disconnection**: System automatically recovers, sensors show "unavailable" until reconnected  
**Rate Limiting**: Normal protection behavior, waits 5s between retry attempts


## FAQ

**Q: Can I monitor multiple UPS devices?**  
A: Each ESP32-S3 supports one UPS via USB OTG. Use multiple ESP32-S3 devices for multiple UPS units.

**Q: Does this work with network-attached UPS devices?**  
A: No, this component requires direct USB connection. For network UPS monitoring, use different ESPHome components.

**Q: Can I use other ESP32 variants?**  
A: Only ESP32-S3 supports USB OTG required for direct UPS communication.

**Q: Why doesn't the beeper test make sound?**  
A: UPS beepers only sound during actual alarms. Test button verifies write operations work correctly.

**Q: Do beeper settings persist after restart?**  
A: Yes, beeper settings are stored in UPS NVRAM and persist across reboots.

## Development

Use `simulation_mode: true` for testing without UPS hardware. For custom protocols, inherit from `UpsProtocolBase` and implement required methods.
