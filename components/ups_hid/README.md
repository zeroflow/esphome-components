# UPS HID Component for ESPHome

A ESPHome component for monitoring UPS devices via USB connection on ESP32-S3. Direct USB HID communication with support for APC, CyberPower, and generic HID UPS devices.

## Features

- 🔋 **Real-time UPS monitoring**: Battery level, voltages, load, runtime, status
- 🧪 **UPS self-test control**: Battery tests (quick/deep), panel tests, with real-time result monitoring
- 🔊 **Beeper control**: Enable/disable/mute/test UPS audible alarms via HID write operations
- ⏱️ **Delay configuration**: Configure UPS shutdown, start, and reboot delays via USB HID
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
| **Configuration** | 3 number entities | UPS delay settings (shutdown/start/reboot) |

### Component Configuration

```yaml
ups_hid:
  id: ups_monitor                # Required component ID
  update_interval: 30s           # Polling interval (5s-60s)
  protocol: auto                 # Protocol: auto, apc, cyberpower, generic
  simulation_mode: false         # Testing without UPS hardware
  usb_recovery: false            # Stufen 3 und 4 der Erholung (Port-Zyklus, Neustart)
```

#### `usb_recovery` — Port-Zyklus und automatischer Neustart (Standard: `false`)

Schaltet die beiden tiefsten Stufen der Erholungsleiter frei.

**Stufe 3** schaltet den USB-Root-Port ab und wieder ein — die Software-Entsprechung des
Umsteckens und der **einzige oeffentliche Weg**, einen dauerhaft eingereihten
EP0-Transfer wieder loszuwerden: `usb_host_endpoint_halt()`, `_flush()` und `_clear()`
lehnen Endpunktadresse 0 ausdruecklich ab (`usbh.c:197-207`).

**Stufe 4** ist der letzte Ausweg: ein `App.safe_reboot()` des ESP32. Sie laeuft an, wenn
Stufe 3 den Bus nicht zurueckgebracht hat, wenn Stufe 3 im Transport festsitzt und nicht
mehr beauftragbar ist, oder nach 30 min ohne einen erfolgreichen Lesezyklus. Sie haengt am
selben Schalter, und das ist keine Bequemlichkeit: ihr Hauptausloeser ist der Fehlausgang
der Stufe 3, und ihr Mittel ist der eingriffsstaerkste der ganzen Leiter.

Die Stufen 1 (Protokoll neu erkennen) und 2 (Geraet schliessen und neu oeffnen) laufen
unabhaengig von diesem Schalter und sind immer aktiv.

**Warum der Standard `false` ist.** Die Messungen **M1 bis M3** aus
`docs/hid-robustheit.md`, Abschnitt 8, sind noch nicht gemacht:

| # | Frage | Was sie entscheidet |
|---|---|---|
| M1 | Feuert der Disconnect beim Abschalten auf dieser Hardware ueberhaupt? | Bleibt er aus, traegt die Massnahme nicht |
| M2 | Kommt das Geraet nach dem Einschalten zurueck? | Wirksamkeit der Stufe |
| M3 | Faellt VBUS wirklich nicht? | Ob die Geraeteseite mit zurueckgesetzt wird |

Dass `DISCONNINT` beim Loeschen von `PRTPWR` feuert, belegt kein Datenblatt, sondern nur
ein Kommentar von Espressif (`hcd_dwc.c:1233`). Und ohne `otg_io_conf` ist `PRTPWR` ein
reines Registerbit ohne Ausgang (`usb_phy.c:129-131`) — VBUS faellt nicht, die Massnahme
bildet nur die **Host-Haelfte** des Umsteckens nach.

Faellt der Zyklus auf der eigenen Hardware durch, laeuft er ins Leere — und ein
Erholungszyklus, der ins Leere laeuft, ist schlimmer als keiner: sein Fehlausgang ist ein
Neustart. **Erst messen, dann einschalten.**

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

#### Beobachtbarkeit der Erholung

| Entity | Typ | Was sie sagt |
|---|---|---|
| `usb_state` | `text_sensor` | Grund des USB-Zustands im Klartext, dazu `conn= proto= rd= det= cyc= rec=<Stufe>/<1>/<2>/<3>/<Neustarts>`. Ein `!` heisst „ein Control-Transfer haengt dauerhaft", ein `?` heisst „Stufe 4 hat aufgegeben" |
| `last_recovery` | `text_sensor` | Der Zustand unmittelbar vor dem letzten automatischen Neustart. Kommt aus dem NVS und ueberlebt ihn |
| `usb_recovery_given_up` | `binary_sensor` | Stufe 4 wollte neu starten und durfte nicht — die Leiter ist zu Ende. Der richtige Ort fuer eine Benachrichtigung |
| `usb_recovery_cycles` | `sensor` | Wie oft Stufe 3 den Root-Port stromlos geschaltet hat |
| `usb_recovery_reboots` | `sensor` | Wie oft sich die Bruecke selbst neu gestartet hat. Der einzige Zaehler der Komponente aus dem NVS — ein Zaehler im RAM koennte genau dieses Ereignis nicht zaehlen |
| `seconds_since_last_read` | `sensor` | Alter des letzten erfolgreichen Lesezyklus. Die Zeitachse, auf der sich alles andere auf ein Ereignis beziehen laesst |
| `usb_devices` | `sensor` | Fuehrt der Host-Stack das Geraet noch? (Messung M8). Erhoben wird der Wert im `usb_client_task`, der Loop-Task liest nur einen zwischengespeicherten Stand — `usb_host_lib_info()` nimmt `mux_lock` mit `portMAX_DELAY`, und diese Sperre wird andernorts ueber einen unbegrenzten Wartepunkt gehalten. Unbekannt (`NAN`) heisst deshalb auch: der `usb_client_task` frischt nicht mehr auf |
| `free_heap_internal` | `sensor` | Stufen von rund 300 B je versuchtem Report belegen haengende Transfers (Messung M6) |

### Platform Types

**Sensor Platform**: `battery_level`, `input_voltage`, `output_voltage`, `load_percent`, `runtime`, `frequency` + extended sensors + `seconds_since_last_read`, `usb_devices`, `free_heap_internal`, `usb_recovery_cycles`, `usb_recovery_reboots` (Diagnose)

**Binary Sensor Platform**: `online`, `on_battery`, `low_battery`, `charging`, `fault`, `overload` + `usb_recovery_given_up` (Diagnose)

**Text Sensor Platform**: `manufacturer`, `model`, `status`, `protocol`, `serial_number`, `firmware_version` + `usb_state`, `last_recovery` (Diagnose)

**Button Platform**: Beeper control (`enable`, `disable`, `mute`, `test`) + UPS testing (`battery_quick`, `battery_deep`, `ups_test`)

**Number Platform**: Delay configuration (`shutdown`, `start`, `reboot`)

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
