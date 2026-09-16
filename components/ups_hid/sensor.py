import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import sensor
from esphome.const import (
    CONF_ACCURACY_DECIMALS,
    CONF_DEVICE_CLASS,
    CONF_TYPE,
    CONF_UNIT_OF_MEASUREMENT,
    DEVICE_CLASS_BATTERY,
    DEVICE_CLASS_VOLTAGE,
    DEVICE_CLASS_POWER_FACTOR,
    DEVICE_CLASS_DURATION,
    DEVICE_CLASS_POWER,
    DEVICE_CLASS_EMPTY,
    UNIT_PERCENT,
    UNIT_VOLT,
    UNIT_MINUTE,
    UNIT_HERTZ,
    UNIT_WATT,
    UNIT_SECOND,
    UNIT_BYTES,
    CONF_STATE_CLASS,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL_INCREASING,
)


from . import (
    ups_hid_ns,
    UpsHidComponent,
    CONF_UPS_HID_ID,
    apply_type_defaults,
    validate_type_defaults,
)

DEPENDENCIES = ["ups_hid"]

UpsHidSensor = ups_hid_ns.class_("UpsHidSensor", sensor.Sensor, cg.Component)

SENSOR_TYPES = {
    "battery_level": {
        "unit": UNIT_PERCENT,
        "device_class": DEVICE_CLASS_BATTERY,
        "accuracy_decimals": 0,
    },
    "input_voltage": {
        "unit": UNIT_VOLT,
        "device_class": DEVICE_CLASS_VOLTAGE,
        "accuracy_decimals": 1,
    },
    "output_voltage": {
        "unit": UNIT_VOLT,
        "device_class": DEVICE_CLASS_VOLTAGE,
        "accuracy_decimals": 1,
    },
    "output_voltage_nominal": {
        "unit": UNIT_VOLT,
        "device_class": DEVICE_CLASS_VOLTAGE,
        "accuracy_decimals": 0,
    },
    "load_percent": {
        "unit": UNIT_PERCENT,
        "device_class": DEVICE_CLASS_POWER_FACTOR,
        "accuracy_decimals": 0,
    },
    "runtime": {
        "unit": UNIT_MINUTE,
        "device_class": DEVICE_CLASS_DURATION,
        "accuracy_decimals": 0,
    },
    "frequency": {
        "unit": UNIT_HERTZ,
        "accuracy_decimals": 1,
    },
    "battery_voltage": {
        "unit": UNIT_VOLT,
        "device_class": DEVICE_CLASS_VOLTAGE,
        "accuracy_decimals": 1,
    },
    "battery_voltage_nominal": {
        "unit": UNIT_VOLT,
        "device_class": DEVICE_CLASS_VOLTAGE,
        "accuracy_decimals": 0,
    },
    "input_voltage_nominal": {
        "unit": UNIT_VOLT,
        "device_class": DEVICE_CLASS_VOLTAGE,
        "accuracy_decimals": 0,
    },
    "input_transfer_low": {
        "unit": UNIT_VOLT,
        "device_class": DEVICE_CLASS_VOLTAGE,
        "accuracy_decimals": 0,
    },
    "input_transfer_high": {
        "unit": UNIT_VOLT,
        "device_class": DEVICE_CLASS_VOLTAGE,
        "accuracy_decimals": 0,
    },
    "ups_realpower_nominal": {
        "unit": UNIT_WATT,
        "device_class": DEVICE_CLASS_POWER,
        "accuracy_decimals": 0,
    },
    "ups_delay_shutdown": {
        "unit": UNIT_SECOND,
        "device_class": DEVICE_CLASS_DURATION,
        "accuracy_decimals": 0,
    },
    "ups_delay_start": {
        "unit": UNIT_SECOND,
        "device_class": DEVICE_CLASS_DURATION,
        "accuracy_decimals": 0,
    },
    "ups_delay_reboot": {
        "unit": UNIT_SECOND,
        "device_class": DEVICE_CLASS_DURATION,
        "accuracy_decimals": 0,
    },
    # Additional missing sensor types from NUT analysis
    "battery_charge_low": {
        "unit": UNIT_PERCENT,
        "device_class": DEVICE_CLASS_BATTERY,
        "accuracy_decimals": 0,
    },
    # Gegenprobe zu battery_charge_low, Report 0x22 statt 0x08 (D-05 aus
    # 02-CONTEXT.md). Rohwert, identisches Schema wie das Vorbild.
    "battery_charge_low_setting": {
        "unit": UNIT_PERCENT,
        "device_class": DEVICE_CLASS_BATTERY,
        "accuracy_decimals": 0,
    },
    # Differenz beider Register (0x22 minus 0x08) in Prozentpunkten. Kein
    # device_class: eine Differenz ist kein Ladezustand, und DEVICE_CLASS_BATTERY
    # erwartet in Home Assistant einen Wert zwischen 0 und 100.
    "battery_charge_low_delta": {
        "unit": UNIT_PERCENT,
        "state_class": STATE_CLASS_MEASUREMENT,
        "accuracy_decimals": 0,
    },
    "battery_charge_warning": {
        "unit": UNIT_PERCENT,
        "device_class": DEVICE_CLASS_BATTERY,
        "accuracy_decimals": 0,
    },
    "battery_runtime_low": {
        "unit": UNIT_MINUTE,
        "device_class": DEVICE_CLASS_DURATION,
        "accuracy_decimals": 0,
    },
    "ups_timer_reboot": {
        "unit": UNIT_SECOND,
        "device_class": DEVICE_CLASS_DURATION,
        "accuracy_decimals": 0,
    },
    "ups_timer_shutdown": {
        "unit": UNIT_SECOND,
        "device_class": DEVICE_CLASS_DURATION,
        "accuracy_decimals": 0,
    },
    "ups_timer_start": {
        "unit": UNIT_SECOND,
        "device_class": DEVICE_CLASS_DURATION,
        "accuracy_decimals": 0,
    },
    # ==== Diagnose der USB-Strecke ====
    # Diese drei kommen nicht aus einem Report, sondern bei jedem update() direkt
    # aus dem Laufzeitzustand -- auch dann, wenn gar nichts mehr gelesen werden kann.
    # Sie sind die Messinstrumente aus docs/hid-robustheit.md, Abschnitt 7.
    #
    # Alter des letzten erfolgreichen Lesezyklus. Kein Saegezahn: der Wert wird am
    # Anfang von update() und damit *vor* dem Lesen veroeffentlicht, im Normalbetrieb
    # steht er also als nahezu konstante Linie knapp unter update_interval und erreicht
    # nie 0. Im Ausfall wird daraus eine gerade Rampe -- und die ueberlebt als
    # HA-Historie jeden Neustart.
    "seconds_since_last_read": {
        "unit": UNIT_SECOND,
        "state_class": STATE_CLASS_MEASUREMENT,
        "accuracy_decimals": 0,
    },
    # Messung M8: fuehrt der USB-Host-Stack das Geraet noch? 1 bei getrenntem
    # Transport heisst, die billige Erholungsstufe genuegt; 0 heisst Port-Zyklus.
    "usb_devices": {
        "state_class": STATE_CLASS_MEASUREMENT,
        "accuracy_decimals": 0,
    },
    # Messung M6: Stufen von ~300 B je versuchtem Report belegen haengende
    # Transfers, ein flacher Verlauf widerlegt sie.
    "free_heap_internal": {
        "unit": UNIT_BYTES,
        "state_class": STATE_CLASS_MEASUREMENT,
        "accuracy_decimals": 0,
    },
    # Schritt 11 der Rettungsmassnahme (docs/hid-robustheit.md, Abschnitt 5, "Stufe 3"):
    # wie oft musste das Geraet den Root-Port stromlos schalten? total_increasing, weil
    # der Zaehler ueber die Laufzeit nie zurueckgesetzt wird -- und weil die Historie in
    # Home Assistant der einzige Ort ist, an dem er einen Neustart ueberlebt.
    "usb_recovery_cycles": {
        "state_class": STATE_CLASS_TOTAL_INCREASING,
        "accuracy_decimals": 0,
    },
    # Erholungsstufe 4 (docs/hid-robustheit.md, Abschnitt 5, "Stufe 4"): wie oft hat sich
    # die Bruecke selbst neu gestartet? Der Zaehler liegt im NVS und nicht im RAM -- er
    # zaehlt genau das Ereignis, das den RAM loescht. total_increasing, weil er ueber die
    # Lebensdauer des Geraets nie zurueckgesetzt wird.
    "usb_recovery_reboots": {
        "state_class": STATE_CLASS_TOTAL_INCREASING,
        "accuracy_decimals": 0,
    },
    # Fehlerzaehler je Erholungsstufe (DIAG-01), gespeist aus
    # get_recovery_total_attempts(). total_increasing aus demselben Grund wie
    # usb_recovery_cycles/usb_recovery_reboots oben: der Wert ist total_attempts, nicht
    # attempts, und steigt deshalb ueber die gesamte Laufzeit monoton.
    "recovery_errors_stage1": {
        "state_class": STATE_CLASS_TOTAL_INCREASING,
        "accuracy_decimals": 0,
    },
    "recovery_errors_stage2": {
        "state_class": STATE_CLASS_TOTAL_INCREASING,
        "accuracy_decimals": 0,
    },
    # Stufe 3 fehlte hier bislang, mit der Begruendung "sie wird auf dieser Hardware gar
    # nicht gebaut". Diese Praemisse gilt seit Plan 260829-d71, Aufgabe 5b (Commit
    # 1da7663, UPS_HID_ENABLE_PORT_POWER_CYCLE=1) nicht mehr -- M1 (VBUS bleibt konstant
    # 4,8 V) galt immer nur fuer die Wirkung am USV-Ende, nicht fuer die Stack-Wirkung am
    # ESP32-Ende, siehe ups_hid.h, Kommentar am Schalter. T10 (Aufgabe 10) traegt sie
    # deshalb jetzt nach, gleiche Vorgaben wie stage2/stage4.
    "recovery_errors_stage3": {
        "state_class": STATE_CLASS_TOTAL_INCREASING,
        "accuracy_decimals": 0,
    },
    "recovery_errors_stage4": {
        "state_class": STATE_CLASS_TOTAL_INCREASING,
        "accuracy_decimals": 0,
    },
    # V4 (Ausfall 2026-08-29): wie lange ist Stufe 4 noch durch das 24-h-Fenster
    # gesperrt (docs/hid-robustheit/ausfall-2026-08-29-bericht.md, Abschnitt 12).
    # Nicht total_increasing: der Wert faellt bei jedem Poll und springt beim
    # Fensterablauf zurueck auf REBOOT_WINDOW_MS -- ein monoton steigender state_class
    # wuerde diesen Sprung als Fehlmessung markieren.
    "reboot_window_remaining": {
        "unit": UNIT_SECOND,
        "device_class": DEVICE_CLASS_DURATION,
        "state_class": STATE_CLASS_MEASUREMENT,
        "accuracy_decimals": 0,
    },
    # R7/R8/D-04 (06-04): RunTimeToEmpty im Moment des letzten
    # shutdown_return()-Aufrufs, in Sekunden. state_class: measurement, weil der
    # Wert bei jedem neuen Aufruf springt statt zu wachsen -- kein Zaehler.
    "shutdown_return_runtime": {
        "unit": UNIT_SECOND,
        "device_class": DEVICE_CLASS_DURATION,
        "state_class": STATE_CLASS_MEASUREMENT,
        "accuracy_decimals": 0,
    },
}


# Jede Vorgabe aus SENSOR_TYPES geht durch denselben Validator, den auch das Schema fuer
# diesen Schluessel benutzt -- und die Validatoren kommen aus der sensor-Komponente
# selbst, nicht aus einer eigenen Nachbildung, die neben ihr veralten wuerde.
#
# Warum das noetig ist: _apply_type_defaults() laeuft in cv.All(schema, ...) *nach* dem
# Schema. Ein hier roh eingesetzter Wert kommt an keiner Pruefung mehr vorbei. Bei einem
# Enum-Schluessel ist das kein Schoenheitsfehler, sondern ein Uebersetzungsfehler: die
# Codegenerierung ruft dann set_state_class("measurement") mit einem const char* statt
# mit sensor::StateClass, und die erzeugte main.cpp baut nicht mehr. Und er bleibt
# latent, bis zum ersten Mal eine YAML einen Typ mit dieser Vorgabe benutzt -- genau so
# ist er hier monatelang unbemerkt geblieben.
_TYPE_DEFAULT_KEYS = {
    "unit": (CONF_UNIT_OF_MEASUREMENT, sensor.validate_unit_of_measurement),
    "device_class": (CONF_DEVICE_CLASS, sensor.validate_device_class),
    "state_class": (CONF_STATE_CLASS, sensor.validate_state_class),
    "accuracy_decimals": (CONF_ACCURACY_DECIMALS, sensor.validate_accuracy_decimals),
}

# Selbsttest beim Laden der Komponente, gemeinsam mit binary_sensor.py und number.py --
# die Begruendung steht bei validate_type_defaults() in __init__.py.
validate_type_defaults("sensor.py", "SENSOR_TYPES", SENSOR_TYPES, _TYPE_DEFAULT_KEYS)


def _apply_type_defaults(config):
    """Fill unit/device_class/state_class/accuracy from SENSOR_TYPES unless the user set them.

    ESPHome removed the runtime setters set_unit_of_measurement()/set_device_class()
    from sensor::Sensor; entity metadata is applied at code generation time from the
    validated config. The defaults therefore have to land in the config, not in a
    cg.add() call -- and they have to land there validated, see _TYPE_DEFAULT_KEYS.
    """
    apply_type_defaults(config, SENSOR_TYPES, _TYPE_DEFAULT_KEYS)

    # accuracy_decimals ist die einzige Vorgabe, die auch dann einen Wert bekommt, wenn
    # der Typ keinen nennt. Bestandsverhalten, an dem die Entities haengen.
    if CONF_ACCURACY_DECIMALS not in config:
        config[CONF_ACCURACY_DECIMALS] = _TYPE_DEFAULT_KEYS["accuracy_decimals"][1](1)

    return config


CONFIG_SCHEMA = cv.All(
    sensor.sensor_schema(UpsHidSensor).extend(
        {
            cv.GenerateID(CONF_UPS_HID_ID): cv.use_id(UpsHidComponent),
            cv.Required(CONF_TYPE): cv.one_of(*SENSOR_TYPES, lower=True),
        }
    ),
    _apply_type_defaults,
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_UPS_HID_ID])
    var = await sensor.new_sensor(config)
    await cg.register_component(var, config)

    sensor_type = config[CONF_TYPE]
    cg.add(var.set_sensor_type(sensor_type))
    cg.add(parent.register_sensor(var, sensor_type))
