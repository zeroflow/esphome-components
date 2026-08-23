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


from . import ups_hid_ns, UpsHidComponent, CONF_UPS_HID_ID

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
}


def _apply_type_defaults(config):
    """Fill unit/device_class/state_class/accuracy from SENSOR_TYPES unless the user set them.

    ESPHome removed the runtime setters set_unit_of_measurement()/set_device_class()
    from sensor::Sensor; entity metadata is applied at code generation time from the
    validated config. The defaults therefore have to land in the config, not in a
    cg.add() call.
    """
    type_defaults = SENSOR_TYPES.get(config[CONF_TYPE], {})

    if CONF_UNIT_OF_MEASUREMENT not in config and "unit" in type_defaults:
        config[CONF_UNIT_OF_MEASUREMENT] = type_defaults["unit"]
    if CONF_DEVICE_CLASS not in config and "device_class" in type_defaults:
        config[CONF_DEVICE_CLASS] = type_defaults["device_class"]
    if CONF_STATE_CLASS not in config and "state_class" in type_defaults:
        # Ueber den Validator der sensor-Komponente und nicht als roher String. Diese
        # Funktion laeuft *nach* dem Schema, der Wert kommt also an keinem Validator mehr
        # vorbei -- die Codegenerierung ruft dann set_state_class("measurement") mit einem
        # const char* statt mit sensor::StateClass, und das uebersetzt nicht. Aufgefallen
        # ist es erst, als die Diagnose-Entities zum ersten Mal in einer YAML standen:
        # solange kein Typ mit state_class-Vorgabe instanziiert wurde, war der Fehler
        # latent. unit und device_class sind davon nicht betroffen, die sind Strings.
        config[CONF_STATE_CLASS] = sensor.validate_state_class(
            type_defaults["state_class"]
        )
    if CONF_ACCURACY_DECIMALS not in config:
        config[CONF_ACCURACY_DECIMALS] = type_defaults.get("accuracy_decimals", 1)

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
