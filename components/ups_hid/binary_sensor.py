import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import binary_sensor
from esphome.const import (
    CONF_DEVICE_CLASS,
    CONF_TYPE,
    DEVICE_CLASS_BATTERY,
    DEVICE_CLASS_BATTERY_CHARGING,
    DEVICE_CLASS_CONNECTIVITY,
    DEVICE_CLASS_PROBLEM,
    DEVICE_CLASS_POWER,
)

from . import (
    ups_hid_ns,
    UpsHidComponent,
    CONF_UPS_HID_ID,
    apply_type_defaults,
    validate_type_defaults,
)

DEPENDENCIES = ["ups_hid"]

UpsHidBinarySensor = ups_hid_ns.class_(
    "UpsHidBinarySensor", binary_sensor.BinarySensor, cg.Component
)

BINARY_SENSOR_TYPES = {
    "online": {
        "device_class": DEVICE_CLASS_CONNECTIVITY,
    },
    "on_battery": {
        "device_class": DEVICE_CLASS_BATTERY,
    },
    "low_battery": {
        "device_class": DEVICE_CLASS_BATTERY,
    },
    "fault": {
        "device_class": DEVICE_CLASS_PROBLEM,
    },
    "overload": {
        "device_class": DEVICE_CLASS_POWER,
    },
    # battery_charging statt battery: HA rendert die Klasse battery als Low/Normal, diese
    # Entity meldet aber keinen Ladestand, sondern einen Ladevorgang -- mit battery waere
    # "Charging" faelschlich als "Low" sichtbar.
    "charging": {
        "device_class": DEVICE_CLASS_BATTERY_CHARGING,
    },
    # Erholungsstufe 4 hat einen faelligen Neustart abgelehnt, weil ihr Budget erschoepft
    # ist (hoechstens zwei je Ausfall, hoechstens drei je 24 h). Ab hier versucht die
    # Erholungsleiter nichts mehr, und das ist ein anderer Zustand als "sie arbeitet
    # noch" -- ohne diese Entity sind die beiden von aussen nicht zu unterscheiden.
    # Als einziger Typ hier stammt der Wert nicht aus den USV-Daten.
    "usb_recovery_given_up": {
        "device_class": DEVICE_CLASS_PROBLEM,
    },
    # R8/D-04 (06-04): Shutdown Delay war beim letzten shutdown_return()-Aufruf
    # >= RunTimeToEmpty -- die Batterie reicht womoeglich nicht bis zur
    # Abschaltung. Wie usb_recovery_given_up stammt der Wert nicht aus den
    # USV-Daten, sondern aus dem Laufzeitzustand von shutdown_return().
    "shutdown_return_warning": {
        "device_class": DEVICE_CLASS_PROBLEM,
    },
    # D-14 (06-04): der tatsaechliche Ausgangszustand aus Output Voltage
    # (Report 0x0E, P-12) -- "online" (Eingangsspannung) sagt nichts darueber,
    # ob der Ausgang selbst an ist. Outlet [1] (Main Outlet) hat im Deskriptor
    # kein eigenes SwitchOnOff (F-11), Output Voltage ist die einzige Quelle.
    "output_on": {
        "device_class": DEVICE_CLASS_POWER,
    },
}


# Dieselbe Regel wie in sensor.py, und aus demselben Grund: _apply_type_defaults() laeuft
# nach dem Schema, ein hier roh eingesetzter Wert kommt an keiner Pruefung mehr vorbei.
# Heute traegt BINARY_SENSOR_TYPES nur device_class, und das ist ein String -- der Fehler
# entsteht erst mit dem naechsten Enum-Schluessel. Genau deshalb steht der Riegel jetzt
# schon hier: in sensor.py hat dieselbe Konstruktion einen Uebersetzungsfehler erzeugt,
# der monatelang latent blieb.
_TYPE_DEFAULT_KEYS = {
    "device_class": (CONF_DEVICE_CLASS, binary_sensor.validate_device_class),
}

# Selbsttest beim Laden der Komponente, gemeinsam mit sensor.py und number.py -- die
# Begruendung steht bei validate_type_defaults() in __init__.py.
validate_type_defaults(
    "binary_sensor.py", "BINARY_SENSOR_TYPES", BINARY_SENSOR_TYPES, _TYPE_DEFAULT_KEYS
)


def _apply_type_defaults(config):
    """Fill device_class from BINARY_SENSOR_TYPES unless the user set it.

    ESPHome removed binary_sensor::BinarySensor::set_device_class(); the device class
    is applied at code generation time from the validated config -- validated, siehe
    _TYPE_DEFAULT_KEYS.
    """
    return apply_type_defaults(config, BINARY_SENSOR_TYPES, _TYPE_DEFAULT_KEYS)


CONFIG_SCHEMA = cv.All(
    binary_sensor.binary_sensor_schema(UpsHidBinarySensor).extend(
        {
            cv.GenerateID(CONF_UPS_HID_ID): cv.use_id(UpsHidComponent),
            cv.Required(CONF_TYPE): cv.one_of(*BINARY_SENSOR_TYPES, lower=True),
        }
    ),
    _apply_type_defaults,
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_UPS_HID_ID])
    var = await binary_sensor.new_binary_sensor(config)
    await cg.register_component(var, config)

    sensor_type = config[CONF_TYPE]
    cg.add(var.set_sensor_type(sensor_type))
    cg.add(parent.register_binary_sensor(var, sensor_type))
