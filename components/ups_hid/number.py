"""ESPHome Number Platform for UPS HID Component"""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import number
from esphome.const import (
    CONF_DEVICE_CLASS,
    CONF_INITIAL_VALUE,
    CONF_RESTORE_VALUE,
    CONF_TYPE,
    CONF_UNIT_OF_MEASUREMENT,
    DEVICE_CLASS_BATTERY,
    DEVICE_CLASS_DURATION,
    ENTITY_CATEGORY_CONFIG,
    UNIT_PERCENT,
    UNIT_SECOND,
)
from . import (
    ups_hid_ns,
    UpsHidComponent,
    CONF_UPS_HID_ID,
    apply_type_defaults,
    validate_type_defaults,
)

DEPENDENCIES = ["ups_hid"]

UpsControlNumber = ups_hid_ns.class_("UpsControlNumber", number.Number, cg.Component)

CONF_DELAY_TYPE = "delay_type"

NumberType = ups_hid_ns.enum("NumberType")

# Per-type entity metadata and range. These are defaults only; anything the user
# sets in YAML wins. They must NOT be schema defaults - a schema default makes the
# key always present, so the per-type value could never apply.
#
# shutdown/start/reboot sind seit 06-02 (D-01) ESP-lokale Sollwerte im NVS, keine
# USB-Schreibwerte mehr -- initial_value ist ihr Startwert, wenn restore_value
# nichts liefert (frischer Flash oder restore_value: false). Der Wert fuer
# "start" (30) muss mit shutdown_return_vorgaben::START_DELAY_SEC
# (shutdown_return.h, E-01-Variante "pause") uebereinstimmen -- eine C++-Header-
# Konstante laesst sich hier nicht importieren, daher die doppelte Pflege samt
# Verweis. battery_charge_low bleibt ein echter USB-Schreibwert und bekommt
# kein initial_value.
NUMBER_TYPES = {
    "shutdown": {
        "enum": NumberType.NUMBER_DELAY_SHUTDOWN,
        "unit": UNIT_SECOND,
        "device_class": DEVICE_CLASS_DURATION,
        "min_value": 0,
        "max_value": 600,
        "step": 10,
        "initial_value": 60,
    },
    "start": {
        "enum": NumberType.NUMBER_DELAY_START,
        "unit": UNIT_SECOND,
        "device_class": DEVICE_CLASS_DURATION,
        "min_value": 0,
        "max_value": 600,
        "step": 10,
        "initial_value": 30,  # shutdown_return_vorgaben::START_DELAY_SEC, Variante "pause"
    },
    "reboot": {
        "enum": NumberType.NUMBER_DELAY_REBOOT,
        "unit": UNIT_SECOND,
        "device_class": DEVICE_CLASS_DURATION,
        "min_value": 0,
        "max_value": 600,
        "step": 10,
    },
    "battery_charge_low": {
        "enum": NumberType.NUMBER_BATTERY_CHARGE_LOW,
        "unit": UNIT_PERCENT,
        "device_class": DEVICE_CLASS_BATTERY,
        "min_value": 0,
        "max_value": 100,
        "step": 1,
    },
}

# Typen, die shutdown/start/reboot als ESP-lokale Sollwerte fuehren (D-01/D-02).
_LOKALE_SOLLWERT_TYPEN = ("shutdown", "start", "reboot")

# The delay types keep their old spelling so existing configurations that use
# `delay_type:` keep working; `type:` is the general key.
DELAY_TYPE_NAMES = ("shutdown", "start", "reboot")


def _resolve_type(config):
    """Accept either `type:` or the older `delay_type:`, but not both."""
    has_type = CONF_TYPE in config
    has_delay_type = CONF_DELAY_TYPE in config

    if has_type and has_delay_type:
        raise cv.Invalid(
            f"Use either '{CONF_TYPE}' or '{CONF_DELAY_TYPE}', not both"
        )
    if not has_type and not has_delay_type:
        raise cv.Invalid(f"'{CONF_TYPE}' is required")

    if has_delay_type:
        config[CONF_TYPE] = config.pop(CONF_DELAY_TYPE)

    return config


# Die dritte Stelle dieser Bauart, und bis hierher die einzige verbliebene, die roh am
# Schema vorbei injizierte. Jede Vorgabe geht jetzt durch denselben Validator, den auch
# das Schema fuer diesen Schluessel benutzt -- die beiden fuer unit und device_class
# kommen aus der number-Komponente selbst, die drei fuer den Wertebereich sind woertlich
# die aus CONFIG_SCHEMA weiter unten. Begruendung siehe __init__.py.
#
# "enum" ist keine Konfigurationsvorgabe, sondern der C++-Enumwert, den to_code() direkt
# aus NUMBER_TYPES liest. Er steht hier trotzdem, mit None: sonst schluege der
# Selbsttest bei ihm an, und ihn dort auszunehmen hiesse, den Riegel aufzumachen.
_RANGE_VALIDATOR = cv.float_range(min=0, max=7200)

_TYPE_DEFAULT_KEYS = {
    "enum": None,
    "unit": (CONF_UNIT_OF_MEASUREMENT, number.validate_unit_of_measurement),
    "device_class": (CONF_DEVICE_CLASS, number.validate_device_class),
    "min_value": ("min_value", _RANGE_VALIDATOR),
    "max_value": ("max_value", _RANGE_VALIDATOR),
    "step": ("step", cv.positive_float),
    "initial_value": (CONF_INITIAL_VALUE, cv.float_),
}

# Selbsttest beim Laden der Komponente, gemeinsam mit sensor.py und binary_sensor.py.
validate_type_defaults("number.py", "NUMBER_TYPES", NUMBER_TYPES, _TYPE_DEFAULT_KEYS)


def _apply_type_defaults(config):
    """Fill unit, device class, range and initial_value from NUMBER_TYPES unless the user set them."""
    return apply_type_defaults(config, NUMBER_TYPES, _TYPE_DEFAULT_KEYS)


def _validate_local_setpoint_keys(config):
    """restore_value/initial_value sind nur fuer die ESP-lokalen Delay-Sollwerte gueltig (D-01)."""
    ist_lokal = config[CONF_TYPE] in _LOKALE_SOLLWERT_TYPEN

    if not ist_lokal:
        if CONF_RESTORE_VALUE in config or CONF_INITIAL_VALUE in config:
            raise cv.Invalid(
                f"'{CONF_RESTORE_VALUE}'/'{CONF_INITIAL_VALUE}' sind nur fuer die ESP-lokalen "
                "Delay-Sollwerte (shutdown/start/reboot) gueltig"
            )
        return config

    # Vorgabe true, hier statt als Schema-Default gesetzt (wie NUMBER_TYPES) --
    # sonst waere der Schluessel bei battery_charge_low immer vorhanden und der
    # obige Riegel schluege staendig an.
    if CONF_RESTORE_VALUE not in config:
        config[CONF_RESTORE_VALUE] = True

    if CONF_INITIAL_VALUE in config:
        value = config[CONF_INITIAL_VALUE]
        if not (config["min_value"] <= value <= config["max_value"]):
            raise cv.Invalid(
                f"'{CONF_INITIAL_VALUE}' ({value}) muss zwischen min_value "
                f"({config['min_value']}) und max_value ({config['max_value']}) liegen"
            )
    return config


CONFIG_SCHEMA = cv.All(
    number.number_schema(
        UpsControlNumber,
        entity_category=ENTITY_CATEGORY_CONFIG,
    ).extend(
        {
            cv.GenerateID(CONF_UPS_HID_ID): cv.use_id(UpsHidComponent),
            cv.Optional(CONF_TYPE): cv.one_of(*NUMBER_TYPES, lower=True),
            cv.Optional(CONF_DELAY_TYPE): cv.one_of(*DELAY_TYPE_NAMES, lower=True),
            cv.Optional("min_value"): cv.float_range(min=0, max=7200),
            cv.Optional("max_value"): cv.float_range(min=0, max=7200),
            cv.Optional("step"): cv.positive_float,
            cv.Optional(CONF_RESTORE_VALUE): cv.boolean,
            cv.Optional(CONF_INITIAL_VALUE): cv.float_,
        }
    ).extend(cv.COMPONENT_SCHEMA),
    _resolve_type,
    _apply_type_defaults,
    _validate_local_setpoint_keys,
)


async def to_code(config):
    var = await number.new_number(
        config,
        min_value=config["min_value"],
        max_value=config["max_value"],
        step=config["step"],
    )
    # UpsControlNumber ist Component (nicht nur number::Number) -- ohne register_component()
    # ruft ESPHome setup()/dump_config() nie auf: kein NVS-Restore, kein publish_state(), der
    # Sollwert blieb auf dem Konstruktions-Default stehen (Nachtrag Number-Registrierung,
    # 06-05-Abweichung). setup() greift nur auf den atomaren Sollwert zu, kein USB (R4).
    await cg.register_component(var, config)

    ups_hid = await cg.get_variable(config[CONF_UPS_HID_ID])
    cg.add(var.set_parent(ups_hid))
    cg.add(var.set_number_type(NUMBER_TYPES[config[CONF_TYPE]]["enum"]))
    cg.add(ups_hid.register_control_number(var))

    if config[CONF_TYPE] in _LOKALE_SOLLWERT_TYPEN:
        cg.add(var.set_restore_value(config.get(CONF_RESTORE_VALUE, True)))
        if CONF_INITIAL_VALUE in config:
            cg.add(var.set_initial_value(config[CONF_INITIAL_VALUE]))
