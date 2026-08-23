"""ESPHome Number Platform for UPS HID Component"""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import number
from esphome.const import (
    CONF_DEVICE_CLASS,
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
NUMBER_TYPES = {
    "shutdown": {
        "enum": NumberType.NUMBER_DELAY_SHUTDOWN,
        "unit": UNIT_SECOND,
        "device_class": DEVICE_CLASS_DURATION,
        "min_value": 0,
        "max_value": 600,
        "step": 10,
    },
    "start": {
        "enum": NumberType.NUMBER_DELAY_START,
        "unit": UNIT_SECOND,
        "device_class": DEVICE_CLASS_DURATION,
        "min_value": 0,
        "max_value": 600,
        "step": 10,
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
}

# Selbsttest beim Laden der Komponente, gemeinsam mit sensor.py und binary_sensor.py.
validate_type_defaults("number.py", "NUMBER_TYPES", NUMBER_TYPES, _TYPE_DEFAULT_KEYS)


def _apply_type_defaults(config):
    """Fill unit, device class and range from NUMBER_TYPES unless the user set them."""
    return apply_type_defaults(config, NUMBER_TYPES, _TYPE_DEFAULT_KEYS)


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
        }
    ),
    _resolve_type,
    _apply_type_defaults,
)


async def to_code(config):
    var = await number.new_number(
        config,
        min_value=config["min_value"],
        max_value=config["max_value"],
        step=config["step"],
    )

    ups_hid = await cg.get_variable(config[CONF_UPS_HID_ID])
    cg.add(var.set_parent(ups_hid))
    cg.add(var.set_number_type(NUMBER_TYPES[config[CONF_TYPE]]["enum"]))
    cg.add(ups_hid.register_control_number(var))
