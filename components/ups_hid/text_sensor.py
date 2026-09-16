import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import text_sensor
from esphome.const import (
    CONF_TYPE,
)

from . import ups_hid_ns, UpsHidComponent, CONF_UPS_HID_ID

DEPENDENCIES = ["ups_hid"]

UpsHidTextSensor = ups_hid_ns.class_(
    "UpsHidTextSensor", text_sensor.TextSensor, cg.Component
)

TEXT_SENSOR_TYPES = [
    "model",
    "manufacturer",
    "status",
    "protocol",
    "serial_number",
    "firmware_version",
    "ups_beeper_status",
    "input_sensitivity",
    # Additional missing text sensor types from NUT analysis
    "battery_status",
    "battery_type",
    "battery_mfr_date",
    "ups_mfr_date",
    "ups_firmware_aux",
    "ups_test_result",
    # Zustand der USB-Verbindung im Klartext, inkl. Grund bei Fehlschlag.
    "usb_state",
    # Beweissicherung der Erholungsstufe 4: der Zustand unmittelbar vor dem letzten
    # automatischen Neustart. Er kommt aus dem NVS und wird nach dem Boot wieder
    # veroeffentlicht -- ein automatischer Neustart loescht sonst die einzige Spur des
    # Ausfalls, den er beheben soll.
    "last_recovery",
    # Letzter Fehlergrund einer Erholungsstufe als kurze, stabile Marke (DIAG-02).
    # last_recovery traegt den vollen Zustand vor dem letzten Neustart, dieser Typ die
    # kurze, ueber die Laufzeit stabile Marke fuer eine HA-Automatisierung. Kein
    # device_class: text_sensor kennt nur "timestamp" und "date", keins davon passt hier.
    "last_recovery_reason",
    # D-13 (06-04): Ausloeser des letzten shutdown_return-Schreibzugriffs
    # (auto/boot/manuell/abbruch, "keiner" seit dem Start). Vor dem ersten
    # SET_REPORT veroeffentlicht, das ESP stirbt mit dem Power-Cycle mit.
    "shutdown_return_source",
    # R7 (06-04): Ergebnis des letzten shutdown_return()/shutdown_return_cancel()-
    # Aufrufs mit gesendeten Werten und Readback, auch bei Ablehnung mit Grund.
    "shutdown_return_result",
]


CONFIG_SCHEMA = text_sensor.text_sensor_schema(UpsHidTextSensor).extend(
    {
        cv.GenerateID(CONF_UPS_HID_ID): cv.use_id(UpsHidComponent),
        cv.Required(CONF_TYPE): cv.one_of(*TEXT_SENSOR_TYPES, lower=True),
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_UPS_HID_ID])
    var = await text_sensor.new_text_sensor(config)
    await cg.register_component(var, config)

    sensor_type = config[CONF_TYPE]
    cg.add(var.set_sensor_type(sensor_type))
    cg.add(parent.register_text_sensor(var, sensor_type))
