"""UPS HID Component for ESPHome - Enhanced validation and configuration."""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.const import (
    CONF_ID,
    CONF_TYPE,
    CONF_UPDATE_INTERVAL,
)

DEPENDENCIES = ["esp32"]
MULTI_CONF = True

CONF_SIMULATION_MODE = "simulation_mode"
CONF_USB_VENDOR_ID = "usb_vendor_id"
CONF_USB_PRODUCT_ID = "usb_product_id"
CONF_PROTOCOL_TIMEOUT = "protocol_timeout"
CONF_PROTOCOL = "protocol"
CONF_FALLBACK_NOMINAL_VOLTAGE = "fallback_nominal_voltage"
CONF_UPS_HID_ID = "ups_hid_id"
CONF_STAGE4_AUTO_REBOOT = "stage4_auto_reboot"
CONF_SHUTDOWN_RETURN = "shutdown_return"
CONF_AUTO_TRIGGER = "auto_trigger"
CONF_TRIGGER_ON_BOOT = "trigger_on_boot"

# Known UPS vendor IDs for validation
KNOWN_VENDOR_IDS = {
    0x0463: "MGE Office Protection Systems",
    0x047C: "Dell",
    0x0483: "STMicroelectronics",
    0x04B3: "IBM",
    0x04D8: "OpenUPS",
    0x050D: "Belkin",
    0x051D: "APC",
    0x0592: "Powerware",
    0x05DD: "Delta Electronics",
    0x06DA: "MGE UPS Systems",
    0x075D: "Idowell",
    0x0764: "CyberPower",
    0x09AE: "Tripp Lite",
    0x09D6: "KSTAR",
}

ups_hid_ns = cg.esphome_ns.namespace("ups_hid")
UpsHidComponent = ups_hid_ns.class_("UpsHidComponent", cg.PollingComponent)


# ---------------------------------------------------------------------------
# Vorgaben je Entity-Typ: ein Riegel fuer alle drei Plattformen
# ---------------------------------------------------------------------------
#
# Alle Plattformen dieser Komponente fuehren eine Tabelle mit Vorgaben je Typ (unit,
# device_class, state_class, Wertebereich ...) und setzen sie in einem
# _apply_type_defaults() nach, das in cv.All(schema, ...) *hinter* dem Schema laeuft.
# Ein dort roh eingesetzter Wert kommt an keiner Pruefung mehr vorbei.
#
# Das ist kein Schoenheitsfehler. In sensor.py hat genau diese Konstruktion
# set_state_class("measurement") mit einem const char* statt mit sensor::StateClass
# erzeugt -- die generierte main.cpp uebersetzte nicht. Und der Fehler blieb latent,
# bis zufaellig eine YAML einen Typ mit dieser Vorgabe instanziierte: das Bau-Gate
# uebersetzt nur, was auch benutzt wird.
#
# Deshalb steht der Riegel hier einmal statt dreimal. Eine dritte Kopie waere die
# naechste, die beim naechsten Umbau danebenlaeuft.


def validate_type_defaults(quelle, tabellenname, typen, vorgabe_schluessel):
    """Selbsttest beim Laden einer Plattform.

    Wer einer Typtabelle einen Vorgabeschluessel gibt, ohne ihn in
    ``vorgabe_schluessel`` einzutragen, faellt sofort und laut auf die Nase statt
    spaeter und still im C++-Uebersetzer.
    """
    for typ, vorgaben in typen.items():
        for schluessel in vorgaben:
            if schluessel not in vorgabe_schluessel:
                raise ValueError(
                    f"ups_hid/{quelle}: {tabellenname}['{typ}'] fuehrt die Vorgabe "
                    f"'{schluessel}', fuer die es in _TYPE_DEFAULT_KEYS keinen Validator "
                    f"gibt. Trag ihn dort ein -- eine Vorgabe ohne Validator landet "
                    f"ungeprueft in der Codegenerierung."
                )


def apply_type_defaults(config, typen, vorgabe_schluessel):
    """Vorgaben des gewaehlten Typs nachtragen, sofern die YAML sie nicht selbst setzt.

    Jeder Wert geht durch denselben Validator, den auch das Schema fuer diesen
    Schluessel benutzt. Ein Eintrag ``None`` in ``vorgabe_schluessel`` heisst: dieser
    Schluessel ist gar keine Konfigurationsvorgabe, sondern wird in ``to_code()``
    direkt aus der Tabelle gelesen (etwa der C++-Enumwert). Er muss trotzdem dort
    stehen -- sonst waere der Selbsttest oben nur noch eine Empfehlung.
    """
    for name, wert in typen.get(config[CONF_TYPE], {}).items():
        eintrag = vorgabe_schluessel[name]
        if eintrag is None:
            continue
        key, validator = eintrag
        if key not in config:
            config[key] = validator(wert)
    return config


def validate_usb_config(config):
    """Validate USB configuration. Manual IDs are now troubleshooting fallbacks only."""
    vendor_id = config.get(CONF_USB_VENDOR_ID)
    product_id = config.get(CONF_USB_PRODUCT_ID)

    # If either ID is specified, both must be provided for troubleshooting mode
    if vendor_id is not None or product_id is not None:
        if vendor_id is None or product_id is None:
            raise cv.Invalid("When using manual USB IDs for troubleshooting, both vendor_id and product_id must be specified")
        
        # Validate non-zero IDs
        if vendor_id == 0 or product_id == 0:
            raise cv.Invalid("USB vendor and product IDs must be non-zero")

        # Warn about unknown vendor IDs
        if vendor_id not in KNOWN_VENDOR_IDS:
            # Just log a warning instead of failing - this is for troubleshooting
            import logging
            logging.getLogger(__name__).warning(
                f"Unknown USB vendor ID 0x{vendor_id:04X}. "
                "Component will attempt auto-detection first, then fall back to manual settings."
            )

    return config


def validate_protocol_timeout(value):
    """Validate protocol timeout with reasonable bounds."""
    value = cv.positive_time_period_milliseconds(value)
    ms = value.total_milliseconds

    if ms < 5000:
        raise cv.Invalid(
            "Protocol timeout must be at least 5 seconds for reliable communication"
        )
    if ms > 60000:
        raise cv.Invalid(
            "Protocol timeout must be at most 60 seconds to avoid blocking"
        )

    return value


def validate_update_interval(value):
    """Validate update interval for UPS HID monitoring."""
    value = cv.update_interval(value)
    ms = value.total_milliseconds

    if ms < 5000:
        cg.global_ns.logger.LOGGER.warning(
            "Update interval less than 5 seconds may cause excessive USB traffic. "
            "Consider using 10s or higher for production."
        )

    return value


def validate_fallback_nominal_voltage(value):
    """Validate fallback nominal voltage for international compatibility."""
    value = cv.voltage(value)
    
    if value < 80.0:
        raise cv.Invalid("Fallback nominal voltage must be at least 80V")
    if value > 300.0:
        raise cv.Invalid("Fallback nominal voltage must be at most 300V")
    
    return value


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(UpsHidComponent),
            cv.Optional(CONF_SIMULATION_MODE, default=False): cv.boolean,
            # Erholungsstufe 4: der selbstbegrenzte Geraeteneustart (App.safe_reboot()),
            # der letzte Ausweg der Leiter. Sagt seit der Entkopplung nichts mehr ueber
            # Erholungsstufe 3 aus -- die ist auf dieser Hardware nicht einmal gebaut
            # (Messung M1: VBUS konstant 4,8 V). Der Compile-Zeit-Guard dafuer sitzt
            # ausschliesslich in ups_hid.h; hier gibt es dafuer keinen Schluessel.
            #
            # Standard aus: der automatische Neustart darf nicht stillschweigend zur
            # Voreinstellung werden. Ist der Schalter an, bleiben die Low-Battery-Sperre
            # und die Selbstbegrenzung im NVS (RebootBudget, hoechstens zwei je Ausfall
            # und drei je 24 h) unveraendert wirksam.
            cv.Optional(CONF_STAGE4_AUTO_REBOOT, default=False): cv.boolean,
            # shutdown_return-Automatik (R2-R4, 06-CONTEXT.md): bei der steigenden
            # Flanke von (auf Batterie UND Low Battery) setzt das ESP den
            # USV-internen Countdown selbst ab. Standard aus, aus demselben Grund
            # wie CONF_STAGE4_AUTO_REBOOT oben (P-04) -- ein automatisches
            # Abschalten des USV-Ausgangs darf nicht stillschweigend zur
            # Voreinstellung werden.
            cv.Optional(CONF_SHUTDOWN_RETURN, default={}): cv.Schema(
                {
                    cv.Optional(CONF_AUTO_TRIGGER, default=False): cv.boolean,
                    # D-07: bewusste Abweichung vom Wortlaut R4 -- der Zweck von
                    # R4 (ein ESP-Reboot im Countdown bricht weder ab noch
                    # startet neu) ist bereits durch D-05 (Readback statt
                    # NVS-Merker) vollstaendig erfuellt. Default an: sonst
                    # verhindert ein PoE-Glitch kurz vor dem Trigger den
                    # Power-Cycle ganz, ohne dass eine Schleife droht (kommt
                    # das Netz zurueck, ist die Bedingung sofort falsch).
                    cv.Optional(CONF_TRIGGER_ON_BOOT, default=True): cv.boolean,
                }
            ),
            # Manual USB IDs are now primarily for troubleshooting when auto-detection fails
            cv.Optional(CONF_USB_VENDOR_ID): cv.hex_uint16_t,
            cv.Optional(CONF_USB_PRODUCT_ID): cv.hex_uint16_t,
            cv.Optional(
                CONF_PROTOCOL_TIMEOUT, default="15s"
            ): validate_protocol_timeout,
            # Protocol selection: auto (default), apc, cyberpower, generic
            cv.Optional(CONF_PROTOCOL, default="auto"): cv.one_of(
                "auto", "apc", "cyberpower", "eaton", "generic", lower=True
            ),
            # Fallback nominal voltage (European 230V default for international compatibility)
            cv.Optional(CONF_FALLBACK_NOMINAL_VOLTAGE, default="230V"): validate_fallback_nominal_voltage,
        }
    ).extend(cv.polling_component_schema("30s"))
     .extend(cv.COMPONENT_SCHEMA),
    validate_usb_config,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    cg.add(var.set_simulation_mode(config[CONF_SIMULATION_MODE]))
    cg.add(var.set_stage4_auto_reboot(config[CONF_STAGE4_AUTO_REBOOT]))
    cg.add(var.set_shutdown_return_auto_trigger(config[CONF_SHUTDOWN_RETURN][CONF_AUTO_TRIGGER]))
    cg.add(var.set_shutdown_return_trigger_on_boot(config[CONF_SHUTDOWN_RETURN][CONF_TRIGGER_ON_BOOT]))

    # USB IDs are now optional - only set if provided for troubleshooting
    if CONF_USB_VENDOR_ID in config:
        cg.add(var.set_usb_vendor_id(config[CONF_USB_VENDOR_ID]))
    if CONF_USB_PRODUCT_ID in config:
        cg.add(var.set_usb_product_id(config[CONF_USB_PRODUCT_ID]))
    
    cg.add(var.set_protocol_timeout(config[CONF_PROTOCOL_TIMEOUT]))
    cg.add(var.set_protocol_selection(config[CONF_PROTOCOL]))
    cg.add(var.set_fallback_nominal_voltage(config[CONF_FALLBACK_NOMINAL_VOLTAGE]))
