from collections.abc import Callable
from dataclasses import dataclass, field
import logging
from pathlib import Path

from esphome import automation, git, pins
import esphome.codegen as cg
from esphome.components import binary_sensor, sensor, uart
import esphome.config_validation as cv
from esphome.const import (
    CONF_ALLOW_OTHER_USES,
    CONF_ESPHOME,
    CONF_FRAMEWORK,
    CONF_ID,
    CONF_INVERTED,
    CONF_MODE,
    CONF_NAME,
    CONF_NUMBER,
    CONF_ON_UPDATE,
    CONF_PLATFORM,
    CONF_PROJECT,
    CONF_PROTOCOL,
    CONF_PULLUP,
    CONF_RX_PIN,
    CONF_TX_PIN,
    CONF_TYPE,
    CONF_UART_ID,
    CONF_VERSION,
)
from esphome.core import CORE, core_data_accessor
from esphome.coroutine import CoroPriority, coroutine_with_priority
import esphome.final_validate as fv
from esphome.types import ConfigType
import voluptuous as vol

# ratgdo.h includes binary_sensor.h
AUTO_LOAD = ["binary_sensor"]
DEPENDENCIES = ["preferences"]
MULTI_CONF = False

DOMAIN = "ratgdo"

_LOGGER = logging.getLogger(__name__)

ratgdo_ns = cg.esphome_ns.namespace("ratgdo")
RATGDO = ratgdo_ns.class_("RATGDOComponent", cg.Component)


@dataclass
class RATGDOData:
    """Per-run state: observed values and used entity types."""

    distance_enabled: bool = False
    observed: set[str] = field(default_factory=set)
    used_types: dict[str, set[str]] = field(default_factory=dict)


_get_data = core_data_accessor(DOMAIN, RATGDOData)


def enable_distance() -> None:
    _get_data().distance_enabled = True


def is_distance_enabled() -> bool:
    return _get_data().distance_enabled


# Security+ 2.0: the opener's auto close time, a sensor and a select type
CONF_TTC_LIMIT = "ttc_limit"
# The select's times in minutes, Off first; the C++ table is generated from it
TTC_LIMIT_MINUTES = (0, 1, 5, 10, 15, 20, 30, 60, 90)

# Hub values that only have room for a subscriber when an entity subscribes; each
# gets a RATGDO_<NAME>_OBSERVED define, set by observe()
OPTIONAL_OBSERVABLES = (
    "door_state",
    "openings",
    "paired_total",
    "paired_remotes",
    "paired_keypads",
    "paired_wall_controls",
    "paired_accessories",
    "ttc_limit",
    "light_state",
    "lock_state",
    "obstruction_state",
    "close_refused",
    "motor_state",
    "button_state",
    "light_button_state",
    "motion_state",
    "learn_state",
    "ttc_state",
    "ttc_countdown",
    "battery_state",
    "door_action_delayed",
    "manually_operated",
    "distance",
    "vehicle_detected",
    "vehicle_arriving",
    "vehicle_leaving",
)


def observe(name: str) -> None:
    """Mark an optional hub value as subscribed."""
    assert name in OPTIONAL_OBSERVABLES, name
    _get_data().observed.add(name)


class ObservingPublisher(cg.HubFunction):
    """A generated hub function that marks its hub value as observed when an item is added."""

    def __init__(
        self,
        name: str,
        value_type: cg.MockObj,
        parameter: str = "state",
        *,
        observable: str | None = None,
    ) -> None:
        super().__init__(name, cg.void, [(value_type, parameter)])
        self._observable = observable or name
        # Here too, so that a wrong name fails on import and not only when configured
        assert self._observable in OPTIONAL_OBSERVABLES, self._observable

    def add(self, hub: cg.MockObj, item: cg.Expression | cg.Statement) -> None:
        super().add(hub, item)
        observe(self._observable)


# The cover and the vehicle sensors. It runs for a new door position too, which the cover reads from the hub
DoorState = ratgdo_ns.enum("DoorState", is_class=True)
DOOR_STATE_PUBLISHER = ObservingPublisher("door_state", DoorState)

# Shared by every entity that shows ttc_state, so it needs one subscriber. Security+ 2.0 only.
TtcState = ratgdo_ns.enum("TtcState", is_class=True)
TTC_STATE_PUBLISHER = ObservingPublisher("ttc_state", TtcState)
# The same for ttc_limit and ttc_countdown
TTC_LIMIT_PUBLISHER = ObservingPublisher("ttc_limit", cg.uint16, "value")
TTC_COUNTDOWN_PUBLISHER = ObservingPublisher("ttc_countdown", cg.uint16, "value")


# The vehicle_arriving binary sensor, the LED switch and the beeper output all add to this one
# generated function, passed to the hub's set_vehicle_arriving_publisher()
VehicleArrivingState = ratgdo_ns.enum("VehicleArrivingState", is_class=True)
VEHICLE_ARRIVING_PUBLISHER = ObservingPublisher(
    "vehicle_arriving", VehicleArrivingState
)
# Binary sensor types that compile in the vehicle sensors (RATGDO_USE_VEHICLE_SENSORS)
VEHICLE_SENSOR_TYPES = {"vehicle_detected", "vehicle_arriving", "vehicle_leaving"}


def has_vehicle_sensors() -> bool:
    """Whether a ratgdo vehicle binary sensor is configured, so vehicle_arriving exists."""
    return any(
        conf.get(CONF_PLATFORM) == DOMAIN
        and conf.get(CONF_TYPE) in VEHICLE_SENSOR_TYPES
        for conf in CORE.config.get("binary_sensor", [])
    )


def validate_unique(kind: str, value: str, message: str) -> None:
    """Raise cv.Invalid if (kind, value) was already seen in this validation run.

    State lives in CORE.data (cleared by CORE.reset() between runs) rather than
    a module-level global, which would leak across validation runs in
    long-lived processes like the dashboard's `esphome vscode --ace` loop.
    """
    used = _get_data().used_types.setdefault(kind, set())
    if value in used:
        raise cv.Invalid(message)
    used.add(value)


def unique_type_validator(
    platform: str, label: str
) -> Callable[[ConfigType], ConfigType]:
    """Return a validator that allows each `type:` only once on a platform.

    `label` names the entity in the error, for example "binary sensor".
    """

    def validator(config: ConfigType) -> ConfigType:
        entity_type = config[CONF_TYPE]
        validate_unique(
            platform,
            entity_type,
            f"Only one {label} of type '{entity_type}' is allowed",
        )
        return config

    return validator


@coroutine_with_priority(CoroPriority.FINAL)
async def _emit_subscriber_defines():
    """Emit which observables have a subscriber, once all children registered."""
    data = _get_data()
    for name in OPTIONAL_OBSERVABLES:
        cg.add_define(f"RATGDO_{name.upper()}_OBSERVED", int(name in data.observed))


CONF_OUTPUT_GDO = "output_gdo_pin"
DEFAULT_OUTPUT_GDO = (
    "D4"  # D4 red control terminal / GarageDoorOpener (UART1 TX) pin is D4 on D1 Mini
)
CONF_INPUT_GDO = "input_gdo_pin"
DEFAULT_INPUT_GDO = (
    "D2"  # D2 red control terminal / GarageDoorOpener (UART1 RX) pin is D2 on D1 Mini
)
CONF_INPUT_OBST = "input_obst_pin"
DEFAULT_INPUT_OBST = "D7"  # D7 black obstruction sensor terminal


def validate_input_obst_pin(value: str | int | ConfigType) -> ConfigType:
    """Keep v3.2 configs saved with a bare GPIO4 obstruction pin working.

    The v3.2 boards (ratgdo32 and disco) are the only ESP32 boards with the obstruction
    sensor on GPIO4, and they need the pin pulled up and inverted. Their configs used
    to set a bare GPIO4 and rely on the C++ code for both. Any other plain pin on ESP32
    is read as is, which flips the old asleep level, so it gets a warning.
    """
    if isinstance(value, dict) and (CONF_INVERTED in value or CONF_MODE in value):
        return pins.gpio_input_pin_schema(value)
    value = pins.gpio_input_pin_schema(value)
    if not CORE.is_esp32:
        return value
    if value[CONF_NUMBER] != 4:
        # Remove after December 2027, with the ESP32 polarity note in the README.
        _LOGGER.warning(
            "%s GPIO%s: ESP32 boards now read the obstruction sensor as asleep when LOW "
            "without a pull-up, like the ESP8266 boards; to keep the old behaviour set "
            "inverted: true and mode: INPUT_PULLUP, or set inverted: false to keep the "
            "new one and silence this (see Troubleshooting in the README)",
            CONF_INPUT_OBST,
            value[CONF_NUMBER],
        )
        return value
    # Remove once saved v3.2 configs have had a release cycle to add mode and inverted
    _LOGGER.warning(
        "%s: GPIO4 on a v3.2 board needs mode: INPUT_PULLUP and inverted: true; "
        "applying them, set them in your config (see Troubleshooting in the README). "
        "On another board, set inverted: false to keep the pin as it is",
        CONF_INPUT_OBST,
    )
    value[CONF_INVERTED] = True
    value[CONF_MODE][CONF_PULLUP] = True
    return value


# Remove after December 2027, with the obst_sleep_low notes in the README.
CONF_OBST_SLEEP_LOW = "obst_sleep_low"


def translate_obst_sleep_low(config: ConfigType) -> ConfigType:
    """Apply the deprecated obst_sleep_low option to a plain input_obst_pin.

    It runs before the schema, so it sees the pin as the user wrote it. The old C++
    read the line as asleep when it differed from obst_sleep_low; inverted on the pin
    now does the same. true matches the plain-pin v2.5 ESP32 board config, with no
    pull-up; false gets the pull-up on ESP32, as the v3.2 boards need.
    """
    if CONF_OBST_SLEEP_LOW not in config:
        return config
    config = config.copy()
    sleep_low = cv.boolean(config.pop(CONF_OBST_SLEEP_LOW))
    pin = config.get(CONF_INPUT_OBST, DEFAULT_INPUT_OBST)
    if pin is None:  # no obstruction sensor, nothing to apply
        return config
    if isinstance(pin, dict) and (CONF_INVERTED in pin or CONF_MODE in pin):
        _LOGGER.warning(
            "%s is ignored because %s sets mode or inverted; remove it",
            CONF_OBST_SLEEP_LOW,
            CONF_INPUT_OBST,
        )
        return config
    pin = dict(pin) if isinstance(pin, dict) else {CONF_NUMBER: pin}
    pin[CONF_INVERTED] = not sleep_low
    applied = f"inverted: {str(not sleep_low).lower()}"
    if CORE.is_esp32 and not sleep_low:
        pin[CONF_MODE] = "INPUT_PULLUP"
        applied += ", mode: INPUT_PULLUP"
    config[CONF_INPUT_OBST] = pin
    _LOGGER.warning(
        "%s is deprecated and works until the end of 2027; applied it as %s on "
        "%s. Set that on %s and remove %s (see Troubleshooting in the README)",
        CONF_OBST_SLEEP_LOW,
        applied,
        CONF_INPUT_OBST,
        CONF_INPUT_OBST,
        CONF_OBST_SLEEP_LOW,
    )
    return config


CONF_DISCRETE_OPEN_PIN = "discrete_open_pin"
CONF_DISCRETE_CLOSE_PIN = "discrete_close_pin"
CONF_DISCRETE_CONTROLS = "discrete_controls"

CONF_RATGDO_ID = "ratgdo_id"

CONF_ON_SYNC_FAILED = "on_sync_failed"

PROTOCOL_SECPLUSV1 = "secplusv1"
PROTOCOL_SECPLUSV2 = "secplusv2"
PROTOCOL_DRYCONTACT = "drycontact"
SUPPORTED_PROTOCOLS = [PROTOCOL_SECPLUSV1, PROTOCOL_SECPLUSV2, PROTOCOL_DRYCONTACT]

_PROTOCOL_SOURCE_FILES = {
    PROTOCOL_SECPLUSV1: ("secplus1.cpp",),
    PROTOCOL_SECPLUSV2: ("secplus2.cpp", "ttc_limit_options.cpp"),
    PROTOCOL_DRYCONTACT: ("dry_contact.cpp",),
}


def FILTER_SOURCE_FILES() -> list[str]:
    """Exclude protocol and platform sources not used by this build."""
    selected = CORE.config.get(DOMAIN, {}).get(CONF_PROTOCOL, PROTOCOL_SECPLUSV2)
    excluded = [
        source
        for protocol, sources in _PROTOCOL_SOURCE_FILES.items()
        if protocol != selected
        for source in sources
    ]
    if not CORE.is_esp32 or selected not in _UART_SETTINGS:
        excluded.append("ratgdo_uart_esp32.cpp")
    # The encoder sensor sets RATGDO_USE_ENCODER
    if CONF_ENCODER not in configured_types("sensor"):
        excluded.append("encoder_input.cpp")
    if not has_vehicle_sensors():
        excluded.append("hub_vehicle.cpp")
    return excluded


def configured_types(domain: str) -> set[str]:
    """The types of the ratgdo entities of this domain (text_sensor, select, ...) in the config."""
    return {
        entity[CONF_TYPE]
        for entity in CORE.config.get(domain, [])
        if entity.get(CONF_PLATFORM) == DOMAIN and CONF_TYPE in entity
    }


CONF_DRY_CONTACT_OPEN_SENSOR = "dry_contact_open_sensor"
CONF_DRY_CONTACT_CLOSE_SENSOR = "dry_contact_close_sensor"
CONF_DRY_CONTACT_SENSOR_GROUP = "dry_contact_sensor_group"
CONF_ENCODER_PIN_A = "encoder_pin_a"
CONF_ENCODER_PIN_B = "encoder_pin_b"
CONF_ENCODER = "encoder"  # the ratgdo sensor type
CONF_ENCODER_SENSOR = "encoder_sensor"
# Here and not in the sensor platform, which imports this module
RATGDOEncoderSensor = ratgdo_ns.class_(
    "RATGDOEncoderSensor", sensor.Sensor, cg.Component
)
CONF_EMULATE_WALL_PANEL = "emulate_wall_panel"
# Remove after December 2027, with the force_emulate note in the README.
CONF_FORCE_EMULATE = "force_emulate"

EMULATE_AUTO = "auto"  # if no wall panel is found after boot
EMULATE_ALWAYS = "always"
EMULATE_NEVER = "never"
EMULATE_DEFINES = {
    EMULATE_ALWAYS: "RATGDO_FORCE_WALL_PANEL_EMULATION",
    EMULATE_NEVER: "RATGDO_NO_WALL_PANEL_EMULATION",
}
validate_emulate_wall_panel = cv.one_of(EMULATE_AUTO, *EMULATE_DEFINES, lower=True)


def translate_force_emulate(config: ConfigType) -> ConfigType:
    """Apply the deprecated force_emulate option as emulate_wall_panel."""
    if CONF_FORCE_EMULATE not in config:
        return config
    config = config.copy()
    if not cv.boolean(config.pop(CONF_FORCE_EMULATE)):
        advice = "remove it"
    elif (
        validate_emulate_wall_panel(config.get(CONF_EMULATE_WALL_PANEL, EMULATE_ALWAYS))
        == EMULATE_ALWAYS
    ):
        config[CONF_EMULATE_WALL_PANEL] = EMULATE_ALWAYS
        advice = f"use {CONF_EMULATE_WALL_PANEL}: {EMULATE_ALWAYS} instead"
    else:
        raise cv.Invalid(
            f"{CONF_FORCE_EMULATE} contradicts {CONF_EMULATE_WALL_PANEL}; remove it"
        )
    _LOGGER.warning(
        "%s is deprecated and works until the end of 2027; %s",
        CONF_FORCE_EMULATE,
        advice,
    )
    return config


def validate_protocol(config):
    is_dry = config.get(CONF_PROTOCOL, None) == PROTOCOL_DRYCONTACT
    has_open = CONF_DRY_CONTACT_OPEN_SENSOR in config
    has_close = CONF_DRY_CONTACT_CLOSE_SENSOR in config
    has_encoder = CONF_ENCODER_SENSOR in config

    if (
        config[CONF_EMULATE_WALL_PANEL] != EMULATE_AUTO
        and config.get(CONF_PROTOCOL) != PROTOCOL_SECPLUSV1
    ):
        raise cv.Invalid(
            f"{CONF_EMULATE_WALL_PANEL} is only valid with protocol secplusv1"
        )

    if is_dry:
        if has_encoder:
            if has_open or has_close:
                raise cv.Invalid(
                    "drycontact protocol cannot use limit switch sensors "
                    "and encoder_sensor simultaneously"
                )
        elif not (has_open and has_close):
            raise cv.Invalid(
                "drycontact protocol requires either both "
                "dry_contact_open_sensor and dry_contact_close_sensor, "
                "or encoder_sensor"
            )
    elif has_open or has_close:
        raise cv.Invalid(
            "dry_contact_open_sensor and dry_contact_close_sensor are only valid "
            "when using protocol drycontact"
        )

    has_pin_a = CONF_ENCODER_PIN_A in config
    has_pin_b = CONF_ENCODER_PIN_B in config
    if has_encoder:
        if not (has_pin_a and has_pin_b):
            raise cv.Invalid(
                "encoder_sensor requires both encoder_pin_a and "
                "encoder_pin_b to be defined in the ratgdo: config"
            )
    elif has_pin_a or has_pin_b:
        raise cv.Invalid(
            "encoder_pin_a and encoder_pin_b are only valid when using encoder_sensor"
        )
    return config


# Baud rate and parity of each serial protocol: the ESP32 driver gets them as defines, and an ESP8266's
# uart: block has to have them
_UART_SETTINGS = {
    PROTOCOL_SECPLUSV1: (1200, "EVEN"),
    PROTOCOL_SECPLUSV2: (9600, "NONE"),
}


def validate_uart(config):
    """On ESP8266 the serial protocols run on ESPHome's software UART from a uart: block."""
    if not CORE.is_esp8266 or config[CONF_PROTOCOL] not in _UART_SETTINGS:
        if CONF_UART_ID in config:
            raise cv.Invalid(
                "uart_id is only used by Security+ on ESP8266", path=[CONF_UART_ID]
            )
        return config
    if uart.DOMAIN not in CORE.loaded_integrations:
        raise cv.Invalid(
            "ESP8266 boards need a uart: block for the garage door opener since ESPHome 2026.12.0; "
            "re-import the board yaml from https://ratgdo.github.io/esphome-ratgdo/"
        )
    if CONF_UART_ID not in config:
        config[CONF_UART_ID] = cv.use_id(uart.UARTComponent)(None)
    # The uart: block holds the same pins; ratgdo keeps them for the preamble and shutdown
    for key in (CONF_INPUT_GDO, CONF_OUTPUT_GDO):
        config[key][CONF_ALLOW_OTHER_USES] = True
    return config


# The project versions in the board YAMLs: the board's version, not the firmware's
BOARD_VERSIONS = {"2.0", "2.5", "2.5i", "32.0", "32disco"}


def source_commit(repo: Path) -> str | None:
    """Return the commit of the ratgdo checkout this component is in, None if it is in none."""
    try:
        remote = git.run_git_command(["git", "remote", "get-url", "origin"], cwd=repo)
        if not remote.removesuffix(".git").endswith("/esphome-ratgdo"):
            return None  # copied into another repository, whose commit says nothing
        return git.run_git_command(["git", "rev-parse", "--short=8", "HEAD"], cwd=repo)
    except git.GitException as err:
        _LOGGER.debug("No ratgdo commit: %s", err)
        return None


def set_project_version(repo: Path) -> None:
    """Report the commit as the project version when it is only the board's version.

    The web installer's firmware has its release number there already (set_release_version.py),
    and a version someone chose stays. So does one that ESPHome compares by order, which commits
    lack: for on_update and for the ESP32's OTA downgrade protection.
    """
    full_config = fv.full_config.get()
    project = full_config.get(CONF_ESPHOME, {}).get(CONF_PROJECT)
    framework = full_config.get("esp32", {}).get(CONF_FRAMEWORK, {})
    if (
        not project
        or not project[CONF_NAME].startswith("ratgdo.")
        or project[CONF_VERSION] not in BOARD_VERSIONS
        or CONF_ON_UPDATE in project
        or framework.get("advanced", {}).get("enable_ota_downgrade_protection")
    ):
        return
    if commit := source_commit(repo):
        project[CONF_VERSION] = commit


def _final_validate(config):
    set_project_version(Path(__file__).resolve().parents[2])
    if CONF_UART_ID not in config:
        return
    baud_rate, parity = _UART_SETTINGS[config[CONF_PROTOCOL]]
    uart.final_validate_device_schema(
        DOMAIN,
        uart_bus=CONF_UART_ID,
        baud_rate=baud_rate,
        require_tx=True,
        require_rx=True,
        data_bits=8,
        parity=parity,
        stop_bits=1,
    )(config)
    # Collision detection and shutdown use ratgdo's own GDO pins, so the UART must sit on them
    uart_config = fv.get_declaring_config(config[CONF_UART_ID])
    for uart_key, gdo_key in (
        (CONF_TX_PIN, CONF_OUTPUT_GDO),
        (CONF_RX_PIN, CONF_INPUT_GDO),
    ):
        pin = uart_config[uart_key]
        if pin[CONF_NUMBER] != config[gdo_key][CONF_NUMBER] or not pin[CONF_INVERTED]:
            raise cv.Invalid(
                f"The uart {uart_key} must use the {gdo_key} with inverted: true",
                path=[CONF_UART_ID],
            )


FINAL_VALIDATE_SCHEMA = _final_validate


CONFIG_SCHEMA = cv.All(
    cv.require_esphome_version(2026, 12, 0),
    translate_obst_sleep_low,
    translate_force_emulate,
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(RATGDO),
            cv.Optional(
                CONF_OUTPUT_GDO, default=DEFAULT_OUTPUT_GDO
            ): pins.gpio_output_pin_schema,
            cv.Optional(
                CONF_INPUT_GDO, default=DEFAULT_INPUT_GDO
            ): pins.gpio_input_pin_schema,
            cv.Optional(CONF_INPUT_OBST, default=DEFAULT_INPUT_OBST): cv.Any(
                cv.none, validate_input_obst_pin
            ),
            cv.Optional(CONF_DISCRETE_OPEN_PIN): pins.gpio_output_pin_schema,
            cv.Optional(CONF_DISCRETE_CLOSE_PIN): pins.gpio_output_pin_schema,
            # The opener has separate Open and Close terminals wired to the discrete outputs
            # (three-button control); otherwise OPEN and CLOSE are a press of the one button
            cv.Optional(CONF_DISCRETE_CONTROLS, default=False): cv.boolean,
            # The hub runs only one automation
            cv.Optional(CONF_ON_SYNC_FAILED): automation.validate_automation(
                single=True
            ),
            cv.Optional(CONF_PROTOCOL, default=PROTOCOL_SECPLUSV2): cv.All(
                vol.In(SUPPORTED_PROTOCOLS)
            ),
            cv.Optional(
                CONF_EMULATE_WALL_PANEL, default=EMULATE_AUTO
            ): validate_emulate_wall_panel,
            # cv.Inclusive(CONF_DRY_CONTACT_OPEN_SENSOR,CONF_DRY_CONTACT_SENSOR_GROUP): cv.use_id(binary_sensor.BinarySensor),
            # cv.Inclusive(CONF_DRY_CONTACT_CLOSE_SENSOR,CONF_DRY_CONTACT_SENSOR_GROUP): cv.use_id(binary_sensor.BinarySensor),
            cv.Optional(CONF_DRY_CONTACT_OPEN_SENSOR): cv.use_id(
                binary_sensor.BinarySensor
            ),
            cv.Optional(CONF_DRY_CONTACT_CLOSE_SENSOR): cv.use_id(
                binary_sensor.BinarySensor
            ),
            cv.Optional(CONF_ENCODER_PIN_A): pins.internal_gpio_input_pin_schema,
            cv.Optional(CONF_ENCODER_PIN_B): pins.internal_gpio_input_pin_schema,
            cv.Optional(CONF_ENCODER_SENSOR): cv.use_id(RATGDOEncoderSensor),
            cv.Optional(CONF_UART_ID): cv.use_id(uart.UARTComponent),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    validate_protocol,
    validate_uart,
)


def validate_hub_has_encoder(config: ConfigType, entity: str) -> None:
    """Raise cv.Invalid unless the ratgdo hub ``config`` points at has an encoder.

    For final validation of a child entity that needs the encoder code compiled in.
    """
    hub = fv.get_declaring_config(config[CONF_RATGDO_ID])
    if CONF_ENCODER_SENSOR not in hub:
        raise cv.Invalid(
            f"The {entity} requires an encoder to be configured on the main ratgdo component."
        )


def _validate_hub_protocol(config: ConfigType, entity: str, *protocols: str) -> None:
    """Raise cv.Invalid unless the ratgdo hub ``config`` points at uses one of ``protocols``."""
    hub = fv.get_declaring_config(config[CONF_RATGDO_ID])
    if hub[CONF_PROTOCOL] not in protocols:
        raise cv.Invalid(f"The {entity} requires protocol {' or '.join(protocols)}.")


def validate_hub_is_secplusv2(config: ConfigType, entity: str) -> None:
    """For final validation of a child entity that only Security+ 2.0 supports."""
    _validate_hub_protocol(config, entity, PROTOCOL_SECPLUSV2)


def validate_hub_is_secplus(config: ConfigType, entity: str) -> None:
    """For final validation of a child entity that dry contact, which only takes door commands, does not support."""
    _validate_hub_protocol(config, entity, PROTOCOL_SECPLUSV1, PROTOCOL_SECPLUSV2)


def validate_has_distance(entity: str) -> None:
    """Raise cv.Invalid unless a ratgdo distance sensor is configured.

    For final validation of a child entity that works from the distance.
    """
    if not is_distance_enabled():
        raise cv.Invalid(f"The {entity} requires a ratgdo sensor of type distance.")


# Child entities without a class of their own publish their first state from the hub's setup()
# and log their config from its dump_config(); both hooks are declared under one define.
ENTITY_SETUP = cg.HubFunction(
    "entity_setup", cg.void, [], define="RATGDO_USE_ENTITY_PUBLISHERS"
)
ENTITY_DUMP = cg.HubFunction(
    "entity_dump",
    cg.void,
    [(cg.const_char_ptr, "log_tag")],
    define="RATGDO_USE_ENTITY_PUBLISHERS",
)
DUMP_TAG = ENTITY_DUMP.param("log_tag")


def add_entity_dump(hub, log_fn, label: str, var) -> None:
    """Print an entity's config from the hub's dump_config() with ESPHome's log_<platform>() helper."""
    ENTITY_DUMP.add(
        hub,
        log_fn(
            DUMP_TAG,
            "  ",
            cg.RawExpression(f'LOG_STR_LITERAL("RATGDO {label}")'),
            automation.parent_ref(var),
        ),
    )


RATGDO_CLIENT_SCHMEA = cv.Schema(
    {
        cv.GenerateID(CONF_RATGDO_ID): cv.use_id(RATGDO),
    }
)


async def register_ratgdo_child(var, config):
    """Point a child at its hub and return the hub."""
    return await cg.add_variable(var.set_parent, config[CONF_RATGDO_ID])


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await cg.add_pin(var.set_output_gdo_pin, config[CONF_OUTPUT_GDO])
    await cg.add_pin(var.set_input_gdo_pin, config[CONF_INPUT_GDO])
    await cg.add_pin(var.set_input_obst_pin, config[CONF_INPUT_OBST])
    await cg.add_variable(
        var.set_dry_contact_open_sensor, config.get(CONF_DRY_CONTACT_OPEN_SENSOR)
    )
    await cg.add_variable(
        var.set_dry_contact_close_sensor, config.get(CONF_DRY_CONTACT_CLOSE_SENSOR)
    )
    # Loads nothing: the encoder sensor's setup() does (setup_encoder_sensor())
    await cg.add_variable(var.set_encoder_sensor, config.get(CONF_ENCODER_SENSOR))
    await cg.add_pin(var.set_encoder_pin_a, config.get(CONF_ENCODER_PIN_A))
    await cg.add_pin(var.set_encoder_pin_b, config.get(CONF_ENCODER_PIN_B))

    if conf := config.get(CONF_ON_SYNC_FAILED):
        cg.add_define("RATGDO_USE_ON_SYNC_FAILED")
        await automation.build_callback_automation(
            var,
            "set_on_sync_failed",
            [],
            conf,
            params=[],  # a plain function, also for actions that need objects
        )

    if CORE.is_esp32 and not CORE.using_arduino:
        from esphome.components import esp32

        esp32.include_builtin_idf_component("esp_driver_rmt")
        esp32.add_idf_component(
            name="secplus",
            repo="https://github.com/ratgdo/secplus.git",
            ref="a4036e02b5d4c834961eced034773088074efb00",  # add-esp-idf-support
        )
    else:
        cg.add_library(
            name="secplus",
            repository="https://github.com/ratgdo/secplus#f98c3220356c27717a25102c0b35815ebbd26ccc",
            version=None,
        )
    if await cg.add_variable(var.set_uart, config.get(CONF_UART_ID)) is not None:
        # The Security+ 2.0 preamble holds TX at the break level
        uart.request_tx_break()

    if settings := _UART_SETTINGS.get(config[CONF_PROTOCOL]):
        baud_rate, parity = settings
        cg.add_define("RATGDO_UART_BAUD_RATE", baud_rate)
        cg.add_define("RATGDO_UART_PARITY_BITS", int(parity != "NONE"))

    if config[CONF_PROTOCOL] == PROTOCOL_SECPLUSV1:
        cg.add_build_flag("-DPROTOCOL_SECPLUSV1")
    elif config[CONF_PROTOCOL] == PROTOCOL_SECPLUSV2:
        cg.add_build_flag("-DPROTOCOL_SECPLUSV2")
        # The auto close time select's times, for ttc_limit_option_seconds()
        cg.add_define(
            "RATGDO_TTC_LIMIT_MINUTES", cg.ArrayInitializer(*TTC_LIMIT_MINUTES)
        )
        cg.add_define("RATGDO_TTC_LIMIT_OPTION_COUNT", len(TTC_LIMIT_MINUTES))
    elif config[CONF_PROTOCOL] == PROTOCOL_DRYCONTACT:
        cg.add_build_flag("-DPROTOCOL_DRYCONTACT")

    if define := EMULATE_DEFINES.get(config[CONF_EMULATE_WALL_PANEL]):
        cg.add_define(define)

    # The one place the vehicle sensor code is compiled in; the LED switch and the beeper check
    # the same has_vehicle_sensors() before they add to vehicle_arriving
    if has_vehicle_sensors():
        cg.add_define("RATGDO_USE_VEHICLE_SENSORS")
        DOOR_STATE_PUBLISHER.add(
            var,
            automation.parent_ref(var).door_changed(
                DOOR_STATE_PUBLISHER.param("state")
            ),
        )

    # Emit the observables' defines after all children register
    CORE.add_job(_emit_subscriber_defines)

    await cg.add_pin(var.set_discrete_open_pin, config.get(CONF_DISCRETE_OPEN_PIN))
    await cg.add_pin(var.set_discrete_close_pin, config.get(CONF_DISCRETE_CLOSE_PIN))
    if config[CONF_DISCRETE_CONTROLS]:
        cg.add(var.set_discrete_controls(True))
