from collections.abc import Callable, Container
from functools import partial
import logging
from pathlib import Path

from esphome import automation, git, pins
import esphome.codegen as cg
from esphome.components import binary_sensor, sensor, uart
from esphome.components.const import CONF_ENABLE_OTA_DOWNGRADE_PROTECTION
import esphome.config_validation as cv
from esphome.const import (
    CONF_ADVANCED,
    CONF_ALLOW_OTHER_USES,
    CONF_DISTANCE,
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
    KEY_ESP32,
)
from esphome.core import CORE, core_data_accessor
from esphome.coroutine import CoroPriority, coroutine_with_priority
import esphome.final_validate as fv
from esphome.types import ConfigType

# ratgdo.h includes binary_sensor.h
AUTO_LOAD = ["binary_sensor"]
DEPENDENCIES = ["preferences"]

DOMAIN = "ratgdo"

_LOGGER = logging.getLogger(__name__)

ratgdo_ns = cg.esphome_ns.namespace("ratgdo")
RATGDO = ratgdo_ns.class_("RATGDOComponent", cg.Component)


# The names of the hub values an entity shows, for one run of ESPHome
_observed = core_data_accessor(DOMAIN, set[str])


# Security+ 2.0: the opener's auto close time, a sensor and a select type
CONF_TTC_LIMIT = "ttc_limit"
# The select's times in minutes, Off first; the C++ table is generated from it
TTC_LIMIT_MINUTES = (0, 1, 5, 10, 15, 20, 30, 60, 90)

# Hub values that publish their changes only when an entity shows them; each
# gets a RATGDO_<NAME>_OBSERVED define, set through its ObservingPublisher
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
    "manually_operated_state",
    "opening_duration",
    "closing_duration",
    "rolling_code_counter",
    "distance",
    "vehicle_detected_state",
    "vehicle_arriving_state",
    "vehicle_leaving_state",
)


class ObservingPublisher(cg.HubFunction):
    """The generated publish_<name>() the hub calls with a new value of ``name``. An item
    added to it marks the value as observed."""

    def __init__(
        self,
        name: str,
        value_type: cg.MockObj,
        parameter: str = "state",
    ) -> None:
        # A wrong name fails on import
        assert name in OPTIONAL_OBSERVABLES, name
        super().__init__(
            name,
            cg.void,
            [(value_type, parameter)],
            # direct= asks for one; the hub goes by the value's RATGDO_<NAME>_OBSERVED
            define="RATGDO_USE_PUBLISHERS",
            direct=getattr(ratgdo_ns, f"publish_{name}"),
        )
        self._observable = name  # HubFunction keeps it too, but as a private attribute

    def add(self, hub: cg.MockObj, item: cg.Expression | cg.Statement) -> None:
        super().add(hub, item)
        _observed().add(self._observable)


# The cover and the vehicle sensors. It runs for a new door position too, which the cover reads from the hub
DoorState = ratgdo_ns.enum("DoorState", is_class=True)
DOOR_STATE_PUBLISHER = ObservingPublisher("door_state", DoorState)
# The obstruction binary sensor and the vehicle sensors (for fast-tracking departure after a beam break)
ObstructionState = ratgdo_ns.enum("ObstructionState", is_class=True)
OBSTRUCTION_STATE_PUBLISHER = ObservingPublisher("obstruction_state", ObstructionState)

# Shared by every entity that shows ttc_state, so one generated function. Security+ 2.0 only.
TtcState = ratgdo_ns.enum("TtcState", is_class=True)
TTC_STATE_PUBLISHER = ObservingPublisher("ttc_state", TtcState)
# The same for ttc_limit and ttc_countdown
TTC_LIMIT_PUBLISHER = ObservingPublisher("ttc_limit", cg.uint16, "value")
TTC_COUNTDOWN_PUBLISHER = ObservingPublisher("ttc_countdown", cg.uint16, "value")


# The vehicle_arriving binary sensor, the LED switch and the beeper output all add to this one
VehicleArrivingState = ratgdo_ns.enum("VehicleArrivingState", is_class=True)
VEHICLE_ARRIVING_PUBLISHER = ObservingPublisher(
    "vehicle_arriving_state", VehicleArrivingState
)
# Binary sensor types that compile in the vehicle sensors (RATGDO_USE_VEHICLE_SENSORS)
VEHICLE_SENSOR_TYPES = {"vehicle_detected", "vehicle_arriving", "vehicle_leaving"}


def has_vehicle_sensors() -> bool:
    """Whether a ratgdo vehicle binary sensor is configured, so vehicle_arriving exists."""
    return not VEHICLE_SENSOR_TYPES.isdisjoint(configured_types("binary_sensor"))


def has_encoder() -> bool:
    """Whether the hub has a door encoder."""
    # Only here: an encoder sensor entity is refused without encoder_sensor
    return CONF_ENCODER_SENSOR in CORE.config[DOMAIN]


def unique_type_validator(platform: str) -> Callable[[ConfigType], ConfigType]:
    """Return a final validator that allows each `type:` only once on a platform."""
    return fv.unique_platform_key(
        domain=platform,
        platform=DOMAIN,
        keys=(CONF_TYPE,),
        message=f"Only one {platform.replace('_', ' ')} of type '{{type}}' is allowed",
    )


@coroutine_with_priority(CoroPriority.FINAL)
async def _emit_observed_defines() -> None:
    """Emit which hub values an entity shows, once all children registered."""
    observed = _observed()
    for name in OPTIONAL_OBSERVABLES:
        cg.add_define(f"RATGDO_{name.upper()}_OBSERVED", int(name in observed))


CONF_OUTPUT_GDO_PIN = "output_gdo_pin"
DEFAULT_OUTPUT_GDO = (
    "D4"  # D4 red control terminal / GarageDoorOpener (UART1 TX) pin is D4 on D1 Mini
)
CONF_INPUT_GDO_PIN = "input_gdo_pin"
DEFAULT_INPUT_GDO = (
    "D2"  # D2 red control terminal / GarageDoorOpener (UART1 RX) pin is D2 on D1 Mini
)
CONF_INPUT_OBST_PIN = "input_obst_pin"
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
            CONF_INPUT_OBST_PIN,
            value[CONF_NUMBER],
        )
        return value
    # Remove once saved v3.2 configs have had a release cycle to add mode and inverted
    _LOGGER.warning(
        "%s: GPIO4 on a v3.2 board needs mode: INPUT_PULLUP and inverted: true; "
        "applying them, set them in your config (see Troubleshooting in the README). "
        "On another board, set inverted: false to keep the pin as it is",
        CONF_INPUT_OBST_PIN,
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
    pin = config.get(CONF_INPUT_OBST_PIN, DEFAULT_INPUT_OBST)
    if pin is None:  # no obstruction sensor, nothing to apply
        return config
    if isinstance(pin, dict) and (CONF_INVERTED in pin or CONF_MODE in pin):
        _LOGGER.warning(
            "%s is ignored because %s sets mode or inverted; remove it",
            CONF_OBST_SLEEP_LOW,
            CONF_INPUT_OBST_PIN,
        )
        return config
    pin = dict(pin) if isinstance(pin, dict) else {CONF_NUMBER: pin}
    pin[CONF_INVERTED] = not sleep_low
    applied = f"inverted: {str(not sleep_low).lower()}"
    if CORE.is_esp32 and not sleep_low:
        pin[CONF_MODE] = "INPUT_PULLUP"
        applied += ", mode: INPUT_PULLUP"
    config[CONF_INPUT_OBST_PIN] = pin
    _LOGGER.warning(
        "%s is deprecated and works until the end of 2027; applied it as %s on "
        "%s. Set that on %s and remove %s (see Troubleshooting in the README)",
        CONF_OBST_SLEEP_LOW,
        applied,
        CONF_INPUT_OBST_PIN,
        CONF_INPUT_OBST_PIN,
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

# Every protocol the option offers, with the sources only it needs
_PROTOCOL_SOURCE_FILES = {
    PROTOCOL_SECPLUSV1: ("secplus1.cpp",),
    PROTOCOL_SECPLUSV2: ("secplus2.cpp", "hub_secplus2.cpp", "ttc_limit_options.cpp"),
    PROTOCOL_DRYCONTACT: ("dry_contact.cpp",),
}


def releases_line_in_hang() -> bool:
    """Whether the board gets LineRelease: a hang can hold the line as if the wall button were held."""
    # Security+ 2.0 rarely sends, and its openers do not take a held line as a press
    return CORE.is_esp8266 and CORE.config[DOMAIN][CONF_PROTOCOL] != PROTOCOL_SECPLUSV2


def line_release_masks(config: ConfigType) -> tuple[int, int]:
    """Return the GPIOs LineRelease drives low and those it drives high, as register masks."""
    if config[CONF_PROTOCOL] == PROTOCOL_SECPLUSV1:
        # Low releases the line, whatever the pin's inversion
        return 1 << config[CONF_OUTPUT_GDO_PIN][CONF_NUMBER], 0
    # By the pin's inversion: the outputs that are released low, and those released high
    masks = [0, 0]
    for key in (CONF_OUTPUT_GDO_PIN, CONF_DISCRETE_OPEN_PIN, CONF_DISCRETE_CLOSE_PIN):
        # GPIO16 is not in these registers. On the board configs it is the discrete Open, which can only open the door
        if (pin := config.get(key)) and pin[CONF_NUMBER] < 16:
            masks[pin[CONF_INVERTED]] |= 1 << pin[CONF_NUMBER]
    return masks[0], masks[1]


def FILTER_SOURCE_FILES() -> list[str]:
    """Exclude protocol and platform sources not used by this build."""
    selected = CORE.config[DOMAIN][CONF_PROTOCOL]
    excluded = [
        source
        for protocol, sources in _PROTOCOL_SOURCE_FILES.items()
        if protocol != selected
        for source in sources
    ]
    if not CORE.is_esp32 or selected not in _UART_SETTINGS:
        excluded.append("ratgdo_uart_esp32.cpp")
    if not releases_line_in_hang():
        excluded.append("line_release_esp8266.cpp")
    if not has_encoder():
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


def filter_source_files_from_types(
    domain: str, files: dict[str, Container[str]]
) -> Callable[[], list[str]]:
    """Return a platform's FILTER_SOURCE_FILES: each file is built only for the types it names."""

    def filter_source_files() -> list[str]:
        types = configured_types(domain)
        return [
            file
            for file, used_by in files.items()
            if not any(type_ in used_by for type_ in types)
        ]

    return filter_source_files


CONF_DRY_CONTACT_OPEN_SENSOR = "dry_contact_open_sensor"
CONF_DRY_CONTACT_CLOSE_SENSOR = "dry_contact_close_sensor"
CONF_ENCODER_PIN_A = "encoder_pin_a"
CONF_ENCODER_PIN_B = "encoder_pin_b"
CONF_ENCODER_SENSOR = "encoder_sensor"
# Here and not in the sensor platform, which imports this module
RATGDOEncoderSensor = ratgdo_ns.class_("RATGDOEncoderSensor", sensor.Sensor)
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


def validate_protocol(config: ConfigType) -> ConfigType:
    has_open = CONF_DRY_CONTACT_OPEN_SENSOR in config
    has_close = CONF_DRY_CONTACT_CLOSE_SENSOR in config
    with_encoder = CONF_ENCODER_SENSOR in config

    if (
        config[CONF_EMULATE_WALL_PANEL] != EMULATE_AUTO
        and config[CONF_PROTOCOL] != PROTOCOL_SECPLUSV1
    ):
        raise cv.Invalid(
            f"{CONF_EMULATE_WALL_PANEL} is only valid with protocol secplusv1"
        )

    if config[CONF_PROTOCOL] == PROTOCOL_DRYCONTACT:
        if with_encoder:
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
    if with_encoder:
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


# Baud rate and parity of each serial protocol: the ESP32 driver and LineRelease get them as defines, and an
# ESP8266's uart: block has to have them
_UART_SETTINGS = {
    PROTOCOL_SECPLUSV1: (1200, "EVEN"),
    PROTOCOL_SECPLUSV2: (9600, "NONE"),
}


def validate_uart(config: ConfigType) -> ConfigType:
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
    for key in (CONF_INPUT_GDO_PIN, CONF_OUTPUT_GDO_PIN):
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
    project = full_config.get(CONF_ESPHOME, {}).get(CONF_PROJECT)  # ty: ignore[missing-attribute]
    framework = full_config.get(KEY_ESP32, {}).get(CONF_FRAMEWORK, {})  # ty: ignore[missing-attribute]
    if (
        not project
        or not project[CONF_NAME].startswith("ratgdo.")
        or project[CONF_VERSION] not in BOARD_VERSIONS
        or CONF_ON_UPDATE in project
        or framework.get(CONF_ADVANCED, {}).get(CONF_ENABLE_OTA_DOWNGRADE_PROTECTION)
    ):
        return
    if commit := source_commit(repo):
        project[CONF_VERSION] = commit


def _final_validate(config: ConfigType) -> None:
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
        (CONF_TX_PIN, CONF_OUTPUT_GDO_PIN),
        (CONF_RX_PIN, CONF_INPUT_GDO_PIN),
    ):
        pin = uart_config[uart_key]
        if pin[CONF_NUMBER] != config[gdo_key][CONF_NUMBER] or not pin[CONF_INVERTED]:
            raise cv.Invalid(
                f"The uart {uart_key} must use the {gdo_key} with inverted: true",
                path=[CONF_UART_ID],
            )


FINAL_VALIDATE_SCHEMA = _final_validate


CONFIG_SCHEMA = cv.All(
    cv.require_esphome_version(2027, 1, 0),
    translate_obst_sleep_low,
    translate_force_emulate,
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(RATGDO),
            cv.Optional(
                CONF_OUTPUT_GDO_PIN, default=DEFAULT_OUTPUT_GDO
            ): pins.gpio_output_pin_schema,
            cv.Optional(
                CONF_INPUT_GDO_PIN, default=DEFAULT_INPUT_GDO
            ): pins.gpio_input_pin_schema,
            cv.Optional(CONF_INPUT_OBST_PIN, default=DEFAULT_INPUT_OBST): cv.Any(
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
            cv.Optional(CONF_PROTOCOL, default=PROTOCOL_SECPLUSV2): cv.one_of(
                *_PROTOCOL_SOURCE_FILES
            ),
            cv.Optional(
                CONF_EMULATE_WALL_PANEL, default=EMULATE_AUTO
            ): validate_emulate_wall_panel,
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


def _validate_hub_protocol(config: ConfigType, entity: str, *protocols: str) -> None:
    """Raise cv.Invalid unless the ratgdo hub ``config`` points at uses one of ``protocols``."""
    hub = fv.get_declaring_config(config[CONF_RATGDO_ID])
    if hub[CONF_PROTOCOL] not in protocols:
        raise cv.Invalid(f"The {entity} requires protocol {' or '.join(protocols)}.")


def _validate_hub_is_secplus(config: ConfigType, entity: str) -> None:
    """For final validation of a child entity that dry contact, which only takes door commands, does not support."""
    _validate_hub_protocol(config, entity, PROTOCOL_SECPLUSV1, PROTOCOL_SECPLUSV2)


def single_secplus_entity(platform: str) -> Callable[[ConfigType], ConfigType]:
    """Return a final validator for a platform with one ratgdo entity, which needs Security+."""
    return cv.All(
        fv.unique_platform_key(
            domain=platform,
            platform=DOMAIN,
            message=f"Only one RATGDO {platform} is allowed",
        ),
        partial(_validate_hub_is_secplus, entity=platform),
    )


def type_requirements(
    platform: str,
    *,
    secplus: Container[str] = (),
    secplusv2: Container[str] = (),
    encoder: Container[str] = (),
    limit_switches: Container[str] = (),
    distance: Container[str] = (),
) -> Callable[[ConfigType], ConfigType]:
    """Return a final validator for a platform where some types need more than the hub itself.

    Each keyword names the types that need: ``secplus``, either Security+ version; ``secplusv2``,
    Security+ 2.0; ``encoder``, an encoder on the hub; ``limit_switches``, dry contact without an
    encoder; ``distance``, a ratgdo distance sensor.
    """

    def validator(config: ConfigType) -> ConfigType:
        type_ = config[CONF_TYPE]
        entity = f"{type_} {platform.replace('_', ' ')}"
        if type_ in secplus:
            _validate_hub_is_secplus(config, entity)
        if type_ in secplusv2:
            _validate_hub_protocol(config, entity, PROTOCOL_SECPLUSV2)
        if type_ in encoder:
            hub = fv.get_declaring_config(config[CONF_RATGDO_ID])
            if CONF_ENCODER_SENSOR not in hub:
                raise cv.Invalid(
                    f"The {entity} requires an encoder to be configured on the main ratgdo component."
                )
        if type_ in limit_switches:
            _validate_hub_protocol(config, entity, PROTOCOL_DRYCONTACT)
            if CONF_ENCODER_SENSOR in fv.get_declaring_config(config[CONF_RATGDO_ID]):
                raise cv.Invalid(
                    f"The {entity} is for a board without an encoder, which shows what a press does."
                )
        if type_ in distance and not fv.platform_entries(
            domain="sensor", platform=DOMAIN, match={CONF_TYPE: CONF_DISTANCE}
        ):
            raise cv.Invalid(f"The {entity} requires a ratgdo sensor of type distance.")
        return config

    return validator


# What the hub does for its entities, last in its setup() and in its dump_config(). Saved values are loaded then: nothing
# earlier in the hub's or a protocol's setup() may read one
ENTITY_SETUP = cg.HubFunction(
    "entity_setup",
    cg.void,
    [],
    define="RATGDO_USE_ENTITY_SETUP",
    direct=ratgdo_ns.setup_entities,
)
ENTITY_DUMP = cg.HubFunction(
    "entity_dump",
    cg.void,
    [(cg.const_char_ptr, "log_tag")],
    define="RATGDO_USE_ENTITY_DUMP",
    direct=ratgdo_ns.dump_entities,
)
DUMP_TAG = ENTITY_DUMP.param("log_tag")


def add_entity_dump(
    hub: cg.MockObj, log_fn: cg.MockObj, label: str, var: cg.MockObj
) -> None:
    """Print an entity's config from the hub's dump_config() with ESPHome's log_<platform>() helper."""
    ENTITY_DUMP.add(
        hub,
        log_fn(
            DUMP_TAG,
            cg.shared_progmem_string("  "),
            cg.RawExpression(f'LOG_STR_LITERAL("RATGDO {label}")'),
            automation.parent_ref(var),
        ),
    )


def add_entity_setup(
    hub: cg.MockObj, log_fn: cg.MockObj, label: str, var: cg.MockObj
) -> None:
    """Run an entity's setup() from the hub's, and print its config as add_entity_dump() does."""
    ENTITY_SETUP.add(hub, automation.parent_ref(var).setup())
    add_entity_dump(hub, log_fn, label, var)


def type_label(config: ConfigType) -> str:
    """An entity's type as its name in the config dump."""
    label = config[CONF_TYPE].replace("_", " ").title()
    return label.replace(" Id", " ID").replace("Led", "LED")


RATGDO_CLIENT_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_RATGDO_ID): cv.use_id(RATGDO),
    }
)


async def register_ratgdo_child(var: cg.MockObj, config: ConfigType) -> cg.MockObj:
    """Point a child at its hub and return the hub."""
    return await cg.add_variable(var.set_parent, config[CONF_RATGDO_ID])


async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await cg.add_pin(var.set_output_gdo_pin, config[CONF_OUTPUT_GDO_PIN])
    await cg.add_pin(var.set_input_gdo_pin, config[CONF_INPUT_GDO_PIN])
    await cg.add_pin(var.set_input_obst_pin, config[CONF_INPUT_OBST_PIN])
    await cg.add_variable(
        var.set_dry_contact_open_sensor, config.get(CONF_DRY_CONTACT_OPEN_SENSOR)
    )
    await cg.add_variable(
        var.set_dry_contact_close_sensor, config.get(CONF_DRY_CONTACT_CLOSE_SENSOR)
    )
    if has_encoder():
        cg.add_define("RATGDO_USE_ENCODER")
        encoder_pins = [
            await cg.gpio_pin_expression(config[pin])
            for pin in (CONF_ENCODER_PIN_A, CONF_ENCODER_PIN_B)
        ]
        cg.add(var.setup_encoder_pins(*encoder_pins))

    if conf := config.get(CONF_ON_SYNC_FAILED):
        cg.add_define("RATGDO_USE_ON_SYNC_FAILED")
        await automation.build_callback_automation(
            var,
            "set_on_sync_failed",
            [],
            conf,
            params=[],  # a plain function, also for actions that need objects
        )

    await cg.add_variable(var.set_uart, config.get(CONF_UART_ID))

    if releases_line_in_hang():
        from esphome.components.esp8266.const import use_timer1

        use_timer1("ratgdo")
        cg.add_define("RATGDO_USE_LINE_RELEASE")
        low, high = line_release_masks(config)
        cg.add_define("RATGDO_LINE_RELEASE_LOW", low)
        cg.add_define("RATGDO_LINE_RELEASE_HIGH", high)

    if settings := _UART_SETTINGS.get(config[CONF_PROTOCOL]):
        baud_rate, parity = settings
        cg.add_define("RATGDO_UART_BAUD_RATE", baud_rate)
        cg.add_define("RATGDO_UART_PARITY_BITS", int(parity != "NONE"))

    cg.add_build_flag(f"-DPROTOCOL_{config[CONF_PROTOCOL].upper()}")
    if config[CONF_PROTOCOL] == PROTOCOL_SECPLUSV2:
        if CORE.is_esp8266:
            uart.request_tx_break()  # the preamble holds TX at the break level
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
                repository="https://github.com/ratgdo/secplus#dbf83626dd3c26b892d4ff6d3b2fc752c38be4ea",
                version=None,
            )
        # The auto close time select's times, for ttc_limit_option_seconds()
        cg.add_define(
            "RATGDO_TTC_LIMIT_MINUTES", cg.ArrayInitializer(*TTC_LIMIT_MINUTES)
        )
        cg.add_define("RATGDO_TTC_LIMIT_OPTION_COUNT", len(TTC_LIMIT_MINUTES))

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
        OBSTRUCTION_STATE_PUBLISHER.add(
            var,
            automation.parent_ref(var).obstruction_changed(
                OBSTRUCTION_STATE_PUBLISHER.param("state")
            ),
        )

    # Emit the observables' defines after all children register
    CORE.add_job(_emit_observed_defines)

    # The options are accepted on Security+ too, which has no use for them
    if config[CONF_PROTOCOL] == PROTOCOL_DRYCONTACT:
        await cg.add_pin(var.set_discrete_open_pin, config.get(CONF_DISCRETE_OPEN_PIN))
        await cg.add_pin(
            var.set_discrete_close_pin, config.get(CONF_DISCRETE_CLOSE_PIN)
        )
        if config[CONF_DISCRETE_CONTROLS]:
            cg.add(var.set_discrete_controls(True))
