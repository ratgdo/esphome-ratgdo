from dataclasses import dataclass

from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import binary_sensor
import esphome.config_validation as cv
from esphome.const import CONF_ID
import esphome.final_validate as fv
from esphome.types import ConfigType

from .. import (
    CONF_ENCODER_PIN_A,
    CONF_ENCODER_SENSOR,
    CONF_RATGDO_ID,
    DUMP_TAG,
    ENTITY_DUMP,
    ENTITY_SETUP,
    RATGDO_CLIENT_SCHMEA,
    ratgdo_ns,
    subscribe_manually_operated,
    subscribe_vehicle_arriving,
    subscribe_vehicle_detected,
    subscribe_vehicle_leaving,
    validate_unique,
)

DEPENDENCIES = ["ratgdo"]

CONF_TYPE = "type"


@dataclass(frozen=True)
class _Type:
    state: str  # the hub's state enum
    on: str  # the enum value that reads as on
    label: str  # dump_config name


TYPES = {
    "motion": _Type("MotionState", "DETECTED", "Motion"),
    "obstruction": _Type("ObstructionState", "OBSTRUCTED", "Obstruction"),
    "motor": _Type("MotorState", "ON", "Motor"),
    "button": _Type("ButtonState", "PRESSED", "Button"),
    "manually_operated": _Type("ManuallyOperatedState", "YES", "Manually Operated"),
    "vehicle_detected": _Type("VehicleDetectedState", "YES", "Vehicle Detected"),
    "vehicle_arriving": _Type("VehicleArrivingState", "YES", "Vehicle Arriving"),
    "vehicle_leaving": _Type("VehicleLeavingState", "YES", "Vehicle Leaving"),
}

# One generated function per type, subscribed through the hub's set_<type>_publisher()
PUBLISHERS = {
    key: cg.HubFunction(
        key, cg.void, [(ratgdo_ns.enum(type_.state, is_class=True), "state")]
    )
    for key, type_ in TYPES.items()
}

# Sensor types that require vehicle sensor support
VEHICLE_SENSOR_TYPES = {"vehicle_detected", "vehicle_arriving", "vehicle_leaving"}


def validate_unique_type(config: ConfigType) -> ConfigType:
    """Validate that each sensor type is only used once."""
    sensor_type = config[CONF_TYPE]
    validate_unique(
        "binary_sensor",
        sensor_type,
        f"Only one binary sensor of type '{sensor_type}' is allowed",
    )
    return config


CONFIG_SCHEMA = cv.All(
    binary_sensor.binary_sensor_schema()
    .extend(
        {
            cv.Required(CONF_TYPE): cv.one_of(*TYPES, lower=True),
        }
    )
    .extend(RATGDO_CLIENT_SCHMEA),
    validate_unique_type,
)


def final_validate(config):
    if config[CONF_TYPE] == "manually_operated":
        ratgdo_id = config.get(CONF_RATGDO_ID)
        try:
            full_cfg = fv.full_config.get()
            ratgdo_configs = full_cfg.get("ratgdo", [])
        except LookupError:
            raise cv.Invalid(
                "Internal error: full_config contextvar is unavailable. "
                "Cannot validate manually_operated sensor without access to the full configuration."
            )

        if isinstance(ratgdo_configs, dict):
            ratgdo_configs = [ratgdo_configs]

        found_ratgdo = False
        has_encoder = False
        for cfg in ratgdo_configs:
            if cfg.get(CONF_ID) == ratgdo_id:
                found_ratgdo = True
                has_encoder = CONF_ENCODER_SENSOR in cfg or CONF_ENCODER_PIN_A in cfg
                break

        if not found_ratgdo:
            raise cv.Invalid(
                f"ratgdo component '{ratgdo_id}' not found in configuration."
            )
        if not has_encoder:
            raise cv.Invalid(
                "The manually_operated binary sensor requires an encoder to be configured "
                "on the main ratgdo component."
            )
    return config


FINAL_VALIDATE_SCHEMA = cv.All(final_validate)


async def to_code(config):
    var = await binary_sensor.new_binary_sensor(config)
    hub = await cg.get_variable(config[CONF_RATGDO_ID])
    type_ = TYPES[config[CONF_TYPE]]
    publisher = PUBLISHERS[config[CONF_TYPE]]
    is_on = cg.RawExpression(
        f"{publisher.param('state')} == esphome::ratgdo::{type_.state}::{type_.on}"
    )
    publisher.add(hub, parent_ref(var).publish_state(is_on))
    if config[CONF_TYPE] == "vehicle_detected":
        publisher.add(hub, parent_ref(hub).presence_change(is_on))
    # The motor sensor stays unknown until the opener reports it
    if config[CONF_TYPE] != "motor":
        ENTITY_SETUP.add(hub, parent_ref(var).publish_initial_state(False))
    ENTITY_DUMP.add(
        hub,
        binary_sensor.binary_sensor_ns.log_binary_sensor(
            DUMP_TAG,
            "",
            cg.RawExpression(f'LOG_STR_LITERAL("RATGDO {type_.label}")'),
            parent_ref(var),
        ),
    )

    # Add defines for enabled features and register observable subscriptions
    sensor_type = config[CONF_TYPE]
    if sensor_type in VEHICLE_SENSOR_TYPES:
        cg.add_define("RATGDO_USE_VEHICLE_SENSORS")
    if sensor_type == "vehicle_detected":
        subscribe_vehicle_detected()
    elif sensor_type == "vehicle_arriving":
        subscribe_vehicle_arriving()
    elif sensor_type == "vehicle_leaving":
        subscribe_vehicle_leaving()
    elif sensor_type == "manually_operated":
        subscribe_manually_operated()
