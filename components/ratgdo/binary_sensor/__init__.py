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


# Binary sensor type -> (the hub's state enum, the value that reads as on)
TYPES = {
    "motion": ("MotionState", "DETECTED"),
    "obstruction": ("ObstructionState", "OBSTRUCTED"),
    "motor": ("MotorState", "ON"),
    "button": ("ButtonState", "PRESSED"),
    "manually_operated": ("ManuallyOperatedState", "YES"),
    "vehicle_detected": ("VehicleDetectedState", "YES"),
    "vehicle_arriving": ("VehicleArrivingState", "YES"),
    "vehicle_leaving": ("VehicleLeavingState", "YES"),
}
_STATES = {
    key: ratgdo_ns.enum(state, is_class=True) for key, (state, _) in TYPES.items()
}

# One generated function per type, subscribed through the hub's set_<type>_publisher()
PUBLISHERS = {
    key: cg.HubFunction(key, cg.void, [(state, "state")])
    for key, state in _STATES.items()
}

# Types whose hub observable is sized by its subscriber count
_SUBSCRIBE = {
    "manually_operated": subscribe_manually_operated,
    "vehicle_detected": subscribe_vehicle_detected,
    "vehicle_arriving": subscribe_vehicle_arriving,
    "vehicle_leaving": subscribe_vehicle_leaving,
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
    sensor_type = config[CONF_TYPE]
    var = await binary_sensor.new_binary_sensor(config)
    hub = await cg.get_variable(config[CONF_RATGDO_ID])
    publisher = PUBLISHERS[sensor_type]
    is_on = publisher.param("state") == getattr(
        _STATES[sensor_type], TYPES[sensor_type][1]
    )
    publisher.add(hub, parent_ref(var).publish_state(is_on))
    if sensor_type == "vehicle_detected":
        publisher.add(hub, parent_ref(hub).presence_change(is_on))
    # The motor sensor stays unknown until the opener reports it
    if sensor_type != "motor":
        ENTITY_SETUP.add(hub, parent_ref(var).publish_initial_state(False))
    label = sensor_type.replace("_", " ").title()
    ENTITY_DUMP.add(
        hub,
        binary_sensor.binary_sensor_ns.log_binary_sensor(
            DUMP_TAG,
            "  ",
            cg.RawExpression(f'LOG_STR_LITERAL("RATGDO {label}")'),
            parent_ref(var),
        ),
    )

    if sensor_type in VEHICLE_SENSOR_TYPES:
        cg.add_define("RATGDO_USE_VEHICLE_SENSORS")
    if (subscribe := _SUBSCRIBE.get(sensor_type)) is not None:
        subscribe()
