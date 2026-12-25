from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import binary_sensor
import esphome.config_validation as cv
from esphome.const import CONF_TYPE
from esphome.types import ConfigType

from .. import (
    CONF_RATGDO_ID,
    ENTITY_SETUP,
    RATGDO_CLIENT_SCHMEA,
    VEHICLE_ARRIVING_PUBLISHER,
    VEHICLE_SENSOR_TYPES,
    ObservingPublisher,
    add_entity_dump,
    ratgdo_ns,
    unique_type_validator,
    validate_has_distance,
    validate_hub_has_encoder,
    validate_hub_is_secplus,
    validate_hub_is_secplusv2,
)

DEPENDENCIES = ["ratgdo"]


# Binary sensor type -> (the hub's state enum, the value that reads as on, the observable)
TYPES = {
    "motion": ("MotionState", "DETECTED", "motion_state"),
    "obstruction": ("ObstructionState", "OBSTRUCTED", "obstruction_state"),
    "close_refused": ("CloseRefusedState", "YES", "close_refused"),
    "motor": ("MotorState", "ON", "motor_state"),
    "button": ("ButtonState", "PRESSED", "button_state"),
    "light_button": ("ButtonState", "PRESSED", "light_button_state"),
    "manually_operated": ("ManuallyOperatedState", "YES", "manually_operated"),
    "vehicle_detected": ("VehicleDetectedState", "YES", "vehicle_detected"),
    "vehicle_arriving": ("VehicleArrivingState", "YES", "vehicle_arriving"),
    "vehicle_leaving": ("VehicleLeavingState", "YES", "vehicle_leaving"),
}
_STATES = {
    key: ratgdo_ns.enum(state, is_class=True) for key, (state, _, _) in TYPES.items()
}

# One generated function per type, subscribed through the hub's set_<type>_publisher();
# vehicle_arriving's is shared with the LED switch and the beeper output
PUBLISHERS = {
    key: ObservingPublisher(key, state, observable=TYPES[key][2])
    for key, state in _STATES.items()
    if key != "vehicle_arriving"
}
PUBLISHERS["vehicle_arriving"] = VEHICLE_ARRIVING_PUBLISHER


CONFIG_SCHEMA = (
    binary_sensor.binary_sensor_schema()
    .extend(
        {
            cv.Required(CONF_TYPE): cv.one_of(*TYPES, lower=True),
        }
    )
    .extend(RATGDO_CLIENT_SCHMEA)
)


def final_validate(config: ConfigType) -> None:
    if config[CONF_TYPE] == "manually_operated":
        validate_hub_has_encoder(config, "manually_operated binary sensor")
    if config[CONF_TYPE] in ("close_refused", "light_button", "motor"):
        validate_hub_is_secplusv2(config, f"{config[CONF_TYPE]} binary sensor")
    if config[CONF_TYPE] == "motion":
        validate_hub_is_secplus(config, "motion binary sensor")
    if config[CONF_TYPE] in VEHICLE_SENSOR_TYPES:
        validate_has_distance(f"{config[CONF_TYPE]} binary sensor")


FINAL_VALIDATE_SCHEMA = cv.All(unique_type_validator("binary_sensor"), final_validate)


async def to_code(config):
    sensor_type = config[CONF_TYPE]
    var = await binary_sensor.new_binary_sensor(config)
    hub = await cg.get_variable(config[CONF_RATGDO_ID])
    publisher = PUBLISHERS[sensor_type]
    is_on = publisher.param("state") == getattr(
        _STATES[sensor_type], TYPES[sensor_type][1]
    )
    publisher.add(hub, parent_ref(var).publish_state(is_on))
    # The motor sensor stays unknown until the opener reports it
    if sensor_type != "motor":
        ENTITY_SETUP.add(hub, parent_ref(var).publish_initial_state(False))
    add_entity_dump(
        hub,
        binary_sensor.binary_sensor_ns.log_binary_sensor,
        sensor_type.replace("_", " ").title(),
        var,
    )
