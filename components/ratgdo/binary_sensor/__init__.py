from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import binary_sensor
import esphome.config_validation as cv
from esphome.const import CONF_TYPE

from .. import (
    CONF_RATGDO_ID,
    ENTITY_SETUP,
    RATGDO_CLIENT_SCHMEA,
    VEHICLE_ARRIVING_PUBLISHER,
    VEHICLE_SENSOR_TYPES,
    add_entity_dump,
    is_distance_enabled,
    observe,
    ratgdo_ns,
    unique_type_validator,
    validate_hub_has_encoder,
    validate_hub_is_secplusv2,
)

DEPENDENCIES = ["ratgdo"]


# Binary sensor type -> (the hub's state enum, the value that reads as on)
TYPES = {
    "motion": ("MotionState", "DETECTED"),
    "obstruction": ("ObstructionState", "OBSTRUCTED"),
    "motor": ("MotorState", "ON"),
    "button": ("ButtonState", "PRESSED"),
    "light_button": ("ButtonState", "PRESSED"),
    "manually_operated": ("ManuallyOperatedState", "YES"),
    "vehicle_detected": ("VehicleDetectedState", "YES"),
    "vehicle_arriving": ("VehicleArrivingState", "YES"),
    "vehicle_leaving": ("VehicleLeavingState", "YES"),
}
_STATES = {
    key: ratgdo_ns.enum(state, is_class=True) for key, (state, _) in TYPES.items()
}

# One generated function per type, subscribed through the hub's set_<type>_publisher();
# vehicle_arriving's is shared with the LED switch and the beeper output
PUBLISHERS = {
    key: cg.HubFunction(key, cg.void, [(state, "state")])
    for key, state in _STATES.items()
    if key != "vehicle_arriving"
}
PUBLISHERS["vehicle_arriving"] = VEHICLE_ARRIVING_PUBLISHER

# The hub state each type subscribes to (see OPTIONAL_OBSERVABLES)
_OBSERVED = {
    "motion": "motion_state",
    "obstruction": "obstruction_state",
    "motor": "motor_state",
    "button": "button_state",
    "light_button": "light_button_state",
    "manually_operated": "manually_operated",
    "vehicle_detected": "vehicle_detected",
    "vehicle_arriving": "vehicle_arriving",
    "vehicle_leaving": "vehicle_leaving",
}


CONFIG_SCHEMA = cv.All(
    binary_sensor.binary_sensor_schema()
    .extend(
        {
            cv.Required(CONF_TYPE): cv.one_of(*TYPES, lower=True),
        }
    )
    .extend(RATGDO_CLIENT_SCHMEA),
    unique_type_validator("binary_sensor", "binary sensor"),
)


def final_validate(config):
    if config[CONF_TYPE] == "manually_operated":
        validate_hub_has_encoder(config, "manually_operated binary sensor")
    if config[CONF_TYPE] == "light_button":
        validate_hub_is_secplusv2(config, "light_button binary sensor")
    if config[CONF_TYPE] in VEHICLE_SENSOR_TYPES and not is_distance_enabled():
        raise cv.Invalid(
            f"The {config[CONF_TYPE]} binary sensor requires a ratgdo sensor of type distance."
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
    add_entity_dump(
        hub,
        binary_sensor.binary_sensor_ns.log_binary_sensor,
        sensor_type.replace("_", " ").title(),
        var,
    )

    observe(_OBSERVED[sensor_type])
