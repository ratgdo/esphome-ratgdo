from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import binary_sensor
import esphome.config_validation as cv
from esphome.const import CONF_TYPE
from esphome.types import ConfigType

from .. import (
    CONF_RATGDO_ID,
    ENTITY_SETUP,
    OBSTRUCTION_STATE_PUBLISHER,
    RATGDO_CLIENT_SCHEMA,
    VEHICLE_ARRIVING_PUBLISHER,
    VEHICLE_SENSOR_TYPES,
    ObservingPublisher,
    ObstructionState,
    VehicleArrivingState,
    add_entity_dump,
    ratgdo_ns,
    type_label,
    type_requirements,
    unique_type_validator,
)

DEPENDENCIES = ["ratgdo"]


def _type(value: str, enum: str, on: str) -> tuple[ObservingPublisher, cg.MockObj]:
    state = ratgdo_ns.enum(enum, is_class=True)
    return ObservingPublisher(value, state), getattr(state, on)


# Binary sensor type -> (the publisher of its hub value, the state that reads as on)
TYPES = {
    "motion": _type("motion_state", "MotionState", "DETECTED"),
    # Shared with the vehicle sensors
    "obstruction": (OBSTRUCTION_STATE_PUBLISHER, ObstructionState.OBSTRUCTED),
    "close_refused": _type("close_refused", "CloseRefusedState", "YES"),
    "motor": _type("motor_state", "MotorState", "ON"),
    "button": _type("button_state", "ButtonState", "PRESSED"),
    "light_button": _type("light_button_state", "ButtonState", "PRESSED"),
    "manually_operated": _type(
        "manually_operated_state", "ManuallyOperatedState", "YES"
    ),
    "vehicle_detected": _type("vehicle_detected_state", "VehicleDetectedState", "YES"),
    # Shared with the LED switch and the beeper output
    "vehicle_arriving": (VEHICLE_ARRIVING_PUBLISHER, VehicleArrivingState.YES),
    "vehicle_leaving": _type("vehicle_leaving_state", "VehicleLeavingState", "YES"),
}


CONFIG_SCHEMA = (
    binary_sensor.binary_sensor_schema()
    .extend(
        {
            cv.Required(CONF_TYPE): cv.one_of(*TYPES, lower=True),
        }
    )
    .extend(RATGDO_CLIENT_SCHEMA)
)

FINAL_VALIDATE_SCHEMA = cv.All(
    unique_type_validator("binary_sensor"),
    type_requirements(
        "binary_sensor",
        secplus={"motion"},
        secplusv2={"close_refused", "light_button", "motor"},
        encoder={"manually_operated"},
        distance=VEHICLE_SENSOR_TYPES,
    ),
)


async def to_code(config: ConfigType) -> None:
    sensor_type = config[CONF_TYPE]
    var = await binary_sensor.new_binary_sensor(config)
    hub = await cg.get_variable(config[CONF_RATGDO_ID])
    publisher, on = TYPES[sensor_type]
    publisher.add(hub, parent_ref(var).publish_state(publisher.param("state") == on))
    # The motor sensor stays unknown until the opener reports it
    if sensor_type != "motor":
        ENTITY_SETUP.add(hub, parent_ref(var).publish_initial_state(False))
    add_entity_dump(
        hub,
        binary_sensor.binary_sensor_ns.log_binary_sensor,
        type_label(config),
        var,
    )
