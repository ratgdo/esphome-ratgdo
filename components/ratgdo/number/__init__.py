from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import number
import esphome.config_validation as cv
from esphome.const import CONF_ID

from .. import (
    RATGDO_CLIENT_SCHMEA,
    ratgdo_ns,
    register_ratgdo_child,
    unique_type_validator,
)

DEPENDENCIES = ["ratgdo"]

RATGDONumber = ratgdo_ns.class_("RATGDONumber", number.Number, cg.Component)
NumberType = ratgdo_ns.enum("NumberType")

CONF_TYPE = "type"
# Each type's enum value and range as (min, max, step)
NUMBER_TYPES = {
    "client_id": (NumberType.RATGDO_CLIENT_ID, 0x539, 0x7FF539, 0x1000),
    "rolling_code_counter": (NumberType.RATGDO_ROLLING_CODE_COUNTER, 0, 0xFFFFFFF, 1),
    "opening_duration": (NumberType.RATGDO_OPENING_DURATION, 0.0, 180.0, 0.1),
    "closing_duration": (NumberType.RATGDO_CLOSING_DURATION, 0.0, 180.0, 0.1),
    "closing_delay": (NumberType.RATGDO_CLOSING_DELAY, 0.0, 60.0, 1),
    "target_distance_measurement": (
        NumberType.RATGDO_TARGET_DISTANCE_MEASUREMENT,
        5,
        3500,
        1,
    ),
}
TYPES = {name: entry[0] for name, entry in NUMBER_TYPES.items()}

# Types the hub feeds back, each through one generated function passed to the hub's
# set_<type>_publisher(); the others only set the hub
PUBLISHERS = {
    key: cg.HubFunction(key, cg.void, [(value_type, "value")])
    for key, value_type in (
        ("rolling_code_counter", cg.uint32),
        ("opening_duration", cg.float_),
        ("closing_duration", cg.float_),
        ("closing_delay", cg.uint32),
    )
}


CONFIG_SCHEMA = cv.All(
    number.number_schema(RATGDONumber)
    .extend(
        {
            cv.Required(CONF_TYPE): cv.enum(TYPES, lower=True),
        }
    )
    .extend(RATGDO_CLIENT_SCHMEA),
    unique_type_validator("number", "number"),
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    _, min_value, max_value, step = NUMBER_TYPES[config[CONF_TYPE]]
    await number.register_number(
        var, config, min_value=min_value, max_value=max_value, step=step
    )
    await cg.register_component(var, config)
    cg.add(var.set_number_type(config[CONF_TYPE]))
    hub = await register_ratgdo_child(var, config)
    if (publisher := PUBLISHERS.get(config[CONF_TYPE])) is not None:
        publisher.add(hub, parent_ref(var).update_state(publisher.param("value")))

    # Add defines for enabled features
    # sensor will add the define for the distance sensor
    if config[CONF_TYPE] == "closing_delay":
        cg.add_define("RATGDO_USE_CLOSING_DELAY")
