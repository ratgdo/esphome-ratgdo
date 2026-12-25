from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import number
import esphome.config_validation as cv
from esphome.const import CONF_TYPE

from .. import (
    RATGDO_CLIENT_SCHMEA,
    add_entity_dump,
    ratgdo_ns,
    register_ratgdo_child,
    type_requirements,
    unique_type_validator,
)

DEPENDENCIES = ["ratgdo"]

RATGDONumber = ratgdo_ns.class_("RATGDONumber", number.Number, cg.Component)
NumberType = ratgdo_ns.enum("NumberType")

# As in ratgdo_number.cpp and ratgdo_state.h: every client ID is a multiple of the step plus the base
CLIENT_ID_BASE = 0x539
CLIENT_ID_STEP = 0x1000
CLIENT_ID_MAX = (
    0x7FF * CLIENT_ID_STEP + CLIENT_ID_BASE
)  # a float holds all of them exactly
ROLLING_CODE_MAX = 0xFFFFFFF  # 28 bits, ROLLING_CODE_MASK in secplus2.h

# Each type's enum value and range as (min, max, step)
NUMBER_TYPES = {
    "client_id": (
        NumberType.RATGDO_CLIENT_ID,
        CLIENT_ID_BASE,
        CLIENT_ID_MAX,
        CLIENT_ID_STEP,
    ),
    "rolling_code_counter": (
        NumberType.RATGDO_ROLLING_CODE_COUNTER,
        0,
        ROLLING_CODE_MAX,
        1,
    ),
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


CONFIG_SCHEMA = (
    number.number_schema(RATGDONumber)
    .extend(
        {
            cv.Required(CONF_TYPE): cv.enum(TYPES, lower=True),
        }
    )
    .extend(RATGDO_CLIENT_SCHMEA)
)

FINAL_VALIDATE_SCHEMA = cv.All(
    unique_type_validator("number"),
    type_requirements(
        "number",
        # Security+ 1.0 uses neither, but its base YAMLs have the first and had the second until #707
        secplus={"client_id", "rolling_code_counter"},
        distance={"target_distance_measurement"},
    ),
)


async def to_code(config):
    _, min_value, max_value, step = NUMBER_TYPES[config[CONF_TYPE]]
    var = await number.new_number(
        config, min_value=min_value, max_value=max_value, step=step
    )
    await cg.register_component(var, config)
    cg.add(var.set_number_type(config[CONF_TYPE]))
    hub = await register_ratgdo_child(var, config)
    label = config[CONF_TYPE].replace("_", " ").title()
    add_entity_dump(hub, number.number_ns.log_number, label, var)
    if (publisher := PUBLISHERS.get(config[CONF_TYPE])) is not None:
        publisher.add(hub, parent_ref(var).update_state(publisher.param("value")))

    if config[CONF_TYPE] == "closing_delay":
        cg.add_define("RATGDO_USE_CLOSING_DELAY")
