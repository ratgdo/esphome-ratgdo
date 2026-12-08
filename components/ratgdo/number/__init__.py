import esphome.codegen as cg
from esphome.components import number
import esphome.config_validation as cv
from esphome.const import CONF_ID
from esphome.types import ConfigType

from .. import RATGDO_CLIENT_SCHMEA, ratgdo_ns, register_ratgdo_child, validate_unique

DEPENDENCIES = ["ratgdo"]

RATGDONumber = ratgdo_ns.class_("RATGDONumber", number.Number, cg.Component)
NumberType = ratgdo_ns.enum("NumberType")

CONF_TYPE = "type"
TYPES = {
    "client_id": NumberType.RATGDO_CLIENT_ID,
    "rolling_code_counter": NumberType.RATGDO_ROLLING_CODE_COUNTER,
    "opening_duration": NumberType.RATGDO_OPENING_DURATION,
    "closing_duration": NumberType.RATGDO_CLOSING_DURATION,
    "closing_delay": NumberType.RATGDO_CLOSING_DELAY,
    "target_distance_measurement": NumberType.RATGDO_TARGET_DISTANCE_MEASUREMENT,
}


# Bounds of each type as (min, max, step)
RANGES = {
    "client_id": (0x539, 0x7FF539, 0x1000),
    "rolling_code_counter": (0, 0xFFFFFFF, 1),
    "opening_duration": (0.0, 180.0, 0.1),
    "closing_duration": (0.0, 180.0, 0.1),
    "closing_delay": (0.0, 60.0, 1),
    "target_distance_measurement": (5, 3500, 1),
}


def validate_unique_type(config: ConfigType) -> ConfigType:
    """Validate that each number type is only used once."""
    number_type = config[CONF_TYPE]
    validate_unique(
        "number", number_type, f"Only one number of type '{number_type}' is allowed"
    )
    return config


CONFIG_SCHEMA = cv.All(
    number.number_schema(RATGDONumber)
    .extend(
        {
            cv.Required(CONF_TYPE): cv.enum(TYPES, lower=True),
        }
    )
    .extend(RATGDO_CLIENT_SCHMEA),
    validate_unique_type,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    min_value, max_value, step = RANGES[config[CONF_TYPE]]
    await number.register_number(
        var, config, min_value=min_value, max_value=max_value, step=step
    )
    await cg.register_component(var, config)
    cg.add(var.set_number_type(config[CONF_TYPE]))
    await register_ratgdo_child(var, config)

    # Add defines for enabled features
    # sensor will add the define for the distance sensor
    if config[CONF_TYPE] == "closing_delay":
        cg.add_define("RATGDO_USE_CLOSING_DELAY")
