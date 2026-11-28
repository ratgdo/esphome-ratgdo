import esphome.codegen as cg
from esphome.components import select
import esphome.config_validation as cv
from esphome.const import (
    CONF_ID,
    CONF_PLATFORM,
    CONF_SENSOR,
    ENTITY_CATEGORY_DIAGNOSTIC,
    ICON_BUG,
)
from esphome.core import CORE
from esphome.types import ConfigType

from .. import (
    DOMAIN,
    RATGDO_CLIENT_SCHMEA,
    ratgdo_ns,
    register_ratgdo_child,
    validate_unique,
)

DEPENDENCIES = ["ratgdo"]

RATGDOSelect = ratgdo_ns.class_("RATGDOSelect", select.Select, cg.Component)
SelectType = ratgdo_ns.enum("SelectType")

CONF_TYPE = "type"
TYPES = {
    "log_level": SelectType.RATGDO_LOG_LEVEL,
}

LOG_LEVEL_OPTIONS_BASE = ["Normal", "Verbose"]
LOG_LEVEL_OPTIONS_DISTANCE = ["Normal", "Verbose", "Verbose with distance"]


def get_log_level_options() -> list[str]:
    """Return log level options, adding the distance tier when a ratgdo distance sensor is present."""
    has_distance = any(
        s.get(CONF_PLATFORM) == DOMAIN and s.get(CONF_TYPE) == "distance"
        for s in CORE.config.get(CONF_SENSOR, [])
    )
    return list(LOG_LEVEL_OPTIONS_DISTANCE if has_distance else LOG_LEVEL_OPTIONS_BASE)


def validate_unique_type(config: ConfigType) -> ConfigType:
    """Validate that each select type is only used once."""
    select_type = config[CONF_TYPE]
    validate_unique(
        "select", select_type, f"Only one select of type '{select_type}' is allowed"
    )
    return config


CONFIG_SCHEMA = cv.All(
    select.select_schema(
        RATGDOSelect,
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        icon=ICON_BUG,
    )
    .extend(
        {
            cv.Required(CONF_TYPE): cv.enum(TYPES, lower=True),
        }
    )
    .extend(RATGDO_CLIENT_SCHMEA),
    validate_unique_type,
)


async def to_code(config: ConfigType) -> None:
    options = get_log_level_options()
    var = cg.new_Pvariable(config[CONF_ID])
    await select.register_select(var, config, options=options)
    await cg.register_component(var, config)
    cg.add(var.set_select_type(config[CONF_TYPE]))
    await register_ratgdo_child(var, config)
