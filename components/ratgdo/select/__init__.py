import esphome.codegen as cg
from esphome.components import select
import esphome.config_validation as cv
from esphome.const import ENTITY_CATEGORY_DIAGNOSTIC, ICON_BUG
from esphome.types import ConfigType

from .. import is_distance_enabled, validate_unique

DEPENDENCIES = ["ratgdo"]

LOG_LEVEL_OPTIONS = ["Normal", "Verbose", "Verbose with distance"]


def get_log_level_options() -> list[str]:
    """Return log level options; the distance tier only when a ratgdo distance sensor is configured."""
    return LOG_LEVEL_OPTIONS if is_distance_enabled() else LOG_LEVEL_OPTIONS[:2]


def validate_unique_select(config: ConfigType) -> ConfigType:
    validate_unique(
        "select", "log_level", "Only one ratgdo log level select is allowed"
    )
    return config


CONFIG_SCHEMA = cv.All(
    select.select_schema(
        select.ApplySelect,
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        icon=ICON_BUG,
    ),
    validate_unique_select,
)


async def to_code(config: ConfigType) -> None:
    var = await select.sub_selects(config).create(
        config,
        None,
        options=get_log_level_options(),
        apply="esphome::ratgdo::log_level = static_cast<esphome::ratgdo::LogLevel>(index)",
        publish="after",
    )
    # The level is not persisted, so every boot starts at Normal
    cg.add(var.publish_state(cg.RawExpression("size_t{0}")))
