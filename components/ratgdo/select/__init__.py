from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import select
import esphome.config_validation as cv
from esphome.const import (
    CONF_DISTANCE,
    CONF_LOG_LEVEL,
    CONF_TYPE,
    ENTITY_CATEGORY_CONFIG,
    ENTITY_CATEGORY_DIAGNOSTIC,
    ICON_BUG,
)
from esphome.types import ConfigType

from .. import (
    CONF_RATGDO_ID,
    CONF_TTC_LIMIT,
    RATGDO_CLIENT_SCHEMA,
    TTC_LIMIT_MINUTES,
    TTC_LIMIT_PUBLISHER,
    TTC_STATE_PUBLISHER,
    add_entity_dump,
    configured_types,
    filter_source_files_from_types,
    ratgdo_ns,
    type_requirements,
    unique_type_validator,
)

DEPENDENCIES = ["ratgdo"]

LOG_LEVEL_OPTIONS = ["Normal", "Verbose", "Verbose with distance"]

# Short labels: a select's options sit in RAM. Other shows a limit set elsewhere and sends nothing
TTC_LIMIT_OPTIONS = [
    "Off",
    *(f"{minutes} min" for minutes in TTC_LIMIT_MINUTES[1:]),
    "Other",
]

publish_ttc_limit_option = ratgdo_ns.publish_ttc_limit_option


FILTER_SOURCE_FILES = filter_source_files_from_types(
    "select", {"ratgdo_select.cpp": {CONF_TTC_LIMIT}}
)


def get_log_level_options() -> list[str]:
    """Return log level options; the distance tier only when a ratgdo distance sensor is configured."""
    if CONF_DISTANCE in configured_types("sensor"):
        return LOG_LEVEL_OPTIONS
    return LOG_LEVEL_OPTIONS[:2]


CONFIG_SCHEMA = cv.typed_schema(
    {
        CONF_LOG_LEVEL: select.select_schema(
            select.ApplySelect,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            icon=ICON_BUG,
        ),
        CONF_TTC_LIMIT: select.select_schema(
            select.ApplySelect,
            entity_category=ENTITY_CATEGORY_CONFIG,
            icon="mdi:timer-cog-outline",
        ).extend(RATGDO_CLIENT_SCHEMA),
    },
    key=CONF_TYPE,
    default_type=CONF_LOG_LEVEL,
    lower=True,
)

FINAL_VALIDATE_SCHEMA = cv.All(
    unique_type_validator("select"),
    type_requirements("select", secplusv2={CONF_TTC_LIMIT}),
)


async def to_code(config: ConfigType) -> None:
    if config[CONF_TYPE] == CONF_TTC_LIMIT:
        hub = await cg.get_variable(config[CONF_RATGDO_ID])
        # No publish of its own: it shows only what the opener reports
        var = await select.sub_selects(config, parent=hub).create(
            config,
            None,
            options=TTC_LIMIT_OPTIONS,
            apply="set_ttc_limit_option(index)",
        )
        # A limit report republishes an unchanged option, so a refused set goes back
        sel = parent_ref(var)
        TTC_LIMIT_PUBLISHER.add(
            hub, publish_ttc_limit_option(sel, parent_ref(hub), True)
        )
        TTC_STATE_PUBLISHER.add(
            hub, publish_ttc_limit_option(sel, parent_ref(hub), False)
        )
        # ESPHome has no log_select() function; this is LOG_SELECT() without the icon
        add_entity_dump(hub, cg.esphome_ns.log_entity_header, "Auto Close Time", var)
        return

    var = await select.sub_selects(config).create(
        config,
        None,
        options=get_log_level_options(),
        apply="esphome::ratgdo::log_level = static_cast<esphome::ratgdo::LogLevel>(index)",
        publish="after",
    )
    # The level is not persisted, so every boot starts at Normal
    cg.add(var.publish_state(cg.RawExpression("size_t{0}")))
