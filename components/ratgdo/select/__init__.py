from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import select
import esphome.config_validation as cv
from esphome.const import (
    CONF_TYPE,
    ENTITY_CATEGORY_CONFIG,
    ENTITY_CATEGORY_DIAGNOSTIC,
    ICON_BUG,
)
from esphome.types import ConfigType

from .. import (
    CONF_RATGDO_ID,
    RATGDO_CLIENT_SCHMEA,
    TTC_LIMIT_PUBLISHER,
    TTC_STATE_PUBLISHER,
    add_entity_dump,
    is_distance_enabled,
    observe,
    ratgdo_ns,
    unique_type_validator,
    validate_hub_is_secplusv2,
)

DEPENDENCIES = ["ratgdo"]

LOG_LEVEL_OPTIONS = ["Normal", "Verbose", "Verbose with distance"]

CONF_LOG_LEVEL = "log_level"
# Security+ 2.0: the opener's auto close time. Setting it sends the limit (Off disables auto close);
# the shown option follows the limit the opener reports
CONF_TTC_LIMIT = "ttc_limit"

# The auto close times, in option order; the first is Off. TTC_LIMIT_OPTION_MINUTES in
# ratgdo_state.cpp holds the same times for the C++ checks
TTC_LIMIT_MINUTES = (0, 1, 5, 10, 15, 20, 30, 60, 90)
# Short labels: ESPHome keeps a select's options in RAM, and a select has no unit. Other, last,
# shows a limit set elsewhere that is none of the times (TTC_LIMIT_OPTION_OTHER); picking it sends
# nothing
TTC_LIMIT_OPTIONS = [
    "Off",
    *(f"{minutes} min" for minutes in TTC_LIMIT_MINUTES[1:]),
    "Other",
]

publish_ttc_limit_option = ratgdo_ns.publish_ttc_limit_option


def get_log_level_options() -> list[str]:
    """Return log level options; the distance tier only when a ratgdo distance sensor is configured."""
    return LOG_LEVEL_OPTIONS if is_distance_enabled() else LOG_LEVEL_OPTIONS[:2]


CONFIG_SCHEMA = cv.All(
    cv.typed_schema(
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
            ).extend(RATGDO_CLIENT_SCHMEA),
        },
        key=CONF_TYPE,
        default_type=CONF_LOG_LEVEL,
        lower=True,
    ),
    unique_type_validator("select", "select"),
)


def final_validate(config: ConfigType) -> None:
    if config[CONF_TYPE] == CONF_TTC_LIMIT:
        validate_hub_is_secplusv2(config, "ttc_limit select")


FINAL_VALIDATE_SCHEMA = final_validate


async def to_code(config: ConfigType) -> None:
    if config[CONF_TYPE] == CONF_TTC_LIMIT:
        hub = await cg.get_variable(config[CONF_RATGDO_ID])
        # No publish of its own: the select shows only what the opener reports, through the
        # publisher below, so a refused or failed set leaves it on the opener's value
        var = await select.sub_selects(config, parent=hub).create(
            config,
            None,
            options=TTC_LIMIT_OPTIONS,
            apply="set_ttc_limit_option(index)",
        )
        # Off whenever TTC is disabled, so it follows the state as well as the limit. A limit
        # report republishes an unchanged option (a refused set goes back), a state report does not
        sel = parent_ref(var)
        TTC_LIMIT_PUBLISHER.add(hub, publish_ttc_limit_option(sel, hub, True))
        TTC_STATE_PUBLISHER.add(hub, publish_ttc_limit_option(sel, hub, False))
        observe("ttc_limit")
        observe("ttc_state")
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
