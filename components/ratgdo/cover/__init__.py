from esphome import automation
from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import cover
from esphome.components.const import CONF_ON_STATE_CHANGE
import esphome.config_validation as cv
from esphome.types import ConfigType

from .. import (
    DOOR_STATE_PUBLISHER,
    RATGDO_CLIENT_SCHEMA,
    add_entity_setup,
    ratgdo_ns,
    register_ratgdo_child,
)

DEPENDENCIES = ["ratgdo"]

RATGDOCover = ratgdo_ns.class_("RATGDOCover", cover.Cover)

# on_opening and on_closing come from ESPHome's cover schema, which runs each once
# when the cover enters that operation.
CONFIG_SCHEMA = (
    cover.cover_schema(RATGDOCover)
    .extend(
        {
            cv.Optional(CONF_ON_STATE_CHANGE): automation.validate_automation(),
        }
    )
    .extend(RATGDO_CLIENT_SCHEMA)
)


async def to_code(config: ConfigType) -> None:
    var = await cover.new_cover(config)

    for conf in config.get(CONF_ON_STATE_CHANGE, []):
        await automation.build_callback_automation(
            var, "add_on_state_callback", [], conf
        )

    hub = await register_ratgdo_child(var, config)
    # ESPHome has no log_cover() helper; the generic entity header logs the name
    add_entity_setup(hub, cg.esphome_ns.log_entity_header, "Cover", var)
    DOOR_STATE_PUBLISHER.add(
        hub, parent_ref(var).on_door_state(DOOR_STATE_PUBLISHER.param("state"))
    )
