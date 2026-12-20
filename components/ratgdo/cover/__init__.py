from esphome import automation
import esphome.codegen as cg
from esphome.components import cover
import esphome.config_validation as cv
from esphome.const import CONF_ID

from .. import (
    RATGDO_CLIENT_SCHMEA,
    ratgdo_ns,
    register_ratgdo_child,
    subscribe_door_state,
)

DEPENDENCIES = ["ratgdo"]

RATGDOCover = ratgdo_ns.class_("RATGDOCover", cover.Cover, cg.Component)

CONF_ON_STATE_CHANGE = "on_state_change"

# on_opening and on_closing come from ESPHome's cover schema, which runs each once
# when the cover enters that operation.
CONFIG_SCHEMA = (
    cover.cover_schema(RATGDOCover)
    .extend(
        {
            cv.GenerateID(): cv.declare_id(RATGDOCover),
            cv.Optional(CONF_ON_STATE_CHANGE): automation.validate_automation({}),
        }
    )
    .extend(RATGDO_CLIENT_SCHMEA)
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await cover.register_cover(var, config)

    for conf in config.get(CONF_ON_STATE_CHANGE, []):
        await automation.build_callback_automation(
            var, "add_on_state_callback", [], conf
        )

    await register_ratgdo_child(var, config)
    subscribe_door_state()
