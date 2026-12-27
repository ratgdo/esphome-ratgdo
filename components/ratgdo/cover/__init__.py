from esphome import automation
from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import cover
from esphome.components.const import CONF_ON_STATE_CHANGE
import esphome.config_validation as cv
from esphome.const import CONF_ID
from esphome.types import ConfigType

from .. import (
    DOOR_STATE_PUBLISHER,
    RATGDO_CLIENT_SCHEMA,
    ratgdo_ns,
    register_ratgdo_child,
)

DEPENDENCIES = ["ratgdo"]

RATGDOCover = ratgdo_ns.class_("RATGDOCover", cover.Cover, cg.Component)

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
    var = cg.new_Pvariable(config[CONF_ID])
    # Not cover.new_cover(): register_cover() waits for the IDs the cover's automations use. Registered after it,
    # the component could move back in the setup order, which the saved values follow on ESP8266
    await cg.register_component(var, config)
    await cover.register_cover(var, config)

    for conf in config.get(CONF_ON_STATE_CHANGE, []):
        await automation.build_callback_automation(
            var, "add_on_state_callback", [], conf
        )

    hub = await register_ratgdo_child(var, config)
    DOOR_STATE_PUBLISHER.add(
        hub, parent_ref(var).on_door_state(DOOR_STATE_PUBLISHER.param("state"))
    )
