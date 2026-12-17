from esphome.components import button
import esphome.config_validation as cv
from esphome.const import CONF_TYPE
from esphome.types import ConfigType

from .. import CONF_RATGDO_ID, RATGDO_CLIENT_SCHMEA

DEPENDENCIES = ["ratgdo"]

# Button type -> the hub call a press makes
TYPES = {
    "query_status": "query_status()",
    "query_openings": "query_openings()",
    "sync": "sync()",
    "toggle_door": "door_toggle()",
    "reset_encoder_calibration": "reset_encoder_calibration()",
}

CONFIG_SCHEMA = (
    button.button_schema(button.ApplyButton)
    .extend({cv.Required(CONF_TYPE): cv.one_of(*TYPES, lower=True)})
    .extend(RATGDO_CLIENT_SCHMEA)
)


async def to_code(config: ConfigType) -> None:
    await button.sub_buttons(config, parent=config[CONF_RATGDO_ID]).create(
        config, None, apply=TYPES[config[CONF_TYPE]]
    )
