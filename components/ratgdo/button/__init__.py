from esphome.components import button
import esphome.config_validation as cv
from esphome.const import CONF_TYPE
from esphome.types import ConfigType

from .. import CONF_RATGDO_ID, RATGDO_CLIENT_SCHEMA, type_requirements

DEPENDENCIES = ["ratgdo"]

# Button type -> the hub call a press makes
TYPES = {
    "query_status": "query_status()",
    "query_openings": "query_openings()",
    "sync": "sync()",
    "toggle_door": "door_toggle()",
    "close_with_warning": "door_close_with_warning()",
    "reset_encoder_calibration": "reset_encoder_calibration()",
}

CONFIG_SCHEMA = (
    button.button_schema(button.ApplyButton)
    .extend({cv.Required(CONF_TYPE): cv.one_of(*TYPES, lower=True)})
    .extend(RATGDO_CLIENT_SCHEMA)
)

FINAL_VALIDATE_SCHEMA = type_requirements(
    "button",
    # Security+ 1.0 sends nothing for it, but its base YAMLs have this button
    secplus={"query_status"},
    secplusv2={"close_with_warning", "query_openings"},
    encoder={"reset_encoder_calibration"},
)


async def to_code(config: ConfigType) -> None:
    await button.sub_buttons(config, parent=config[CONF_RATGDO_ID]).create(
        config, None, apply=TYPES[config[CONF_TYPE]]
    )
