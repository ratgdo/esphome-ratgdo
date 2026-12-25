from esphome.components import button
import esphome.config_validation as cv
from esphome.const import CONF_TYPE
from esphome.types import ConfigType

from .. import (
    CONF_RATGDO_ID,
    RATGDO_CLIENT_SCHMEA,
    validate_hub_has_encoder,
    validate_hub_is_secplus,
    validate_hub_is_secplusv2,
)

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


def final_validate(config: ConfigType) -> ConfigType:
    if config[CONF_TYPE] == "reset_encoder_calibration":
        validate_hub_has_encoder(config, "reset_encoder_calibration button")
    if config[CONF_TYPE] == "query_openings":
        validate_hub_is_secplusv2(config, "query_openings button")
    # Security+ 1.0 sends nothing for it either, but its base YAMLs have it
    if config[CONF_TYPE] == "query_status":
        validate_hub_is_secplus(config, "query_status button")
    return config


FINAL_VALIDATE_SCHEMA = final_validate


async def to_code(config: ConfigType) -> None:
    await button.sub_buttons(config, parent=config[CONF_RATGDO_ID]).create(
        config, None, apply=TYPES[config[CONF_TYPE]]
    )
