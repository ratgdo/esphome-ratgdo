from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import text_sensor
import esphome.config_validation as cv
from esphome.types import ConfigType

from .. import (
    CONF_RATGDO_ID,
    ENTITY_SETUP,
    RATGDO_CLIENT_SCHMEA,
    TTC_STATE_PUBLISHER,
    TtcState,
    add_entity_dump,
    observe,
    ratgdo_ns,
    validate_hub_is_secplusv2,
    validate_unique,
)

DEPENDENCIES = ["ratgdo"]

CONF_TYPE = "type"
publish_ttc_state = ratgdo_ns.publish_ttc_state


def validate_unique_type(config: ConfigType) -> ConfigType:
    """Validate that each text_sensor type is only used once."""
    sensor_type = config[CONF_TYPE]
    validate_unique(
        "text_sensor",
        sensor_type,
        f"Only one text_sensor of type '{sensor_type}' is allowed",
    )
    return config


CONFIG_SCHEMA = cv.All(
    text_sensor.text_sensor_schema()
    .extend({cv.Required(CONF_TYPE): cv.one_of("ttc_state", lower=True)})
    .extend(RATGDO_CLIENT_SCHMEA),
    validate_unique_type,
)


def final_validate(config: ConfigType) -> ConfigType:
    validate_hub_is_secplusv2(config, "ttc_state text sensor")
    return config


FINAL_VALIDATE_SCHEMA = final_validate


async def to_code(config: ConfigType) -> None:
    var = await text_sensor.new_text_sensor(config)
    hub = await cg.get_variable(config[CONF_RATGDO_ID])
    sensor = parent_ref(var)
    TTC_STATE_PUBLISHER.add(
        hub, publish_ttc_state(sensor, TTC_STATE_PUBLISHER.param("state"))
    )
    ENTITY_SETUP.add(hub, publish_ttc_state(sensor, TtcState.TTC_UNKNOWN))
    observe("ttc_state")
    add_entity_dump(hub, text_sensor.text_sensor_ns.log_text_sensor, "TTC State", var)
