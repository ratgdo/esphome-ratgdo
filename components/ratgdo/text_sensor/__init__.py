from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import text_sensor
import esphome.config_validation as cv
from esphome.const import DEVICE_CLASS_TIMESTAMP, ENTITY_CATEGORY_DIAGNOSTIC
from esphome.types import ConfigType

from .. import (
    CONF_RATGDO_ID,
    ENTITY_SETUP,
    RATGDO_CLIENT_SCHMEA,
    TTC_COUNTDOWN_PUBLISHER,
    TTC_STATE_PUBLISHER,
    TtcState,
    add_entity_dump,
    observe,
    ratgdo_ns,
    unique_type_validator,
    validate_hub_is_secplusv2,
)

DEPENDENCIES = ["ratgdo"]

CONF_TYPE = "type"
# Security+ 2.0: when the opener will auto close, from its countdown and the system clock (set by
# a time component), as a UTC timestamp Home Assistant shows as a time; unknown while it is not
# counting, and without a time component
CONF_TTC_CLOSE_AT = "ttc_close_at"
publish_ttc_state = ratgdo_ns.publish_ttc_state
CONF_CLOSE_AT_ID = "close_at_id"
publish_ttc_close_at = ratgdo_ns.publish_ttc_close_at
TtcCloseAt = ratgdo_ns.class_("TtcCloseAt")


CONFIG_SCHEMA = cv.All(
    cv.typed_schema(
        {
            "ttc_state": text_sensor.text_sensor_schema(
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC
            ).extend(RATGDO_CLIENT_SCHMEA),
            CONF_TTC_CLOSE_AT: text_sensor.text_sensor_schema(
                device_class=DEVICE_CLASS_TIMESTAMP,
                icon="mdi:timer-sand",
            )
            .extend({cv.GenerateID(CONF_CLOSE_AT_ID): cv.declare_id(TtcCloseAt)})
            .extend(RATGDO_CLIENT_SCHMEA),
        },
        key=CONF_TYPE,
        lower=True,
    ),
    unique_type_validator("text_sensor", "text_sensor"),
)


def final_validate(config: ConfigType) -> None:
    validate_hub_is_secplusv2(config, f"{config[CONF_TYPE]} text sensor")


FINAL_VALIDATE_SCHEMA = final_validate


async def to_code(config: ConfigType) -> None:
    var = await text_sensor.new_text_sensor(config)
    hub = await cg.get_variable(config[CONF_RATGDO_ID])
    sensor = parent_ref(var)
    if config[CONF_TYPE] == CONF_TTC_CLOSE_AT:
        close_at = cg.new_Pvariable(config[CONF_CLOSE_AT_ID])
        TTC_COUNTDOWN_PUBLISHER.add(
            hub,
            publish_ttc_close_at(
                sensor, close_at, TTC_COUNTDOWN_PUBLISHER.param("value")
            ),
        )
        observe("ttc_countdown")
        add_entity_dump(
            hub, text_sensor.text_sensor_ns.log_text_sensor, "Auto Close At", var
        )
        return
    TTC_STATE_PUBLISHER.add(
        hub, publish_ttc_state(sensor, TTC_STATE_PUBLISHER.param("state"))
    )
    ENTITY_SETUP.add(hub, publish_ttc_state(sensor, TtcState.TTC_UNKNOWN))
    observe("ttc_state")
    add_entity_dump(hub, text_sensor.text_sensor_ns.log_text_sensor, "TTC State", var)
