from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import text_sensor
import esphome.config_validation as cv
from esphome.const import CONF_TYPE, DEVICE_CLASS_TIMESTAMP, ENTITY_CATEGORY_DIAGNOSTIC
from esphome.types import ConfigType

from .. import (
    CONF_RATGDO_ID,
    ENTITY_SETUP,
    RATGDO_CLIENT_SCHMEA,
    TTC_COUNTDOWN_PUBLISHER,
    TTC_STATE_PUBLISHER,
    add_entity_dump,
    configured_types,
    observe,
    ratgdo_ns,
    unique_type_validator,
    validate_hub_is_secplusv2,
)

DEPENDENCIES = ["ratgdo"]

# Security+ 2.0: when the opener will auto close; unknown while not counting or without a clock
CONF_TTC_CLOSE_AT = "ttc_close_at"
# Security+ 2.0: the opener's backup battery
CONF_BATTERY_STATE = "battery_state"
BatteryState = ratgdo_ns.enum("BatteryState", is_class=True)
BATTERY_STATE_PUBLISHER = cg.HubFunction(
    "battery_state", cg.void, [(BatteryState, "state")]
)
BatteryStateLabels = ratgdo_ns.BatteryStateLabels
TtcStateLabels = ratgdo_ns.TtcStateLabels
state_bytes = ratgdo_ns.state_bytes
publish_ttc_state_unknown = ratgdo_ns.publish_ttc_state_unknown
# The whole TtcState or BatteryState byte; anything past the table shows Unknown
STATE_FIELD = cg.RegisterField(register=0, mask=0x0F, on=())
publish_ttc_close_at = ratgdo_ns.publish_ttc_close_at


def FILTER_SOURCE_FILES() -> list[str]:
    """The "Auto close at" sources only when that text sensor is configured."""
    if CONF_TTC_CLOSE_AT in configured_types("text_sensor"):
        return []
    return ["ratgdo_text_sensor.cpp", "ttc_close_at.cpp"]


CONFIG_SCHEMA = cv.All(
    cv.typed_schema(
        {
            "ttc_state": text_sensor.text_sensor_schema(
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC
            ).extend(RATGDO_CLIENT_SCHMEA),
            CONF_BATTERY_STATE: text_sensor.text_sensor_schema(
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
                icon="mdi:home-battery-outline",
            ).extend(RATGDO_CLIENT_SCHMEA),
            CONF_TTC_CLOSE_AT: text_sensor.text_sensor_schema(
                device_class=DEVICE_CLASS_TIMESTAMP,
                icon="mdi:timer-sand",
            ).extend(RATGDO_CLIENT_SCHMEA),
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
        TTC_COUNTDOWN_PUBLISHER.add(
            hub, publish_ttc_close_at(sensor, TTC_COUNTDOWN_PUBLISHER.param("value"))
        )
        observe("ttc_countdown")
        add_entity_dump(
            hub, text_sensor.text_sensor_ns.log_text_sensor, "Auto Close At", var
        )
        return
    if config[CONF_TYPE] == CONF_BATTERY_STATE:
        text_sensor.add_table_on_change(
            BATTERY_STATE_PUBLISHER,
            hub,
            var,
            state_bytes(BATTERY_STATE_PUBLISHER.param("state")),
            STATE_FIELD,
            table=BatteryStateLabels,
            fallback=0,
        )
        observe("battery_state")
        add_entity_dump(
            hub, text_sensor.text_sensor_ns.log_text_sensor, "Battery State", var
        )
        return
    # Published only when the state changes, from one static byte
    state = TTC_STATE_PUBLISHER.param("state")
    text_sensor.add_table_on_change(
        TTC_STATE_PUBLISHER,
        hub,
        var,
        state_bytes(state),
        STATE_FIELD,
        table=TtcStateLabels,
        fallback=0,
    )
    # Unknown at boot; the first report still publishes, the change tracker starts unset
    ENTITY_SETUP.add(hub, publish_ttc_state_unknown(sensor))
    observe("ttc_state")
    add_entity_dump(hub, text_sensor.text_sensor_ns.log_text_sensor, "TTC State", var)
