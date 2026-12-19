from esphome import pins
from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import switch
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_PIN
from esphome.types import ConfigType

from .. import (
    CONF_RATGDO_ID,
    RATGDO_CLIENT_SCHMEA,
    TTC_STATE_PUBLISHER,
    TtcState,
    add_entity_dump,
    observe,
    ratgdo_ns,
    register_ratgdo_child,
    subscribe_vehicle_arriving,
    validate_hub_is_secplusv2,
)

DEPENDENCIES = ["ratgdo"]

RATGDOSwitch = ratgdo_ns.class_("RATGDOSwitch", switch.Switch, cg.Component)
SwitchType = ratgdo_ns.enum("SwitchType")

CONF_TYPE = "type"
TYPES = {
    "led": SwitchType.RATGDO_LED,
    "reverse_encoder": SwitchType.RATGDO_REVERSE_ENCODER,
}
CONF_LEARN = "learn"
# Security+ 2.0: on while the opener reports TTC holding; turning it on or off sends the hold toggle
CONF_HOLD_AUTO_CLOSE = "hold_auto_close"

# The learn switch is a plain entity: ApplySwitch turns learn on or off through the hub, and this
# generated function, passed to the hub's set_learn_publisher(), publishes the opener's learn state
LearnState = ratgdo_ns.enum("LearnState", is_class=True)
LEARN_PUBLISHER = cg.HubFunction("learn", cg.void, [(LearnState, "state")])

_RATGDO_SWITCH_SCHEMA = (
    switch.switch_schema(RATGDOSwitch)
    .extend({cv.Optional(CONF_PIN): pins.gpio_output_pin_schema})
    .extend(RATGDO_CLIENT_SCHMEA)
)

CONFIG_SCHEMA = cv.typed_schema(
    {
        CONF_LEARN: switch.switch_schema(switch.ApplySwitch).extend(
            RATGDO_CLIENT_SCHMEA
        ),
        CONF_HOLD_AUTO_CLOSE: switch.switch_schema(switch.ApplySwitch).extend(
            RATGDO_CLIENT_SCHMEA
        ),
        **{key: _RATGDO_SWITCH_SCHEMA for key in TYPES},
    },
    key=CONF_TYPE,
    lower=True,
)


def final_validate(config: ConfigType) -> ConfigType:
    if config[CONF_TYPE] == CONF_HOLD_AUTO_CLOSE:
        validate_hub_is_secplusv2(config, "hold_auto_close switch")
    return config


FINAL_VALIDATE_SCHEMA = final_validate


async def to_code(config):
    if config[CONF_TYPE] == CONF_LEARN:
        hub = await cg.get_variable(config[CONF_RATGDO_ID])
        var = await switch.sub_switches(config, parent=hub).create(
            config, None, apply="set_learn(state)"
        )
        LEARN_PUBLISHER.add(
            hub,
            parent_ref(var).publish_state(
                LEARN_PUBLISHER.param("state") == LearnState.ACTIVE
            ),
        )
        add_entity_dump(hub, switch.switch_ns.log_switch, "Learn", var)
        observe("learn_state")
        return

    if config[CONF_TYPE] == CONF_HOLD_AUTO_CLOSE:
        # Shows only what the opener reports, so it has no state of its own to restore
        hub = await cg.get_variable(config[CONF_RATGDO_ID])
        var = await switch.sub_switches(config, parent=hub).create(
            config, None, apply="set_ttc_hold(state)"
        )
        TTC_STATE_PUBLISHER.add(
            hub,
            parent_ref(var).publish_state(
                TTC_STATE_PUBLISHER.param("state") == TtcState.TTC_ENABLED_HOLDING
            ),
        )
        add_entity_dump(hub, switch.switch_ns.log_switch, "Hold Auto Close", var)
        observe("ttc_state")
        return

    var = cg.new_Pvariable(config[CONF_ID])
    await switch.register_switch(var, config)
    await cg.register_component(var, config)
    cg.add(var.set_switch_type(TYPES[config[CONF_TYPE]]))
    await register_ratgdo_child(var, config)
    if CONF_PIN in config:
        pin = await cg.gpio_pin_expression(config[CONF_PIN])
        cg.add(var.set_pin(pin))
    # LED switch conditionally subscribes to vehicle_arriving in C++ (#ifdef RATGDO_USE_VEHICLE_SENSORS).
    # Always register the subscription — the C++ guard ensures it's only active when vehicle sensors
    # are enabled, and the codegen emits the define to size the observable accordingly.
    if config[CONF_TYPE] == "led":
        subscribe_vehicle_arriving()
