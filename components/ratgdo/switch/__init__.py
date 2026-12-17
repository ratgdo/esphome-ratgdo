from esphome import pins
from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import switch
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_PIN

from .. import (
    CONF_RATGDO_ID,
    DUMP_TAG,
    ENTITY_DUMP,
    RATGDO_CLIENT_SCHMEA,
    ratgdo_ns,
    register_ratgdo_child,
    subscribe_vehicle_arriving,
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

# The learn switch is a plain entity: ApplySwitch turns learn on or off through the hub, and this
# generated function, passed to the hub's set_learn_publisher(), publishes the opener's learn state
LEARN_PUBLISHER = cg.HubFunction(
    "learn", cg.void, [(ratgdo_ns.enum("LearnState", is_class=True), "state")]
)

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
        **{key: _RATGDO_SWITCH_SCHEMA for key in TYPES},
    },
    key=CONF_TYPE,
    lower=True,
)


async def to_code(config):
    if config[CONF_TYPE] == CONF_LEARN:
        hub = await cg.get_variable(config[CONF_RATGDO_ID])
        var = await switch.sub_switches(config, parent=hub).create(
            config, None, apply="set_learn(state)"
        )
        LEARN_PUBLISHER.add(
            hub,
            parent_ref(var).publish_state(
                LEARN_PUBLISHER.param("state")
                == ratgdo_ns.enum("LearnState", is_class=True).ACTIVE
            ),
        )
        ENTITY_DUMP.add(
            hub,
            switch.switch_ns.log_switch(
                DUMP_TAG,
                "  ",
                cg.RawExpression('LOG_STR_LITERAL("RATGDO Learn")'),
                parent_ref(var),
            ),
        )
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
