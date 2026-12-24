from esphome import pins
from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import switch
import esphome.config_validation as cv
from esphome.const import CONF_PIN, CONF_TYPE
from esphome.types import ConfigType

from .. import (
    CONF_RATGDO_ID,
    RATGDO_CLIENT_SCHMEA,
    TTC_STATE_PUBLISHER,
    VEHICLE_ARRIVING_PUBLISHER,
    VehicleArrivingState,
    add_entity_dump,
    has_vehicle_sensors,
    observe,
    ratgdo_ns,
    register_ratgdo_child,
    validate_hub_is_secplusv2,
)

DEPENDENCIES = ["ratgdo"]

RATGDOSwitch = ratgdo_ns.class_("RATGDOSwitch", switch.Switch, cg.Component)
RATGDOReverseEncoderSwitch = ratgdo_ns.class_(
    "RATGDOReverseEncoderSwitch", switch.Switch, cg.Component
)

CONF_LED = "led"
CONF_REVERSE_ENCODER = "reverse_encoder"
CONF_LEARN = "learn"
# Security+ 2.0: on while the opener reports TTC holding; turning it on or off sends the hold toggle
CONF_HOLD_AUTO_CLOSE = "hold_auto_close"

# The learn switch is a plain entity: ApplySwitch turns learn on or off through the hub, and this
# generated function, passed to the hub's set_learn_publisher(), publishes the opener's learn state
LearnState = ratgdo_ns.enum("LearnState", is_class=True)
LEARN_PUBLISHER = cg.HubFunction("learn", cg.void, [(LearnState, "state")])

# The switches with a class of their own. Both take a pin, though only the LED uses it
_COMPONENT_SWITCHES = {
    CONF_LED: RATGDOSwitch,
    CONF_REVERSE_ENCODER: RATGDOReverseEncoderSwitch,
}

# Plain switches that show a hub state and set it through the hub: the hub call, the publisher the
# hub feeds, whether a published state shows the switch on, the dump name and the observable
_HUB_SWITCHES = {
    CONF_LEARN: (
        "set_learn(state)",
        LEARN_PUBLISHER,
        lambda state: state == LearnState.ACTIVE,
        "Learn",
        "learn_state",
    ),
    # Shows only what the opener reports, so it has no state of its own to restore
    CONF_HOLD_AUTO_CLOSE: (
        "set_ttc_hold(state)",
        TTC_STATE_PUBLISHER,
        ratgdo_ns.ttc_is_holding,
        "Hold Auto Close",
        "ttc_state",
    ),
}

CONFIG_SCHEMA = cv.typed_schema(
    {
        **{
            key: switch.switch_schema(switch.ApplySwitch).extend(RATGDO_CLIENT_SCHMEA)
            for key in _HUB_SWITCHES
        },
        **{
            key: switch.switch_schema(switch_class)
            .extend({cv.Optional(CONF_PIN): pins.gpio_output_pin_schema})
            .extend(RATGDO_CLIENT_SCHMEA)
            for key, switch_class in _COMPONENT_SWITCHES.items()
        },
    },
    key=CONF_TYPE,
    lower=True,
)


def final_validate(config: ConfigType) -> None:
    if config[CONF_TYPE] == CONF_HOLD_AUTO_CLOSE:
        validate_hub_is_secplusv2(config, "hold_auto_close switch")


FINAL_VALIDATE_SCHEMA = final_validate


async def to_code(config: ConfigType) -> None:
    if (hub_switch := _HUB_SWITCHES.get(config[CONF_TYPE])) is not None:
        apply, publisher, is_on, name, observable = hub_switch
        hub = await cg.get_variable(config[CONF_RATGDO_ID])
        var = await switch.sub_switches(config, parent=hub).create(
            config, None, apply=apply
        )
        publisher.add(
            hub, parent_ref(var).publish_state(is_on(publisher.param("state")))
        )
        add_entity_dump(hub, switch.switch_ns.log_switch, name, var)
        observe(observable)
        return

    var = await switch.new_switch(config)
    await cg.register_component(var, config)
    hub = await register_ratgdo_child(var, config)
    if config[CONF_TYPE] != CONF_LED:
        return
    await cg.add_pin(var.set_pin, config.get(CONF_PIN))
    # The LED lights while a vehicle is arriving, when a vehicle sensor is configured
    if has_vehicle_sensors():
        state = VEHICLE_ARRIVING_PUBLISHER.param("state")
        VEHICLE_ARRIVING_PUBLISHER.add(
            hub, parent_ref(var).write_state(state == VehicleArrivingState.YES)
        )
        observe("vehicle_arriving")
