from esphome import pins
from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import switch
import esphome.config_validation as cv
from esphome.const import CONF_LED, CONF_PIN, CONF_TYPE
from esphome.types import ConfigType

from .. import (
    CONF_RATGDO_ID,
    DOOR_ACTION_DELAYED_PUBLISHER,
    RATGDO_CLIENT_SCHEMA,
    TTC_STATE_PUBLISHER,
    VEHICLE_ARRIVING_PUBLISHER,
    ObservingPublisher,
    VehicleArrivingState,
    add_entity_dump,
    filter_source_files_from_types,
    has_vehicle_sensors,
    ratgdo_ns,
    register_ratgdo_child,
    type_requirements,
)

DEPENDENCIES = ["ratgdo"]

RATGDOSwitch = ratgdo_ns.class_("RATGDOSwitch", switch.Switch, cg.Component)
CloseWarningLight = ratgdo_ns.class_("CloseWarningLight", switch.Switch, cg.Component)

CONF_REVERSE_ENCODER = "reverse_encoder"
# Flashes the opener's light while the closing delay counts down
CONF_CLOSE_WARNING_LIGHT = "close_warning_light"
FILTER_SOURCE_FILES = filter_source_files_from_types(
    "switch",
    {
        "ratgdo_switch.cpp": {CONF_LED, CONF_REVERSE_ENCODER},
        "close_warning_light.cpp": {CONF_CLOSE_WARNING_LIGHT},
    },
)
CONF_LEARN = "learn"
# Security+ 2.0: on while the opener reports TTC holding; turning it on or off sends the hold toggle
CONF_HOLD_AUTO_CLOSE = "hold_auto_close"

# The learn switch is a plain entity: ApplySwitch turns learn on or off through the hub, and this
# generated function, passed to the hub's set_learn_state_publisher(), publishes the opener's learn state
LearnState = ratgdo_ns.enum("LearnState", is_class=True)
LEARN_PUBLISHER = ObservingPublisher("learn_state", LearnState)

_RATGDO_SWITCH_SCHEMA = switch.switch_schema(RATGDOSwitch).extend(RATGDO_CLIENT_SCHEMA)

# Plain switches that show a hub state and set it through the hub, all Security+ 2.0 only: the hub
# call, the publisher the hub feeds, whether a published state shows the switch on and the dump name
_HUB_SWITCHES = {
    CONF_LEARN: (
        "set_learn(state)",
        LEARN_PUBLISHER,
        lambda state: state == LearnState.ACTIVE,
        "Learn",
    ),
    # Shows only what the opener reports, so it has no state of its own to restore
    CONF_HOLD_AUTO_CLOSE: (
        "set_ttc_hold(state)",
        TTC_STATE_PUBLISHER,
        ratgdo_ns.ttc_is_holding,
        "Hold Auto Close",
    ),
}

CONFIG_SCHEMA = cv.typed_schema(
    {
        **{
            key: switch.switch_schema(switch.ApplySwitch).extend(RATGDO_CLIENT_SCHEMA)
            for key in _HUB_SWITCHES
        },
        CONF_LED: _RATGDO_SWITCH_SCHEMA.extend(
            {cv.Required(CONF_PIN): pins.gpio_output_pin_schema}
        ),
        # Its pin is not used
        CONF_REVERSE_ENCODER: _RATGDO_SWITCH_SCHEMA.extend(
            {cv.Optional(CONF_PIN): pins.gpio_output_pin_schema}
        ),
        CONF_CLOSE_WARNING_LIGHT: switch.switch_schema(
            CloseWarningLight, default_restore_mode="RESTORE_DEFAULT_OFF"
        ).extend(RATGDO_CLIENT_SCHEMA),
    },
    key=CONF_TYPE,
    lower=True,
)

FINAL_VALIDATE_SCHEMA = type_requirements(
    "switch",
    secplusv2=_HUB_SWITCHES,
    encoder={CONF_REVERSE_ENCODER},
    secplus={CONF_CLOSE_WARNING_LIGHT},
    closing_delay={CONF_CLOSE_WARNING_LIGHT},
)


async def to_code(config: ConfigType) -> None:
    if (hub_switch := _HUB_SWITCHES.get(config[CONF_TYPE])) is not None:
        apply, publisher, is_on, name = hub_switch
        hub = await cg.get_variable(config[CONF_RATGDO_ID])
        var = await switch.sub_switches(config, parent=hub).create(
            config, None, apply=apply
        )
        publisher.add(
            hub, parent_ref(var).publish_state(is_on(publisher.param("state")))
        )
        add_entity_dump(hub, switch.switch_ns.log_switch, name, var)
        return

    var = await switch.new_switch(config)
    await cg.register_component(var, config)
    hub = await register_ratgdo_child(var, config)
    if config[CONF_TYPE] == CONF_REVERSE_ENCODER:
        return  # without a pin, which is how RATGDOSwitch knows it
    if config[CONF_TYPE] == CONF_CLOSE_WARNING_LIGHT:
        DOOR_ACTION_DELAYED_PUBLISHER.add(
            hub,
            parent_ref(var).on_door_action_delayed(
                DOOR_ACTION_DELAYED_PUBLISHER.param("state")
            ),
        )
        add_entity_dump(hub, switch.switch_ns.log_switch, "Close Warning Light", var)
        return
    await cg.add_pin(var.set_pin, config[CONF_PIN])
    # The LED lights while a vehicle is arriving, when a vehicle sensor is configured
    if has_vehicle_sensors():
        state = VEHICLE_ARRIVING_PUBLISHER.param("state")
        VEHICLE_ARRIVING_PUBLISHER.add(
            hub, parent_ref(var).write_state(state == VehicleArrivingState.YES)
        )
