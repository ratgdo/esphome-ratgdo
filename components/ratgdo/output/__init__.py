from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import rtttl
from esphome.components.rtttl import CONF_RTTTL
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_TYPE
from esphome.types import ConfigType

from .. import (
    RATGDO_CLIENT_SCHEMA,
    VEHICLE_ARRIVING_PUBLISHER,
    ObservingPublisher,
    has_vehicle_sensors,
    ratgdo_ns,
    register_ratgdo_child,
)

CONF_SONG = "song"

DEPENDENCIES = ["esp32", "ratgdo", "rtttl"]

RATGDOOutput = ratgdo_ns.class_("RATGDOOutput", cg.Component)
StaticSong = rtttl.rtttl_ns.struct("StaticSong")

TYPE_BEEPER = "beeper"  # the only type

# Every beeper adds to this one generated function, passed to the hub's
# set_door_action_delayed_publisher()
DoorActionDelayed = ratgdo_ns.enum("DoorActionDelayed", is_class=True)
DOOR_ACTION_DELAYED_PUBLISHER = ObservingPublisher(
    "door_action_delayed", DoorActionDelayed
)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_ID): cv.declare_id(RATGDOOutput),
        cv.Required(CONF_TYPE): cv.one_of(TYPE_BEEPER, lower=True),
        cv.Required(CONF_RTTTL): cv.use_id(rtttl.Rtttl),
        cv.Required(CONF_SONG): cv.string,
    }
).extend(RATGDO_CLIENT_SCHEMA)


async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await cg.add_variable(var.set_rtttl, config[CONF_RTTTL])
    # rtttl only compiles its callback in on request; before ESPHome 2027.1.0 that takes its define
    if hasattr(rtttl, "request_finished_playback_listener"):
        rtttl.request_finished_playback_listener()
    else:
        cg.add_define("USE_RTTTL_FINISHED_PLAYBACK_CALLBACK")
    # Played from flash, with no copy in RAM
    song = cg.FlashStringLiteral(config[CONF_SONG])
    cg.add(var.set_song(cg.StructInitializer(StaticSong, ("rtttl", song))))
    hub = await register_ratgdo_child(var, config)
    # It beeps when a vehicle arrives, if a vehicle sensor is configured
    if has_vehicle_sensors():
        VEHICLE_ARRIVING_PUBLISHER.add(
            hub,
            parent_ref(var).on_vehicle_arriving(
                VEHICLE_ARRIVING_PUBLISHER.param("state")
            ),
        )
    DOOR_ACTION_DELAYED_PUBLISHER.add(
        hub,
        parent_ref(var).on_door_action_delayed(
            DOOR_ACTION_DELAYED_PUBLISHER.param("state")
        ),
    )
