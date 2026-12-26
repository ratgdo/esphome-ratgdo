from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import light
import esphome.config_validation as cv
from esphome.const import CONF_EFFECTS, CONF_ID
from esphome.types import ConfigType

from .. import (
    RATGDO_CLIENT_SCHEMA,
    ObservingPublisher,
    add_entity_dump,
    ratgdo_ns,
    register_ratgdo_child,
    single_entity_validator,
    validate_hub_is_secplus,
)

DEPENDENCIES = ["ratgdo"]

RATGDOLightOutput = ratgdo_ns.class_("RATGDOLightOutput", light.LightOutput)
publish_light_state = ratgdo_ns.publish_light_state

# Passed to the hub's set_light_state_publisher(), which subscribes it to the light state
LIGHT_PUBLISHER = ObservingPublisher(
    "light_state", ratgdo_ns.enum("LightState", is_class=True)
)


CONFIG_SCHEMA = (
    # On/off only, so ESPHome can leave out the color mode and transition code
    light.light_schema(RATGDOLightOutput, light.LightType.BINARY)
    .extend(RATGDO_CLIENT_SCHEMA)
    .extend(
        {
            # Each effect step would be a command to the opener
            cv.Optional(CONF_EFFECTS): cv.invalid(
                "The ratgdo light does not support effects"
            ),
        }
    )
)


def final_validate(config: ConfigType) -> None:
    validate_hub_is_secplus(config, "light")


FINAL_VALIDATE_SCHEMA = cv.All(single_entity_validator("light"), final_validate)


async def to_code(config: ConfigType) -> None:
    var = await light.new_light(config)
    hub = await register_ratgdo_child(var, config)
    light_state = await cg.get_variable(config[CONF_ID])
    LIGHT_PUBLISHER.add(
        hub,
        publish_light_state(
            parent_ref(var), parent_ref(light_state), LIGHT_PUBLISHER.param("state")
        ),
    )
    # ESPHome has no log_light(); the light logs only its header line
    add_entity_dump(hub, cg.esphome_ns.log_entity_header, "Light", light_state)
