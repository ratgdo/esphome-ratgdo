from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import light
import esphome.config_validation as cv
from esphome.const import CONF_EFFECTS, CONF_ID
from esphome.types import ConfigType

from .. import (
    RATGDO_CLIENT_SCHMEA,
    ObservingPublisher,
    add_entity_dump,
    ratgdo_ns,
    register_ratgdo_child,
    validate_hub_is_secplus,
    validate_unique,
)

DEPENDENCIES = ["ratgdo"]

RATGDOLightOutput = ratgdo_ns.class_("RATGDOLightOutput", light.LightOutput)
publish_light_state = ratgdo_ns.publish_light_state

# Passed to the hub's set_light_publisher(), which subscribes it to the light state
LIGHT_PUBLISHER = ObservingPublisher(
    "light", ratgdo_ns.enum("LightState", is_class=True), observable="light_state"
)


def validate_single_light(config: ConfigType) -> ConfigType:
    """Validate that only one RATGDO light is configured."""
    validate_unique("light", "ratgdo_light", "Only one RATGDO light is allowed")
    return config


CONFIG_SCHEMA = cv.All(
    # On/off only, so ESPHome can leave out the color mode and transition code
    light.light_schema(RATGDOLightOutput, light.LightType.BINARY)
    .extend(RATGDO_CLIENT_SCHMEA)
    .extend(
        {
            # Each effect step would be a command to the opener
            cv.Optional(CONF_EFFECTS): cv.invalid(
                "The ratgdo light does not support effects"
            ),
        }
    ),
    validate_single_light,
)


def final_validate(config: ConfigType) -> None:
    """A dry contact opener only takes door commands."""
    validate_hub_is_secplus(config, "light")


FINAL_VALIDATE_SCHEMA = final_validate


async def to_code(config):
    var = await light.new_light(config)
    hub = await register_ratgdo_child(var, config)
    LIGHT_PUBLISHER.add(
        hub, publish_light_state(parent_ref(var), LIGHT_PUBLISHER.param("state"))
    )
    # ESPHome has no log_light(); the light logs only its header line
    add_entity_dump(
        hub,
        cg.esphome_ns.log_entity_header,
        "Light",
        await cg.get_variable(config[CONF_ID]),
    )
