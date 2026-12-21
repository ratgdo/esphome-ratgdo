from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import light
import esphome.config_validation as cv
from esphome.const import CONF_EFFECTS, CONF_ID, CONF_OUTPUT_ID  # New in 2023.5
from esphome.types import ConfigType

from .. import (
    RATGDO_CLIENT_SCHMEA,
    add_entity_dump,
    observe,
    ratgdo_ns,
    register_ratgdo_child,
    validate_unique,
)

DEPENDENCIES = ["ratgdo"]

RATGDOLightOutput = ratgdo_ns.class_("RATGDOLightOutput", light.LightOutput)
publish_light_state = ratgdo_ns.publish_light_state
# ESPHome has no log_light(); the light logs only its header line
log_entity_header = cg.esphome_ns.log_entity_header

# Passed to the hub's set_light_publisher(), which subscribes it to the light state
LIGHT_PUBLISHER = cg.HubFunction(
    "light", cg.void, [(ratgdo_ns.enum("LightState", is_class=True), "state")]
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


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_OUTPUT_ID])
    await light.register_light(var, config)
    hub = await register_ratgdo_child(var, config)
    LIGHT_PUBLISHER.add(
        hub, publish_light_state(parent_ref(var), LIGHT_PUBLISHER.param("state"))
    )
    add_entity_dump(
        hub, log_entity_header, "Light", await cg.get_variable(config[CONF_ID])
    )
    observe("light_state")
