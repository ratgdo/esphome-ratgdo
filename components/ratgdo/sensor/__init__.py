from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import CONF_ID
from esphome.types import ConfigType

from .. import (
    CONF_RATGDO_ID,
    DUMP_TAG,
    ENTITY_DUMP,
    OBSERVED_BY_TYPE,
    RATGDO_CLIENT_SCHMEA,
    observe,
    ratgdo_ns,
    register_ratgdo_child,
    subscribe_distance,
    validate_unique,
)

CONF_DISTANCE = "distance"
CONF_DISTANCE_SENSOR_ID = "distance_sensor_id"

DEPENDENCIES = ["ratgdo"]

RATGDODistanceSensor = ratgdo_ns.class_(
    "RATGDODistanceSensor", sensor.Sensor, cg.Component
)

CONF_TYPE = "type"
# Sensor type -> dump_config name
TYPES = {
    "openings": "Openings",
    "paired_devices_total": "Paired Devices",
    "paired_devices_remotes": "Paired Remotes",
    "paired_devices_keypads": "Paired Keypads",
    "paired_devices_wall_controls": "Paired Wall Controls",
    "paired_devices_accessories": "Paired Accessories",
    "distance": "Distance",
    "encoder": "Encoder",
}

# Hub values the sensors publish; one generated function per type, subscribed through the
# hub's set_<type>_publisher()
PUBLISHERS = {
    key: cg.HubFunction(key, cg.void, [(value_type, "value")])
    for key, value_type in {
        "openings": cg.uint16,
        "paired_devices_total": cg.uint8,
        "paired_devices_remotes": cg.uint8,
        "paired_devices_keypads": cg.uint8,
        "paired_devices_wall_controls": cg.uint8,
        "paired_devices_accessories": cg.uint8,
    }.items()
}


def validate_unique_type(config: ConfigType) -> ConfigType:
    """Validate that each sensor type is only used once."""
    sensor_type = config[CONF_TYPE]
    validate_unique(
        "sensor", sensor_type, f"Only one sensor of type '{sensor_type}' is allowed"
    )
    return config


VL53L4CXSensor = cg.esphome_ns.namespace("vl53l4cx").class_("VL53L4CXSensor")

_BASE_SCHEMA = sensor.sensor_schema().extend(RATGDO_CLIENT_SCHMEA)
_SCHEMAS = {sensor_type: _BASE_SCHEMA for sensor_type in TYPES}
_SCHEMAS[CONF_DISTANCE] = (
    sensor.sensor_schema(RATGDODistanceSensor)
    .extend(
        {
            cv.Required(
                CONF_DISTANCE_SENSOR_ID,
                msg=f"The distance sensor now reads a vl53l4cx sensor given by {CONF_DISTANCE_SENSOR_ID}; "
                "re-import the v3.2 Disco yaml from https://ratgdo.github.io/esphome-ratgdo/",
            ): cv.use_id(VL53L4CXSensor),
        }
    )
    .extend(RATGDO_CLIENT_SCHMEA)
)

CONFIG_SCHEMA = cv.All(
    cv.typed_schema(_SCHEMAS, key=CONF_TYPE, lower=True),
    validate_unique_type,
)


async def to_code(config):
    sensor_type = config[CONF_TYPE]
    if sensor_type == CONF_DISTANCE:
        source = await cg.get_variable(config[CONF_DISTANCE_SENSOR_ID])
        var = cg.new_Pvariable(config[CONF_ID], source)
        await sensor.register_sensor(var, config)
        await cg.register_component(var, config)
        await register_ratgdo_child(var, config)
        cg.add_define("RATGDO_USE_DISTANCE_SENSOR")
        subscribe_distance()
        return

    var = await sensor.new_sensor(config)
    hub = await cg.get_variable(config[CONF_RATGDO_ID])
    if sensor_type == "encoder":
        cg.add_define("RATGDO_USE_ENCODER")
        cg.add(hub.set_encoder_sensor(var))
    else:
        publisher = PUBLISHERS[sensor_type]
        publisher.add(hub, parent_ref(var).publish_state(publisher.param("value")))
    if (observed := OBSERVED_BY_TYPE.get(sensor_type)) is not None:
        observe(observed)
    ENTITY_DUMP.add(
        hub,
        sensor.sensor_ns.log_sensor(
            DUMP_TAG,
            "",
            cg.RawExpression(f'LOG_STR_LITERAL("RATGDO {TYPES[sensor_type]}")'),
            parent_ref(var),
        ),
    )
