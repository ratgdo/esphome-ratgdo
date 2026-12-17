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
    enable_distance,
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
RATGDOEncoderSensor = ratgdo_ns.class_(
    "RATGDOEncoderSensor", sensor.Sensor, cg.Component
)

CONF_TYPE = "type"
# Sensor type -> (dump_config name, the hub value's C++ type; None for the types that keep a
# component of their own)
TYPES = {
    "openings": ("Openings", cg.uint16),
    "paired_devices_total": ("Paired Devices", cg.uint8),
    "paired_devices_remotes": ("Paired Remotes", cg.uint8),
    "paired_devices_keypads": ("Paired Keypads", cg.uint8),
    "paired_devices_wall_controls": ("Paired Wall Controls", cg.uint8),
    "paired_devices_accessories": ("Paired Accessories", cg.uint8),
    "distance": ("Distance", None),
    "encoder": ("Encoder", None),
}

# One generated function per published type, subscribed through the hub's set_<type>_publisher()
PUBLISHERS = {
    key: cg.HubFunction(key, cg.void, [(value_type, "value")])
    for key, (_, value_type) in TYPES.items()
    if value_type is not None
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
_SCHEMAS["encoder"] = sensor.sensor_schema(RATGDOEncoderSensor).extend(
    RATGDO_CLIENT_SCHMEA
)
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


def _mark_distance(config: ConfigType) -> ConfigType:
    """Let the log level select offer the distance option when a distance sensor is configured."""
    if config[CONF_TYPE] == CONF_DISTANCE:
        enable_distance()
    return config


CONFIG_SCHEMA = cv.All(
    cv.typed_schema(_SCHEMAS, key=CONF_TYPE, lower=True),
    validate_unique_type,
    _mark_distance,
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

    if sensor_type == "encoder":
        # Keeps its component: see ratgdo_encoder_sensor.h
        var = cg.new_Pvariable(config[CONF_ID])
        await sensor.register_sensor(var, config)
        await cg.register_component(var, config)
        await register_ratgdo_child(var, config)
        cg.add_define("RATGDO_USE_ENCODER")
        return

    var = await sensor.new_sensor(config)
    hub = await cg.get_variable(config[CONF_RATGDO_ID])
    publisher = PUBLISHERS[sensor_type]
    publisher.add(hub, parent_ref(var).publish_state(publisher.param("value")))
    if (observed := OBSERVED_BY_TYPE.get(sensor_type)) is not None:
        observe(observed)
    ENTITY_DUMP.add(
        hub,
        sensor.sensor_ns.log_sensor(
            DUMP_TAG,
            "  ",
            cg.RawExpression(f'LOG_STR_LITERAL("RATGDO {TYPES[sensor_type][0]}")'),
            parent_ref(var),
        ),
    )
