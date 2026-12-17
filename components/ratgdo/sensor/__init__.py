import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import CONF_ID
from esphome.types import ConfigType

from .. import (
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

RATGDOSensor = ratgdo_ns.class_("RATGDOSensor", sensor.Sensor, cg.Component)
RATGDODistanceSensor = ratgdo_ns.class_("RATGDODistanceSensor", RATGDOSensor)
RATGDOSensorType = ratgdo_ns.enum("RATGDOSensorType")

CONF_TYPE = "type"
TYPES = {
    "openings": RATGDOSensorType.RATGDO_OPENINGS,
    "paired_devices_total": RATGDOSensorType.RATGDO_PAIRED_DEVICES_TOTAL,
    "paired_devices_remotes": RATGDOSensorType.RATGDO_PAIRED_REMOTES,
    "paired_devices_keypads": RATGDOSensorType.RATGDO_PAIRED_KEYPADS,
    "paired_devices_wall_controls": RATGDOSensorType.RATGDO_PAIRED_WALL_CONTROLS,
    "paired_devices_accessories": RATGDOSensorType.RATGDO_PAIRED_ACCESSORIES,
    "distance": RATGDOSensorType.RATGDO_DISTANCE,
    "encoder": RATGDOSensorType.RATGDO_ENCODER,
}


def validate_unique_type(config: ConfigType) -> ConfigType:
    """Validate that each sensor type is only used once."""
    sensor_type = config[CONF_TYPE]
    validate_unique(
        "sensor", sensor_type, f"Only one sensor of type '{sensor_type}' is allowed"
    )
    return config


VL53L4CXSensor = cg.esphome_ns.namespace("vl53l4cx").class_("VL53L4CXSensor")

_BASE_SCHEMA = sensor.sensor_schema(RATGDOSensor).extend(RATGDO_CLIENT_SCHMEA)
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


def _mark_distance(config: ConfigType) -> ConfigType:
    """Let the log level select offer the distance option when a distance sensor is configured."""
    if config[CONF_TYPE] == CONF_DISTANCE:
        enable_distance()
    return config


CONFIG_SCHEMA = cv.All(
    cv.typed_schema(_SCHEMAS, key=CONF_TYPE, enum=TYPES, lower=True),
    validate_unique_type,
    _mark_distance,
)


async def to_code(config):
    if config[CONF_TYPE] == CONF_DISTANCE:
        source = await cg.get_variable(config[CONF_DISTANCE_SENSOR_ID])
        var = cg.new_Pvariable(config[CONF_ID], source)
    else:
        var = cg.new_Pvariable(config[CONF_ID])
    await sensor.register_sensor(var, config)
    await cg.register_component(var, config)
    cg.add(var.set_ratgdo_sensor_type(config[CONF_TYPE]))
    await register_ratgdo_child(var, config)

    if config[CONF_TYPE] == CONF_DISTANCE:
        cg.add_define("RATGDO_USE_DISTANCE_SENSOR")
        subscribe_distance()
    if (observed := OBSERVED_BY_TYPE.get(config[CONF_TYPE])) is not None:
        observe(observed)
    if config[CONF_TYPE] == "encoder":
        cg.add_define("RATGDO_USE_ENCODER")
