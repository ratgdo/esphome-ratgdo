import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import CONF_ID
from esphome.types import ConfigType

from .. import (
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


def _select_sensor_class(config: ConfigType) -> ConfigType:
    """Override the ID type for the distance sensor, which needs its own class/storage."""
    if config[CONF_TYPE] == CONF_DISTANCE:
        if CONF_DISTANCE_SENSOR_ID not in config:
            raise cv.Invalid(
                f"The distance sensor now reads a vl53l4cx sensor given by "
                f"{CONF_DISTANCE_SENSOR_ID}; re-import the v3.2 Disco yaml from "
                "https://ratgdo.github.io/esphome-ratgdo/",
                path=[CONF_DISTANCE_SENSOR_ID],
            )
        config[CONF_ID].type = RATGDODistanceSensor
    elif CONF_DISTANCE_SENSOR_ID in config:
        raise cv.Invalid(
            f"{CONF_DISTANCE_SENSOR_ID} is only for type: {CONF_DISTANCE}",
            path=[CONF_DISTANCE_SENSOR_ID],
        )
    return config


CONFIG_SCHEMA = cv.All(
    sensor.sensor_schema(RATGDOSensor)
    .extend(
        {
            cv.Required(CONF_TYPE): cv.enum(TYPES, lower=True),
            cv.Optional(CONF_DISTANCE_SENSOR_ID): cv.use_id(sensor.Sensor),
        }
    )
    .extend(RATGDO_CLIENT_SCHMEA),
    validate_unique_type,
    _select_sensor_class,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await sensor.register_sensor(var, config)
    await cg.register_component(var, config)
    cg.add(var.set_ratgdo_sensor_type(config[CONF_TYPE]))
    await register_ratgdo_child(var, config)

    if config[CONF_TYPE] == CONF_DISTANCE:
        source = await cg.get_variable(config[CONF_DISTANCE_SENSOR_ID])
        cg.add(var.set_source(source))
        cg.add_define("RATGDO_USE_DISTANCE_SENSOR")
        subscribe_distance()
    if (observed := OBSERVED_BY_TYPE.get(config[CONF_TYPE])) is not None:
        observe(observed)
    if config[CONF_TYPE] == "encoder":
        cg.add_define("RATGDO_USE_ENCODER")
