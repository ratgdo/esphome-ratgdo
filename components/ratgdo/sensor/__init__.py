from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import sensor
from esphome.components.vl53l4cx.sensor import VL53L4CXSensor
import esphome.config_validation as cv
from esphome.const import (
    CONF_DISTANCE,
    CONF_TYPE,
    DEVICE_CLASS_DURATION,
    ENTITY_CATEGORY_DIAGNOSTIC,
    UNIT_SECOND,
)
from esphome.types import ConfigType

from .. import (
    CONF_RATGDO_ID,
    CONF_TTC_LIMIT,
    ENTITY_SETUP,
    RATGDO_CLIENT_SCHEMA,
    TTC_LIMIT_PUBLISHER,
    ObservingPublisher,
    RATGDOEncoderSensor,
    add_entity_dump,
    add_entity_setup,
    filter_source_files_from_types,
    ratgdo_ns,
    register_ratgdo_child,
    type_requirements,
    unique_type_validator,
)

CONF_DISTANCE_SENSOR_ID = "distance_sensor_id"
CONF_ENCODER = "encoder"

DEPENDENCIES = ["ratgdo"]

RATGDODistanceSensor = ratgdo_ns.class_("RATGDODistanceSensor", sensor.Sensor)

ttc_seconds_float = ratgdo_ns.ttc_seconds_float

FILTER_SOURCE_FILES = filter_source_files_from_types(
    "sensor", {"ratgdo_distance_sensor.cpp": {CONF_DISTANCE}}
)


def _count(value: str, value_type: cg.MockObj = cg.uint8) -> ObservingPublisher:
    return ObservingPublisher(value, value_type, "value")


# The sensor types published from a hub value, all from reports only Security+ 2.0 has: the publisher
# and the dump_config name. The hub publishes the encoder's itself
TYPES = {
    "openings": (_count("openings", cg.uint16), "Openings"),
    "paired_devices_total": (_count("paired_total"), "Paired Devices"),
    "paired_devices_remotes": (_count("paired_remotes"), "Paired Remotes"),
    "paired_devices_keypads": (_count("paired_keypads"), "Paired Keypads"),
    "paired_devices_wall_controls": (
        _count("paired_wall_controls"),
        "Paired Wall Controls",
    ),
    "paired_devices_accessories": (_count("paired_accessories"), "Paired Accessories"),
    # Shared with the auto close time select
    CONF_TTC_LIMIT: (TTC_LIMIT_PUBLISHER, "TTC Limit"),
}
# The distance sensor keeps its class (it reads the vl53l4cx in setup()) and is fed the same way
DISTANCE_PUBLISHER = _count(CONF_DISTANCE, cg.int16)


_BASE_SCHEMA = sensor.sensor_schema().extend(RATGDO_CLIENT_SCHEMA)
_SCHEMAS = dict.fromkeys(TYPES, _BASE_SCHEMA)
_SCHEMAS[CONF_TTC_LIMIT] = sensor.sensor_schema(
    unit_of_measurement=UNIT_SECOND,
    device_class=DEVICE_CLASS_DURATION,
    accuracy_decimals=0,
    icon="mdi:timer-cog-outline",
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
).extend(RATGDO_CLIENT_SCHEMA)
# A type of its own for the check of the hub's encoder_sensor
_SCHEMAS[CONF_ENCODER] = sensor.sensor_schema(RATGDOEncoderSensor).extend(
    RATGDO_CLIENT_SCHEMA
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
    .extend(RATGDO_CLIENT_SCHEMA)
)


CONFIG_SCHEMA = cv.typed_schema(_SCHEMAS, key=CONF_TYPE, lower=True)

FINAL_VALIDATE_SCHEMA = cv.All(
    unique_type_validator("sensor"),
    type_requirements(
        "sensor",
        secplusv2=TYPES,
        encoder={CONF_ENCODER},
    ),
)


async def to_code(config: ConfigType) -> None:
    sensor_type = config[CONF_TYPE]
    if sensor_type == CONF_ENCODER:
        var = await sensor.new_sensor(config)
        hub = await cg.get_variable(config[CONF_RATGDO_ID])
        ENTITY_SETUP.add(hub, parent_ref(hub).setup_encoder_sensor(parent_ref(var)))
        add_entity_dump(hub, sensor.sensor_ns.log_sensor, "Encoder", var)
        return

    if sensor_type == CONF_DISTANCE:
        cg.add_define("RATGDO_USE_DISTANCE_SENSOR")
        source = await cg.get_variable(config[CONF_DISTANCE_SENSOR_ID])
        var = await sensor.new_sensor(config, source)
        hub = await register_ratgdo_child(var, config)
        add_entity_setup(hub, sensor.sensor_ns.log_sensor, "Distance", var)
        publisher = DISTANCE_PUBLISHER
    else:
        publisher, name = TYPES[sensor_type]
        var = await sensor.new_sensor(config)
        hub = await cg.get_variable(config[CONF_RATGDO_ID])
        add_entity_dump(hub, sensor.sensor_ns.log_sensor, name, var)
    value = publisher.param("value")
    if sensor_type == CONF_TTC_LIMIT:
        value = ttc_seconds_float(value)
    publisher.add(hub, parent_ref(var).publish_state(value))
