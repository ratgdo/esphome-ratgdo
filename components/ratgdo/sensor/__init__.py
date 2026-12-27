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
    RATGDO_CLIENT_SCHEMA,
    TTC_LIMIT_PUBLISHER,
    ObservingPublisher,
    RATGDOEncoderSensor,
    add_entity_dump,
    configured_types,
    ratgdo_ns,
    register_ratgdo_child,
    type_requirements,
    unique_type_validator,
)

CONF_DISTANCE_SENSOR_ID = "distance_sensor_id"
CONF_ENCODER = "encoder"

DEPENDENCIES = ["ratgdo"]

RATGDODistanceSensor = ratgdo_ns.class_(
    "RATGDODistanceSensor", sensor.Sensor, cg.Component
)

ttc_seconds_float = ratgdo_ns.ttc_seconds_float

# The sources of the types with a class of their own
_SOURCE_FILES = {
    CONF_DISTANCE: "ratgdo_distance_sensor.cpp",
    CONF_ENCODER: "ratgdo_encoder_sensor.cpp",
}


def FILTER_SOURCE_FILES() -> list[str]:
    """Exclude the sources of sensors that are not configured."""
    types = configured_types("sensor")
    return [source for type_, source in _SOURCE_FILES.items() if type_ not in types]


def _count(value: str, value_type: cg.MockObj = cg.uint8) -> ObservingPublisher:
    return ObservingPublisher(value, value_type, "value")


# The sensor types published from a hub value, all from reports only Security+ 2.0 has: the publisher
# and the dump_config name. Distance and encoder keep a component of their own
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
# Distance and encoder have classes of their own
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
        # Stays a component for its place in the setup order, see ratgdo_encoder_sensor.h
        var = await sensor.new_sensor(config)
        await cg.register_component(var, config)
        await register_ratgdo_child(var, config)
        return

    if sensor_type == CONF_DISTANCE:
        cg.add_define("RATGDO_USE_DISTANCE_SENSOR")
        source = await cg.get_variable(config[CONF_DISTANCE_SENSOR_ID])
        var = await sensor.new_sensor(config, source)
        await cg.register_component(var, config)
        hub = await register_ratgdo_child(var, config)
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
