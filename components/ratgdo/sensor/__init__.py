from typing import NamedTuple

from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import DEVICE_CLASS_DURATION, ENTITY_CATEGORY_DIAGNOSTIC, UNIT_SECOND
from esphome.types import ConfigType

from .. import (
    CONF_RATGDO_ID,
    OBSERVED_BY_TYPE,
    RATGDO_CLIENT_SCHMEA,
    TTC_LIMIT_PUBLISHER,
    add_entity_dump,
    enable_distance,
    observe,
    ratgdo_ns,
    register_ratgdo_child,
    unique_type_validator,
    use_publisher,
    validate_hub_is_secplusv2,
)

CONF_DISTANCE = "distance"
CONF_ENCODER = "encoder"
CONF_DISTANCE_SENSOR_ID = "distance_sensor_id"

DEPENDENCIES = ["ratgdo"]

RATGDODistanceSensor = ratgdo_ns.class_(
    "RATGDODistanceSensor", sensor.Sensor, cg.Component
)
RATGDOEncoderSensor = ratgdo_ns.class_(
    "RATGDOEncoderSensor", sensor.Sensor, cg.Component
)

CONF_TYPE = "type"
CONF_TTC_LIMIT = "ttc_limit"


class _Type(NamedTuple):
    label: str  # the dump_config name
    value_type: cg.MockObj  # the hub value's C++ type


# The sensor types published from a hub value; distance and encoder keep a component of their own
TYPES = {
    "openings": _Type("Openings", cg.uint16),
    "paired_devices_total": _Type("Paired Devices", cg.uint8),
    "paired_devices_remotes": _Type("Paired Remotes", cg.uint8),
    "paired_devices_keypads": _Type("Paired Keypads", cg.uint8),
    "paired_devices_wall_controls": _Type("Paired Wall Controls", cg.uint8),
    "paired_devices_accessories": _Type("Paired Accessories", cg.uint8),
    # The opener's auto close limit in seconds: Security+ 2.0 only, and unknown (NAN) until the
    # opener reports it
    CONF_TTC_LIMIT: _Type("TTC Limit", cg.uint16),
}

# One generated function per published type, subscribed through the hub's set_<type>_publisher()
PUBLISHERS = {
    key: cg.HubFunction(key, cg.void, [(sensor_type.value_type, "value")])
    for key, sensor_type in TYPES.items()
}
# The auto close time select adds to ttc_limit's as well, so that one is shared
PUBLISHERS[CONF_TTC_LIMIT] = TTC_LIMIT_PUBLISHER
# The distance sensor keeps its class (it reads the vl53l4cx in setup()) and is fed the same way
PUBLISHERS[CONF_DISTANCE] = cg.HubFunction("distance", cg.void, [(cg.int16, "value")])


VL53L4CXSensor = cg.esphome_ns.namespace("vl53l4cx").class_("VL53L4CXSensor")

_BASE_SCHEMA = sensor.sensor_schema().extend(RATGDO_CLIENT_SCHMEA)
_SCHEMAS = {sensor_type: _BASE_SCHEMA for sensor_type in TYPES}
_SCHEMAS[CONF_TTC_LIMIT] = sensor.sensor_schema(
    unit_of_measurement=UNIT_SECOND,
    device_class=DEVICE_CLASS_DURATION,
    accuracy_decimals=0,
    icon="mdi:timer-cog-outline",
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
).extend(RATGDO_CLIENT_SCHMEA)
# Distance and encoder have classes of their own
_SCHEMAS[CONF_ENCODER] = sensor.sensor_schema(RATGDOEncoderSensor).extend(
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
    unique_type_validator("sensor", "sensor"),
    _mark_distance,
)


def final_validate(config: ConfigType) -> None:
    if config[CONF_TYPE] == CONF_TTC_LIMIT:
        validate_hub_is_secplusv2(config, f"{CONF_TTC_LIMIT} sensor")


FINAL_VALIDATE_SCHEMA = final_validate


async def to_code(config):
    sensor_type = config[CONF_TYPE]
    if sensor_type == CONF_ENCODER:
        # Stays a component for its place in the setup order, see ratgdo_encoder_sensor.h
        cg.add_define("RATGDO_USE_ENCODER")
        var = await sensor.new_sensor(config)
        await cg.register_component(var, config)
        await register_ratgdo_child(var, config)
        return

    if sensor_type == CONF_DISTANCE:
        cg.add_define("RATGDO_USE_DISTANCE_SENSOR")
        use_publisher(CONF_DISTANCE)
        source = await cg.get_variable(config[CONF_DISTANCE_SENSOR_ID])
        var = await sensor.new_sensor(config, source)
        await cg.register_component(var, config)
        hub = await register_ratgdo_child(var, config)
    else:
        var = await sensor.new_sensor(config)
        hub = await cg.get_variable(config[CONF_RATGDO_ID])
        observe(OBSERVED_BY_TYPE[sensor_type])
        add_entity_dump(hub, sensor.sensor_ns.log_sensor, TYPES[sensor_type].label, var)
    publisher = PUBLISHERS[sensor_type]
    value = publisher.param("value")
    if sensor_type == CONF_TTC_LIMIT:
        # Unknown (NAN) until the opener reports it
        value = cg.RawExpression(
            f"{value} == ratgdo::TTC_SECONDS_UNKNOWN ? NAN : static_cast<float>({value})"
        )
    publisher.add(hub, parent_ref(var).publish_state(value))
