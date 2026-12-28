"""Stands in for ESPHome's vl53l4cx, which does not build for the host: a sensor the tests publish to."""

import esphome.codegen as cg
from esphome.components import sensor

VL53L4CXSensor = cg.esphome_ns.namespace("vl53l4cx").class_(
    "VL53L4CXSensor", sensor.Sensor, cg.Component
)
CONFIG_SCHEMA = sensor.sensor_schema(VL53L4CXSensor)


async def to_code(config):
    await sensor.new_sensor(config)
