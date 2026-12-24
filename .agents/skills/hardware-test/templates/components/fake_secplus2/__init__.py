"""Test-only fake Security+ 2.0 opener (the wireline side) for templates/secplus2_fake_opener.yaml."""

import esphome.codegen as cg
from esphome.components import esp32
import esphome.config_validation as cv
from esphome.const import CONF_ID

DEPENDENCIES = ["esp32"]

fake_ns = cg.esphome_ns.namespace("fake_secplus2")
FakeSecplus2 = fake_ns.class_("FakeSecplus2", cg.Component)

CONF_TX_PIN = "tx_pin"
CONF_RX_PIN = "rx_pin"
CONF_CLIENT_ID = "client_id"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(FakeSecplus2),
        cv.Required(CONF_TX_PIN): cv.int_range(0, 48),
        cv.Required(CONF_RX_PIN): cv.int_range(0, 48),
        cv.Optional(CONF_CLIENT_ID, default=0x00A5A5A5): cv.hex_uint32_t,
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add(var.set_pins(config[CONF_TX_PIN], config[CONF_RX_PIN]))
    cg.add(var.set_client_id(config[CONF_CLIENT_ID]))
    # The secplus library at the commit ratgdo builds with on ESP-IDF, for encode/decode_wireline
    esp32.add_idf_component(
        name="secplus",
        repo="https://github.com/ratgdo/secplus.git",
        ref="a4036e02b5d4c834961eced034773088074efb00",
    )
