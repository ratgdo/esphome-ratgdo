"""Test-only: one more saved value, created before ratgdo's, so an ESP8266 stores ratgdo's in the next slot."""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.coroutine import coroutine_with_priority

CONFIG_SCHEMA = cv.Schema({})


# Ahead of the components' own code, which creates ratgdo's preferences
@coroutine_with_priority(500.0)
async def to_code(config):
    cg.add(
        cg.RawStatement(
            "{ uint32_t v = 0xA5A5A5A5; "
            "auto pref = global_preferences->make_preference<uint32_t>(0x5107ABCD, true); pref.save(&v); }"
        )
    )
