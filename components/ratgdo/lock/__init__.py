from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import lock
import esphome.config_validation as cv
from esphome.types import ConfigType

from .. import (
    RATGDO_CLIENT_SCHMEA,
    ObservingPublisher,
    add_entity_dump,
    ratgdo_ns,
    register_ratgdo_child,
    single_entity_validator,
    validate_hub_is_secplus,
)

DEPENDENCIES = ["ratgdo"]

RATGDOLock = ratgdo_ns.class_("RATGDOLock", lock.Lock)

# Passed to the hub's set_lock_publisher(), which subscribes it to the lock state
LOCK_PUBLISHER = ObservingPublisher(
    "lock", ratgdo_ns.enum("LockState", is_class=True), observable="lock_state"
)
publish_lock_state = ratgdo_ns.publish_lock_state


CONFIG_SCHEMA = cv.All(
    lock.lock_schema(RATGDOLock).extend(RATGDO_CLIENT_SCHMEA),
    single_entity_validator("lock"),
)


def final_validate(config: ConfigType) -> None:
    validate_hub_is_secplus(config, "lock")


FINAL_VALIDATE_SCHEMA = final_validate


async def to_code(config):
    var = await lock.new_lock(config)
    hub = await register_ratgdo_child(var, config)
    LOCK_PUBLISHER.add(
        hub, publish_lock_state(parent_ref(var), LOCK_PUBLISHER.param("state"))
    )
    # ESPHome has no log_lock() helper; the generic entity header logs the name
    add_entity_dump(hub, cg.esphome_ns.log_entity_header, "Lock", var)
