from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import lock
from esphome.types import ConfigType

from .. import (
    RATGDO_CLIENT_SCHEMA,
    ObservingPublisher,
    add_entity_dump,
    ratgdo_ns,
    register_ratgdo_child,
    single_secplus_entity,
)

DEPENDENCIES = ["ratgdo"]

RATGDOLock = ratgdo_ns.class_("RATGDOLock", lock.Lock)

# Passed to the hub's set_lock_state_publisher(), which subscribes it to the lock state
LOCK_PUBLISHER = ObservingPublisher(
    "lock_state", ratgdo_ns.enum("LockState", is_class=True)
)
publish_lock_state = ratgdo_ns.publish_lock_state


CONFIG_SCHEMA = lock.lock_schema(RATGDOLock).extend(RATGDO_CLIENT_SCHEMA)


FINAL_VALIDATE_SCHEMA = single_secplus_entity("lock")


async def to_code(config: ConfigType) -> None:
    var = await lock.new_lock(config)
    hub = await register_ratgdo_child(var, config)
    LOCK_PUBLISHER.add(
        hub, publish_lock_state(parent_ref(var), LOCK_PUBLISHER.param("state"))
    )
    # ESPHome has no log_lock() helper; the generic entity header logs the name
    add_entity_dump(hub, cg.esphome_ns.log_entity_header, "Lock", var)
