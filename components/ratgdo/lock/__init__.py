from esphome.automation import parent_ref
import esphome.codegen as cg
from esphome.components import lock
import esphome.config_validation as cv
from esphome.const import CONF_ID
from esphome.types import ConfigType

from .. import (
    DUMP_TAG,
    ENTITY_DUMP,
    RATGDO_CLIENT_SCHMEA,
    observe,
    ratgdo_ns,
    register_ratgdo_child,
    validate_unique,
)

DEPENDENCIES = ["ratgdo"]

RATGDOLock = ratgdo_ns.class_("RATGDOLock", lock.Lock)

# Passed to the hub's set_lock_publisher(), which subscribes it to the lock state
RatgdoLockState = ratgdo_ns.enum("LockState", is_class=True)
LOCK_PUBLISHER = cg.HubFunction("lock", cg.void, [(RatgdoLockState, "state")])


def validate_single_lock(config: ConfigType) -> ConfigType:
    """Validate that only one RATGDO lock is configured."""
    validate_unique("lock", "ratgdo_lock", "Only one RATGDO lock is allowed")
    return config


CONFIG_SCHEMA = cv.All(
    lock.lock_schema(RATGDOLock)
    .extend(
        {
            cv.GenerateID(): cv.declare_id(RATGDOLock),
        }
    )
    .extend(RATGDO_CLIENT_SCHMEA),
    validate_single_lock,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await lock.register_lock(var, config)
    hub = await register_ratgdo_child(var, config)
    lock_ref = parent_ref(var)
    state = LOCK_PUBLISHER.param("state")
    # An unknown state publishes nothing; publish_state() skips a state the lock already has
    LOCK_PUBLISHER.add(
        hub,
        cg.RawStatement(
            f"if ({state} != {RatgdoLockState.UNKNOWN}) "
            f"{lock_ref}->publish_state({state} == {RatgdoLockState.LOCKED} "
            f"? {lock.LockState.LOCK_STATE_LOCKED} : {lock.LockState.LOCK_STATE_UNLOCKED});"
        ),
    )
    # LOG_LOCK is a macro that logs under TAG; ESPHome has no log_lock() function
    ENTITY_DUMP.add(
        hub,
        cg.RawStatement(
            f'{{ const char *const TAG = {DUMP_TAG}; LOG_LOCK("  ", "RATGDO Lock", {lock_ref}); }}'
        ),
    )
    observe("lock_state")
