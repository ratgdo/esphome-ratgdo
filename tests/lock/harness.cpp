// Builds the real lock/ratgdo_lock.h against a stub lock::Lock and hub, so pytest can run
// publish_lock_state() and RATGDOLock::control() through ctypes.
#include "lock/ratgdo_lock.h"

using esphome::lock::LockCall;
using esphome::lock::LockState;
using esphome::ratgdo::RATGDOComponent;
using esphome::ratgdo::RATGDOLock;

namespace {

RATGDOComponent g_hub;
RATGDOLock g_lock;

} // namespace

extern "C" {

void lock_reset()
{
    g_hub = RATGDOComponent { };
    g_lock.published.clear();
    g_lock.state = esphome::lock::LOCK_STATE_NONE;
    g_lock.set_parent(&g_hub);
}

// Feeds a hub LockState (0 UNLOCKED, 1 LOCKED, 2 UNKNOWN) to the generated publisher's call
void lock_publish(int state) { esphome::ratgdo::publish_lock_state(&g_lock, static_cast<esphome::ratgdo::LockState>(state)); }

// Runs control() with a lock::LockState, or with no state when state is negative
void lock_control(int state)
{
    LockCall call;
    if (state >= 0) {
        call.state_ = static_cast<LockState>(state);
    }
    g_lock.control(call);
}

int lock_published_count() { return static_cast<int>(g_lock.published.size()); }
int lock_published(int index) { return g_lock.published.at(index); }
int lock_hub_locks() { return g_hub.locks; }
int lock_hub_unlocks() { return g_hub.unlocks; }

} // extern "C"
