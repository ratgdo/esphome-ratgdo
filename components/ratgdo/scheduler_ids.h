#pragma once

#include <cstdint>

// The IDs of the hub's timeouts and intervals; uint32_t to avoid heap allocations
namespace esphome::ratgdo::scheduler_ids {

enum : uint32_t {
  INTERVAL_POSITION_SYNC,
  TIMEOUT_DOOR_QUERY_STATE,
  TIMEOUT_DOOR_ACTION,
  TIMEOUT_MOVE_TO_POSITION,
  TIMEOUT_CLEAR_MOTION,
  TIMEOUT_LIGHT_BUTTON_RELEASE,
  // Secplus1's door state callbacks (scheduler owner ratgdo_)
  TIMEOUT_DOOR_STATE_EXPIRY,
  TIMEOUT_PRESENCE_DETECT_WINDOW,
  TIMEOUT_CLEAR_PRESENCE,
  TIMEOUT_PRESENCE_OBSTRUCTION,
  TIMEOUT_PRESENCE_OFF_HOLD,
  TIMEOUT_WALL_PANEL_EMULATION,
  TIMEOUT_SYNC,
  INTERVAL_STATUS_WATCHDOG,
  TIMEOUT_ENCODER_STOPPED,
  TIMEOUT_DOOR_PENDING_EXPIRY,  // DoorControl; Secplus1 has TIMEOUT_DOOR_STATE_EXPIRY
  TIMEOUT_DIR_CORRECTION,       // the wrong-direction correction's STOP
  TIMEOUT_DOOR_MOVING_EXPIRY,   // Secplus1's door_moving (#723)
  TIMEOUT_DOOR_CONFIRM_STATE,   // Security+ 2.0: reads a state the opener did not report
  TIMEOUT_TTC_QUERY,            // Secplus2's TTC queries: the state at sync, and a hold or limit request's
  TIMEOUT_TTC_ANSWER,           // Secplus2's deferred answer to the opener's auto close check
  TIMEOUT_TTC_COUNTING_CHECK,   // Secplus2's read-back of Counting taken from a countdown
  TIMEOUT_BATTERY_SETTLED,      // Secplus2's wait before the battery shows Charging or No battery
  TIMEOUT_BATTERY_QUERY,        // Secplus2's battery query when a STATUS says otherwise about the power
  TIMEOUT_BEAM_BROKEN,          // Secplus2's check of a beam break that has not cleared
  TIMEOUT_LIGHT_CHECK,          // Secplus2's check that the opener followed a light command
  TIMEOUT_COMMAND_RERUN,        // DryContactDoor: a single-button Open or Close run again after a reversing press
  TIMEOUT_DOOR_LEAVING,  // DryContactDoor: the wait for the encoder's first steps, or for a limit switch after a press
                         // sent the door from its end, or back to it
  TIMEOUT_DRY_CONTACT_PRESS,  // DryContactDoor: a press's release, then the gap before the next
  TIMER_ID_END,               // keep last: the harness of tests/door_control looks names up below it
};

}  // namespace esphome::ratgdo::scheduler_ids
