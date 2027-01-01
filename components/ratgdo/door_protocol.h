#pragma once

#include "ratgdo_state.h"

#include <concepts>
#include <cstdint>
#include <type_traits>

namespace esphome::ratgdo {

// The hooks DoorControl's shared code asks of the protocol, given const where DoorControl passes a value, so a hook
// taking one by mutable reference fails here and not at the call site; asserted on the protocol class each host binds
// (ProtocolImpl in ratgdo.h, FakeProtocol in the tests' harness).
// The hooks live in the "DoorControl hooks" block of Secplus1Door, Secplus2Door and DryContactDoor, those both
// Security+ protocols answer alike in SecplusSharedHooks (secplus_door.h), and those that differ with a door encoder
// in a base of these with a version for each board: SecplusEncoderHooks, and DryContactEncoder or DryContactSwitches.
// Those of a feature that several of these do without are in bases in hook_bases.h, which each class names.
// DoorControl reaches them through protocol_t<Host> and selects code with if constexpr, so every flag must be a
// constant expression.
// There are no defaults: a protocol states every flag, so a new one cannot pick up another's behaviour by leaving one
// out. A new hook in DoorControl is added here as well. Door is the host DoorControl runs in (RATGDOComponent, the
// harness's FakeHost), which some hooks are given.
// Not checked here: a protocol must also call DoorControl's door_sent_() (door_control.h).
template<typename T, typename Door>
concept DoorProtocolContract =
    requires(T protocol, Door &door, const DoorAction action, const DoorAction command, const DoorAction press,
             const DoorAction cancelled, const DoorState state, const DoorState before, const DoorPending next,
             const bool from_opener, const float delta, const float position, const uint32_t now_ms,
             const uint32_t pulses, const uint32_t elapsed_ms, const uint32_t gap_us, const int8_t dir,
             const int16_t steps, const bool obstructed, const bool awake, const bool maybe_closed) {
      // A press that sends nothing: the protocol drops what an earlier press left under way. It may
      // still turn the door, if its last press sends it the other way after all
      { protocol.door_press_skipped() } -> std::same_as<void>;
      // A command the protocol cannot accept now. Asked before planning any presses or their timers
      { T::door_command_blocked(door) } -> std::same_as<bool>;
      // Whether that can be true: false leaves the question out of the build
      requires std::same_as<decltype(T::BLOCKS_DOOR_COMMANDS), const bool>;
      typename std::bool_constant<T::BLOCKS_DOOR_COMMANDS>;
      // A new command: the protocol drops the one that has not gone out, tells DoorControl
      // (door_command_removed()) and returns it, or UNKNOWN. What it waits to send again for a command
      // that did go out is dropped too
      { protocol.cancel_queued_door_commands() } -> std::same_as<DoorAction>;
      // Whether a CLOSE closes the door without obstruction sensors; otherwise close_action_() picks
      // CLOSE or the TOGGLE fallback
      { protocol.closes_without_sensors() } -> std::same_as<bool>;
      // A press the protocol sent that no report answered yet: DoorControl counts an UNKNOWN door as
      // moving, and what waits behind a STOP waits for the answer (always false where presses are
      // not matched to their answers)
      { T::press_unanswered(door) } -> std::same_as<bool>;
      // The door state DoorControl acts on (effective_door_state()): the reported one, or where an
      // unanswered press sends the door
      { T::door_state_ahead(door) } -> std::same_as<DoorState>;
      // A door state arrived, from the opener or (from_opener false) the encoder count: the state to
      // show for it. The opener's may answer the last press
      { T::door_state_received(door, state, from_opener) } -> std::same_as<DoorState>;
      // A door state other than the one shown is about to be taken (at now_ms), and door_state still
      // reads the last one
      { T::door_state_changing(door, state, now_ms) } -> std::same_as<void>;
      // What was saved is restored at boot, the cover's position or on encoder boards the calibration:
      // whether the door may be at the closed end
      { T::restored_at_boot(door, maybe_closed) } -> std::same_as<void>;
      // On encoder boards, a state the encoder shows that the opener did not report
      { T::encoder_end_inferred(door, state) } -> std::same_as<void>;
      // An Open or a Close (command) that takes more than one press (the first is press): true when the
      // protocol has the presses under way, and DoorControl sends nothing itself
      { T::multi_press(door, command, press) } -> std::same_as<bool>;
      // A move to a position (delta from where the door is) whose press would send the door the
      // other way: true when it is not sent
      { T::move_press_reverses(door, delta, position) } -> std::same_as<bool>;
      // The STOP DoorControl sent for a command to wait behind reversed the door at once (its state
      // no longer the one before): true when nothing waits behind it
      { T::stop_press_reversed(door, before, next) } -> std::same_as<bool>;
      // DoorControl is about to send a STOP of its own, for a command to wait behind or to end a move to
      // a position: true when the blocked beam rules it out, and the door is left as it is
      { T::own_stop_ruled_out(door) } -> std::same_as<bool>;
      // The Close about to go out is one the opener warns of itself: the closing delay does not hold it back
      { T::close_warns(door) } -> std::same_as<bool>;
      // A move to a position in the direction of an unanswered press sends that press again. False: it stops the
      // door first, as a repeated press could stop or turn it
      { T::repeats_unanswered(door) } -> std::same_as<bool>;
      // door_close() was called: a Close like any other, also if the one it replaces was a special kind of the
      // protocol's own (run_close_())
      { T::plain_close_asked(door) } -> std::same_as<void>;
      // The STOP that ends a move to a position is due: true when the door still shows an end and the STOP
      // could start it. DoorControl waits for the door to leave, then drops the STOP
      { T::stop_starts_door(door) } -> std::same_as<bool>;
      // The wait behind a STOP ended with no stop shown, as the door still moves or never started: true when
      // the protocol sent the command that waited (next), otherwise DoorControl drops it
      { T::turn_after_unanswered_stop(door, next) } -> std::same_as<bool>;
      // The way a command means the door to go (dir: 1 open, -1 close), or 0 for no way: a Toggle, a
      // door at rest, a move that ended or that a STOP ends
      { T::direction_intended(door, dir) } -> std::same_as<void>;
      // The wrong-direction correction, which stops a door that goes the other way from the command
      // and sends it again. An Open or a Close (next) while the door already moves its way: the
      // direction to correct to
      { T::correction_dir_set(door, next) } -> std::same_as<void>;
      // An Open or a Close (next), after what it called off unsent (cancelled): true when the correction
      // was about to stop a door going that way, and is called off instead
      { T::correction_goes_way(door, next, cancelled) } -> std::same_as<bool>;
      // The pending action was dropped, and the correction's STOP with it
      { T::correction_called_off(door) } -> std::same_as<void>;
      // The encoder shows the door moving: stop it if it goes the wrong way, unless the
      // opener reversed it for an obstruction
      { T::correct_direction(door) } -> std::same_as<void>;
      // The closing delay of a Close ended: true to drop it, since the door moves or has closed and the press
      // would stop, turn or open it. False where the protocol sees to that itself
      { T::drops_delayed_close(door) } -> std::same_as<bool>;
      // The encoder count changed (by steps), before DoorEncoder takes the step in
      { T::encoder_step(door, steps) } -> std::same_as<void>;
      // A Toggle, a command refused (door_command_blocked()) or a wall button press, with an action
      // pending: drop it, or have the door's stop end it
      { T::toggle_pending(door) } -> std::same_as<void>;
      // The obstruction sensor on the beam pin, checked every OBSTRUCTION_CHECK_PERIOD. Whether a check that counted
      // pulses over elapsed_ms is a brief beam break, taken as a broken reading (awake: the sensor has not read asleep
      // for the last ASLEEP_SETTLE_MS; gap_us as in ObstructionInput)
      { protocol.beam_break(pulses, elapsed_ms, gap_us, awake) } -> std::same_as<bool>;
      // A pin reading, broken (obstructed) or clear: the state to show. The protocol may
      // also act on the reading here (DryContactDoor: the opener's reversal)
      { T::pin_obstruction_state(door, obstructed) } -> std::same_as<ObstructionState>;

      // A Close is sent as CLOSE, and the protocol picks its TOGGLE fallback as it goes out
      // (Secplus2Door::door_press_due()); otherwise close_action_() picks it before it is sent
      requires std::same_as<decltype(T::CLOSE_FALLBACK_AS_SENT), const bool>;
      typename std::bool_constant<T::CLOSE_FALLBACK_AS_SENT>;
      // True: the wait behind a STOP starts when the STOP goes out (door_sent_()), and at its end a report at rest
      // from before it counts, unless a later press is unanswered.
      // False: the wait starts when DoorControl queues what waits
      requires std::same_as<decltype(T::STOP_WAIT_FROM_SEND), const bool>;
      typename std::bool_constant<T::STOP_WAIT_FROM_SEND>;
      // How long that wait runs
      requires std::same_as<decltype(T::STOP_ANSWER_WAIT_MS), const uint32_t>;
      typename std::integral_constant<uint32_t, T::STOP_ANSWER_WAIT_MS>;
      // On encoder boards, the encoder's count is the only source of the door's state: DoorEncoder
      // takes its ends, its motion and its stops as the door's. Otherwise the opener reports the
      // state, and the count only adds to it
      requires std::same_as<decltype(T::ENCODER_IS_ONLY_DOOR_SOURCE), const bool>;
      typename std::bool_constant<T::ENCODER_IS_ONLY_DOOR_SOURCE>;
      // On encoder boards, how long the count may move while the last report still has the door at rest: past
      // that the opener does not know of the move, and it counts as manual operation
      requires std::same_as<decltype(T::REPORT_WAIT_MS), const uint32_t>;
      typename std::integral_constant<uint32_t, T::REPORT_WAIT_MS>;
      // Whether correct_direction() can set a RETRY_ DoorPending, to send the command again. With false
      // door_at_rest_() does not look for one
      requires std::same_as<decltype(T::CORRECTS_DIRECTION), const bool>;
      typename std::bool_constant<T::CORRECTS_DIRECTION>;
      // Something reports a door that stopped mid-travel; otherwise (limit switches) the end of
      // the wait behind a STOP takes the door as stopped
      requires std::same_as<decltype(T::REPORTS_STOPS), const bool>;
      typename std::bool_constant<T::REPORTS_STOPS>;
    };

}  // namespace esphome::ratgdo
