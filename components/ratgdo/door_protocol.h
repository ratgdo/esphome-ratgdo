#pragma once

#include "door_control.h"
#include "ratgdo_state.h"

#include <concepts>
#include <cstdint>
#include <type_traits>

namespace esphome::ratgdo {

// The wait constant DoorControl reads where a protocol's flag says it does: STOP_ANSWER_WAIT_MS,
// how long the wait behind a STOP runs from the STOP going out (STOP_WAIT_FROM_SEND)
template <typename T>
concept DoorProtocolWaits
    = !T::STOP_WAIT_FROM_SEND || requires { requires std::same_as<decltype(T::STOP_ANSWER_WAIT_MS), const uint32_t>; };

// The hooks DoorControl's shared code asks of the protocol, given const where DoorControl passes a
// value, so a hook taking one by mutable reference fails here and not at the call site; asserted on
// the protocol class each host binds (ProtocolImpl in ratgdo.h, FakeProtocol in the tests'
// harness). The hooks live in the "DoorControl hooks" block of Secplus1Door, Secplus2Door and
// DryContactDoor, and those both Security+ protocols answer alike in SecplusSharedHooks
// (secplus_door.h); DoorControl reaches them through protocol_t<> and selects code with if constexpr,
// so every flag must be a constant expression. There are no defaults: a protocol states every flag,
// so a new one cannot pick up another's behaviour by leaving one out. A new hook in DoorControl is
// added here as well. Door is the host DoorControl runs in (RATGDOComponent, the harness's
// FakeHost), which some hooks are given.
template <typename T, typename Door>
concept DoorProtocolContract = requires(T protocol, Door& door, const DoorAction action, const DoorAction command, const DoorAction press, const DoorAction cancelled,
                                   const DoorState state, const DoorState before, const DoorState in_motion, const DoorPending next, const bool from_opener, const bool calibrated, const bool flipped, const float delta,
                                   const float position, const uint32_t now_ms, uint32_t& expiry_ms, const uint8_t min_calibrated, const int8_t effective_dir, const bool obstructed) {
    // A press that sends nothing: the protocol drops what an earlier press left under way
    { protocol.door_press_skipped() } -> std::same_as<void>;
    // Whether OPEN or CLOSE drives an opener input of its own; otherwise a press is the one button
    // (or a toggle), and close_action_() picks CLOSE or the TOGGLE fallback
    { protocol.has_output_for(action) } -> std::same_as<bool>;
    // A press the protocol sent that no report answered yet: DoorControl counts an UNKNOWN door as
    // moving, and what waits behind a STOP waits for the answer (always false where presses are
    // not matched to their answers)
    { T::press_unanswered(door) } -> std::same_as<bool>;
    // The door state DoorControl acts on (effective_state_()): the reported one, or where an
    // unanswered press sends the door
    { T::door_state_ahead(door) } -> std::same_as<DoorState>;
    // A door state arrived, from the opener or (from_opener false) the encoder count: the opener's
    // may answer the last press
    { T::door_state_received(door, state, from_opener) } -> std::same_as<void>;
    // On encoder boards, an end the encoder shows that the opener did not report
    { T::encoder_end_inferred(door, state) } -> std::same_as<void>;
    // An Open or a Close (command) that takes more than one press (the first is press): true when the
    // protocol has the presses under way, and DoorControl sends nothing itself
    { T::multi_press(door, command, press) } -> std::same_as<bool>;
    // A new command calls off an Open or Close the protocol waits to run again
    { T::cancel_rerun(door) } -> std::same_as<void>;
    // A move to a position (delta from where the door is) whose press would send the door the
    // other way: true when it is not sent
    { T::move_press_reverses(door, delta, position) } -> std::same_as<bool>;
    // The STOP DoorControl sent for a command to wait behind reversed the door at once (its state
    // no longer the one before): true when nothing waits behind it
    { T::stop_press_reversed(door, before, next) } -> std::same_as<bool>;
    // Before DoorControl arms the wait behind a STOP (its expiry in ms, which the protocol may
    // lengthen): true when the protocol ends the wait itself and no expiry is armed
    { T::stop_wait_on_encoder(door, expiry_ms) } -> std::same_as<bool>;
    // by reference: a copy would lose the lengthening
    requires !requires(const uint32_t& fixed_ms) { T::stop_wait_on_encoder(door, fixed_ms); };
    // The wrong-direction correction, which stops a door that goes the other way from the command
    // and sends it again. An Open or a Close (next) while the door already moves its way: the
    // direction to correct to
    { T::correction_dir_set(door, next) } -> std::same_as<void>;
    // An Open or a Close (next), after what it called off unsent (cancelled): true when the correction
    // was about to stop a door going that way, and is called off instead
    { T::correction_goes_way(door, next, cancelled) } -> std::same_as<bool>;
    // The pending action was dropped, and the correction's STOP with it
    { T::correction_called_off(door) } -> std::same_as<void>;
    // The encoder shows the door moving (in_motion), counting effective_dir
    { T::correct_direction(door, in_motion, effective_dir, calibrated) } -> std::same_as<void>;
    // A press called off unsent while the door moves
    { T::press_called_off_moving(door) } -> std::same_as<void>;
    // The door stopped with a Close waiting behind the STOP: true when the protocol sent the Close
    { T::close_after_stop(door) } -> std::same_as<bool>;
    // The encoder's first step of a move, and its stopped watchdog firing
    { T::encoder_move_started(door) } -> std::same_as<void>;
    { T::encoder_stopped(door) } -> std::same_as<void>;
    // The encoder count's first state, before the door's state is known
    { T::encoder_state_first(door, state) } -> std::same_as<void>;
    // An end the encoder shows is the door's
    { T::encoder_owns_ends(door) } -> std::same_as<bool>;
    // The encoder reports motion, given whether its count is calibrated
    { T::encoder_reports_motion(door, calibrated) } -> std::same_as<bool>;
    // When a move that reached its end (now) arrived and began, for the learned durations
    { T::move_arrived_ms(door, now_ms) } -> std::same_as<uint32_t>;
    { T::move_started_ms(door, now_ms) } -> std::same_as<uint32_t>;
    // A move's first steps, before the door reads moving
    { T::move_first_steps(door) } -> std::same_as<bool>;
    // A Toggle sent with an action pending: true when the protocol dealt with it, otherwise
    // DoorControl drops it
    { T::toggle_pending(door) } -> std::same_as<bool>;
    // The encoder direction an opener's report confirmed or flipped (flipped), saved with the
    // calibration (min_calibrated's direction bits), loaded at boot, and the closed end read
    // from the count
    { T::encoder_direction_learned(door, flipped) } -> std::same_as<void>;
    { T::encoder_direction_known(door) } -> std::same_as<bool>;
    { T::encoder_direction_loaded(door, min_calibrated) } -> std::same_as<void>;
    { T::encoder_off_the_bottom(door) } -> std::same_as<bool>;

    // The obstruction sensor on the beam pin, checked every OBSTRUCTION_CHECK_PERIOD. Each check, a
    // pin reading or not (now)
    { T::obstruction_checked(door, now_ms) } -> std::same_as<void>;
    // A pin reading, broken (obstructed) or clear: the state to show
    { T::pin_obstruction_state(door, obstructed) } -> std::same_as<ObstructionState>;

    // A Close is sent as CLOSE, and the protocol picks its TOGGLE fallback as it goes out
    // (Secplus2Door::door_press_due()); otherwise close_action_() picks it before it is sent
    requires std::same_as<decltype(T::CLOSE_FALLBACK_AS_SENT), const bool>;
    typename std::bool_constant<T::CLOSE_FALLBACK_AS_SENT>;
    // The protocol tells DoorControl when a press goes out (Secplus2Door::door_press_sent(),
    // door_press_out());
    // otherwise DoorControl takes it as sent once queued
    requires std::same_as<decltype(T::REPORTS_PRESS_SENT), const bool>;
    typename std::bool_constant<T::REPORTS_PRESS_SENT>;
    // The wait behind a STOP starts when the STOP goes out (Secplus2Door::door_press_sent()), and
    // runs STOP_ANSWER_WAIT_MS; at its end a report at rest from before it counts, unless a later
    // press is unanswered. Otherwise it starts when DoorControl queues what waits and runs
    // DOOR_STATE_CALLBACK_TIMEOUT
    requires std::same_as<decltype(T::STOP_WAIT_FROM_SEND), const bool>;
    typename std::bool_constant<T::STOP_WAIT_FROM_SEND>;
    // Something reports a door that stopped mid-travel; otherwise (limit switches) the end of
    // the wait behind a STOP takes the door as stopped
    requires std::same_as<decltype(T::REPORTS_STOPS), const bool>;
    typename std::bool_constant<T::REPORTS_STOPS>;
    // The opener's reports teach the encoder's direction (set_resolved_door_state())
    requires std::same_as<decltype(T::LEARNS_ENCODER_DIRECTION), const bool>;
    typename std::bool_constant<T::LEARNS_ENCODER_DIRECTION>;
    // DoorControl marks whether the door was seen leaving CLOSED (flags_.closed_mark), and shows a
    // STOPPED the opener reports at the closed limit, never left, as CLOSED
    requires std::same_as<decltype(T::CLOSED_MARK), const bool>;
    typename std::bool_constant<T::CLOSED_MARK>;

    // How the hooks depend on each other:
    // The mark lives in the hosts' flags_.closed_mark, still declared by PROTOCOL_SECPLUSV2, so a
    // protocol keeps it exactly when the hosts do
    requires T::CLOSED_MARK == DOOR_CONTROL_CLOSED_MARK;
    // The wait behind a STOP is armed as the STOP goes out, by the protocol as it reports the press
    // sent: a protocol that waits from the send must report the presses it sends
    requires !T::STOP_WAIT_FROM_SEND || T::REPORTS_PRESS_SENT;
} && DoorProtocolWaits<T>;

} // namespace esphome::ratgdo
