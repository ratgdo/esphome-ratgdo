#pragma once

#include "ratgdo_state.h"

#include <concepts>
#include <cstdint>
#include <type_traits>

namespace esphome::ratgdo {

// The wait constants DoorControl reads where a protocol's flags say it does: STOP_ANSWER_WAIT_MS,
// how long the wait behind a STOP runs from the STOP going out (STOP_WAIT_FROM_SEND), and
// PRESS_ANSWER_WAIT_MS, how long a press counts as unanswered (TRACKS_PRESS_ANSWERS)
template <typename T>
concept DoorProtocolWaits
    = (!T::STOP_WAIT_FROM_SEND || requires { requires std::same_as<decltype(T::STOP_ANSWER_WAIT_MS), const uint32_t>; })
    && (!T::TRACKS_PRESS_ANSWERS || requires { requires std::same_as<decltype(T::PRESS_ANSWER_WAIT_MS), const uint32_t>; });

// The hooks DoorControl's shared code asks of the protocol, asserted on the protocol class each
// host binds (ProtocolImpl in ratgdo.h, FakeProtocol in the tests' harness). The hooks live in the
// "DoorControl hooks" block of Secplus1Door, Secplus2Door and DryContactDoor; DoorControl reaches
// them through protocol_t<> and selects code with if constexpr, so every flag must be a constant
// expression. There are no defaults: a protocol states every flag, so a new one cannot pick up
// another's behaviour by leaving one out. A new hook in DoorControl is added here as well.
template <typename T>
concept DoorProtocolContract = requires(T protocol, DoorAction action) {
    // A press that sends nothing: the protocol drops what an earlier press left under way
    { protocol.door_press_skipped() } -> std::same_as<void>;
    // Whether OPEN or CLOSE drives an opener input of its own; otherwise a press is the one button
    // (or a toggle), and close_action_() picks CLOSE or the TOGGLE fallback
    { protocol.has_output_for(action) } -> std::same_as<bool>;

    // A Close is sent as CLOSE, and the protocol picks its TOGGLE fallback as it goes out
    // (DoorControl::door_press_due()); otherwise close_action_() picks it before it is sent
    requires std::same_as<decltype(T::CLOSE_FALLBACK_AS_SENT), const bool>;
    typename std::bool_constant<T::CLOSE_FALLBACK_AS_SENT>;
    // The protocol tells DoorControl when a press goes out (door_press_sent(), door_press_out());
    // otherwise DoorControl takes it as sent once queued
    requires std::same_as<decltype(T::REPORTS_PRESS_SENT), const bool>;
    typename std::bool_constant<T::REPORTS_PRESS_SENT>;
    // The wait behind a STOP starts when the STOP goes out (door_press_sent()), and runs
    // STOP_ANSWER_WAIT_MS; otherwise it starts when DoorControl queues what waits and runs
    // DOOR_STATE_CALLBACK_TIMEOUT
    requires std::same_as<decltype(T::STOP_WAIT_FROM_SEND), const bool>;
    typename std::bool_constant<T::STOP_WAIT_FROM_SEND>;
    // With an encoder fitted it is the only door state source, so its stopped watchdog ends
    // every move and the wait behind a STOP lasts as long as the door can coast
    requires std::same_as<decltype(T::ENCODER_ONLY_SOURCE), const bool>;
    typename std::bool_constant<T::ENCODER_ONLY_SOURCE>;
    // Something reports a door that stopped mid-travel; otherwise (limit switches) the end of
    // the wait behind a STOP takes the door as stopped
    requires std::same_as<decltype(T::REPORTS_STOPS), const bool>;
    typename std::bool_constant<T::REPORTS_STOPS>;
    // DoorControl matches each press sent to the report that answers it (press_unanswered_()),
    // within PRESS_ANSWER_WAIT_MS
    requires std::same_as<decltype(T::TRACKS_PRESS_ANSWERS), const bool>;
    typename std::bool_constant<T::TRACKS_PRESS_ANSWERS>;
} && DoorProtocolWaits<T>;

} // namespace esphome::ratgdo
