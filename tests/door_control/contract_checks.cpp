// Compile-time checks that DoorProtocolContract (door_protocol.h) rejects what it is meant to: each
// probe below breaks one requirement of an otherwise valid protocol, so a contract weakened by an
// edit fails this file's build in every door_control variant. The variants differ in
// DOOR_CONTROL_TRACKS_PRESSES (Security+ 2.0) and ENCODER_FITTED (encoder builds), so the valid
// baseline follows them, and a case that only one of them makes meaningful is checked where it is.
// Nothing here is called at run time.

#include "door_protocol.h"

#include <cstdint>

namespace esphome::ratgdo::contract_checks {

// A valid protocol for this build, its flags given as template arguments: each probe changes one
template <bool TRACKS = DOOR_CONTROL_TRACKS_PRESSES, bool STOP_FROM_SEND = false, bool REPORTS_SENT = true,
    bool ENCODER_ONLY = false, bool STOPS = true, bool MARK = DOOR_CONTROL_CLOSED_MARK>
struct Probe {
    void door_press_skipped() { }
    static constexpr bool has_output_for(DoorAction) { return false; }
    static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
    static constexpr bool REPORTS_PRESS_SENT = REPORTS_SENT;
    static constexpr bool STOP_WAIT_FROM_SEND = STOP_FROM_SEND;
    static constexpr bool ENCODER_ONLY_SOURCE = ENCODER_ONLY;
    static constexpr bool REPORTS_STOPS = STOPS;
    static constexpr bool TRACKS_PRESS_ANSWERS = TRACKS;
    static constexpr bool CLOSED_MARK = MARK;
    static constexpr uint32_t STOP_ANSWER_WAIT_MS = 3000;
    static constexpr uint32_t PRESS_ANSWER_WAIT_MS = 2500;
};

// The positive controls: the baseline passes, so each probe below fails for its own reason
static_assert(DoorProtocolContract<Probe<>>, "a protocol with every hook satisfies the contract");
// Waiting from the send, with its constants, is valid where DoorControl tracks presses
static_assert(!DOOR_CONTROL_TRACKS_PRESSES || DoorProtocolContract<Probe<true, true>>,
    "waiting from the send with presses reported and tracked satisfies the contract");
// An encoder that is the only source and reports stops is valid on every build
static_assert(DoorProtocolContract<Probe<DOOR_CONTROL_TRACKS_PRESSES, false, true, true, true>>,
    "an encoder that is the only source and reports stops satisfies the contract");

// A hook function left out
struct NoPressSkipped {
    static constexpr bool has_output_for(DoorAction) { return false; }
    static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
    static constexpr bool REPORTS_PRESS_SENT = true;
    static constexpr bool STOP_WAIT_FROM_SEND = false;
    static constexpr bool ENCODER_ONLY_SOURCE = false;
    static constexpr bool REPORTS_STOPS = true;
    static constexpr bool TRACKS_PRESS_ANSWERS = DOOR_CONTROL_TRACKS_PRESSES;
    static constexpr bool CLOSED_MARK = DOOR_CONTROL_CLOSED_MARK;
};
static_assert(!DoorProtocolContract<NoPressSkipped>, "a missing door_press_skipped() must fail the contract");

// A hook function with the wrong result
struct OutputForNotBool {
    void door_press_skipped() { }
    static constexpr int has_output_for(DoorAction) { return 0; }
    static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
    static constexpr bool REPORTS_PRESS_SENT = true;
    static constexpr bool STOP_WAIT_FROM_SEND = false;
    static constexpr bool ENCODER_ONLY_SOURCE = false;
    static constexpr bool REPORTS_STOPS = true;
    static constexpr bool TRACKS_PRESS_ANSWERS = DOOR_CONTROL_TRACKS_PRESSES;
    static constexpr bool CLOSED_MARK = DOOR_CONTROL_CLOSED_MARK;
};
static_assert(!DoorProtocolContract<OutputForNotBool>, "has_output_for() must return bool");

// A flag left out: no default stands in for it
struct NoReportsStops {
    void door_press_skipped() { }
    static constexpr bool has_output_for(DoorAction) { return false; }
    static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
    static constexpr bool REPORTS_PRESS_SENT = true;
    static constexpr bool STOP_WAIT_FROM_SEND = false;
    static constexpr bool ENCODER_ONLY_SOURCE = false;
    static constexpr bool TRACKS_PRESS_ANSWERS = DOOR_CONTROL_TRACKS_PRESSES;
    static constexpr bool CLOSED_MARK = DOOR_CONTROL_CLOSED_MARK;
};
static_assert(!DoorProtocolContract<NoReportsStops>, "a missing flag must fail the contract");

// A flag that is not a constant: if constexpr cannot read it
struct RuntimeFlag {
    void door_press_skipped() { }
    static constexpr bool has_output_for(DoorAction) { return false; }
    static bool CLOSE_FALLBACK_AS_SENT;
    static constexpr bool REPORTS_PRESS_SENT = true;
    static constexpr bool STOP_WAIT_FROM_SEND = false;
    static constexpr bool ENCODER_ONLY_SOURCE = false;
    static constexpr bool REPORTS_STOPS = true;
    static constexpr bool TRACKS_PRESS_ANSWERS = DOOR_CONTROL_TRACKS_PRESSES;
    static constexpr bool CLOSED_MARK = DOOR_CONTROL_CLOSED_MARK;
};
static_assert(!DoorProtocolContract<RuntimeFlag>, "a flag that is not constexpr must fail the contract");

// A flag of the wrong type
struct IntFlag {
    void door_press_skipped() { }
    static constexpr bool has_output_for(DoorAction) { return false; }
    static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
    static constexpr int REPORTS_PRESS_SENT = 1;
    static constexpr bool STOP_WAIT_FROM_SEND = false;
    static constexpr bool ENCODER_ONLY_SOURCE = false;
    static constexpr bool REPORTS_STOPS = true;
    static constexpr bool TRACKS_PRESS_ANSWERS = DOOR_CONTROL_TRACKS_PRESSES;
    static constexpr bool CLOSED_MARK = DOOR_CONTROL_CLOSED_MARK;
};
static_assert(!DoorProtocolContract<IntFlag>, "a flag that is not a bool must fail the contract");

// Waiting from the send without STOP_ANSWER_WAIT_MS. Only a build that tracks presses can wait from
// the send at all (the positive control above), so only there is the constant what fails
struct NoStopAnswerWait {
    void door_press_skipped() { }
    static constexpr bool has_output_for(DoorAction) { return false; }
    static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
    static constexpr bool REPORTS_PRESS_SENT = true;
    static constexpr bool STOP_WAIT_FROM_SEND = true;
    static constexpr bool ENCODER_ONLY_SOURCE = false;
    static constexpr bool REPORTS_STOPS = true;
    static constexpr bool TRACKS_PRESS_ANSWERS = true;
    static constexpr bool CLOSED_MARK = DOOR_CONTROL_CLOSED_MARK;
    static constexpr uint32_t PRESS_ANSWER_WAIT_MS = 2500;
};
static_assert(!DOOR_CONTROL_TRACKS_PRESSES || !DoorProtocolContract<NoStopAnswerWait>,
    "waiting from the send without STOP_ANSWER_WAIT_MS must fail the contract");

// Tracking press answers without PRESS_ANSWER_WAIT_MS, where DoorControl tracks them
struct NoPressAnswerWait {
    void door_press_skipped() { }
    static constexpr bool has_output_for(DoorAction) { return false; }
    static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
    static constexpr bool REPORTS_PRESS_SENT = true;
    static constexpr bool STOP_WAIT_FROM_SEND = false;
    static constexpr bool ENCODER_ONLY_SOURCE = false;
    static constexpr bool REPORTS_STOPS = true;
    static constexpr bool TRACKS_PRESS_ANSWERS = true;
    static constexpr bool CLOSED_MARK = DOOR_CONTROL_CLOSED_MARK;
};
static_assert(!DOOR_CONTROL_TRACKS_PRESSES || !DoorProtocolContract<NoPressAnswerWait>,
    "tracking press answers without PRESS_ANSWER_WAIT_MS must fail the contract");

// The closed mark left out: no default stands in for it
struct NoClosedMark {
    void door_press_skipped() { }
    static constexpr bool has_output_for(DoorAction) { return false; }
    static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
    static constexpr bool REPORTS_PRESS_SENT = true;
    static constexpr bool STOP_WAIT_FROM_SEND = false;
    static constexpr bool ENCODER_ONLY_SOURCE = false;
    static constexpr bool REPORTS_STOPS = true;
    static constexpr bool TRACKS_PRESS_ANSWERS = DOOR_CONTROL_TRACKS_PRESSES;
};
static_assert(!DoorProtocolContract<NoClosedMark>, "a missing CLOSED_MARK must fail the contract");

// The dependencies between hooks:
// TRACKS_PRESS_ANSWERS must match the press tracking DoorControl builds
static_assert(!DoorProtocolContract<Probe<!DOOR_CONTROL_TRACKS_PRESSES>>,
    "TRACKS_PRESS_ANSWERS unlike DOOR_CONTROL_TRACKS_PRESSES must fail the contract");
// Tracking press answers needs the presses reported sent
static_assert(!DOOR_CONTROL_TRACKS_PRESSES || !DoorProtocolContract<Probe<true, false, false>>,
    "tracking press answers without REPORTS_PRESS_SENT must fail the contract");
// CLOSED_MARK must match the hosts keeping flags_.closed_mark
static_assert(!DoorProtocolContract<Probe<DOOR_CONTROL_TRACKS_PRESSES, false, true, false, true, !DOOR_CONTROL_CLOSED_MARK>>,
    "CLOSED_MARK unlike DOOR_CONTROL_CLOSED_MARK must fail the contract");
// Waiting from the send needs the presses reported, and their answers tracked
static_assert(!DoorProtocolContract<Probe<DOOR_CONTROL_TRACKS_PRESSES, true, false>>,
    "waiting from the send without REPORTS_PRESS_SENT must fail the contract");
static_assert(DOOR_CONTROL_TRACKS_PRESSES || !DoorProtocolContract<Probe<false, true, true>>,
    "waiting from the send without TRACKS_PRESS_ANSWERS must fail the contract");
// An encoder that is the only source must report stops; without an encoder the flag is not read
static_assert(!ENCODER_FITTED || !DoorProtocolContract<Probe<DOOR_CONTROL_TRACKS_PRESSES, false, true, true, false>>,
    "an encoder that is the only source but reports no stops must fail the contract");
static_assert(ENCODER_FITTED || DoorProtocolContract<Probe<DOOR_CONTROL_TRACKS_PRESSES, false, true, true, false>>,
    "without an encoder, ENCODER_ONLY_SOURCE does not require REPORTS_STOPS");

} // namespace esphome::ratgdo::contract_checks
