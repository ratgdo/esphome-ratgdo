// Compile-time checks that DoorProtocolContract (door_protocol.h) rejects what it is meant to: each
// probe below breaks one requirement of an otherwise valid protocol, so a contract weakened by an
// edit fails this file's build in every door_control variant. The variants differ in
// DOOR_CONTROL_CLOSED_MARK (Security+ 2.0) and ENCODER_FITTED (encoder builds), so the valid
// baseline follows them, and a case that only one of them makes meaningful is checked where it is.
// Nothing here is called at run time.

#include "door_protocol.h"

#include <cstdint>

namespace esphome::ratgdo::contract_checks {

// The host the hooks are given; the probes' hooks do not look inside it
struct ProbeDoor { };

template <typename T>
constexpr bool valid = DoorProtocolContract<T, ProbeDoor>;

// Every hook function, valid
struct Hooks {
    void door_press_skipped() { }
    static constexpr bool has_output_for(DoorAction) { return false; }
    template <typename Door>
    static bool press_unanswered(Door&) { return false; }
    template <typename Door>
    static DoorState door_state_ahead(Door&) { return DoorState::UNKNOWN; }
    template <typename Door>
    static void door_state_received(Door&, DoorState, bool) { }
    template <typename Door>
    static void encoder_end_inferred(Door&, DoorState) { }
};

// Every flag, valid for this build
struct Flags {
    static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
    static constexpr bool REPORTS_PRESS_SENT = true;
    static constexpr bool STOP_WAIT_FROM_SEND = false;
    static constexpr bool ENCODER_ONLY_SOURCE = false;
    static constexpr bool REPORTS_STOPS = true;
    static constexpr bool CLOSED_MARK = DOOR_CONTROL_CLOSED_MARK;
};

// A valid protocol for this build, its flags given as template arguments: each probe changes one
template <bool STOP_FROM_SEND = false, bool REPORTS_SENT = true, bool ENCODER_ONLY = false, bool STOPS = true,
    bool MARK = DOOR_CONTROL_CLOSED_MARK>
struct Probe : Hooks {
    static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
    static constexpr bool REPORTS_PRESS_SENT = REPORTS_SENT;
    static constexpr bool STOP_WAIT_FROM_SEND = STOP_FROM_SEND;
    static constexpr bool ENCODER_ONLY_SOURCE = ENCODER_ONLY;
    static constexpr bool REPORTS_STOPS = STOPS;
    static constexpr bool CLOSED_MARK = MARK;
    static constexpr uint32_t STOP_ANSWER_WAIT_MS = 3000;
};

// The positive controls: the baseline passes, so each probe below fails for its own reason
static_assert(valid<Probe<>>, "a protocol with every hook satisfies the contract");
struct AllHooksAndFlags : Hooks, Flags { };
static_assert(valid<AllHooksAndFlags>, "the hooks and flags above satisfy the contract");
// Waiting from the send, with its constant and the presses reported, is valid
static_assert(valid<Probe<true>>, "waiting from the send with presses reported satisfies the contract");
// An encoder that is the only source and reports stops is valid on every build
static_assert(valid<Probe<false, true, true, true>>, "an encoder that is the only source and reports stops satisfies the contract");

// A hook function left out: no default stands in for it
struct NoPressSkipped : Flags {
    static constexpr bool has_output_for(DoorAction) { return false; }
    template <typename Door>
    static bool press_unanswered(Door&) { return false; }
    template <typename Door>
    static DoorState door_state_ahead(Door&) { return DoorState::UNKNOWN; }
    template <typename Door>
    static void door_state_received(Door&, DoorState, bool) { }
    template <typename Door>
    static void encoder_end_inferred(Door&, DoorState) { }
};
static_assert(!valid<NoPressSkipped>, "a missing door_press_skipped() must fail the contract");
struct NoPressUnanswered : Flags {
    void door_press_skipped() { }
    static constexpr bool has_output_for(DoorAction) { return false; }
    template <typename Door>
    static DoorState door_state_ahead(Door&) { return DoorState::UNKNOWN; }
    template <typename Door>
    static void door_state_received(Door&, DoorState, bool) { }
    template <typename Door>
    static void encoder_end_inferred(Door&, DoorState) { }
};
static_assert(!valid<NoPressUnanswered>, "a missing press_unanswered() must fail the contract");
struct NoDoorStateAhead : Flags {
    void door_press_skipped() { }
    static constexpr bool has_output_for(DoorAction) { return false; }
    template <typename Door>
    static bool press_unanswered(Door&) { return false; }
    template <typename Door>
    static void door_state_received(Door&, DoorState, bool) { }
    template <typename Door>
    static void encoder_end_inferred(Door&, DoorState) { }
};
static_assert(!valid<NoDoorStateAhead>, "a missing door_state_ahead() must fail the contract");
struct NoDoorStateReceived : Flags {
    void door_press_skipped() { }
    static constexpr bool has_output_for(DoorAction) { return false; }
    template <typename Door>
    static bool press_unanswered(Door&) { return false; }
    template <typename Door>
    static DoorState door_state_ahead(Door&) { return DoorState::UNKNOWN; }
    template <typename Door>
    static void encoder_end_inferred(Door&, DoorState) { }
};
static_assert(!valid<NoDoorStateReceived>, "a missing door_state_received() must fail the contract");
struct NoEncoderEndInferred : Flags {
    void door_press_skipped() { }
    static constexpr bool has_output_for(DoorAction) { return false; }
    template <typename Door>
    static bool press_unanswered(Door&) { return false; }
    template <typename Door>
    static DoorState door_state_ahead(Door&) { return DoorState::UNKNOWN; }
    template <typename Door>
    static void door_state_received(Door&, DoorState, bool) { }
};
static_assert(!valid<NoEncoderEndInferred>, "a missing encoder_end_inferred() must fail the contract");

// A hook function with the wrong result
struct OutputForNotBool : Probe<> {
    static constexpr int has_output_for(DoorAction) { return 0; }
};
static_assert(!valid<OutputForNotBool>, "has_output_for() must return bool");
struct UnansweredNotBool : Probe<> {
    template <typename Door>
    static int press_unanswered(Door&) { return 0; }
};
static_assert(!valid<UnansweredNotBool>, "press_unanswered() must return bool");
struct StateAheadNotState : Probe<> {
    template <typename Door>
    static int door_state_ahead(Door&) { return 0; }
};
static_assert(!valid<StateAheadNotState>, "door_state_ahead() must return a DoorState");
struct ReceivedNotVoid : Probe<> {
    template <typename Door>
    static bool door_state_received(Door&, DoorState, bool) { return false; }
};
static_assert(!valid<ReceivedNotVoid>, "door_state_received() must return void");
struct InferredNotVoid : Probe<> {
    template <typename Door>
    static bool encoder_end_inferred(Door&, DoorState) { return false; }
};
static_assert(!valid<InferredNotVoid>, "encoder_end_inferred() must return void");

// A hook without the arguments DoorControl gives it
struct StateReceivedNoSource : Probe<> {
    template <typename Door>
    static void door_state_received(Door&, DoorState) { }
};
static_assert(!valid<StateReceivedNoSource>, "door_state_received() must take whether the state came from the opener");

// A hook DoorControl calls on the class that needs an object: it must be static
struct UnansweredNotStatic : Probe<> {
    template <typename Door>
    bool press_unanswered(Door&) { return false; }
};
static_assert(!valid<UnansweredNotStatic>, "press_unanswered() must be static");
struct StateAheadNotStatic : Probe<> {
    template <typename Door>
    DoorState door_state_ahead(Door&) { return DoorState::UNKNOWN; }
};
static_assert(!valid<StateAheadNotStatic>, "door_state_ahead() must be static");
struct ReceivedNotStatic : Probe<> {
    template <typename Door>
    void door_state_received(Door&, DoorState, bool) { }
};
static_assert(!valid<ReceivedNotStatic>, "door_state_received() must be static");
struct InferredNotStatic : Probe<> {
    template <typename Door>
    void encoder_end_inferred(Door&, DoorState) { }
};
static_assert(!valid<InferredNotStatic>, "encoder_end_inferred() must be static");

// A flag left out: no default stands in for it
struct NoReportsStops : Hooks {
    static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
    static constexpr bool REPORTS_PRESS_SENT = true;
    static constexpr bool STOP_WAIT_FROM_SEND = false;
    static constexpr bool ENCODER_ONLY_SOURCE = false;
    static constexpr bool CLOSED_MARK = DOOR_CONTROL_CLOSED_MARK;
};
static_assert(!valid<NoReportsStops>, "a missing flag must fail the contract");
struct NoClosedMark : Hooks {
    static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
    static constexpr bool REPORTS_PRESS_SENT = true;
    static constexpr bool STOP_WAIT_FROM_SEND = false;
    static constexpr bool ENCODER_ONLY_SOURCE = false;
    static constexpr bool REPORTS_STOPS = true;
};
static_assert(!valid<NoClosedMark>, "a missing CLOSED_MARK must fail the contract");

// A flag that is not a constant: if constexpr cannot read it
struct RuntimeFlag : Probe<> {
    static bool CLOSE_FALLBACK_AS_SENT;
};
static_assert(!valid<RuntimeFlag>, "a flag that is not constexpr must fail the contract");

// A flag of the wrong type
struct IntFlag : Probe<> {
    static constexpr int REPORTS_PRESS_SENT = 1;
};
static_assert(!valid<IntFlag>, "a flag that is not a bool must fail the contract");

// Waiting from the send without STOP_ANSWER_WAIT_MS
struct NoStopAnswerWait : Hooks, Flags {
    static constexpr bool STOP_WAIT_FROM_SEND = true;
};
static_assert(!valid<NoStopAnswerWait>, "waiting from the send without STOP_ANSWER_WAIT_MS must fail the contract");

// The dependencies between hooks:
// CLOSED_MARK must match the hosts keeping flags_.closed_mark
static_assert(!valid<Probe<false, true, false, true, !DOOR_CONTROL_CLOSED_MARK>>,
    "CLOSED_MARK unlike DOOR_CONTROL_CLOSED_MARK must fail the contract");
// Waiting from the send needs the presses reported
static_assert(!valid<Probe<true, false>>, "waiting from the send without REPORTS_PRESS_SENT must fail the contract");
// An encoder that is the only source must report stops; without an encoder the flag is not read
static_assert(!ENCODER_FITTED || !valid<Probe<false, true, true, false>>,
    "an encoder that is the only source but reports no stops must fail the contract");
static_assert(ENCODER_FITTED || valid<Probe<false, true, true, false>>,
    "without an encoder, ENCODER_ONLY_SOURCE does not require REPORTS_STOPS");

} // namespace esphome::ratgdo::contract_checks
