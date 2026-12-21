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

// Every hook function, valid: one struct each, so a probe can leave one out
struct PressSkipped {
    void door_press_skipped() { }
};
struct OutputFor {
    static constexpr bool has_output_for(DoorAction) { return false; }
};
struct PressUnanswered {
    template <typename Door>
    static bool press_unanswered(Door&) { return false; }
};
struct StateAhead {
    template <typename Door>
    static DoorState door_state_ahead(Door&) { return DoorState::UNKNOWN; }
};
struct StateReceived {
    template <typename Door>
    static void door_state_received(Door&, DoorState, bool) { }
};
struct EndInferred {
    template <typename Door>
    static void encoder_end_inferred(Door&, DoorState) { }
};
struct MultiPress {
    template <typename Door>
    static bool multi_press(Door&, DoorAction, DoorAction) { return false; }
};
struct CancelRerun {
    template <typename Door>
    static void cancel_rerun(Door&) { }
};
struct MovePressReverses {
    template <typename Door>
    static bool move_press_reverses(Door&, float, float) { return false; }
};
struct StopPressReversed {
    template <typename Door>
    static bool stop_press_reversed(Door&, DoorState, DoorPending) { return false; }
};
struct Hooks : PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed { };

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
struct NoPressSkipped : Flags, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed { };
static_assert(!valid<NoPressSkipped>, "a missing door_press_skipped() must fail the contract");
struct NoOutputFor : Flags, PressSkipped, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed { };
static_assert(!valid<NoOutputFor>, "a missing has_output_for() must fail the contract");
struct NoPressUnanswered : Flags, PressSkipped, OutputFor, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed { };
static_assert(!valid<NoPressUnanswered>, "a missing press_unanswered() must fail the contract");
struct NoStateAhead : Flags, PressSkipped, OutputFor, PressUnanswered, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed { };
static_assert(!valid<NoStateAhead>, "a missing door_state_ahead() must fail the contract");
struct NoStateReceived : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed { };
static_assert(!valid<NoStateReceived>, "a missing door_state_received() must fail the contract");
struct NoEndInferred : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, MultiPress, CancelRerun, MovePressReverses, StopPressReversed { };
static_assert(!valid<NoEndInferred>, "a missing encoder_end_inferred() must fail the contract");
struct NoMultiPress : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, CancelRerun, MovePressReverses, StopPressReversed { };
static_assert(!valid<NoMultiPress>, "a missing multi_press() must fail the contract");
struct NoCancelRerun : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, MovePressReverses, StopPressReversed { };
static_assert(!valid<NoCancelRerun>, "a missing cancel_rerun() must fail the contract");
struct NoMovePressReverses : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, StopPressReversed { };
static_assert(!valid<NoMovePressReverses>, "a missing move_press_reverses() must fail the contract");
struct NoStopPressReversed : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses { };
static_assert(!valid<NoStopPressReversed>, "a missing stop_press_reversed() must fail the contract");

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
struct MultiPressNotBool : Probe<> {
    template <typename Door>
    static int multi_press(Door&, DoorAction, DoorAction) { return 0; }
};
static_assert(!valid<MultiPressNotBool>, "multi_press() must return bool");
struct MovePressNotBool : Probe<> {
    template <typename Door>
    static int move_press_reverses(Door&, float, float) { return 0; }
};
static_assert(!valid<MovePressNotBool>, "move_press_reverses() must return bool");
struct StopPressNotBool : Probe<> {
    template <typename Door>
    static int stop_press_reversed(Door&, DoorState, DoorPending) { return 0; }
};
static_assert(!valid<StopPressNotBool>, "stop_press_reversed() must return bool");
struct CancelRerunNotVoid : Probe<> {
    template <typename Door>
    static bool cancel_rerun(Door&) { return false; }
};
static_assert(!valid<CancelRerunNotVoid>, "cancel_rerun() must return void");

// A hook without the arguments DoorControl gives it
struct StateReceivedNoSource : Probe<> {
    template <typename Door>
    static void door_state_received(Door&, DoorState) { }
};
static_assert(!valid<StateReceivedNoSource>, "door_state_received() must take whether the state came from the opener");
struct MultiPressNoPress : Probe<> {
    template <typename Door>
    static bool multi_press(Door&, DoorAction) { return false; }
};
static_assert(!valid<MultiPressNoPress>, "multi_press() must take the press as well as the command");
struct StopPressNoNext : Probe<> {
    template <typename Door>
    static bool stop_press_reversed(Door&, DoorState) { return false; }
};
static_assert(!valid<StopPressNoNext>, "stop_press_reversed() must take what waits behind the STOP");
struct MovePressNoPosition : Probe<> {
    template <typename Door>
    static bool move_press_reverses(Door&, float) { return false; }
};
static_assert(!valid<MovePressNoPosition>, "move_press_reverses() must take the position as well as the delta");
struct CancelRerunExtraArg : Probe<> {
    template <typename Door>
    static void cancel_rerun(Door&, DoorAction) { }
};
static_assert(!valid<CancelRerunExtraArg>, "cancel_rerun() must take only the door");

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
struct MultiPressNotStatic : Probe<> {
    template <typename Door>
    bool multi_press(Door&, DoorAction, DoorAction) { return false; }
};
static_assert(!valid<MultiPressNotStatic>, "multi_press() must be static");
struct CancelRerunNotStatic : Probe<> {
    template <typename Door>
    void cancel_rerun(Door&) { }
};
static_assert(!valid<CancelRerunNotStatic>, "cancel_rerun() must be static");
struct MovePressNotStatic : Probe<> {
    template <typename Door>
    bool move_press_reverses(Door&, float, float) { return false; }
};
static_assert(!valid<MovePressNotStatic>, "move_press_reverses() must be static");
struct StopPressNotStatic : Probe<> {
    template <typename Door>
    bool stop_press_reversed(Door&, DoorState, DoorPending) { return false; }
};
static_assert(!valid<StopPressNotStatic>, "stop_press_reversed() must be static");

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
