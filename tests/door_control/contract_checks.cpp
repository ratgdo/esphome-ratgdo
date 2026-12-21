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
struct StopWaitOnEncoder {
    template <typename Door>
    static bool stop_wait_on_encoder(Door&, uint32_t&) { return false; }
};
struct CorrectionDirSet {
    template <typename Door>
    static void correction_dir_set(Door&, DoorPending) { }
};
struct PressCalledOff {
    template <typename Door>
    static void press_called_off_moving(Door&) { }
};
struct CloseAfterStop {
    template <typename Door>
    static bool close_after_stop(Door&) { return false; }
};
struct MoveStarted {
    template <typename Door>
    static void encoder_move_started(Door&) { }
};
struct EncoderStopped {
    template <typename Door>
    static void encoder_stopped(Door&) { }
};
struct StateFirst {
    template <typename Door>
    static void encoder_state_first(Door&, DoorState) { }
};
struct OwnsEnds {
    template <typename Door>
    static bool encoder_owns_ends(Door&) { return false; }
};
struct ReportsMotion {
    template <typename Door>
    static bool encoder_reports_motion(Door&, bool) { return false; }
};
struct ArrivedMs {
    template <typename Door>
    static uint32_t move_arrived_ms(Door&, uint32_t) { return 0; }
};
struct StartedMs {
    template <typename Door>
    static uint32_t move_started_ms(Door&, uint32_t) { return 0; }
};
struct FirstSteps {
    template <typename Door>
    static bool move_first_steps(Door&) { return false; }
};
struct TogglePending {
    template <typename Door>
    static bool toggle_pending(Door&) { return false; }
};
struct DirLearned {
    template <typename Door>
    static void encoder_direction_learned(Door&, bool) { }
};
struct DirKnown {
    template <typename Door>
    static bool encoder_direction_known(Door&) { return false; }
};
struct DirLoaded {
    template <typename Door>
    static void encoder_direction_loaded(Door&, uint8_t) { }
};
struct OffBottom {
    template <typename Door>
    static bool encoder_off_the_bottom(Door&) { return false; }
};
struct CorrectionGoesWay {
    template <typename Door>
    static bool correction_goes_way(Door&, DoorPending, DoorAction) { return false; }
};
struct CorrectionCalledOff {
    template <typename Door>
    static void correction_called_off(Door&) { }
};
struct CorrectDirection {
    template <typename Door>
    static void correct_direction(Door&, DoorState, int8_t, bool) { }
};
struct ObstructionChecked {
    template <typename Door>
    static void obstruction_checked(Door&, uint32_t) { }
};
struct PinObstructionState {
    template <typename Door>
    static ObstructionState pin_obstruction_state(Door&, bool) { return ObstructionState::UNKNOWN; }
};
struct Hooks : PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };

// Every flag, valid for this build
struct Flags {
    static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
    static constexpr bool REPORTS_PRESS_SENT = true;
    static constexpr bool STOP_WAIT_FROM_SEND = false;
    static constexpr bool REPORTS_STOPS = true;
    static constexpr bool LEARNS_ENCODER_DIRECTION = true;
    static constexpr bool CLOSED_MARK = DOOR_CONTROL_CLOSED_MARK;
};

// A valid protocol for this build, its flags given as template arguments: each probe changes one
template <bool STOP_FROM_SEND = false, bool REPORTS_SENT = true, bool MARK = DOOR_CONTROL_CLOSED_MARK>
struct Probe : Hooks {
    static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
    static constexpr bool REPORTS_PRESS_SENT = REPORTS_SENT;
    static constexpr bool STOP_WAIT_FROM_SEND = STOP_FROM_SEND;
    static constexpr bool REPORTS_STOPS = true;
    static constexpr bool LEARNS_ENCODER_DIRECTION = true;
    static constexpr bool CLOSED_MARK = MARK;
    static constexpr uint32_t STOP_ANSWER_WAIT_MS = 3000;
};

// The positive controls: the baseline passes, so each probe below fails for its own reason
static_assert(valid<Probe<>>, "a protocol with every hook satisfies the contract");
struct AllHooksAndFlags : Hooks, Flags { };
static_assert(valid<AllHooksAndFlags>, "the hooks and flags above satisfy the contract");
// Waiting from the send, with its constant and the presses reported, is valid
static_assert(valid<Probe<true>>, "waiting from the send with presses reported satisfies the contract");

// A hook function left out: no default stands in for it
struct NoPressSkipped : Flags, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoPressSkipped>, "a missing door_press_skipped() must fail the contract");
struct NoOutputFor : Flags, PressSkipped, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoOutputFor>, "a missing has_output_for() must fail the contract");
struct NoPressUnanswered : Flags, PressSkipped, OutputFor, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoPressUnanswered>, "a missing press_unanswered() must fail the contract");
struct NoStateAhead : Flags, PressSkipped, OutputFor, PressUnanswered, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoStateAhead>, "a missing door_state_ahead() must fail the contract");
struct NoStateReceived : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoStateReceived>, "a missing door_state_received() must fail the contract");
struct NoEndInferred : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoEndInferred>, "a missing encoder_end_inferred() must fail the contract");
struct NoMultiPress : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoMultiPress>, "a missing multi_press() must fail the contract");
struct NoCancelRerun : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoCancelRerun>, "a missing cancel_rerun() must fail the contract");
struct NoMovePressReverses : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoMovePressReverses>, "a missing move_press_reverses() must fail the contract");
struct NoStopPressReversed : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoStopPressReversed>, "a missing stop_press_reversed() must fail the contract");
struct NoStopWaitOnEncoder : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoStopWaitOnEncoder>, "a missing stop_wait_on_encoder() must fail the contract");
struct NoCorrectionDirSet : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoCorrectionDirSet>, "a missing correction_dir_set() must fail the contract");
struct NoPressCalledOff : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoPressCalledOff>, "a missing press_called_off_moving() must fail the contract");
struct NoCloseAfterStop : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoCloseAfterStop>, "a missing close_after_stop() must fail the contract");
struct NoMoveStarted : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoMoveStarted>, "a missing encoder_move_started() must fail the contract");
struct NoEncoderStopped : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoEncoderStopped>, "a missing encoder_stopped() must fail the contract");
struct NoStateFirst : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoStateFirst>, "a missing encoder_state_first() must fail the contract");
struct NoOwnsEnds : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoOwnsEnds>, "a missing encoder_owns_ends() must fail the contract");
struct NoReportsMotion : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoReportsMotion>, "a missing encoder_reports_motion() must fail the contract");
struct NoArrivedMs : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoArrivedMs>, "a missing move_arrived_ms() must fail the contract");
struct NoStartedMs : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoStartedMs>, "a missing move_started_ms() must fail the contract");
struct NoFirstSteps : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoFirstSteps>, "a missing move_first_steps() must fail the contract");
struct NoTogglePending : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoTogglePending>, "a missing toggle_pending() must fail the contract");
struct NoDirLearned : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoDirLearned>, "a missing encoder_direction_learned() must fail the contract");
struct NoDirKnown : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoDirKnown>, "a missing encoder_direction_known() must fail the contract");
struct NoDirLoaded : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoDirLoaded>, "a missing encoder_direction_loaded() must fail the contract");
struct NoOffBottom : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoOffBottom>, "a missing encoder_off_the_bottom() must fail the contract");
struct NoCorrectionGoesWay : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionCalledOff, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoCorrectionGoesWay>, "a missing correction_goes_way() must fail the contract");
struct NoCorrectionCalledOff : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectDirection, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoCorrectionCalledOff>, "a missing correction_called_off() must fail the contract");
struct NoCorrectDirection : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, ObstructionChecked, PinObstructionState { };
static_assert(!valid<NoCorrectDirection>, "a missing correct_direction() must fail the contract");
struct NoObstructionChecked : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, PinObstructionState { };
static_assert(!valid<NoObstructionChecked>, "a missing obstruction_checked() must fail the contract");
struct NoPinObstructionState : Flags, PressSkipped, OutputFor, PressUnanswered, StateAhead, StateReceived, EndInferred, MultiPress, CancelRerun, MovePressReverses, StopPressReversed, StopWaitOnEncoder, CorrectionDirSet, PressCalledOff, CloseAfterStop, MoveStarted, EncoderStopped, StateFirst, OwnsEnds, ReportsMotion, ArrivedMs, StartedMs, FirstSteps, TogglePending, DirLearned, DirKnown, DirLoaded, OffBottom, CorrectionGoesWay, CorrectionCalledOff, CorrectDirection, ObstructionChecked { };
static_assert(!valid<NoPinObstructionState>, "a missing pin_obstruction_state() must fail the contract");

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
struct DirLearnedWrongResult : Probe<> {
    template <typename Door>
    static bool encoder_direction_learned(Door&, bool) { return false; }
};
static_assert(!valid<DirLearnedWrongResult>, "encoder_direction_learned() must return void");
struct DirKnownWrongResult : Probe<> {
    template <typename Door>
    static int encoder_direction_known(Door&) { return 0; }
};
static_assert(!valid<DirKnownWrongResult>, "encoder_direction_known() must return bool");
struct DirLoadedWrongResult : Probe<> {
    template <typename Door>
    static bool encoder_direction_loaded(Door&, uint8_t) { return false; }
};
static_assert(!valid<DirLoadedWrongResult>, "encoder_direction_loaded() must return void");
struct OffBottomWrongResult : Probe<> {
    template <typename Door>
    static int encoder_off_the_bottom(Door&) { return 0; }
};
static_assert(!valid<OffBottomWrongResult>, "encoder_off_the_bottom() must return bool");
struct StateFirstWrongResult : Probe<> {
    template <typename Door>
    static bool encoder_state_first(Door&, DoorState) { return false; }
};
static_assert(!valid<StateFirstWrongResult>, "encoder_state_first() must return void");
struct OwnsEndsWrongResult : Probe<> {
    template <typename Door>
    static int encoder_owns_ends(Door&) { return 0; }
};
static_assert(!valid<OwnsEndsWrongResult>, "encoder_owns_ends() must return bool");
struct ReportsMotionWrongResult : Probe<> {
    template <typename Door>
    static int encoder_reports_motion(Door&, bool) { return 0; }
};
static_assert(!valid<ReportsMotionWrongResult>, "encoder_reports_motion() must return bool");
struct ArrivedMsWrongResult : Probe<> {
    template <typename Door>
    static bool move_arrived_ms(Door&, uint32_t) { return false; }
};
static_assert(!valid<ArrivedMsWrongResult>, "move_arrived_ms() must return uint32_t");
struct StartedMsWrongResult : Probe<> {
    template <typename Door>
    static bool move_started_ms(Door&, uint32_t) { return false; }
};
static_assert(!valid<StartedMsWrongResult>, "move_started_ms() must return uint32_t");
struct FirstStepsWrongResult : Probe<> {
    template <typename Door>
    static int move_first_steps(Door&) { return 0; }
};
static_assert(!valid<FirstStepsWrongResult>, "move_first_steps() must return bool");
struct TogglePendingWrongResult : Probe<> {
    template <typename Door>
    static int toggle_pending(Door&) { return 0; }
};
static_assert(!valid<TogglePendingWrongResult>, "toggle_pending() must return bool");
struct StopWaitOnEncoderWrongResult : Probe<> {
    template <typename Door>
    static int stop_wait_on_encoder(Door&, uint32_t&) { return 0; }
};
static_assert(!valid<StopWaitOnEncoderWrongResult>, "stop_wait_on_encoder() must return bool");
struct CorrectionDirSetWrongResult : Probe<> {
    template <typename Door>
    static bool correction_dir_set(Door&, DoorPending) { return false; }
};
static_assert(!valid<CorrectionDirSetWrongResult>, "correction_dir_set() must return void");
struct PressCalledOffWrongResult : Probe<> {
    template <typename Door>
    static bool press_called_off_moving(Door&) { return false; }
};
static_assert(!valid<PressCalledOffWrongResult>, "press_called_off_moving() must return void");
struct CloseAfterStopWrongResult : Probe<> {
    template <typename Door>
    static int close_after_stop(Door&) { return 0; }
};
static_assert(!valid<CloseAfterStopWrongResult>, "close_after_stop() must return bool");
struct MoveStartedWrongResult : Probe<> {
    template <typename Door>
    static bool encoder_move_started(Door&) { return false; }
};
static_assert(!valid<MoveStartedWrongResult>, "encoder_move_started() must return void");
struct EncoderStoppedWrongResult : Probe<> {
    template <typename Door>
    static bool encoder_stopped(Door&) { return false; }
};
static_assert(!valid<EncoderStoppedWrongResult>, "encoder_stopped() must return void");
struct CorrectionGoesWayWrongResult : Probe<> {
    template <typename Door>
    static int correction_goes_way(Door&, DoorPending, DoorAction) { return 0; }
};
static_assert(!valid<CorrectionGoesWayWrongResult>, "correction_goes_way() must return bool");
struct CorrectionCalledOffWrongResult : Probe<> {
    template <typename Door>
    static bool correction_called_off(Door&) { return false; }
};
static_assert(!valid<CorrectionCalledOffWrongResult>, "correction_called_off() must return void");
struct CorrectDirectionWrongResult : Probe<> {
    template <typename Door>
    static bool correct_direction(Door&, DoorState, int8_t, bool) { return false; }
};
static_assert(!valid<CorrectDirectionWrongResult>, "correct_direction() must return void");
struct ObstructionCheckedWrongResult : Probe<> {
    template <typename Door>
    static bool obstruction_checked(Door&, uint32_t) { return false; }
};
static_assert(!valid<ObstructionCheckedWrongResult>, "obstruction_checked() must return void");
struct PinObstructionStateWrongResult : Probe<> {
    template <typename Door>
    static int pin_obstruction_state(Door&, bool) { return 0; }
};
static_assert(!valid<PinObstructionStateWrongResult>, "pin_obstruction_state() must return ObstructionState");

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
struct DirLearnedWrongArgs : Probe<> {
    template <typename Door>
    static void encoder_direction_learned(Door&) { }
};
static_assert(!valid<DirLearnedWrongArgs>, "encoder_direction_learned() must take (Door&, bool)");
struct DirKnownWrongArgs : Probe<> {
    template <typename Door>
    static bool encoder_direction_known(Door&, DoorState) { return false; }
};
static_assert(!valid<DirKnownWrongArgs>, "encoder_direction_known() must take (Door&)");
struct DirLoadedWrongArgs : Probe<> {
    template <typename Door>
    static void encoder_direction_loaded(Door&) { }
};
static_assert(!valid<DirLoadedWrongArgs>, "encoder_direction_loaded() must take (Door&, uint8_t)");
struct OffBottomWrongArgs : Probe<> {
    template <typename Door>
    static bool encoder_off_the_bottom(Door&, DoorState) { return false; }
};
static_assert(!valid<OffBottomWrongArgs>, "encoder_off_the_bottom() must take (Door&)");
struct StateFirstWrongArgs : Probe<> {
    template <typename Door>
    static void encoder_state_first(Door&) { }
};
static_assert(!valid<StateFirstWrongArgs>, "encoder_state_first() must take (Door&, DoorState)");
struct OwnsEndsWrongArgs : Probe<> {
    template <typename Door>
    static bool encoder_owns_ends(Door&, DoorState) { return false; }
};
static_assert(!valid<OwnsEndsWrongArgs>, "encoder_owns_ends() must take (Door&)");
struct ReportsMotionWrongArgs : Probe<> {
    template <typename Door>
    static bool encoder_reports_motion(Door&) { return false; }
};
static_assert(!valid<ReportsMotionWrongArgs>, "encoder_reports_motion() must take whether the count is calibrated");
struct ArrivedMsWrongArgs : Probe<> {
    template <typename Door>
    static uint32_t move_arrived_ms(Door&) { return 0; }
};
static_assert(!valid<ArrivedMsWrongArgs>, "move_arrived_ms() must take (Door&, uint32_t)");
struct StartedMsWrongArgs : Probe<> {
    template <typename Door>
    static uint32_t move_started_ms(Door&) { return 0; }
};
static_assert(!valid<StartedMsWrongArgs>, "move_started_ms() must take (Door&, uint32_t)");
struct FirstStepsWrongArgs : Probe<> {
    template <typename Door>
    static bool move_first_steps(Door&, DoorState) { return false; }
};
static_assert(!valid<FirstStepsWrongArgs>, "move_first_steps() must take (Door&)");
struct TogglePendingWrongArgs : Probe<> {
    template <typename Door>
    static bool toggle_pending(Door&, DoorState) { return false; }
};
static_assert(!valid<TogglePendingWrongArgs>, "toggle_pending() must take (Door&)");
struct StopWaitOnEncoderNoExpiry : Probe<> {
    template <typename Door>
    static bool stop_wait_on_encoder(Door&) { return false; }
};
static_assert(!valid<StopWaitOnEncoderNoExpiry>, "stop_wait_on_encoder() must take the expiry to lengthen");
struct StopWaitOnEncoderExpiryByValue : Probe<> {
    template <typename Door>
    static bool stop_wait_on_encoder(Door&, uint32_t) { return false; }
};
static_assert(!valid<StopWaitOnEncoderExpiryByValue>, "stop_wait_on_encoder() must take the expiry by reference");
struct ReportsMotionMutableRef : Probe<> {
    template <typename Door>
    static bool encoder_reports_motion(Door&, bool&) { return false; }
};
static_assert(!valid<ReportsMotionMutableRef>, "encoder_reports_motion() must take calibrated by value or const reference");
struct ArrivedMsMutableRef : Probe<> {
    template <typename Door>
    static uint32_t move_arrived_ms(Door&, uint32_t&) { return 0; }
};
static_assert(!valid<ArrivedMsMutableRef>, "move_arrived_ms() must take now by value or const reference");
struct StartedMsMutableRef : Probe<> {
    template <typename Door>
    static uint32_t move_started_ms(Door&, uint32_t&) { return 0; }
};
static_assert(!valid<StartedMsMutableRef>, "move_started_ms() must take now by value or const reference");
struct StateFirstMutableRef : Probe<> {
    template <typename Door>
    static void encoder_state_first(Door&, DoorState&) { }
};
static_assert(!valid<StateFirstMutableRef>, "encoder_state_first() must take the state by value or const reference");
struct StateReceivedStateMutableRef : Probe<> {
    template <typename Door>
    static void door_state_received(Door&, DoorState&, bool) { }
};
static_assert(!valid<StateReceivedStateMutableRef>, "door_state_received() must take the state by value or const reference");
struct StateReceivedFromOpenerMutableRef : Probe<> {
    template <typename Door>
    static void door_state_received(Door&, DoorState, bool&) { }
};
static_assert(!valid<StateReceivedFromOpenerMutableRef>, "door_state_received() must take from_opener by value or const reference");
struct EndInferredMutableRef : Probe<> {
    template <typename Door>
    static void encoder_end_inferred(Door&, DoorState&) { }
};
static_assert(!valid<EndInferredMutableRef>, "encoder_end_inferred() must take the state by value or const reference");
struct OutputForMutableRef : Probe<> {
    static bool has_output_for(DoorAction&) { return false; }
};
static_assert(!valid<OutputForMutableRef>, "has_output_for() must take the action by value or const reference");
struct MultiPressMutableRef : Probe<> {
    template <typename Door>
    static bool multi_press(Door&, DoorAction&, DoorAction) { return false; }
};
static_assert(!valid<MultiPressMutableRef>, "multi_press() must take the command by value or const reference");
struct MultiPressPressMutableRef : Probe<> {
    template <typename Door>
    static bool multi_press(Door&, DoorAction, DoorAction&) { return false; }
};
static_assert(!valid<MultiPressPressMutableRef>, "multi_press() must take the press by value or const reference");
struct MovePressReversesMutableRef : Probe<> {
    template <typename Door>
    static bool move_press_reverses(Door&, float&, float) { return false; }
};
static_assert(!valid<MovePressReversesMutableRef>, "move_press_reverses() must take delta by value or const reference");
struct MovePressReversesPositionMutableRef : Probe<> {
    template <typename Door>
    static bool move_press_reverses(Door&, float, float&) { return false; }
};
static_assert(!valid<MovePressReversesPositionMutableRef>, "move_press_reverses() must take the position by value or const reference");
struct StopPressReversedBeforeMutableRef : Probe<> {
    template <typename Door>
    static bool stop_press_reversed(Door&, DoorState&, DoorPending) { return false; }
};
static_assert(!valid<StopPressReversedBeforeMutableRef>, "stop_press_reversed() must take the state before by value or const reference");
struct StopPressReversedMutableRef : Probe<> {
    template <typename Door>
    static bool stop_press_reversed(Door&, DoorState, DoorPending&) { return false; }
};
static_assert(!valid<StopPressReversedMutableRef>, "stop_press_reversed() must take the pending action by value or const reference");
struct DirLearnedMutableRef : Probe<> {
    template <typename Door>
    static void encoder_direction_learned(Door&, bool&) { }
};
static_assert(!valid<DirLearnedMutableRef>, "encoder_direction_learned() must take flipped by value or const reference");
struct DirLoadedMutableRef : Probe<> {
    template <typename Door>
    static void encoder_direction_loaded(Door&, uint8_t&) { }
};
static_assert(!valid<DirLoadedMutableRef>, "encoder_direction_loaded() must take the saved bits by value or const reference");
struct CorrectionDirSetWrongArgs : Probe<> {
    template <typename Door>
    static void correction_dir_set(Door&) { }
};
static_assert(!valid<CorrectionDirSetWrongArgs>, "correction_dir_set() must take (Door&, DoorPending)");
struct CorrectionDirSetMutableRef : Probe<> {
    template <typename Door>
    static void correction_dir_set(Door&, DoorPending&) { }
};
static_assert(!valid<CorrectionDirSetMutableRef>, "correction_dir_set() must take its DoorPending by value or const reference");
struct PressCalledOffExtraArg : Probe<> {
    template <typename Door>
    static void press_called_off_moving(Door&, DoorState) { }
};
static_assert(!valid<PressCalledOffExtraArg>, "press_called_off_moving() must take only the door");
struct CloseAfterStopExtraArg : Probe<> {
    template <typename Door>
    static bool close_after_stop(Door&, DoorState) { return false; }
};
static_assert(!valid<CloseAfterStopExtraArg>, "close_after_stop() must take only the door");
struct MoveStartedExtraArg : Probe<> {
    template <typename Door>
    static void encoder_move_started(Door&, DoorState) { }
};
static_assert(!valid<MoveStartedExtraArg>, "encoder_move_started() must take only the door");
struct EncoderStoppedExtraArg : Probe<> {
    template <typename Door>
    static void encoder_stopped(Door&, DoorState) { }
};
static_assert(!valid<EncoderStoppedExtraArg>, "encoder_stopped() must take only the door");
struct CorrectionGoesWayWrongArgs : Probe<> {
    template <typename Door>
    static bool correction_goes_way(Door&, DoorPending) { return false; }
};
static_assert(!valid<CorrectionGoesWayWrongArgs>, "correction_goes_way() must take (Door&, DoorPending, DoorAction)");
struct CorrectionGoesWay1MutableRef : Probe<> {
    template <typename Door>
    static bool correction_goes_way(Door&, DoorPending&, DoorAction) { return false; }
};
static_assert(!valid<CorrectionGoesWay1MutableRef>, "correction_goes_way() must take its DoorPending by value or const reference");
struct CorrectionGoesWay2MutableRef : Probe<> {
    template <typename Door>
    static bool correction_goes_way(Door&, DoorPending, DoorAction&) { return false; }
};
static_assert(!valid<CorrectionGoesWay2MutableRef>, "correction_goes_way() must take its DoorAction by value or const reference");
struct CorrectionCalledOffWrongArgs : Probe<> {
    template <typename Door>
    static void correction_called_off(Door&, DoorState) { }
};
static_assert(!valid<CorrectionCalledOffWrongArgs>, "correction_called_off() must take (Door&)");
struct CorrectDirectionWrongArgs : Probe<> {
    template <typename Door>
    static void correct_direction(Door&, DoorState, int8_t) { }
};
static_assert(!valid<CorrectDirectionWrongArgs>, "correct_direction() must take (Door&, DoorState, int8_t, bool)");
struct CorrectDirection1MutableRef : Probe<> {
    template <typename Door>
    static void correct_direction(Door&, DoorState&, int8_t, bool) { }
};
static_assert(!valid<CorrectDirection1MutableRef>, "correct_direction() must take its DoorState by value or const reference");
struct CorrectDirection2MutableRef : Probe<> {
    template <typename Door>
    static void correct_direction(Door&, DoorState, int8_t&, bool) { }
};
static_assert(!valid<CorrectDirection2MutableRef>, "correct_direction() must take its int8_t by value or const reference");
struct CorrectDirection3MutableRef : Probe<> {
    template <typename Door>
    static void correct_direction(Door&, DoorState, int8_t, bool&) { }
};
static_assert(!valid<CorrectDirection3MutableRef>, "correct_direction() must take its bool by value or const reference");
struct ObstructionCheckedWrongArgs : Probe<> {
    template <typename Door>
    static void obstruction_checked(Door&) { }
};
static_assert(!valid<ObstructionCheckedWrongArgs>, "obstruction_checked() must take (Door&, uint32_t)");
struct ObstructionCheckedMutableRef : Probe<> {
    template <typename Door>
    static void obstruction_checked(Door&, uint32_t&) { }
};
static_assert(!valid<ObstructionCheckedMutableRef>, "obstruction_checked() must take its uint32_t by value or const reference");
struct PinObstructionStateWrongArgs : Probe<> {
    template <typename Door>
    static ObstructionState pin_obstruction_state(Door&) { return ObstructionState::UNKNOWN; }
};
static_assert(!valid<PinObstructionStateWrongArgs>, "pin_obstruction_state() must take (Door&, bool)");
struct PinObstructionStateMutableRef : Probe<> {
    template <typename Door>
    static ObstructionState pin_obstruction_state(Door&, bool&) { return ObstructionState::UNKNOWN; }
};
static_assert(!valid<PinObstructionStateMutableRef>, "pin_obstruction_state() must take its bool by value or const reference");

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
struct DirLearnedNotStatic : Probe<> {
    template <typename Door>
    void encoder_direction_learned(Door&, bool) { }
};
static_assert(!valid<DirLearnedNotStatic>, "encoder_direction_learned() must be static");
struct DirKnownNotStatic : Probe<> {
    template <typename Door>
    bool encoder_direction_known(Door&) { return false; }
};
static_assert(!valid<DirKnownNotStatic>, "encoder_direction_known() must be static");
struct DirLoadedNotStatic : Probe<> {
    template <typename Door>
    void encoder_direction_loaded(Door&, uint8_t) { }
};
static_assert(!valid<DirLoadedNotStatic>, "encoder_direction_loaded() must be static");
struct OffBottomNotStatic : Probe<> {
    template <typename Door>
    bool encoder_off_the_bottom(Door&) { return false; }
};
static_assert(!valid<OffBottomNotStatic>, "encoder_off_the_bottom() must be static");
struct StateFirstNotStatic : Probe<> {
    template <typename Door>
    void encoder_state_first(Door&, DoorState) { }
};
static_assert(!valid<StateFirstNotStatic>, "encoder_state_first() must be static");
struct OwnsEndsNotStatic : Probe<> {
    template <typename Door>
    bool encoder_owns_ends(Door&) { return false; }
};
static_assert(!valid<OwnsEndsNotStatic>, "encoder_owns_ends() must be static");
struct ReportsMotionNotStatic : Probe<> {
    template <typename Door>
    bool encoder_reports_motion(Door&, bool) { return false; }
};
static_assert(!valid<ReportsMotionNotStatic>, "encoder_reports_motion() must be static");
struct ArrivedMsNotStatic : Probe<> {
    template <typename Door>
    uint32_t move_arrived_ms(Door&, uint32_t) { return 0; }
};
static_assert(!valid<ArrivedMsNotStatic>, "move_arrived_ms() must be static");
struct StartedMsNotStatic : Probe<> {
    template <typename Door>
    uint32_t move_started_ms(Door&, uint32_t) { return 0; }
};
static_assert(!valid<StartedMsNotStatic>, "move_started_ms() must be static");
struct FirstStepsNotStatic : Probe<> {
    template <typename Door>
    bool move_first_steps(Door&) { return false; }
};
static_assert(!valid<FirstStepsNotStatic>, "move_first_steps() must be static");
struct TogglePendingNotStatic : Probe<> {
    template <typename Door>
    bool toggle_pending(Door&) { return false; }
};
static_assert(!valid<TogglePendingNotStatic>, "toggle_pending() must be static");
struct StopWaitOnEncoderNotStatic : Probe<> {
    template <typename Door>
    bool stop_wait_on_encoder(Door&, uint32_t&) { return false; }
};
static_assert(!valid<StopWaitOnEncoderNotStatic>, "stop_wait_on_encoder() must be static");
struct CorrectionDirSetNotStatic : Probe<> {
    template <typename Door>
    void correction_dir_set(Door&, DoorPending) { }
};
static_assert(!valid<CorrectionDirSetNotStatic>, "correction_dir_set() must be static");
struct PressCalledOffNotStatic : Probe<> {
    template <typename Door>
    void press_called_off_moving(Door&) { }
};
static_assert(!valid<PressCalledOffNotStatic>, "press_called_off_moving() must be static");
struct CloseAfterStopNotStatic : Probe<> {
    template <typename Door>
    bool close_after_stop(Door&) { return false; }
};
static_assert(!valid<CloseAfterStopNotStatic>, "close_after_stop() must be static");
struct MoveStartedNotStatic : Probe<> {
    template <typename Door>
    void encoder_move_started(Door&) { }
};
static_assert(!valid<MoveStartedNotStatic>, "encoder_move_started() must be static");
struct EncoderStoppedNotStatic : Probe<> {
    template <typename Door>
    void encoder_stopped(Door&) { }
};
static_assert(!valid<EncoderStoppedNotStatic>, "encoder_stopped() must be static");
struct CorrectionGoesWayNotStatic : Probe<> {
    template <typename Door>
    bool correction_goes_way(Door&, DoorPending, DoorAction) { return false; }
};
static_assert(!valid<CorrectionGoesWayNotStatic>, "correction_goes_way() must be static");
struct CorrectionCalledOffNotStatic : Probe<> {
    template <typename Door>
    void correction_called_off(Door&) { }
};
static_assert(!valid<CorrectionCalledOffNotStatic>, "correction_called_off() must be static");
struct CorrectDirectionNotStatic : Probe<> {
    template <typename Door>
    void correct_direction(Door&, DoorState, int8_t, bool) { }
};
static_assert(!valid<CorrectDirectionNotStatic>, "correct_direction() must be static");
struct ObstructionCheckedNotStatic : Probe<> {
    template <typename Door>
    void obstruction_checked(Door&, uint32_t) { }
};
static_assert(!valid<ObstructionCheckedNotStatic>, "obstruction_checked() must be static");
struct PinObstructionStateNotStatic : Probe<> {
    template <typename Door>
    ObstructionState pin_obstruction_state(Door&, bool) { return ObstructionState::UNKNOWN; }
};
static_assert(!valid<PinObstructionStateNotStatic>, "pin_obstruction_state() must be static");

// A flag left out: no default stands in for it
struct NoReportsPressSent : Hooks {
    static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
    static constexpr bool STOP_WAIT_FROM_SEND = false;
    static constexpr bool REPORTS_STOPS = true;
    static constexpr bool LEARNS_ENCODER_DIRECTION = true;
    static constexpr bool CLOSED_MARK = DOOR_CONTROL_CLOSED_MARK;
};
static_assert(!valid<NoReportsPressSent>, "a missing REPORTS_PRESS_SENT must fail the contract");
struct NoReportsStops : Hooks {
    static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
    static constexpr bool REPORTS_PRESS_SENT = true;
    static constexpr bool STOP_WAIT_FROM_SEND = false;
    static constexpr bool LEARNS_ENCODER_DIRECTION = true;
    static constexpr bool CLOSED_MARK = DOOR_CONTROL_CLOSED_MARK;
};
static_assert(!valid<NoReportsStops>, "a missing REPORTS_STOPS must fail the contract");
struct NoLearnsDirection : Hooks {
    static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
    static constexpr bool REPORTS_PRESS_SENT = true;
    static constexpr bool STOP_WAIT_FROM_SEND = false;
    static constexpr bool REPORTS_STOPS = true;
    static constexpr bool CLOSED_MARK = DOOR_CONTROL_CLOSED_MARK;
};
static_assert(!valid<NoLearnsDirection>, "a missing LEARNS_ENCODER_DIRECTION must fail the contract");
struct NoClosedMark : Hooks {
    static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
    static constexpr bool REPORTS_PRESS_SENT = true;
    static constexpr bool STOP_WAIT_FROM_SEND = false;
    static constexpr bool REPORTS_STOPS = true;
    static constexpr bool LEARNS_ENCODER_DIRECTION = true;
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
static_assert(!valid<Probe<false, true, !DOOR_CONTROL_CLOSED_MARK>>,
    "CLOSED_MARK unlike DOOR_CONTROL_CLOSED_MARK must fail the contract");
// Waiting from the send needs the presses reported
static_assert(!valid<Probe<true, false>>, "waiting from the send without REPORTS_PRESS_SENT must fail the contract");

} // namespace esphome::ratgdo::contract_checks
