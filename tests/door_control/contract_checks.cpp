// Compile-time checks that DoorProtocolContract (door_protocol.h) rejects what it is meant to: each
// probe below breaks one requirement of an otherwise valid protocol, so a contract weakened by an
// edit fails this file's build in every door_control variant. A hook added to the contract is added to
// Probe, with a check for each way of getting it wrong.
// Nothing here is called at run time.

#include "door_protocol.h"

#include <cstdint>

namespace esphome::ratgdo::contract_checks {

// The host the hooks are given; the probes' hooks do not look inside it
struct ProbeDoor { };

template <typename T>
constexpr bool valid = DoorProtocolContract<T, ProbeDoor>;

// A valid protocol for this build: every hook and flag. Each check below derives from it and declares
// one member again, which hides the valid one; two flags the contract ties together are arguments
template <bool STOP_FROM_SEND = false, bool REPORTS_SENT = true>
struct Probe {
    void door_press_skipped() { }
    static constexpr bool has_output_for(DoorAction) { return false; }
    static bool press_unanswered(auto&) { return false; }
    static DoorState door_state_ahead(auto&) { return DoorState::UNKNOWN; }
    static DoorState door_state_received(auto&, DoorState, bool) { return DoorState::UNKNOWN; }
    static void door_state_changing(auto&, DoorState, uint32_t) { }
    static void door_position_restored(auto&, float) { }
    static void encoder_end_inferred(auto&, DoorState) { }
    static bool multi_press(auto&, DoorAction, DoorAction) { return false; }
    static void cancel_rerun(auto&) { }
    static bool move_press_reverses(auto&, float, float) { return false; }
    static bool stop_press_reversed(auto&, DoorState, DoorPending) { return false; }
    static bool stop_wait_on_encoder(auto&, uint32_t&) { return false; }
    static void correction_dir_set(auto&, DoorPending) { }
    static void press_called_off_moving(auto&) { }
    static bool close_after_stop(auto&) { return false; }
    static void encoder_step(auto&, int16_t) { }
    static void encoder_move_started(auto&) { }
    static void encoder_stopped(auto&) { }
    static void encoder_state_first(auto&, DoorState) { }
    static bool encoder_owns_ends(auto&) { return false; }
    static bool encoder_reports_motion(auto&, bool) { return false; }
    static uint32_t move_arrived_ms(auto&, uint32_t) { return 0; }
    static uint32_t move_started_ms(auto&, uint32_t) { return 0; }
    static bool move_first_steps(auto&) { return false; }
    static bool toggle_pending(auto&) { return false; }
    static bool encoder_direction_known(auto&) { return false; }
    static void encoder_direction_loaded(auto&, uint8_t) { }
    static bool correction_goes_way(auto&, DoorPending, DoorAction) { return false; }
    static void correction_called_off(auto&) { }
    static void correct_direction(auto&, DoorState, int8_t, bool) { }
    static void obstruction_checked(auto&, uint32_t) { }
    static ObstructionState pin_obstruction_state(auto&, bool) { return ObstructionState::UNKNOWN; }
    static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
    static constexpr bool REPORTS_PRESS_SENT = REPORTS_SENT;
    static constexpr bool STOP_WAIT_FROM_SEND = STOP_FROM_SEND;
    static constexpr bool REPORTS_STOPS = true;
    static constexpr uint32_t STOP_ANSWER_WAIT_MS = 3000;
};

// A protocol valid but for the members given, which must fail the contract; why is the rule it breaks
#define REJECTS(name, why, ...) \
    struct name : Probe<> {     \
        __VA_ARGS__             \
    };                          \
    static_assert(!valid<name>, why)
// The same with a hook or a flag left out: no default stands in for it
#define REJECTS_MISSING(member) REJECTS(Missing_##member, "a missing " #member " must fail the contract", static void member() = delete;)

// The positive controls: the baseline passes, so each check below fails for its own reason
static_assert(valid<Probe<>>, "a protocol with every hook and flag satisfies the contract");
// Waiting from the send, with its constant and the presses reported, is valid
static_assert(valid<Probe<true>>, "waiting from the send with presses reported satisfies the contract");
// The constant is needed only when waiting from the send
struct NoWaitConstant : Probe<> {
    static void STOP_ANSWER_WAIT_MS() = delete;
};
static_assert(valid<NoWaitConstant>, "without waiting from the send, STOP_ANSWER_WAIT_MS is not needed");

// A hook function left out
REJECTS_MISSING(door_press_skipped);
REJECTS_MISSING(has_output_for);
REJECTS_MISSING(press_unanswered);
REJECTS_MISSING(door_state_ahead);
REJECTS_MISSING(door_state_received);
REJECTS_MISSING(door_state_changing);
REJECTS_MISSING(door_position_restored);
REJECTS_MISSING(encoder_end_inferred);
REJECTS_MISSING(multi_press);
REJECTS_MISSING(cancel_rerun);
REJECTS_MISSING(move_press_reverses);
REJECTS_MISSING(stop_press_reversed);
REJECTS_MISSING(stop_wait_on_encoder);
REJECTS_MISSING(correction_dir_set);
REJECTS_MISSING(press_called_off_moving);
REJECTS_MISSING(close_after_stop);
REJECTS_MISSING(encoder_step);
REJECTS_MISSING(encoder_move_started);
REJECTS_MISSING(encoder_stopped);
REJECTS_MISSING(encoder_state_first);
REJECTS_MISSING(encoder_owns_ends);
REJECTS_MISSING(encoder_reports_motion);
REJECTS_MISSING(move_arrived_ms);
REJECTS_MISSING(move_started_ms);
REJECTS_MISSING(move_first_steps);
REJECTS_MISSING(toggle_pending);
REJECTS_MISSING(encoder_direction_known);
REJECTS_MISSING(encoder_direction_loaded);
REJECTS_MISSING(correction_goes_way);
REJECTS_MISSING(correction_called_off);
REJECTS_MISSING(correct_direction);
REJECTS_MISSING(obstruction_checked);
REJECTS_MISSING(pin_obstruction_state);

// A hook function with the wrong result
REJECTS(OutputForNotBool, "has_output_for() must return bool", static constexpr int has_output_for(DoorAction) { return 0; });
REJECTS(UnansweredNotBool, "press_unanswered() must return bool", static int press_unanswered(auto&) { return 0; });
REJECTS(StateAheadNotState, "door_state_ahead() must return a DoorState", static int door_state_ahead(auto&) { return 0; });
REJECTS(ReceivedNotState, "door_state_received() must return the DoorState to show", static void door_state_received(auto&, DoorState, bool) { });
REJECTS(StateChangingWrongResult, "door_state_changing() must return void", static bool door_state_changing(auto&, DoorState, uint32_t) { return false; });
REJECTS(PositionRestoredWrongResult, "door_position_restored() must return void", static bool door_position_restored(auto&, float) { return false; });
REJECTS(InferredNotVoid, "encoder_end_inferred() must return void", static bool encoder_end_inferred(auto&, DoorState) { return false; });
REJECTS(MultiPressNotBool, "multi_press() must return bool", static int multi_press(auto&, DoorAction, DoorAction) { return 0; });
REJECTS(MovePressNotBool, "move_press_reverses() must return bool", static int move_press_reverses(auto&, float, float) { return 0; });
REJECTS(StopPressNotBool, "stop_press_reversed() must return bool", static int stop_press_reversed(auto&, DoorState, DoorPending) { return 0; });
REJECTS(CancelRerunNotVoid, "cancel_rerun() must return void", static bool cancel_rerun(auto&) { return false; });
REJECTS(DirKnownWrongResult, "encoder_direction_known() must return bool", static int encoder_direction_known(auto&) { return 0; });
REJECTS(DirLoadedWrongResult, "encoder_direction_loaded() must return void", static bool encoder_direction_loaded(auto&, uint8_t) { return false; });
REJECTS(StateFirstWrongResult, "encoder_state_first() must return void", static bool encoder_state_first(auto&, DoorState) { return false; });
REJECTS(OwnsEndsWrongResult, "encoder_owns_ends() must return bool", static int encoder_owns_ends(auto&) { return 0; });
REJECTS(ReportsMotionWrongResult, "encoder_reports_motion() must return bool", static int encoder_reports_motion(auto&, bool) { return 0; });
REJECTS(ArrivedMsWrongResult, "move_arrived_ms() must return uint32_t", static bool move_arrived_ms(auto&, uint32_t) { return false; });
REJECTS(StartedMsWrongResult, "move_started_ms() must return uint32_t", static bool move_started_ms(auto&, uint32_t) { return false; });
REJECTS(FirstStepsWrongResult, "move_first_steps() must return bool", static int move_first_steps(auto&) { return 0; });
REJECTS(TogglePendingWrongResult, "toggle_pending() must return bool", static int toggle_pending(auto&) { return 0; });
REJECTS(StopWaitOnEncoderWrongResult, "stop_wait_on_encoder() must return bool", static int stop_wait_on_encoder(auto&, uint32_t&) { return 0; });
REJECTS(CorrectionDirSetWrongResult, "correction_dir_set() must return void", static bool correction_dir_set(auto&, DoorPending) { return false; });
REJECTS(PressCalledOffWrongResult, "press_called_off_moving() must return void", static bool press_called_off_moving(auto&) { return false; });
REJECTS(CloseAfterStopWrongResult, "close_after_stop() must return bool", static int close_after_stop(auto&) { return 0; });
REJECTS(EncoderStepWrongResult, "encoder_step() must return void", static bool encoder_step(auto&, int16_t) { return false; });
REJECTS(MoveStartedWrongResult, "encoder_move_started() must return void", static bool encoder_move_started(auto&) { return false; });
REJECTS(EncoderStoppedWrongResult, "encoder_stopped() must return void", static bool encoder_stopped(auto&) { return false; });
REJECTS(CorrectionGoesWayWrongResult, "correction_goes_way() must return bool", static int correction_goes_way(auto&, DoorPending, DoorAction) { return 0; });
REJECTS(CorrectionCalledOffWrongResult, "correction_called_off() must return void", static bool correction_called_off(auto&) { return false; });
REJECTS(CorrectDirectionWrongResult, "correct_direction() must return void", static bool correct_direction(auto&, DoorState, int8_t, bool) { return false; });
REJECTS(ObstructionCheckedWrongResult, "obstruction_checked() must return void", static bool obstruction_checked(auto&, uint32_t) { return false; });
REJECTS(PinObstructionStateWrongResult, "pin_obstruction_state() must return ObstructionState", static int pin_obstruction_state(auto&, bool) { return 0; });

// A hook without the arguments DoorControl gives it
REJECTS(StateReceivedNoSource, "door_state_received() must take whether the state came from the opener", static DoorState door_state_received(auto&, DoorState) { return DoorState::UNKNOWN; });
REJECTS(MultiPressNoPress, "multi_press() must take the press as well as the command", static bool multi_press(auto&, DoorAction) { return false; });
REJECTS(StopPressNoNext, "stop_press_reversed() must take what waits behind the STOP", static bool stop_press_reversed(auto&, DoorState) { return false; });
REJECTS(MovePressNoPosition, "move_press_reverses() must take the position as well as the delta", static bool move_press_reverses(auto&, float) { return false; });
REJECTS(CancelRerunExtraArg, "cancel_rerun() must take only the door", static void cancel_rerun(auto&, DoorAction) { });
REJECTS(DirKnownWrongArgs, "encoder_direction_known() must take (Door&)", static bool encoder_direction_known(auto&, DoorState) { return false; });
REJECTS(DirLoadedWrongArgs, "encoder_direction_loaded() must take (Door&, uint8_t)", static void encoder_direction_loaded(auto&) { });
REJECTS(StateFirstWrongArgs, "encoder_state_first() must take (Door&, DoorState)", static void encoder_state_first(auto&) { });
REJECTS(OwnsEndsWrongArgs, "encoder_owns_ends() must take (Door&)", static bool encoder_owns_ends(auto&, DoorState) { return false; });
REJECTS(ReportsMotionWrongArgs, "encoder_reports_motion() must take whether the count is calibrated", static bool encoder_reports_motion(auto&) { return false; });
REJECTS(ArrivedMsWrongArgs, "move_arrived_ms() must take (Door&, uint32_t)", static uint32_t move_arrived_ms(auto&) { return 0; });
REJECTS(StartedMsWrongArgs, "move_started_ms() must take (Door&, uint32_t)", static uint32_t move_started_ms(auto&) { return 0; });
REJECTS(FirstStepsWrongArgs, "move_first_steps() must take (Door&)", static bool move_first_steps(auto&, DoorState) { return false; });
REJECTS(TogglePendingWrongArgs, "toggle_pending() must take (Door&)", static bool toggle_pending(auto&, DoorState) { return false; });
REJECTS(StopWaitOnEncoderNoExpiry, "stop_wait_on_encoder() must take the expiry to lengthen", static bool stop_wait_on_encoder(auto&) { return false; });
REJECTS(StopWaitOnEncoderExpiryByValue, "stop_wait_on_encoder() must take the expiry by reference", static bool stop_wait_on_encoder(auto&, uint32_t) { return false; });
REJECTS(ReportsMotionMutableRef, "encoder_reports_motion() must take calibrated by value or const reference", static bool encoder_reports_motion(auto&, bool&) { return false; });
REJECTS(ArrivedMsMutableRef, "move_arrived_ms() must take now by value or const reference", static uint32_t move_arrived_ms(auto&, uint32_t&) { return 0; });
REJECTS(StartedMsMutableRef, "move_started_ms() must take now by value or const reference", static uint32_t move_started_ms(auto&, uint32_t&) { return 0; });
REJECTS(StateFirstMutableRef, "encoder_state_first() must take the state by value or const reference", static void encoder_state_first(auto&, DoorState&) { });
REJECTS(StateReceivedStateMutableRef, "door_state_received() must take the state by value or const reference", static DoorState door_state_received(auto&, DoorState&, bool) { return DoorState::UNKNOWN; });
REJECTS(StateReceivedFromOpenerMutableRef, "door_state_received() must take from_opener by value or const reference", static DoorState door_state_received(auto&, DoorState, bool&) { return DoorState::UNKNOWN; });
REJECTS(StateChangingWrongArgs, "door_state_changing() must take (Door&, DoorState, uint32_t)", static void door_state_changing(auto&, DoorState) { });
REJECTS(StateChangingStateMutableRef, "door_state_changing() must take the state by value or const reference", static void door_state_changing(auto&, DoorState&, uint32_t) { });
REJECTS(StateChangingNowMutableRef, "door_state_changing() must take now by value or const reference", static void door_state_changing(auto&, DoorState, uint32_t&) { });
REJECTS(PositionRestoredWrongArgs, "door_position_restored() must take (Door&, float)", static void door_position_restored(auto&) { });
REJECTS(PositionRestoredMutableRef, "door_position_restored() must take the position by value or const reference", static void door_position_restored(auto&, float&) { });
REJECTS(EndInferredMutableRef, "encoder_end_inferred() must take the state by value or const reference", static void encoder_end_inferred(auto&, DoorState&) { });
REJECTS(OutputForMutableRef, "has_output_for() must take the action by value or const reference", static bool has_output_for(DoorAction&) { return false; });
REJECTS(MultiPressMutableRef, "multi_press() must take the command by value or const reference", static bool multi_press(auto&, DoorAction&, DoorAction) { return false; });
REJECTS(MultiPressPressMutableRef, "multi_press() must take the press by value or const reference", static bool multi_press(auto&, DoorAction, DoorAction&) { return false; });
REJECTS(MovePressReversesMutableRef, "move_press_reverses() must take delta by value or const reference", static bool move_press_reverses(auto&, float&, float) { return false; });
REJECTS(MovePressReversesPositionMutableRef, "move_press_reverses() must take the position by value or const reference", static bool move_press_reverses(auto&, float, float&) { return false; });
REJECTS(StopPressReversedBeforeMutableRef, "stop_press_reversed() must take the state before by value or const reference", static bool stop_press_reversed(auto&, DoorState&, DoorPending) { return false; });
REJECTS(StopPressReversedMutableRef, "stop_press_reversed() must take the pending action by value or const reference", static bool stop_press_reversed(auto&, DoorState, DoorPending&) { return false; });
REJECTS(DirLoadedMutableRef, "encoder_direction_loaded() must take the saved bits by value or const reference", static void encoder_direction_loaded(auto&, uint8_t&) { });
REJECTS(CorrectionDirSetWrongArgs, "correction_dir_set() must take (Door&, DoorPending)", static void correction_dir_set(auto&) { });
REJECTS(CorrectionDirSetMutableRef, "correction_dir_set() must take its DoorPending by value or const reference", static void correction_dir_set(auto&, DoorPending&) { });
REJECTS(PressCalledOffExtraArg, "press_called_off_moving() must take only the door", static void press_called_off_moving(auto&, DoorState) { });
REJECTS(CloseAfterStopExtraArg, "close_after_stop() must take only the door", static bool close_after_stop(auto&, DoorState) { return false; });
REJECTS(EncoderStepWrongArgs, "encoder_step() must take (Door&, int16_t)", static void encoder_step(auto&) { });
REJECTS(EncoderStepMutableRef, "encoder_step() must take the steps by value or const reference", static void encoder_step(auto&, int16_t&) { });
REJECTS(MoveStartedExtraArg, "encoder_move_started() must take only the door", static void encoder_move_started(auto&, DoorState) { });
REJECTS(EncoderStoppedExtraArg, "encoder_stopped() must take only the door", static void encoder_stopped(auto&, DoorState) { });
REJECTS(CorrectionGoesWayWrongArgs, "correction_goes_way() must take (Door&, DoorPending, DoorAction)", static bool correction_goes_way(auto&, DoorPending) { return false; });
REJECTS(CorrectionGoesWay1MutableRef, "correction_goes_way() must take its DoorPending by value or const reference", static bool correction_goes_way(auto&, DoorPending&, DoorAction) { return false; });
REJECTS(CorrectionGoesWay2MutableRef, "correction_goes_way() must take its DoorAction by value or const reference", static bool correction_goes_way(auto&, DoorPending, DoorAction&) { return false; });
REJECTS(CorrectionCalledOffWrongArgs, "correction_called_off() must take (Door&)", static void correction_called_off(auto&, DoorState) { });
REJECTS(CorrectDirectionWrongArgs, "correct_direction() must take (Door&, DoorState, int8_t, bool)", static void correct_direction(auto&, DoorState, int8_t) { });
REJECTS(CorrectDirection1MutableRef, "correct_direction() must take its DoorState by value or const reference", static void correct_direction(auto&, DoorState&, int8_t, bool) { });
REJECTS(CorrectDirection2MutableRef, "correct_direction() must take its int8_t by value or const reference", static void correct_direction(auto&, DoorState, int8_t&, bool) { });
REJECTS(CorrectDirection3MutableRef, "correct_direction() must take its bool by value or const reference", static void correct_direction(auto&, DoorState, int8_t, bool&) { });
REJECTS(ObstructionCheckedWrongArgs, "obstruction_checked() must take (Door&, uint32_t)", static void obstruction_checked(auto&) { });
REJECTS(ObstructionCheckedMutableRef, "obstruction_checked() must take its uint32_t by value or const reference", static void obstruction_checked(auto&, uint32_t&) { });
REJECTS(PinObstructionStateWrongArgs, "pin_obstruction_state() must take (Door&, bool)", static ObstructionState pin_obstruction_state(auto&) { return ObstructionState::UNKNOWN; });
REJECTS(PinObstructionStateMutableRef, "pin_obstruction_state() must take its bool by value or const reference", static ObstructionState pin_obstruction_state(auto&, bool&) { return ObstructionState::UNKNOWN; });

// A hook DoorControl calls on the class that needs an object: it must be static
REJECTS(UnansweredNotStatic, "press_unanswered() must be static", bool press_unanswered(auto&) { return false; });
REJECTS(StateAheadNotStatic, "door_state_ahead() must be static", DoorState door_state_ahead(auto&) { return DoorState::UNKNOWN; });
REJECTS(ReceivedNotStatic, "door_state_received() must be static", DoorState door_state_received(auto&, DoorState, bool) { return DoorState::UNKNOWN; });
REJECTS(StateChangingNotStatic, "door_state_changing() must be static", void door_state_changing(auto&, DoorState, uint32_t) { });
REJECTS(PositionRestoredNotStatic, "door_position_restored() must be static", void door_position_restored(auto&, float) { });
REJECTS(InferredNotStatic, "encoder_end_inferred() must be static", void encoder_end_inferred(auto&, DoorState) { });
REJECTS(MultiPressNotStatic, "multi_press() must be static", bool multi_press(auto&, DoorAction, DoorAction) { return false; });
REJECTS(CancelRerunNotStatic, "cancel_rerun() must be static", void cancel_rerun(auto&) { });
REJECTS(MovePressNotStatic, "move_press_reverses() must be static", bool move_press_reverses(auto&, float, float) { return false; });
REJECTS(StopPressNotStatic, "stop_press_reversed() must be static", bool stop_press_reversed(auto&, DoorState, DoorPending) { return false; });
REJECTS(DirKnownNotStatic, "encoder_direction_known() must be static", bool encoder_direction_known(auto&) { return false; });
REJECTS(DirLoadedNotStatic, "encoder_direction_loaded() must be static", void encoder_direction_loaded(auto&, uint8_t) { });
REJECTS(StateFirstNotStatic, "encoder_state_first() must be static", void encoder_state_first(auto&, DoorState) { });
REJECTS(OwnsEndsNotStatic, "encoder_owns_ends() must be static", bool encoder_owns_ends(auto&) { return false; });
REJECTS(ReportsMotionNotStatic, "encoder_reports_motion() must be static", bool encoder_reports_motion(auto&, bool) { return false; });
REJECTS(ArrivedMsNotStatic, "move_arrived_ms() must be static", uint32_t move_arrived_ms(auto&, uint32_t) { return 0; });
REJECTS(StartedMsNotStatic, "move_started_ms() must be static", uint32_t move_started_ms(auto&, uint32_t) { return 0; });
REJECTS(FirstStepsNotStatic, "move_first_steps() must be static", bool move_first_steps(auto&) { return false; });
REJECTS(TogglePendingNotStatic, "toggle_pending() must be static", bool toggle_pending(auto&) { return false; });
REJECTS(StopWaitOnEncoderNotStatic, "stop_wait_on_encoder() must be static", bool stop_wait_on_encoder(auto&, uint32_t&) { return false; });
REJECTS(CorrectionDirSetNotStatic, "correction_dir_set() must be static", void correction_dir_set(auto&, DoorPending) { });
REJECTS(PressCalledOffNotStatic, "press_called_off_moving() must be static", void press_called_off_moving(auto&) { });
REJECTS(CloseAfterStopNotStatic, "close_after_stop() must be static", bool close_after_stop(auto&) { return false; });
REJECTS(EncoderStepNotStatic, "encoder_step() must be static", void encoder_step(auto&, int16_t) { });
REJECTS(MoveStartedNotStatic, "encoder_move_started() must be static", void encoder_move_started(auto&) { });
REJECTS(EncoderStoppedNotStatic, "encoder_stopped() must be static", void encoder_stopped(auto&) { });
REJECTS(CorrectionGoesWayNotStatic, "correction_goes_way() must be static", bool correction_goes_way(auto&, DoorPending, DoorAction) { return false; });
REJECTS(CorrectionCalledOffNotStatic, "correction_called_off() must be static", void correction_called_off(auto&) { });
REJECTS(CorrectDirectionNotStatic, "correct_direction() must be static", void correct_direction(auto&, DoorState, int8_t, bool) { });
REJECTS(ObstructionCheckedNotStatic, "obstruction_checked() must be static", void obstruction_checked(auto&, uint32_t) { });
REJECTS(PinObstructionStateNotStatic, "pin_obstruction_state() must be static", ObstructionState pin_obstruction_state(auto&, bool) { return ObstructionState::UNKNOWN; });

// A flag left out
REJECTS_MISSING(CLOSE_FALLBACK_AS_SENT);
REJECTS_MISSING(REPORTS_PRESS_SENT);
REJECTS_MISSING(STOP_WAIT_FROM_SEND);
REJECTS_MISSING(REPORTS_STOPS);

// A flag that is not a constant: if constexpr cannot read it
REJECTS(RuntimeFlag, "a flag that is not constexpr must fail the contract", static bool CLOSE_FALLBACK_AS_SENT;);

// A flag of the wrong type
REJECTS(IntFlag, "a flag that is not a bool must fail the contract", static constexpr int REPORTS_PRESS_SENT = 1;);

// Waiting from the send without STOP_ANSWER_WAIT_MS
struct NoStopAnswerWait : Probe<true> {
    static void STOP_ANSWER_WAIT_MS() = delete;
};
static_assert(!valid<NoStopAnswerWait>, "waiting from the send without STOP_ANSWER_WAIT_MS must fail the contract");

// The dependencies between hooks:
// Waiting from the send needs the presses reported
static_assert(!valid<Probe<true, false>>, "waiting from the send without REPORTS_PRESS_SENT must fail the contract");

} // namespace esphome::ratgdo::contract_checks
