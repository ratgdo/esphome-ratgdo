// Compile-time checks that DoorProtocolContract (door_protocol.h) rejects what it is meant to: each
// probe below breaks one requirement of an otherwise valid protocol, so a contract weakened by an
// edit fails this file's build in every door_control variant. A hook added to the contract is added to
// Probe, with a check for each way of getting it wrong.
// Nothing here is called at run time.

#include "door_protocol.h"

#include <cstdint>
#include <type_traits>

namespace esphome::ratgdo::contract_checks {

// The host the hooks are given; the probes' hooks do not look inside it
struct ProbeDoor {};

template<typename T> constexpr bool valid = DoorProtocolContract<T, ProbeDoor>;

// A valid protocol for this build: every hook and flag. Each check below derives from it and declares
// one member again, which hides the valid one
struct Probe {
  void door_press_skipped() {}
  static constexpr bool BLOCKS_DOOR_COMMANDS = false;
  static bool door_command_blocked(auto &) { return false; }
  DoorAction cancel_queued_door_commands() { return DoorAction::UNKNOWN; }
  static constexpr bool closes_without_sensors() { return false; }
  static bool press_unanswered(auto &) { return false; }
  static DoorState door_state_ahead(auto &) { return DoorState::UNKNOWN; }
  static DoorState door_state_received(auto &, DoorState, bool) { return DoorState::UNKNOWN; }
  static void door_state_changing(auto &, DoorState, uint32_t) {}
  static void restored_at_boot(auto &, bool) {}
  static void encoder_end_inferred(auto &, DoorState) {}
  static bool multi_press(auto &, DoorAction, DoorAction) { return false; }
  static bool move_press_reverses(auto &, float, float) { return false; }
  static bool stop_press_reversed(auto &, DoorState, DoorPending) { return false; }
  static bool own_stop_ruled_out(auto &) { return false; }
  static bool repeats_unanswered(auto &) { return false; }
  static void plain_close_asked(auto &) {}
  static bool close_warns(auto &) { return false; }
  static bool stop_starts_door(auto &) { return false; }
  static bool turn_after_unanswered_stop(auto &, DoorPending) { return false; }
  static void direction_intended(auto &, int8_t) {}
  static void correction_dir_set(auto &, DoorPending) {}
  static bool drops_delayed_close(auto &) { return false; }
  static void encoder_step(auto &, int16_t) {}
  static void toggle_pending(auto &) {}
  static bool correction_goes_way(auto &, DoorPending, DoorAction) { return false; }
  static void correction_called_off(auto &) {}
  static void correct_direction(auto &) {}
  static bool beam_break(uint32_t, uint32_t, uint32_t, bool) { return false; }
  static ObstructionState pin_obstruction_state(auto &, bool) { return ObstructionState::UNKNOWN; }
  static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
  static constexpr bool STOP_WAIT_FROM_SEND = false;
  static constexpr bool ENCODER_IS_ONLY_DOOR_SOURCE = false;
  static constexpr bool CORRECTS_DIRECTION = false;
  static constexpr bool REPORTS_STOPS = true;
  static constexpr uint32_t STOP_ANSWER_WAIT_MS = 3000;
  static constexpr uint32_t REPORT_WAIT_MS = 500;
};

// A protocol valid but for the members given, which must fail the contract; why is the rule it breaks
#define REJECTS(name, why, ...) \
  struct name : Probe { \
    __VA_ARGS__ \
  }; \
  static_assert(!valid<name>, why)
// The same with a hook or a flag left out: no default stands in for it
#define REJECTS_MISSING(member) \
  REJECTS(Missing_##member, "a missing " #member " must fail the contract", static void member() = delete;)
// The same with a flag that converts to the valid one's value as a constant, but is not a bool
#define REJECTS_NOT_BOOL(flag) \
  REJECTS(NotBool_##flag, #flag " must be a bool", static constexpr std::bool_constant<Probe::flag> flag{};)
// The same with a flag that is a const bool, but whose value if constexpr cannot read
#define REJECTS_NOT_CONSTANT(flag) \
  REJECTS(NotConstant_##flag, #flag " must be a constant expression", static const bool flag;)
// Each way to get a flag wrong
#define REJECTS_BAD_FLAG(flag) \
  REJECTS_MISSING(flag); \
  REJECTS_NOT_BOOL(flag); \
  REJECTS_NOT_CONSTANT(flag)

// The positive control: the baseline passes, so each check below fails for its own reason
static_assert(valid<Probe>, "a protocol with every hook and flag satisfies the contract");
// A hook function left out
REJECTS_MISSING(door_press_skipped);
REJECTS_MISSING(door_command_blocked);
REJECTS_MISSING(closes_without_sensors);
REJECTS_MISSING(press_unanswered);
REJECTS_MISSING(door_state_ahead);
REJECTS_MISSING(door_state_received);
REJECTS_MISSING(door_state_changing);
REJECTS_MISSING(restored_at_boot);
REJECTS_MISSING(cancel_queued_door_commands);
REJECTS_MISSING(encoder_end_inferred);
REJECTS_MISSING(multi_press);
REJECTS_MISSING(move_press_reverses);
REJECTS_MISSING(stop_press_reversed);
REJECTS_MISSING(own_stop_ruled_out);
REJECTS_MISSING(repeats_unanswered);
REJECTS_MISSING(plain_close_asked);
REJECTS_MISSING(close_warns);
REJECTS_MISSING(stop_starts_door);
REJECTS_MISSING(turn_after_unanswered_stop);
REJECTS_MISSING(direction_intended);
REJECTS_MISSING(correction_dir_set);
REJECTS_MISSING(drops_delayed_close);
REJECTS_MISSING(encoder_step);
REJECTS_MISSING(toggle_pending);
REJECTS_MISSING(correction_goes_way);
REJECTS_MISSING(correction_called_off);
REJECTS_MISSING(correct_direction);
REJECTS_MISSING(beam_break);
REJECTS_MISSING(pin_obstruction_state);

// A hook function with the wrong result
REJECTS(
    CommandBlockedNotBool, "door_command_blocked() must return bool",
    static int door_command_blocked(auto &) { return 0; });
REJECTS(PressSkippedNotVoid, "door_press_skipped() must return void", bool door_press_skipped() { return false; });
REJECTS(
    ClosesWithoutSensorsNotBool, "closes_without_sensors() must return bool",
    static constexpr int closes_without_sensors() { return 0; });
REJECTS(UnansweredNotBool, "press_unanswered() must return bool", static int press_unanswered(auto &) { return 0; });
REJECTS(
    StateAheadNotState, "door_state_ahead() must return a DoorState",
    static int door_state_ahead(auto &) { return 0; });
REJECTS(ReceivedNotState, "door_state_received() must return the DoorState to show",
        static void door_state_received(auto &, DoorState, bool){});
REJECTS(
    StateChangingWrongResult, "door_state_changing() must return void",
    static bool door_state_changing(auto &, DoorState, uint32_t) { return false; });
REJECTS(
    RestoredAtBootWrongResult, "restored_at_boot() must return void",
    static bool restored_at_boot(auto &, bool) { return false; });
REJECTS(
    CancelQueuedWrongResult, "cancel_queued_door_commands() must return the DoorAction called off",
    bool cancel_queued_door_commands() { return false; });
REJECTS(
    InferredNotVoid, "encoder_end_inferred() must return void",
    static bool encoder_end_inferred(auto &, DoorState) { return false; });
REJECTS(
    MultiPressNotBool, "multi_press() must return bool",
    static int multi_press(auto &, DoorAction, DoorAction) { return 0; });
REJECTS(
    MovePressNotBool, "move_press_reverses() must return bool",
    static int move_press_reverses(auto &, float, float) { return 0; });
REJECTS(
    StopPressNotBool, "stop_press_reversed() must return bool",
    static int stop_press_reversed(auto &, DoorState, DoorPending) { return 0; });
REJECTS(OwnStopNotBool, "own_stop_ruled_out() must return bool", static int own_stop_ruled_out(auto &) { return 0; });
REJECTS(RepeatsNotBool, "repeats_unanswered() must return bool", static int repeats_unanswered(auto &) { return 0; });
REJECTS(
    PlainCloseWrongResult, "plain_close_asked() must return void",
    static bool plain_close_asked(auto &) { return false; });
REJECTS(CloseWarnsNotBool, "close_warns() must return bool", static int close_warns(auto &) { return 0; });
REJECTS(StopStartsNotBool, "stop_starts_door() must return bool", static int stop_starts_door(auto &) { return 0; });
REJECTS(
    TurnAfterStopNotBool, "turn_after_unanswered_stop() must return bool",
    static int turn_after_unanswered_stop(auto &, DoorPending) { return 0; });
REJECTS(
    TogglePendingWrongResult, "toggle_pending() must return void",
    static bool toggle_pending(auto &) { return false; });
REJECTS(
    DirectionIntendedWrongResult, "direction_intended() must return void",
    static bool direction_intended(auto &, int8_t) { return false; });
REJECTS(
    CorrectionDirSetWrongResult, "correction_dir_set() must return void",
    static bool correction_dir_set(auto &, DoorPending) { return false; });
REJECTS(
    DropsDelayedCloseNotBool, "drops_delayed_close() must return bool",
    static int drops_delayed_close(auto &) { return 0; });
REJECTS(
    EncoderStepWrongResult, "encoder_step() must return void",
    static bool encoder_step(auto &, int16_t) { return false; });
REJECTS(
    CorrectionGoesWayWrongResult, "correction_goes_way() must return bool",
    static int correction_goes_way(auto &, DoorPending, DoorAction) { return 0; });
REJECTS(
    CorrectionCalledOffWrongResult, "correction_called_off() must return void",
    static bool correction_called_off(auto &) { return false; });
REJECTS(
    CorrectDirectionWrongResult, "correct_direction() must return void",
    static bool correct_direction(auto &) { return false; });
REJECTS(
    BeamBreakWrongResult, "beam_break() must return bool",
    static int beam_break(uint32_t, uint32_t, uint32_t, bool) { return 0; });
REJECTS(
    PinObstructionStateWrongResult, "pin_obstruction_state() must return ObstructionState",
    static int pin_obstruction_state(auto &, bool) { return 0; });

// A hook without the arguments DoorControl gives it
REJECTS(
    CommandBlockedWrongArgs, "door_command_blocked() must take (Door&)",
    static bool door_command_blocked(auto &, DoorAction) { return false; });
REJECTS(
    StateReceivedNoSource, "door_state_received() must take whether the state came from the opener",
    static DoorState door_state_received(auto &, DoorState) { return DoorState::UNKNOWN; });
REJECTS(
    MultiPressNoPress, "multi_press() must take the press as well as the command",
    static bool multi_press(auto &, DoorAction) { return false; });
REJECTS(
    StopPressNoNext, "stop_press_reversed() must take what waits behind the STOP",
    static bool stop_press_reversed(auto &, DoorState) { return false; });
REJECTS(
    OwnStopExtraArg, "own_stop_ruled_out() must take only the door",
    static bool own_stop_ruled_out(auto &, DoorPending) { return false; });
REJECTS(
    RepeatsExtraArg, "repeats_unanswered() must take only the door",
    static bool repeats_unanswered(auto &, DoorPending) { return false; });
REJECTS(PlainCloseExtraArg, "plain_close_asked() must take only the door",
        static void plain_close_asked(auto &, DoorPending){});
REJECTS(
    CloseWarnsExtraArg, "close_warns() must take only the door",
    static bool close_warns(auto &, DoorPending) { return false; });
REJECTS(
    StopStartsExtraArg, "stop_starts_door() must take only the door",
    static bool stop_starts_door(auto &, DoorPending) { return false; });
REJECTS(
    TurnAfterStopNoNext, "turn_after_unanswered_stop() must take what waits behind the STOP",
    static bool turn_after_unanswered_stop(auto &) { return false; });
REJECTS(
    MovePressNoPosition, "move_press_reverses() must take the position as well as the delta",
    static bool move_press_reverses(auto &, float) { return false; });
REJECTS(TogglePendingWrongArgs, "toggle_pending() must take (Door&)", static void toggle_pending(auto &, DoorState){});
REJECTS(
    StateReceivedStateMutableRef, "door_state_received() must take the state by value or const reference",
    static DoorState door_state_received(auto &, DoorState &, bool) { return DoorState::UNKNOWN; });
REJECTS(
    StateReceivedFromOpenerMutableRef, "door_state_received() must take from_opener by value or const reference",
    static DoorState door_state_received(auto &, DoorState, bool &) { return DoorState::UNKNOWN; });
REJECTS(StateChangingWrongArgs, "door_state_changing() must take (Door&, DoorState, uint32_t)",
        static void door_state_changing(auto &, DoorState){});
REJECTS(StateChangingStateMutableRef, "door_state_changing() must take the state by value or const reference",
        static void door_state_changing(auto &, DoorState &, uint32_t){});
REJECTS(StateChangingNowMutableRef, "door_state_changing() must take now by value or const reference",
        static void door_state_changing(auto &, DoorState, uint32_t &){});
REJECTS(RestoredAtBootWrongArgs, "restored_at_boot() must take (Door&, bool)", static void restored_at_boot(auto &){});
REJECTS(
    ClosesWithoutSensorsExtraArg, "closes_without_sensors() must take nothing",
    static constexpr bool closes_without_sensors(DoorAction) { return false; });
REJECTS(
    CancelQueuedExtraArg, "cancel_queued_door_commands() must take nothing",
    DoorAction cancel_queued_door_commands(DoorAction) { return DoorAction::UNKNOWN; });
REJECTS(RestoredAtBootMutableRef, "restored_at_boot() must take maybe_closed by value or const reference",
        static void restored_at_boot(auto &, bool &){});
REJECTS(EndInferredMutableRef, "encoder_end_inferred() must take the state by value or const reference",
        static void encoder_end_inferred(auto &, DoorState &){});
REJECTS(
    MultiPressMutableRef, "multi_press() must take the command by value or const reference",
    static bool multi_press(auto &, DoorAction &, DoorAction) { return false; });
REJECTS(
    MultiPressPressMutableRef, "multi_press() must take the press by value or const reference",
    static bool multi_press(auto &, DoorAction, DoorAction &) { return false; });
REJECTS(
    MovePressReversesMutableRef, "move_press_reverses() must take delta by value or const reference",
    static bool move_press_reverses(auto &, float &, float) { return false; });
REJECTS(
    MovePressReversesPositionMutableRef, "move_press_reverses() must take the position by value or const reference",
    static bool move_press_reverses(auto &, float, float &) { return false; });
REJECTS(
    StopPressReversedBeforeMutableRef, "stop_press_reversed() must take the state before by value or const reference",
    static bool stop_press_reversed(auto &, DoorState &, DoorPending) { return false; });
REJECTS(
    StopPressReversedMutableRef, "stop_press_reversed() must take the pending action by value or const reference",
    static bool stop_press_reversed(auto &, DoorState, DoorPending &) { return false; });
REJECTS(
    TurnAfterStopMutableRef, "turn_after_unanswered_stop() must take the pending action by value or const reference",
    static bool turn_after_unanswered_stop(auto &, DoorPending &) { return false; });
REJECTS(DirectionIntendedWrongArgs, "direction_intended() must take (Door&, int8_t)",
        static void direction_intended(auto &){});
REJECTS(DirectionIntendedMutableRef, "direction_intended() must take the direction by value or const reference",
        static void direction_intended(auto &, int8_t &){});
REJECTS(CorrectionDirSetWrongArgs, "correction_dir_set() must take (Door&, DoorPending)",
        static void correction_dir_set(auto &){});
REJECTS(CorrectionDirSetMutableRef, "correction_dir_set() must take its DoorPending by value or const reference",
        static void correction_dir_set(auto &, DoorPending &){});
REJECTS(
    DropsDelayedCloseExtraArg, "drops_delayed_close() must take only the door",
    static bool drops_delayed_close(auto &, DoorState) { return false; });
REJECTS(EncoderStepWrongArgs, "encoder_step() must take (Door&, int16_t)", static void encoder_step(auto &){});
REJECTS(EncoderStepMutableRef, "encoder_step() must take the steps by value or const reference",
        static void encoder_step(auto &, int16_t &){});
REJECTS(
    CorrectionGoesWayWrongArgs, "correction_goes_way() must take (Door&, DoorPending, DoorAction)",
    static bool correction_goes_way(auto &, DoorPending) { return false; });
REJECTS(
    CorrectionGoesWay1MutableRef, "correction_goes_way() must take its DoorPending by value or const reference",
    static bool correction_goes_way(auto &, DoorPending &, DoorAction) { return false; });
REJECTS(
    CorrectionGoesWay2MutableRef, "correction_goes_way() must take its DoorAction by value or const reference",
    static bool correction_goes_way(auto &, DoorPending, DoorAction &) { return false; });
REJECTS(CorrectionCalledOffWrongArgs, "correction_called_off() must take (Door&)",
        static void correction_called_off(auto &, DoorState){});
REJECTS(CorrectDirectionWrongArgs, "correct_direction() must take (Door&)",
        static void correct_direction(auto &, DoorState){});
REJECTS(
    BeamBreakWrongArgs, "beam_break() must take (uint32_t, uint32_t, uint32_t, bool)",
    static bool beam_break(uint32_t, bool) { return false; });
REJECTS(
    BeamBreakPulsesMutableRef, "beam_break() must take the pulses by value or const reference",
    static bool beam_break(uint32_t &, uint32_t, uint32_t, bool) { return false; });
REJECTS(
    BeamBreakElapsedMutableRef, "beam_break() must take the elapsed time by value or const reference",
    static bool beam_break(uint32_t, uint32_t &, uint32_t, bool) { return false; });
REJECTS(
    BeamBreakGapMutableRef, "beam_break() must take the gap by value or const reference",
    static bool beam_break(uint32_t, uint32_t, uint32_t &, bool) { return false; });
REJECTS(
    BeamBreakAwakeMutableRef, "beam_break() must take awake by value or const reference",
    static bool beam_break(uint32_t, uint32_t, uint32_t, bool &) { return false; });
REJECTS(
    PinObstructionStateWrongArgs, "pin_obstruction_state() must take (Door&, bool)",
    static ObstructionState pin_obstruction_state(auto &) { return ObstructionState::UNKNOWN; });
REJECTS(
    PinObstructionStateMutableRef, "pin_obstruction_state() must take its bool by value or const reference",
    static ObstructionState pin_obstruction_state(auto &, bool &) { return ObstructionState::UNKNOWN; });

// A hook DoorControl calls on the class that needs an object: it must be static
REJECTS(
    CommandBlockedNotStatic, "door_command_blocked() must be static",
    bool door_command_blocked(auto &) { return false; });
REJECTS(UnansweredNotStatic, "press_unanswered() must be static", bool press_unanswered(auto &) { return false; });
REJECTS(
    StateAheadNotStatic, "door_state_ahead() must be static",
    DoorState door_state_ahead(auto &) { return DoorState::UNKNOWN; });
REJECTS(
    ReceivedNotStatic, "door_state_received() must be static",
    DoorState door_state_received(auto &, DoorState, bool) { return DoorState::UNKNOWN; });
REJECTS(StateChangingNotStatic, "door_state_changing() must be static",
        void door_state_changing(auto &, DoorState, uint32_t){});
REJECTS(RestoredAtBootNotStatic, "restored_at_boot() must be static", void restored_at_boot(auto &, bool){});
REJECTS(InferredNotStatic, "encoder_end_inferred() must be static", void encoder_end_inferred(auto &, DoorState){});
REJECTS(
    MultiPressNotStatic, "multi_press() must be static",
    bool multi_press(auto &, DoorAction, DoorAction) { return false; });
REJECTS(
    MovePressNotStatic, "move_press_reverses() must be static",
    bool move_press_reverses(auto &, float, float) { return false; });
REJECTS(
    StopPressNotStatic, "stop_press_reversed() must be static",
    bool stop_press_reversed(auto &, DoorState, DoorPending) { return false; });
REJECTS(OwnStopNotStatic, "own_stop_ruled_out() must be static", bool own_stop_ruled_out(auto &) { return false; });
REJECTS(RepeatsNotStatic, "repeats_unanswered() must be static", bool repeats_unanswered(auto &) { return false; });
REJECTS(PlainCloseNotStatic, "plain_close_asked() must be static", void plain_close_asked(auto &){});
REJECTS(CloseWarnsNotStatic, "close_warns() must be static", bool close_warns(auto &) { return false; });
REJECTS(StopStartsNotStatic, "stop_starts_door() must be static", bool stop_starts_door(auto &) { return false; });
REJECTS(
    TurnAfterStopNotStatic, "turn_after_unanswered_stop() must be static",
    bool turn_after_unanswered_stop(auto &, DoorPending) { return false; });
REJECTS(TogglePendingNotStatic, "toggle_pending() must be static", void toggle_pending(auto &){});
REJECTS(DirectionIntendedNotStatic, "direction_intended() must be static", void direction_intended(auto &, int8_t){});
REJECTS(CorrectionDirSetNotStatic, "correction_dir_set() must be static",
        void correction_dir_set(auto &, DoorPending){});
REJECTS(
    DropsDelayedCloseNotStatic, "drops_delayed_close() must be static",
    bool drops_delayed_close(auto &) { return false; });
REJECTS(EncoderStepNotStatic, "encoder_step() must be static", void encoder_step(auto &, int16_t){});
REJECTS(
    CorrectionGoesWayNotStatic, "correction_goes_way() must be static",
    bool correction_goes_way(auto &, DoorPending, DoorAction) { return false; });
REJECTS(CorrectionCalledOffNotStatic, "correction_called_off() must be static", void correction_called_off(auto &){});
REJECTS(CorrectDirectionNotStatic, "correct_direction() must be static", void correct_direction(auto &){});
REJECTS(
    PinObstructionStateNotStatic, "pin_obstruction_state() must be static",
    ObstructionState pin_obstruction_state(auto &, bool) { return ObstructionState::UNKNOWN; });

REJECTS_BAD_FLAG(CLOSE_FALLBACK_AS_SENT);
REJECTS_BAD_FLAG(STOP_WAIT_FROM_SEND);
REJECTS_BAD_FLAG(ENCODER_IS_ONLY_DOOR_SOURCE);
REJECTS_BAD_FLAG(CORRECTS_DIRECTION);
REJECTS_BAD_FLAG(REPORTS_STOPS);
REJECTS_BAD_FLAG(BLOCKS_DOOR_COMMANDS);

// How long the wait behind a STOP runs
REJECTS_MISSING(STOP_ANSWER_WAIT_MS);
REJECTS(StopAnswerWaitNotUint32, "STOP_ANSWER_WAIT_MS must be a uint32_t",
        static constexpr float STOP_ANSWER_WAIT_MS = 3000;);
REJECTS(StopAnswerWaitNotConstant, "STOP_ANSWER_WAIT_MS must be a constant expression",
        static const uint32_t STOP_ANSWER_WAIT_MS;);

// How long the encoder may see motion before the opener reports it
REJECTS_MISSING(REPORT_WAIT_MS);
REJECTS(ReportWaitNotUint32, "REPORT_WAIT_MS must be a uint32_t", static constexpr float REPORT_WAIT_MS = 500;);
REJECTS(ReportWaitNotConstant, "REPORT_WAIT_MS must be a constant expression", static const uint32_t REPORT_WAIT_MS;);

}  // namespace esphome::ratgdo::contract_checks
