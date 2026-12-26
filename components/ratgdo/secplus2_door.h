#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "door_encoder.h"
#include "esphome/core/helpers.h"
#include "paired_devices.h"
#include "ratgdo_state.h"
#include "secplus2_command_queue.h"
#include "secplus2_encoder.h"
#include "secplus_door.h"
#include "short_time.h"

#include <cstdint>

namespace esphome::ratgdo::secplus2 {

// Whether the door was seen leaving CLOSED. An opener stopped
// at the closed limit before its motor started reports STOPPED there, and opens on a CLOSE in that state
enum class ClosedMark : uint8_t {
  LEFT,                  // seen leaving CLOSED, or not known to be there
  CLOSED_REPORTED,       // the opener reported CLOSED (or the cover restored 0), not left since
  STOPPED_SHOWN_CLOSED,  // as CLOSED_REPORTED, and the CLOSED shown is the opener's STOPPED
};

// Secplus2's commands, sending, sync and what the opener's packets say, split out for the host tests (CRTP; Secplus2
// on the device; definitions in secplus2_door_impl.h). Commands go out of a CommandQueue one packet
// per loop() pass, TX_MIN_GAP_MS apart; a press's release is always next, with the press's code.
// The Host's hooks: packet_due_(cmd) (false drops a queued packet about to go out), packet_sent_(cmd),
// queue_flushed_() and other_packet_received_(cmd) (one handle_command_() does not know).
template<typename Host> class Secplus2Door : public SecplusSharedHooks {
  using Encoder = Secplus2Encoder<ENCODER_FITTED>;

 public:
  // A Close is queued as CLOSE: door_press_due() picks its TOGGLE fallback as it goes out
  void door_action(DoorAction action);
  // The nibble names the state: 1 on or locked, 0 off or unlocked
  void set_light(bool on) { this->queue_command_(Command(CommandType::LIGHT, on)); }
  void set_lock(bool locked) { this->queue_command_(Command(CommandType::LOCK, locked)); }
  // The press still in the queue
  DoorAction cancel_queued_door_commands();

  // DoorControl hooks. DoorProtocolContract (door_protocol.h) says what each one asks; the comments
  // here say why this protocol's answer differs
  // Nothing is left under way to drop
  void door_press_skipped() {}
  // Some openers ignore a CLOSE then
  static constexpr bool closes_without_sensors() { return false; }
  // A Close can wait in the queue while the door moves: door_press_due() picks the fallback as it
  // goes out
  static constexpr bool CLOSE_FALLBACK_AS_SENT = true;
  // How long a press counts as unanswered (press_unanswered(), secplus_door.h): a press and a STOP
  // behind it take up to 2.2 s
  static constexpr uint32_t PRESS_ANSWER_WAIT_MS = 2500;
  // The opener reports a move by itself, about when it starts
  static constexpr uint32_t REPORT_WAIT_MS = 500;
  // Past the STOP's answer window
  static constexpr uint32_t STOP_ANSWER_WAIT_MS = PRESS_ANSWER_WAIT_MS + 500;
  // The unanswered press's direction, else the state shown. Each press sent, STOP included, is matched
  // to the report that answers it (DoorPressSent). This hook and those below without a body are defined
  // in secplus2_press_impl.h, compiled with DoorControl's by door_control.cpp
  template<typename Door> static inline DoorState ESPHOME_ALWAYS_INLINE door_state_ahead(Door &door);
  // An opener stopped at the closed limit before its motor started answers STOPPED there until the
  // next press, shown as CLOSED while the door was not seen leaving it (closed_mark). Any state calls
  // off a read_status_in_(), unless the last press is still unanswered
  template<typename Door>
  static inline DoorState ESPHOME_ALWAYS_INLINE door_state_received(Door &door, DoorState door_state, bool from_opener);
  // Also asks for the status when the report of a move's end is due and has not come: a move from the
  // wall or a remote has no press of ratgdo's to arm that read (#699), and a STOPPED calls it off.
  // At CLOSED it asks for the opener's count of openings, which may be a new one
  template<typename Door>
  static inline void ESPHOME_ALWAYS_INLINE door_state_changing(Door &door, DoorState state, uint32_t now);
  // A door that may be at the closed end is taken as not seen leaving CLOSED: an opener stopped at
  // the limit before the restart answers STOPPED there
  template<typename Door> static void restored_at_boot(Door &door, bool maybe_closed) {
    door.protocol_.door_flags_.closed_mark =
        maybe_closed && Encoder::closed_end_known(door) ? ClosedMark::CLOSED_REPORTED : ClosedMark::LEFT;
  }
  // An encoder count off the closed end shows that the door left CLOSED
  template<typename Door> static inline void ESPHOME_ALWAYS_INLINE encoder_step(Door &door, int16_t steps);
  // Some openers ignore a STOP while closing (#58): an Open that waited goes out all the same, and
  // door_press_due() picks its TOGGLE
  template<typename Door> static bool turn_after_unanswered_stop(Door &door, DoorPending next);
  // The opener takes the STOP of a door on its way up, then may refuse to close: it would stay partway
  template<typename Door> static bool own_stop_ruled_out(Door &door);
  // The status is read CONFIRM_STATE_MS later, unless a report comes first
  template<typename Door> static void encoder_end_inferred(Door &door, DoorState state);
  // Long enough for the opener's answer to a query, or its own report, to land first: a slow opener
  // starts its motor 2.1 s after an OPEN
  static constexpr uint32_t CONFIRM_STATE_MS = 3000;
  // After a STOP for a closing door: well past the opener's usual answer (1.1 s), and early enough for
  // the query's answer to come before the wait behind the STOP ends (STOP_ANSWER_WAIT_MS)
  static constexpr uint32_t CONFIRM_STOP_MS = 1700;
  // The encoder direction the opener's reports teach (door_state_changing(), secplus_encoder.h):
  // saved with the calibration once learned or changed (flipped), so the next boot knows
  // which end is closed; definitions in secplus2_press_impl.h
  template<typename Door> static inline void ESPHOME_ALWAYS_INLINE encoder_direction_learned(Door &door, bool flipped);
  // The hooks Security+ 1.0 and 2.0 answer alike: SecplusSharedHooks (secplus_door.h)
  // The pin counts alone once detected: shown as it is, and none ages out
  template<typename Door> static void obstruction_checked(Door &, uint32_t) {}
  template<typename Door> static ObstructionState pin_obstruction_state(Door &, bool obstructed) {
    return obstructed ? ObstructionState::OBSTRUCTED : ObstructionState::CLEAR;
  }

  // Between any two packets, as the ratgdo firmware spaces its sends; the opener misses closer ones
  static constexpr uint32_t TX_MIN_GAP_MS = 150;
  // A line busy this long means the opener is gone: warn, as main does, and drop what is queued
  static constexpr uint16_t LINE_BUSY_WARN_MS = 10000;
  // A sync query unanswered this long counts as unanswered: the opener answers in about 1.1 s
  static constexpr uint16_t SYNC_ANSWER_WAIT_MS = 1500;
  // How long the opener has to report Charging or no battery before it shows, see battery_received_():
  // longer than a top-up of a full battery (about 70 s at most), far shorter than a charge (23 min and more)
  static constexpr uint32_t BATTERY_SETTLED_MS = 120000;
  // Byte1 of a STATUS: the opener runs on its battery, see check_battery_()
  static constexpr uint8_t STATUS_ON_BATTERY = 0x10;
  // Also byte1: the beam is clear, see beam_received_()
  static constexpr uint8_t STATUS_BEAM_CLEAR = 0x40;
  // Byte2 of a STATUS
  static constexpr uint8_t STATUS_LOCKED = 0x01;
  static constexpr uint8_t STATUS_LIGHT_ON = 0x02;
  static constexpr uint8_t STATUS_LEARNING = 0x20;
  // How long after a STATUS the opener's own battery report may take: 0.3 s seen
  static constexpr uint32_t BATTERY_REPORT_LAG_MS = 1000;
  // Byte2 of an OBST_1, see beam_received_()
  static constexpr uint8_t BEAM_CLEAR = 0x00;
  // 0x08 as it breaks; 0x01 once it has stayed broken for about 4 s, with 0x08 if it breaks again then
  static constexpr uint8_t BEAM_BROKEN = 0x08 | 0x01;
  // How long after the beam broke a STATUS packet may still say clear: more than twice the 4.4 s measured
  static constexpr uint32_t BEAM_STATUS_LAG_MS = 10000;
  // Codes that can go out between two flash saves of the counter (flash_write_interval 1min)
  static constexpr uint8_t MAX_CODES_WITHOUT_FLASH_WRITE = 60;

  // Secplus2::sync() calls this before its first sync_pass_()
  void sync_started() {
    this->door_flags_.sync_probe_unanswered = this->door_flags_.sync_settled = false;
    this->sync_retries_ = 0;
  }
  // A reply to a sync query: the opener accepts the code, so no jump for the rest of the sync
  void sync_reply_received() {
    this->door_flags_.sync_settled |= this->door_flags_.sync_probe_unanswered;
    this->door_flags_.sync_probe_unanswered = false;
  }

  void query_status();
  void query_openings();
  void query_battery() { this->queue_command_(Command(CommandType::GET_BATTERY, BATTERY_NIBBLE)); }
  // ALL asks for the total and for every kind
  void query_paired_devices(PairedDevice kind);
  void clear_paired_devices(PairedDevice kind);
  // Sent as the wall control's learn button sends them; the status shows whether learn is on
  void set_learn(bool on);

 protected:
  // The door press about to go out: a Close becomes its TOGGLE fallback without obstruction
  // sensors, or UNKNOWN (dropped) where it would open or stop the door. An Open becomes a TOGGLE
  // for a door still closing after a STOP: some openers that ignore the STOP ignore an OPEN too
  // (#58). One that did stop, its report late or lost, opens on the TOGGLE as well, as it closed last
  template<typename Door> static DoorAction door_press_due(Door &door, DoorAction action);
  // A door press transmitted, as door_press_due() gave it: recorded until a report answers it
  template<typename Door> static void door_press_sent(Door &door, DoorAction action, uint32_t now);
  // Reads the status END_REPORT_WAIT_S after the door should have reached `end` (after_s from now), unless
  // it shows it by then: the report may be lost
  template<typename Door> static void read_status_unless_at(Door &door, DoorState end, float after_s);
  static constexpr int END_REPORT_WAIT_S = 2;
  // after_s for an Open at OPEN or a Close at CLOSED (#298: answered CLOSING only)
  static constexpr float AT_END_STATUS_READ_S = 2;
  // The mark for a state the opener reported, and the state to show for it
  template<typename Door>
  static inline DoorState ESPHOME_ALWAYS_INLINE closed_mark_shown(Door &door, DoorState reported);
  // Where a press sends a door headed `from`; UNKNOWN for a Toggle that can go either way. Few
  // callers, inlined into them: a function costs more flash
  static inline DoorState ESPHOME_ALWAYS_INLINE press_direction(DoorAction action, DoorState from);

  // A packet from the opener, or from a wall control or remote it passes on
  void handle_command_(const Command &cmd);
  // The door, light, lock, obstruction and learn states in a STATUS packet
  void status_received_(const Command &cmd);
  // Byte2 of an OBST_1 packet, which the opener sends as the beam breaks and as it clears. Some
  // openers send 0 both times, so it counts only once it said broken. From then on it decides the
  // obstruction state, as the bit in a STATUS packet (byte1 bit 6):
  // - follows the beam about 4 s late, and never shows a short break
  // - reads obstructed with nothing in the way after the opener restarts, until the door has closed
  //   once, and while the door moves on the backup battery
  // Of that bit only a clear still counts then, and not for BEAM_STATUS_LAG_MS after a break. A break
  // that has not cleared by then is asked about: the clear is sent once and may be lost
  void beam_received_(uint8_t value);
  // A MOTOR_ON, which not every opener sends. At a door that reads at rest the report of a move may be
  // lost, one from the wall too: the status is read, unless the last press is unanswered: it has its own read
  void motor_on_received_();
  // Reads the status delay_ms from now, in case a report is lost; replaces the one set before
  void read_status_in_(uint32_t delay_ms);
  // An OPENINGS or PAIRED_DEVICES reply, which a sync waits for
  void count_received_(const Command &cmd);
  // A BATTERY_STATUS packet's state byte. The opener sends one by itself when the state changes: On
  // battery and Low battery show at once in a power cut. Full does not mean that the battery still
  // works: one too worn out to open the door read Full until the power was cut, then Low battery.
  // Two states show only once they have lasted BATTERY_SETTLED_MS, and what showed before stays until
  // then (Unknown after a restart). Charging does not wait while On battery or Low battery shows:
  // - Charging: some openers report it while they top up a full battery, seen for 14 to 21 s about
  //   every 10 minutes on one and for about 70 s every 30 minutes on another. It is no proof of a power cut: some
  //   openers also charge for 20 to 45 minutes once or twice a day without one, which looks the same
  // - No battery: an opener with one reports it too for about 5 s after a restart
  // Battery connected is also sent by an opener with a dead battery, for a few minutes before it goes
  // back to No battery
  void battery_received_(uint8_t value);
  static constexpr bool on_battery(BatteryState state) {
    return state == BatteryState::ON_BATTERY || state == BatteryState::LOW_BATTERY;
  }
  // The opener reports a power cut and its end once, and that packet can be lost: then On battery would
  // show until its next report, hours later. A STATUS that disagrees with the last report about the
  // power gets the battery asked for, once the opener had time to report it by itself
  inline void ESPHOME_ALWAYS_INLINE check_battery_(uint8_t status_byte1);

  // The only way a command goes out
  void queue_command_(const Command &cmd);

  // Queues a query for every value still unknown; false once all are known, and then asks for the
  // battery state once: an opener without a battery may never answer, so no sync waits for it
  bool sync_pass_();
  // True if the count is known; otherwise queries it
  bool sync_paired_(uint8_t count, PairedDevice kind);
  // Asks for one count, ALL being the total
  void query_paired_(PairedDevice kind);

  // A sync query: its answer shows the opener takes our code, so one left unanswered moves the
  // code on (sync_pass_). Not every query: one an opener may not support would jump it falsely
  static bool is_sync_probe(const Command &cmd) {
    switch (cmd.type()) {
      case CommandType::GET_STATUS:
      case CommandType::GET_OPENINGS:
      case CommandType::GET_PAIRED_DEVICES:
        return true;
      default:
        return false;
    }
  }
  // Sends the next packet once the gap has passed; false when it sent one or found the line busy
  bool transmit_queued_(uint32_t now);
  // loop()'s send: a buffered packet is read first (a press's release goes ahead of it), and the
  // wait counts toward the stuck-line flush. True if the pass may read
  bool send_pass_(uint32_t now, bool rx) {
    if (!this->has_queued_packet_()) {
      return true;
    }
    if (rx && !this->door_flags_.release_pending) {
      this->line_busy_(now);
      return true;
    }
    return this->transmit_queued_(now);
  }

  bool has_queued_packet_() const { return !this->queue_.empty() || this->door_flags_.release_pending; }
  bool door_command_in_flight_() const { return this->queue_.has_door() || this->door_flags_.release_pending; }
  // A door command waits: DoorControl's, one queued, or a press's release
  bool door_busy_() { return this->parent_()->door_command_pending() || this->door_command_in_flight_(); }
  // DoorControl's hook for a door command the queue removed (what CommandQueue returns)
  void apply_(DoorAction removed);
  void clear_line_busy_if_idle_() {
    if (!this->has_queued_packet_()) {
      this->door_flags_.line_busy = false;
    }
  }
  void drop_queued_(CommandType type) {
    this->queue_.remove(type);
    this->clear_line_busy_if_idle_();
  }
  bool fits_(size_t packets);
  static constexpr size_t LEARN_PACKETS = 3;       // two LEARN and the status
  static constexpr size_t CLEAR_ALL_PACKETS = 10;  // four clears, the status and five counts
  static constexpr size_t CLEAR_ONE_PACKETS = 3;   // one clear, the status and its count

  Host *host_() { return static_cast<Host *>(this); }
  // The RATGDOComponent the protocol reports to (RATGDOComponent itself in the tests' harness)
  auto *parent_() { return this->host_()->ratgdo_; }

  void line_busy_(uint32_t now);

  // Whether the next queued packet is still wanted (false: dropped); a door press gets DoorControl's action
  bool send_due_(Command &cmd, DoorAction &intent);
  // Two bytes of flags
  struct DoorFlags {
    uint8_t press_nibble : 2;           // the last press's DoorAction, for its release; never UNKNOWN
    bool status_read_armed : 1;         // read_status_unless_at()'s read is still to come
    bool release_pending : 1;           // a press went out (press_code_, press_nibble): its release is next
    bool line_busy : 1;                 // the line is busy since line_busy_since_ms_, for the 10 s flush
    bool sync_probe_unanswered : 1;     // a sync query went out at sync_probe_ms_ and no reply came since
    bool sync_settled : 1;              // this sync got a reply or moved the rolling code on: no jump now
    bool collision_logged : 1;          // this wait for the line logged its first collision
    ClosedMark closed_mark : 2;         // the door was seen leaving CLOSED, or not
    BatteryState battery_reported : 4;  // the opener's last battery report, shown yet or not
    bool beam_reported : 1;             // an OBST_1 said broken once, see beam_received_()
    bool beam_broken : 1;               // the last OBST_1 said broken, less than BEAM_STATUS_LAG_MS ago
  };
  static_assert(sizeof(DoorFlags) == 2, "DoorFlags packs into two bytes");

  // Largest first, so no padding is left between them
  uint32_t press_code_{0};  // the last press's rolling code, which its release keeps
  CommandQueue queue_;
  DoorFlags door_flags_{};
  ShortTime last_tx_ms_;  // a wrap costs a wait of TX_MIN_GAP_MS at most
  ShortTime sync_probe_ms_;
  ShortTime line_busy_since_ms_;
  uint8_t sync_retries_{0};  // how often this sync has asked again
};

}  // namespace esphome::ratgdo::secplus2

#endif  // PROTOCOL_SECPLUSV2
