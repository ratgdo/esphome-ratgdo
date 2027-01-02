#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "door_encoder.h"
#include "esphome/core/helpers.h"
#include "hub_secplus2.h"
#include "ratgdo_state.h"
#include "secplus2_encoder.h"
#include "secplus2_transmit.h"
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

// Secplus2's commands, sync and what the opener's packets say, split out for the host tests (CRTP; Secplus2
// on the device; definitions in secplus2_door_impl.h). Secplus2Transmit sends the commands; as the first
// base it is at the same address, so calling it takes no more flash.
// It passes a packet handle_command_() does not know to Secplus2Ttc.
template<typename Host> class Secplus2Door : public Secplus2Transmit<Host>, public SecplusSharedHooks {
  using Encoder = Secplus2Encoder<ENCODER_FITTED>;

 public:
  // A Close is queued as CLOSE: door_press_due() picks its TOGGLE fallback as it goes out
  void door_action(DoorAction action);
  // The nibble names the state: 1 on or locked, 0 off or unlocked
  void set_light(bool on) {
    this->light_checks_left_ = 0;
    this->queue_command_(Command(CommandType::LIGHT, on));
  }
  void set_lock(bool locked) { this->queue_command_(Command(CommandType::LOCK, locked)); }
  // A Close that the opener warns of first
  void close_with_warning() {
    this->close_warns_ = true;
    this->parent_()->run_close_();
  }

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
  // The same for a CLOSE the opener warns of first: it reports CLOSING 8.8 to 9.6 s after the press. Until then the
  // door reads OPEN, with nothing to tell that it is about to close: a Stop has to go out, which ends the warning and
  // leaves the door open, and a second Close must not, as the opener takes it for a Stop too
  static constexpr uint32_t CLOSE_WARNING_MS = 12000;
  uint32_t press_answer_wait_ms() const {
    return this->tx_flags_.press_warns ? CLOSE_WARNING_MS : PRESS_ANSWER_WAIT_MS;
  }
  // Not a CLOSE during its warning
  template<typename Door> static bool repeats_unanswered(Door &door) { return !door.protocol_.tx_flags_.press_warns; }
  template<typename Door> static void plain_close_asked(Door &door) { door.protocol_.close_warns_ = false; }
  // Not the CLOSE of a move to a position
  template<typename Door> static bool close_warns(Door &door) {
    return door.protocol_.close_warns_ && !door.flags_.move_to_position;
  }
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
  // The hooks Security+ 1.0 and 2.0 answer alike: SecplusSharedHooks (secplus_door.h)
  // The pin counts alone once detected: shown as it is
  template<typename Door> static ObstructionState pin_obstruction_state(Door &, bool obstructed) {
    return obstruction_for(obstructed);
  }

  // A sync asks for what is still unknown, then again up to SYNC_RETRIES times; it gives up at the last one,
  // after 35 s. The first SYNC_RETRIES_PER_DELAY waits are SYNC_DELAY_START_MS; after as many retries the wait
  // grows by half each time
  static constexpr uint8_t SYNC_RETRIES = 16;
  static_assert(SYNC_RETRIES < 32, "DoorFlags::sync_retries has five bits");
  static constexpr uint32_t SYNC_DELAY_START_MS = 750;
  static constexpr uint8_t SYNC_RETRIES_PER_DELAY = 3;
  // A sync query unanswered this long counts as unanswered: well past the opener's answer (about 1.1 s). The
  // third pass counts one that went out up to 100 ms after the first
  static constexpr uint16_t SYNC_ANSWER_WAIT_MS = 2 * SYNC_DELAY_START_MS - 100;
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

  // Asks for every value still unknown, and again until all are known or the tries run out
  void sync();
  // sync() calls this before sync_helper_()
  void sync_started() {
    this->door_flags_.sync_probe_unanswered = this->door_flags_.sync_settled = false;
    this->door_flags_.sync_retries = 0;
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
  // A door press went out, recorded until a report answers it. action is the one queued, before door_press_due()
  template<typename Door> static void door_press_sent(Door &door, DoorAction action, bool warns, uint32_t now);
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

  // The opener does not answer a LIGHT, and ignores one whose code it has seen or that is too far ahead. So the
  // status is read after each, and the LIGHT sent again if that says otherwise. Until then light_state is what was
  // asked for. Once the opener may switch or flash its light by itself (the door, its warning, a button, motion), the
  // LIGHT is not sent again, but the status is still read and shown
  inline void ESPHOME_ALWAYS_INLINE light_packet_sent_(const Command &cmd, uint32_t now);
  // Run by loop(), which is cheaper than a timer: that takes heap
  void light_loop_(uint32_t now) {
    if (this->light_read_due_() && this->light_ms_.age(now) >= LIGHT_CHECK_MS) {
      this->read_light_(now);
    }
  }
  bool light_read_due_() const { return this->light_checks_left_ != 0 || this->light_unread_; }
  void read_light_(uint32_t now);
  // The LIGHT is not sent again, also if it is queued already
  void end_light_checks_();
  // The light in a STATUS, shown unless the LIGHT is sent again
  inline void ESPHOME_ALWAYS_INLINE light_received_(LightState reported, DoorState door_state);
  // Asked 0.3 s after a LIGHT, an opener knew its new state; it answered within 0.2 s
  static constexpr uint32_t LIGHT_CHECK_MS = 500;
  static constexpr uint8_t LIGHT_CHECKS = 4;
  // For a code the opener has seen, as after a power cut. The next LIGHT is then 8 ahead of the last one, which an
  // opener took; it ignored 13 ahead (#1301)
  static constexpr uint32_t LIGHT_CODES_SKIPPED = 7;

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

  // One try of a sync, and the next one if something is still unknown
  void sync_helper_();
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
  // A packet went out. A sync counts as unanswered only once a sync query did and its answer is overdue
  inline void ESPHOME_ALWAYS_INLINE sync_packet_sent_(const Command &cmd, uint32_t now) {
    if (is_sync_probe(cmd) && !this->door_flags_.sync_probe_unanswered) {
      this->door_flags_.sync_probe_unanswered = true;
      this->sync_probe_ms_.set(now);
    }
  }

  static constexpr size_t LEARN_PACKETS = 3;       // two LEARN and the status
  static constexpr size_t CLEAR_ALL_PACKETS = 10;  // four clears, the status and five counts
  static constexpr size_t CLEAR_ONE_PACKETS = 3;   // one clear, the status and its count

  // Two bytes of flags
  // closed_mark first and sync_retries last: the smallest code
  struct DoorFlags {
    ClosedMark closed_mark : 2;         // the door was seen leaving CLOSED, or not
    BatteryState battery_reported : 4;  // the opener's last battery report, shown yet or not
    bool beam_reported : 1;             // an OBST_1 said broken once, see beam_received_()
    bool beam_broken : 1;               // the last OBST_1 said broken, less than BEAM_STATUS_LAG_MS ago
    bool sync_probe_unanswered : 1;     // a sync query went out at sync_probe_ms_ and no reply came since
    bool sync_settled : 1;              // this sync got a reply or moved the rolling code on: no jump now
    bool status_read_armed : 1;         // read_status_unless_at()'s read is still to come
    uint8_t sync_retries : 5;           // how often this sync has asked again
  };
  static_assert(sizeof(DoorFlags) == 2, "DoorFlags packs into two bytes");

  DoorFlags door_flags_{};
  uint8_t light_checks_left_{0};  // reads before the last LIGHT is given up; 0: it is not sent again
  bool light_unread_{false};      // the status was not asked for since the last LIGHT
  ShortTime light_ms_;            // the last LIGHT, or the last time the status was asked for after it
  ShortTime sync_probe_ms_;
};

}  // namespace esphome::ratgdo::secplus2

#endif  // PROTOCOL_SECPLUSV2
