#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "secplus2_command_queue.h"
#include "short_time.h"

#include <cstdint>

namespace esphome::ratgdo::secplus2 {

// The sending of Secplus2, the base of Secplus2Door (CRTP; Secplus2 on the device; definitions in
// secplus2_transmit_impl.h, compiled once in secplus2.cpp). Commands go out of a CommandQueue one packet per
// loop() pass, TX_MIN_GAP_MS apart; a press's release is always next, with the press's code.
// It calls Secplus2Ttc: ttc_send_due_(cmd) (false drops a queued packet about to go out), ttc_packet_sent_(cmd) and
// ttc_queue_flushed_(). It also calls Secplus2Door, which derives from it: sync_packet_sent_() for each packet sent,
// light_sent_() for a LIGHT, light_loop_() while nothing is queued, door_press_due() in place of ttc_send_due_() for a
// door press, and door_press_sent() and end_light_checks_() once that went out.
template<typename Host> class Secplus2Transmit {
 public:
  // Calls off the press still in the queue and returns it, UNKNOWN for none
  DoorAction cancel_queued_door_commands();

 protected:
  // Between any two packets, as the ratgdo firmware spaces its sends; the opener misses closer ones
  static constexpr uint32_t TX_MIN_GAP_MS = 150;
  // A line busy this long means the opener is gone: warn, and drop what is queued
  static constexpr uint16_t LINE_BUSY_WARN_MS = 10000;

  // The only way a command goes out
  void queue_command_(const Command &cmd);

  // Sends the next packet once the gap has passed; false when it sent one or found the line busy
  bool transmit_queued_(uint32_t now);
  // Whether the next queued packet is still wanted (false: dropped); a door press becomes what door_press_due() picks
  bool send_due_(Command &cmd, DoorAction &intent);
  void line_busy_(uint32_t now);
  // loop()'s send: a buffered packet is read first (a press's release goes ahead of it), and the
  // wait counts toward the stuck-line flush. True if the pass may read
  bool send_pass_(uint32_t now, bool rx) {
    if (!this->has_queued_packet_()) {
      this->host_()->light_loop_(now);
      return true;
    }
    if (rx && !this->tx_flags_.release_pending) {
      this->line_busy_(now);
      return true;
    }
    return this->transmit_queued_(now);
  }

  bool has_queued_packet_() const { return !this->queue_.empty() || this->tx_flags_.release_pending; }
  // A door command queued, or a press's release
  bool door_command_in_flight_() const { return this->queue_.has_door() || this->tx_flags_.release_pending; }
  // DoorControl's hook for a door command the queue removed (what CommandQueue returns)
  void apply_(DoorAction removed);
  void clear_line_busy_if_idle_() {
    if (!this->has_queued_packet_()) {
      this->tx_flags_.line_busy = false;
    }
  }
  void drop_queued_(CommandType type) {
    this->queue_.remove(type);
    this->clear_line_busy_if_idle_();
  }
  // Whether so many commands still fit; warns when they do not
  bool fits_(size_t packets);

  Host *host_() { return static_cast<Host *>(this); }
  // The RATGDOComponent the protocol reports to (RATGDOComponent itself in the tests' harness)
  auto *parent_() { return this->host_()->ratgdo_; }

  struct TxFlags {
    uint8_t press_nibble : 2;   // the last press's DoorAction, for its release; never UNKNOWN
    bool release_pending : 1;   // a press went out (press_code_, press_nibble): its release is next
    bool line_busy : 1;         // the line is busy since line_busy_since_ms_, for the 10 s flush
    bool collision_logged : 1;  // this wait for the line logged its first collision
    bool press_warns : 1;       // the last press was a CLOSE the opener warns of first
    bool close_warns : 1;       // the last Close asked for was close_with_warning()
  };
  static_assert(sizeof(TxFlags) == 1, "one more byte takes 4 of RAM");

  // Largest first, so no padding is left between them
  uint32_t press_code_{0};  // the last press's rolling code, which its release keeps
  CommandQueue queue_;
  ShortTime last_tx_ms_;  // a wrap delays a packet by TX_MIN_GAP_MS, or a light check by LIGHT_CHECK_MS
  ShortTime line_busy_since_ms_;
  TxFlags tx_flags_{};
  // Secplus2Door's check of the last LIGHT sent, in a byte that was padding. 0: none, or a new LIGHT waits.
  // Even: the status was asked for, and its answer decides; half of it is how often it may be asked for again.
  // Odd: it is still to be asked for, and a STATUS until then decides nothing. 1: once more, only to show the light
  uint8_t light_check_{0};
};

}  // namespace esphome::ratgdo::secplus2

#endif  // PROTOCOL_SECPLUSV2
