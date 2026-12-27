#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "secplus2_command_queue.h"
#include "short_time.h"

#include <cstdint>

namespace esphome::ratgdo::secplus2 {

// The sending of Secplus2, split out for the host tests as Secplus2Door is (CRTP; Secplus2 on the device; definitions
// in secplus2_transmit_impl.h, compiled once in secplus2.cpp). Commands go out of a CommandQueue one packet per
// loop() pass, TX_MIN_GAP_MS apart; a press's release is always next, with the press's code.
// The Host's hooks: packet_due_(cmd) (false drops a queued packet about to go out), packet_sent_(cmd, now) and
// queue_flushed_(). A door press goes to Secplus2Door's door_press_due() and door_press_sent().
template<typename Host> class Secplus2Transmit {
 public:
  // Between any two packets, as the ratgdo firmware spaces its sends; the opener misses closer ones
  static constexpr uint32_t TX_MIN_GAP_MS = 150;
  // A line busy this long means the opener is gone: warn, as main does, and drop what is queued
  static constexpr uint16_t LINE_BUSY_WARN_MS = 10000;
  // The press still in the queue
  DoorAction cancel_queued_door_commands();

 protected:
  // The only way a command goes out
  void queue_command_(const Command &cmd);

  // Sends the next packet once the gap has passed; false when it sent one or found the line busy
  bool transmit_queued_(uint32_t now);
  // loop()'s send: a buffered packet is read first (a press's release goes ahead of it), and the
  // wait counts toward the stuck-line flush. True if the pass may read
  bool send_pass_(uint32_t now, bool rx) {
    if (!this->has_queued_packet_()) {
      return true;
    }
    if (rx && !this->tx_flags_.release_pending) {
      this->line_busy_(now);
      return true;
    }
    return this->transmit_queued_(now);
  }

  bool has_queued_packet_() const { return !this->queue_.empty() || this->tx_flags_.release_pending; }
  bool door_command_in_flight_() const { return this->queue_.has_door() || this->tx_flags_.release_pending; }
  // A door command waits: DoorControl's, one queued, or a press's release
  bool door_busy_() { return this->host_()->ratgdo_->door_command_pending() || this->door_command_in_flight_(); }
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

  void line_busy_(uint32_t now);

  // Whether the next queued packet is still wanted (false: dropped); a door press gets DoorControl's action
  bool send_due_(Command &cmd, DoorAction &intent);

  struct TxFlags {
    uint8_t press_nibble : 2;   // the last press's DoorAction, for its release; never UNKNOWN
    bool release_pending : 1;   // a press went out (press_code_, press_nibble): its release is next
    bool line_busy : 1;         // the line is busy since line_busy_since_ms_, for the 10 s flush
    bool collision_logged : 1;  // this wait for the line logged its first collision
  };

  // Largest first, so no padding is left between them
  uint32_t press_code_{0};  // the last press's rolling code, which its release keeps
  CommandQueue queue_;
  ShortTime last_tx_ms_;  // a wrap costs a wait of TX_MIN_GAP_MS at most
  ShortTime line_busy_since_ms_;
  TxFlags tx_flags_{};
};

}  // namespace esphome::ratgdo::secplus2

#endif  // PROTOCOL_SECPLUSV2
