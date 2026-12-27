#pragma once

#ifdef PROTOCOL_SECPLUSV1

#include "esphome/core/optional.h"
#include "secplus1_door.h"

#include <cstdint>

namespace esphome::ratgdo::secplus1 {

// A byte waiting in Secplus1's transmit queue, due at time (millis())
struct TxCommand {
  CommandType request;
  uint32_t time;
};

// Due times compare as signed differences, so the order holds across the millis() rollover
inline bool due_by(uint32_t time, uint32_t now) { return static_cast<int32_t>(now - time) >= 0; }

// How long a press is held: from its byte to its release. A light press has its own (LIGHT_RELEASE_SPACING)
static constexpr uint32_t DOOR_HOLD_MS = 500;
static constexpr uint32_t LOCK_HOLD_MS = 3500;
// The door status is asked for this long after a door press goes out
static constexpr uint32_t STATUS_AFTER_PRESS_MS = 600;
static_assert(STATUS_AFTER_PRESS_MS > DOOR_HOLD_MS, "the status is asked for after the release");
// A press whose last release still waits is looked at again after this
static constexpr uint32_t PRESS_RETRY_MS = 10;
// loop() sends a byte more than TX_GAP_MS after the last one, so not twice in a period, and once nothing
// has been received for RX_QUIET_MS
static constexpr uint32_t TX_GAP_MS = 200;
static constexpr uint32_t RX_QUIET_MS = 50;

// SIZE commands, read and set whole. The times and the requests are apart, as an array of TxCommand has three
// bytes of padding in each
template<uint8_t SIZE> class TxCommands {
 public:
  TxCommand operator[](uint8_t i) const { return {this->requests_[i], this->times_[i]}; }
  void set(uint8_t i, TxCommand cmd) {
    this->times_[i] = cmd.time;
    this->requests_[i] = cmd.request;
  }

 protected:
  uint32_t times_[SIZE];
  CommandType requests_[SIZE];
};

// The bytes waiting to go out: the earliest due first, and of those due together the first added
class TxQueue {
 public:
  // False when there is no room, which the size rules out
  bool add(TxCommand added);
  // Takes request out; the others keep their order
  void remove(CommandType request);
  bool empty() const { return this->count_ == 0; }
  TxCommand front() const { return this->entries_[this->count_ - 1]; }
  void pop() { this->count_--; }

 protected:
  // The most that can wait at once: a press of the door, the light and the lock, the releases of the last one of
  // each, and the status queries of the last two door presses
  static constexpr uint8_t SIZE = 3 + 1 + LIGHT_RELEASES + LOCK_RELEASES + 2;
  static_assert(STATUS_AFTER_PRESS_MS <= 2 * DOOR_HOLD_MS, "a door press's query must go out before the next release");

  [[no_unique_address]] TxCommands<SIZE> entries_;  // the front is the last one; count_ goes in its padding
  uint8_t count_{0};
};

// The sending of Secplus1: the transmit queue, and loop()'s sending of the earliest due byte in it,
// with the release each press queues when it goes out.
// Split out so unit tests can build it against a fake host, as Secplus1Door is. Host is the class
// that derives from this one (CRTP): Secplus1 on the device. The definitions are in
// secplus1_transmit_impl.h, compiled once in secplus1.cpp.
template<typename Host> class Secplus1Transmit {
 protected:
  // Queues a byte due now
  void enqueue_transmit_(CommandType cmd);
  // Queues a byte due at time; any value, 0 included, is a due time (the clock wraps to 0). Dropped with a
  // warning when the queue has no room
  void enqueue_transmit_(CommandType cmd, uint32_t time);
  // A press not sent yet is called off
  void remove_transmit_(CommandType press) { this->pending_tx_.remove(press); }
  // For a slot of the emulated panel. False if no byte is due
  bool do_transmit_if_pending_();
  // cmd, which settle_front_() returned, goes out
  void send_front_(CommandType cmd, uint32_t now);
  // cmd's bit in held_, set while a door or lock press is out and its release is not: the opener
  // would read a second press then as the first one, still held. Bit 0 for the door (0x30, 0x31) and
  // bit 2 for the lock (0x34, 0x35); 0 for the rest (light presses are spaced when queued)
  static constexpr uint8_t held_bit(CommandType cmd) { return (1 << ((static_cast<uint8_t>(cmd) >> 1) & 7)) & 0b101; }
  // The byte to send next, if one is due. First clears the front of what cannot go out, so that does
  // not take the turn of the byte after it: a door press the beam rules out leaves the queue, and a
  // press whose last release still waits is looked at again PRESS_RETRY_MS later (a status query due by then
  // may go ahead of it)
  optional<CommandType> settle_front_(uint32_t now);
  // A press is going out: queue its release(s), and after a door press the query for what it did
  void enqueue_command_pair_(CommandType cmd, uint32_t now);
  // What loop() sends: the earliest due byte, more than TX_GAP_MS after the last byte sent
  void transmit_if_due_(uint32_t now);

  Host *host_() { return static_cast<Host *>(this); }

  uint32_t last_tx_{0};                       // set by transmit_byte_()
  [[no_unique_address]] TxQueue pending_tx_;  // held_ goes in its padding
  uint8_t held_{0};                           // presses out whose release is not: held_bit()
};

}  // namespace esphome::ratgdo::secplus1

#endif  // PROTOCOL_SECPLUSV1
