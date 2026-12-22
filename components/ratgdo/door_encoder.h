#pragma once

#include "encoder_tracker.h"
#include "esphome/core/defines.h"
#include "esphome/core/helpers.h"
#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::ratgdo {

// The protocol's class, for its DoorControl hooks (the "DoorControl hooks" in Secplus1Door,
// Secplus2Door and DryContactDoor), named by Host. Host is not complete where DoorControl and
// DoorEncoder are declared: only their definitions use this, whose constants select code with if
// constexpr
template <typename Host>
using protocol_t = typename Host::Protocol;

// The base of DoorEncoder, and so of DoorControl: Host derives from them (CRTP)
template <typename Host>
class DoorHost {
protected:
    Host* host_() { return static_cast<Host*>(this); }
};

// Whether the board has a door encoder (RATGDO_USE_ENCODER, set by codegen), for the code and the
// protocol hooks that depend on it
#ifdef RATGDO_USE_ENCODER
inline constexpr bool ENCODER_FITTED = true;

// What the door encoder shows of the door: its motion, its stops, its ends and the calibration that
// keeps them. The base of DoorControl, and like it built by unit tests against a fake host. The count
// and what follows from it are EncoderTracker's, held by Host as encoder_. The definitions are in
// door_encoder_impl.h, compiled once in ratgdo.cpp.
template <typename Host>
class DoorEncoder : public DoorHost<Host> {
public:
    void encoder_received(const DoorState door_state);
    void reset_encoder_calibration();
    void on_encoder_update(int16_t raw);
    void check_encoder_stopped();
    void recalculate_encoder_state();
    // The saved calibration (RATGDOEncoderSettings), loaded at boot. On Security+ 2.0, with both
    // ends and the direction known, a STOPPED at the closed end is shown CLOSED, as after a CLOSED,
    // since an opener stopped at the limit before the restart answers so
    // Inlined at its one call, which knows how the packed settings are aligned
    inline void ESPHOME_ALWAYS_INLINE encoder_calibration_loaded(const RATGDOEncoderSettings& saved);

protected:
    void mark_stop_commanded_(DoorAction action);
    void encoder_save_();
};
#else
inline constexpr bool ENCODER_FITTED = false;

// A board without an encoder
template <typename Host>
class DoorEncoder : public DoorHost<Host> { };
#endif

} // namespace esphome::ratgdo
