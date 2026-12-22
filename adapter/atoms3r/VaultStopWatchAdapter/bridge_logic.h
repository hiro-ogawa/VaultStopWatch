// VaultStopWatch BLE HID -> USB HID bridge: platform-independent logic.
//
// This header intentionally has no Arduino / ESP-IDF / Zephyr dependency so
// the same logic can be reused when porting the adapter from AtomS3R
// (ESP32-S3) to Raytac MDBT50Q-CX-40 (nRF52840, Zephyr).
#pragma once

#include <cstddef>
#include <cstdint>

namespace vsw {

// Standard USB HID boot keyboard report: modifier, reserved, 6 keycodes.
struct KeyboardReport {
  uint8_t modifier;
  uint8_t reserved;
  uint8_t keycode[6];
};

static_assert(sizeof(KeyboardReport) == 8, "boot keyboard report must be 8 bytes");

// Validate an incoming BLE HID input report before forwarding it to USB.
// The prototype only accepts the fixed 8-byte boot keyboard format
// (the peer is the VaultStopWatch StopWatch, not arbitrary keyboards).
inline bool parse_keyboard_report(const uint8_t* data, size_t len,
                                  KeyboardReport* out) {
  if (data == nullptr || out == nullptr || len != sizeof(KeyboardReport)) {
    return false;
  }
  out->modifier = data[0];
  out->reserved = data[1];
  for (int i = 0; i < 6; ++i) {
    out->keycode[i] = data[2 + i];
  }
  return true;
}

// Adapter state machine states, shared by LED indication and pairing policy.
enum class AdapterState {
  kIdle,        // no bonded device, not accepting pairing
  kPairing,     // accepting a new bond (time-boxed, physical button only)
  kConnecting,  // bonded device known, scanning/connecting
  kConnected,   // BLE link up and encrypted, forwarding reports
};

// Pairing policy:
// - A new bond is accepted only in kPairing, entered by a physical button
//   press and time-boxed (see kPairingWindowMs in the platform code).
// - Once bonded, the adapter is non-bondable: it only reconnects to the
//   bonded peer. Pairing uses Just Works + LE Secure Connections because
//   the dongle has no display; legacy pairing must be rejected.
inline bool may_accept_new_bond(AdapterState state, bool has_bonded_peer) {
  return state == AdapterState::kPairing && !has_bonded_peer;
}

}  // namespace vsw
