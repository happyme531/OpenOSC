#pragma once
#include "openosc/companion/link.hpp"
#include <cstdint>

namespace openosc::companion {
// The status bar's wireless glyph (ApplicationView::wireless): what the module's Wi-Fi is doing, shown
// only once a module is known to be fitted (Preferences::companionInstalled).
//   Hidden       no ESP32 module installed (the default: none has ever answered), or its power is off (Link::State::Off)
//   Idle         ESP32 module installed, but Wi-Fi is not up - the connection is starting, stopping or unavailable, Wi-Fi is
//                off (BLE alone), or Station without a network or after a failed join: muted
//   Joining      Station, not connected, joining or scanning: the dot with faint arcs, accent
//   Connected    Station, connected: accent
//   AccessPoint  the module's own network: accent
enum class Wireless : uint8_t { Hidden, Joining, Idle, Connected, AccessPoint };

constexpr Wireless wirelessGlyph(bool installed, Link::State state, const Link::Status &status) {
    if (!installed) return Wireless::Hidden;
    // Hide the indicator completely when power is off
    if (state == Link::State::Off) return Wireless::Hidden;
    if ((state != Link::State::On && state != Link::State::Debug) || status.mode == Mode::Off) return Wireless::Idle;
    if (status.mode == Mode::AccessPoint) return Wireless::AccessPoint;
    if (status.flags & Flag::Connected) return Wireless::Connected;
    if (status.flags & (Flag::Joining | Flag::Scanning)) return Wireless::Joining;
    return Wireless::Idle;
}
} // namespace openosc::companion
