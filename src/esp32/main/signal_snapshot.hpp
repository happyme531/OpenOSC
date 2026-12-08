#pragma once
#include "openosc/companion/protocol.hpp"
#include "openosc/companion/signal_levels.hpp"
#include <atomic>
#include <cstdint>

namespace openosc::companion {
// The latest radio signal levels, written by the main loop and read by HTTP handlers.
// The whole reading lives in one atomic word, so a reader never sees half of an update.
class SignalSnapshot {
public:
    static constexpr uint32_t IntervalMs = 1000;
    struct Reading {
        SignalLevels levels;
        Mode mode = Mode::Off;
        bool bluetooth = false;
    };
    // The radio state a reading belongs to. A change makes the reading stale at once.
    static uint8_t context(Mode mode, bool connected, bool clients, bool bluetooth, bool central) {
        return uint8_t(mode) | (connected ? 4 : 0) | (clients ? 8 : 0) | (bluetooth ? 16 : 0) | (central ? 32 : 0);
    }
    bool takeSample(uint32_t now, uint8_t context) {
        if (sampled_ && context == context_ && now - sampledAt_ < IntervalMs) return false;
        sampled_ = true;
        sampledAt_ = now;
        context_ = context;
        return true;
    }
    void store(const Reading &reading) { word_.store(pack(reading), std::memory_order_release); }
    Reading load() const { return unpack(word_.load(std::memory_order_acquire)); }

private:
    static uint32_t pack(const Reading &r) {
        return uint32_t(uint8_t(r.levels.wifi)) | uint32_t(uint8_t(r.levels.ble)) << 8 | uint32_t(r.levels.apClients) << 16 |
               uint32_t(uint8_t(r.mode) | (r.bluetooth ? 0x80 : 0)) << 24;
    }
    static Reading unpack(uint32_t word) {
        Reading r;
        r.levels.wifi = int8_t(uint8_t(word));
        r.levels.ble = int8_t(uint8_t(word >> 8));
        r.levels.apClients = uint8_t(word >> 16);
        r.mode = Mode((word >> 24) & 0x7f);
        r.bluetooth = word >> 31;
        return r;
    }
    std::atomic<uint32_t> word_{pack({})};
    // Owned by the main loop.
    uint32_t sampledAt_ = 0;
    uint8_t context_ = 0;
    bool sampled_ = false;
};
}
