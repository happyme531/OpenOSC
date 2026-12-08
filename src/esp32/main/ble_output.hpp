#pragma once
#include "bridge.hpp"
#include <algorithm>
#include <cstddef>
#include <cstdint>

namespace openosc::companion {
// Moves the BLE session's bridge output into notifications, in order. Bytes leave the bridge only
// after the stack has queued their notification, and only from the session they were read from.
// A failed send waits RetryMs before the next attempt; a session that makes no progress for StallMs
// is reported once as stalled.
class BleOutput {
public:
    static constexpr uint32_t RetryMs = 20, StallMs = 5000;
    static constexpr size_t Chunk = 244;
    enum class Result { Idle, Waiting, Sent, Failed, Stalled };
    struct Failure { int code; uint32_t attempts; uint8_t session; };

    // send(bytes, count) returns 0 once the stack has queued the notification, or its error. It runs
    // without the bridge's mutex.
    template <class Send> Result poll(Bridge &bridge, size_t limit, uint32_t now, Send &&send) {
        using Owner = Bridge::Owner;
        const auto session = bridge.session(Owner::Ble);
        if (session != session_) { session_ = session; attempts_ = 0; }
        if (attempts_ && now - failedAt_ < RetryMs) return Result::Waiting;
        uint8_t bytes[Chunk];
        const size_t count = bridge.output(Owner::Ble, session, bytes, std::min(limit, Chunk));
        if (!count) return Result::Idle;
        const int code = send(static_cast<const uint8_t *>(bytes), count);
        if (!code) {
            attempts_ = 0;
            bridge.sent(Owner::Ble, session, count, now);
            return Result::Sent;
        }
        if (!attempts_) stalledFrom_ = now;
        failedAt_ = now;
        ++attempts_;
        if (now - stalledFrom_ < StallMs) return Result::Failed;
        failure_ = {code, attempts_, session};
        attempts_ = 0;
        return Result::Stalled;
    }
    // The failure behind the last Result::Stalled; its session is the one to give up.
    Failure failure() const { return failure_; }

private:
    uint8_t session_ = 0;
    uint32_t attempts_ = 0, failedAt_ = 0, stalledFrom_ = 0;
    Failure failure_{};
};
}
