#pragma once
#include "bridge.hpp"
#include <cstring>
#include <string_view>

namespace openosc::companion {
// The module's side of one relay connection (openosc.scpi.v1) apart from its WebSocket transport:
// the session commands and the SCPI bytes in both directions. A chunk that does not fit the bridge
// waits here while the instrument's output keeps flowing, and the transport reads no further.
class RelayChannel {
public:
    static constexpr unsigned Chunk = 1024;
    static constexpr uint32_t OpenMs = 4000, StallMs = 10000;
    enum class Phase { Idle, Opening, Active };
    enum class Reply { None, Ready, Busy, Closed, Fail };

    explicit RelayChannel(Bridge &bridge) : bridge_(bridge) {}
    RelayChannel(const RelayChannel &) = delete;
    RelayChannel &operator=(const RelayChannel &) = delete;
    ~RelayChannel() { bridge_.close(Owner); }

    static const char *text(Reply reply) {
        return reply == Reply::Ready ? "ready" : reply == Reply::Busy ? "busy" : reply == Reply::Closed ? "closed" : "";
    }
    Phase phase() const { return phase_; }
    bool reading() const { return pending_ == 0; }

    // The instrument link's progress: the session confirmed or ended, and input moved to the bridge.
    Reply update(uint32_t now) {
        if (phase_ != Phase::Idle && (!bridge_.active(Owner) || (phase_ == Phase::Opening && now - openedAt_ >= OpenMs)))
            return end();
        if (phase_ == Phase::Opening && bridge_.accepted(Owner)) {
            phase_ = Phase::Active;
            return Reply::Ready;
        }
        if (pending_) {
            const auto stored = bridge_.input(Owner, input_ + offset_, pending_, now);
            if (stored) {
                offset_ += stored;
                pending_ -= stored;
                pendingSince_ = now;
            } else if (now - pendingSince_ >= StallMs) return Reply::Fail;
        }
        return Reply::None;
    }

    Reply control(std::string_view message, uint32_t now) {
        // The relay can ask to close as the module reports a session that already ended.
        if (message == "close") return phase_ == Phase::Idle ? Reply::None : end();
        if (message != "open" || phase_ != Phase::Idle) return Reply::Fail;
        if (!bridge_.open(Owner, now)) return Reply::Busy;
        phase_ = Phase::Opening;
        openedAt_ = now;
        return Reply::None;
    }

    Reply receive(const uint8_t *bytes, size_t size, uint32_t now) {
        if (phase_ != Phase::Active || !size || size > Chunk || pending_) return Reply::Fail;
        const auto stored = bridge_.input(Owner, bytes, size, now);
        pending_ = size - stored;
        offset_ = 0;
        pendingSince_ = now;
        std::memcpy(input_, bytes + stored, pending_);
        return Reply::None;
    }

    size_t output(uint8_t *bytes) { return phase_ == Phase::Active ? bridge_.output(Owner, bytes, Chunk) : 0; }
    void sent(size_t size, uint32_t now) { bridge_.sent(Owner, size, now); }

private:
    static constexpr auto Owner = Bridge::Owner::Relay;
    Reply end() {
        bridge_.close(Owner);
        phase_ = Phase::Idle;
        pending_ = 0;
        return Reply::Closed;
    }
    Bridge &bridge_;
    Phase phase_ = Phase::Idle;
    uint32_t openedAt_ = 0, pendingSince_ = 0;
    size_t offset_ = 0, pending_ = 0;
    uint8_t input_[Chunk];
};
}
