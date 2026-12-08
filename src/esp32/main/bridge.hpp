#pragma once
#include "openosc/companion/protocol.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

namespace openosc::companion {
// Wireless transports share one SCPI byte stream. Replacing the owner invalidates queued bytes.
class Bridge {
public:
    enum class Owner { Tcp, Ble, WebSocket, Relay };
    Bridge() : mutex_(xSemaphoreCreateMutexStatic(&storage_)) {}
    bool open(Owner owner, uint32_t now) {
        Lock lock(mutex_);
        if (session_) return false;
        if (++generation_ == 0) ++generation_;
        inbound_.clear(); outbound_.clear();
        owner_ = owner; session_ = generation_; lastActivity_ = now;
        return true;
    }
    void close(Owner owner) {
        Lock lock(mutex_);
        if (session_ && owner == owner_) reset();
    }
    void close() { Lock lock(mutex_); reset(); }
    bool active(Owner owner) {
        Lock lock(mutex_);
        return session_ && owner == owner_;
    }
    bool accepted(Owner owner) {
        Lock lock(mutex_);
        return session_ && owner == owner_ && accepted_;
    }
    size_t input(Owner owner, const uint8_t *bytes, size_t size, uint32_t now) {
        Lock lock(mutex_);
        if (!session_ || owner != owner_) return 0;
        const size_t result = inbound_.append(bytes, size);
        if (result) lastActivity_ = now;
        return result;
    }
    size_t space(Owner owner) {
        Lock lock(mutex_);
        return session_ && owner == owner_ ? inbound_.free() : 0;
    }
    size_t output(Owner owner, uint8_t *bytes, size_t limit) {
        Lock lock(mutex_);
        return session_ && owner == owner_ ? outbound_.peek(bytes, limit) : 0;
    }
    // The same for one session of the owner: a replaced session yields nothing.
    size_t output(Owner owner, uint8_t session, uint8_t *bytes, size_t limit) {
        Lock lock(mutex_);
        return owns(owner, session) ? outbound_.peek(bytes, limit) : 0;
    }
    bool hasOutput(Owner owner) {
        Lock lock(mutex_);
        return session_ && owner == owner_ && !outbound_.empty();
    }
    void sent(Owner owner, size_t size, uint32_t now) {
        Lock lock(mutex_);
        if (session_ && owner == owner_) { outbound_.consume(size); lastActivity_ = now; }
    }
    void sent(Owner owner, uint8_t session, size_t size, uint32_t now) {
        Lock lock(mutex_);
        if (owns(owner, session)) { outbound_.consume(size); lastActivity_ = now; }
    }
    // Ends the owner's session only if it is still this one; true when it did.
    bool close(Owner owner, uint8_t session) {
        Lock lock(mutex_);
        if (!owns(owner, session)) return false;
        reset();
        return true;
    }
    uint32_t activity() const { return lastActivity_.load(); }
    uint8_t session() {
        Lock lock(mutex_);
        return session_;
    }
    // The owner's session, or 0 while another owner (or none) holds the bridge.
    uint8_t session(Owner owner) {
        Lock lock(mutex_);
        return owner == owner_ ? session_ : 0;
    }
    size_t read(uint8_t session, uint8_t *bytes, size_t size) {
        Lock lock(mutex_);
        if (!session || session != session_) return 0;
        const size_t got = inbound_.peek(bytes, size);
        inbound_.consume(got);
        return got;
    }
    size_t write(uint8_t session, const uint8_t *bytes, size_t size) {
        Lock lock(mutex_);
        return session && session == session_ ? outbound_.append(bytes, size) : 0;
    }
    void drop(uint8_t session) {
        Lock lock(mutex_);
        if (session && session == session_) reset();
    }
    // Request: session, receive allowance, flags, output. Reply: result, session, credit, input.
    void exchange(const Frame &request, Frame &response) {
        transfer(request.data, request.size, response, 1);
    }
    // The same for a long frame (Link agreed on it): its credit takes two bytes.
    void stream(const LongFrame &request, Frame &response) {
        transfer(request.data, request.size, response, 2);
    }

private:
    void transfer(const uint8_t *data, size_t size, Frame &response, unsigned creditBytes) {
        if (size < 3) { response.data[0] = uint8_t(Result::Invalid); return; }
        Lock lock(mutex_);
        const auto seen = data[0];
        if (seen && seen == session_) {
            if (data[2] || outbound_.append(data + 3, size - 3) != size - 3u)
                reset();
            else accepted_ = true;
        }
        response.data[1] = session_;
        const size_t credit = std::min<size_t>(creditBytes == 2 ? 0xffff : Stream, outbound_.free());
        response.data[2] = uint8_t(credit);
        if (creditBytes == 2) response.data[3] = uint8_t(credit >> 8);
        const unsigned head = 2 + creditBytes;
        response.size = uint8_t(head);
        if (session_ && seen == session_) {
            const auto got = inbound_.peek(response.data + head, std::min<unsigned>(Payload - head, data[1]));
            inbound_.consume(got);
            response.size = uint8_t(response.size + got);
        }
    }
    class Lock {
    public:
        explicit Lock(SemaphoreHandle_t mutex) : mutex_(mutex) { xSemaphoreTake(mutex_, portMAX_DELAY); }
        ~Lock() { xSemaphoreGive(mutex_); }
    private:
        SemaphoreHandle_t mutex_;
    };
    template <size_t Capacity> class Queue {
    public:
        void clear() { head_ = count_ = 0; }
        bool empty() const { return count_ == 0; }
        size_t free() const { return bytes_.size() - count_; }
        size_t append(const uint8_t *bytes, size_t count) {
            const auto length = std::min(count, free());
            for (size_t i = 0; i < length; ++i) bytes_[(head_ + count_ + i) % bytes_.size()] = bytes[i];
            count_ += length;
            return length;
        }
        size_t peek(uint8_t *bytes, size_t limit) const {
            const auto length = std::min(limit, count_);
            for (size_t i = 0; i < length; ++i) bytes[i] = bytes_[(head_ + i) % bytes_.size()];
            return length;
        }
        void consume(size_t size) { size = std::min(size, count_); head_ = (head_ + size) % bytes_.size(); count_ -= size; }
    private:
        std::array<uint8_t, Capacity> bytes_{};
        size_t head_ = 0, count_ = 0;
    };
    bool owns(Owner owner, uint8_t session) const { return session && session == session_ && owner == owner_; }
    void reset() { session_ = 0; accepted_ = false; inbound_.clear(); outbound_.clear(); }
    StaticSemaphore_t storage_{};
    SemaphoreHandle_t mutex_;
    // Outbound: the instrument's output on its way to the computer, room for several Stream frames.
    Queue<2048> inbound_;
    Queue<8192> outbound_;
    Owner owner_ = Owner::Tcp;
    uint8_t session_ = 0, generation_ = 0;
    bool accepted_ = false;
    std::atomic<uint32_t> lastActivity_{0};
};
}
