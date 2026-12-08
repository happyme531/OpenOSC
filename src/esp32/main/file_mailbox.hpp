#pragma once
#include "openosc/companion/file_wire.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <algorithm>
#include <atomic>

namespace openosc::companion {
// The HTTP server is the sole requester. The UART loop only exchanges queued frames.
class FileMailbox {
public:
    FileMailbox() : mutex_(xSemaphoreCreateMutexStatic(&storage_)) {}
    bool active() const { return active_.load(); }
    void active(bool value) { active_ = value; }
    void online(bool value) { online_ = value; }
    bool call(files::Operation op, const uint8_t *data, unsigned size, Frame &reply) {
        if (!online_ || (op != files::Operation::Write && size > files::Chunk)) return false;
        {
            Lock lock(mutex_);
            const unsigned take = std::min(size, files::Chunk);
            remaining_ = size - take;
            next_ = remaining_ ? data + take : nullptr;
            reply_.size = 0;
            queue(op, data, take);
        }
        for (;;) {
            {
                Lock lock(mutex_);
                if (reply_.size) { reply = reply_; return true; }
                // The timeout applies to a stalled wire request, even in the middle of a batch.
                if (!online_ || xTaskGetTickCount() - queuedAt_ >= pdMS_TO_TICKS(4500)) {
                    pending_ = false;
                    remaining_ = 0;
                    next_ = nullptr;
                    return false;
                }
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
    void exchange(const Frame &incoming, Frame &outgoing) {
        Lock lock(mutex_);
        if (pending_ && incoming.size >= 2 && incoming.data[0] == id_) {
            // Send the next part of the HTTP buffer with this acknowledgement, using the same
            // short wire requests and IDs understood by older instrument firmware.
            if (remaining_ && incoming.data[1] == uint8_t(files::Status::Ok)) {
                const unsigned take = std::min(remaining_, files::Chunk);
                queue(files::Operation::Write, next_, take);
                next_ += take;
                remaining_ -= take;
            } else {
                reply_ = incoming;
                pending_ = false;
                remaining_ = 0;
                next_ = nullptr;
            }
        }
        if (pending_) {
            outgoing.size = request_.size;
            std::memcpy(outgoing.data + 1, request_.data + 1, request_.size - 1);
        } else {
            outgoing.size = 2;
            outgoing.data[1] = 0;
        }
    }
private:
    void queue(files::Operation op, const uint8_t *data, unsigned size) {
        if (++id_ == 0) ++id_;
        request_.size = size + 3;
        request_.data[1] = id_;
        request_.data[2] = uint8_t(op);
        if (size) std::memcpy(request_.data + 3, data, size);
        queuedAt_ = xTaskGetTickCount();
        pending_ = true;
    }
    class Lock {
    public:
        explicit Lock(SemaphoreHandle_t mutex) : mutex_(mutex) { xSemaphoreTake(mutex_, portMAX_DELAY); }
        ~Lock() { xSemaphoreGive(mutex_); }
    private:
        SemaphoreHandle_t mutex_;
    };
    StaticSemaphore_t storage_{};
    SemaphoreHandle_t mutex_;
    std::atomic<bool> online_{false}, active_{false};
    Frame request_{}, reply_{};
    const uint8_t *next_ = nullptr;
    unsigned remaining_ = 0;
    TickType_t queuedAt_ = 0;
    uint8_t id_ = 0;
    bool pending_ = false;
};
}
