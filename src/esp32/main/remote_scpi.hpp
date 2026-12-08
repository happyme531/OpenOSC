#pragma once
#include "bridge.hpp"
#include "freertos/task.h"

namespace openosc::companion {
struct RemoteSettings {
    char url[192]{};
    char token[128]{};
    bool valid() const;
};

class RemoteScpi {
public:
    explicit RemoteScpi(Bridge &bridge) : bridge_(bridge) {}
    void initialize();
    bool configure(const RemoteSettings &settings);
    void poll(bool allowed);
    bool enabled() const { return enabled_.load(); }
    bool connected() const { return connected_.load() && allowed_.load(); }

private:
    static void runTask(void *context);
    void run();
    void connect(const RemoteSettings &settings, unsigned revision);
    bool current(unsigned revision) const { return allowed_.load() && revision_.load() == revision; }

    Bridge &bridge_;
    StaticSemaphore_t mutexStorage_{};
    SemaphoreHandle_t mutex_ = xSemaphoreCreateMutexStatic(&mutexStorage_);
    TaskHandle_t task_ = nullptr;
    uint32_t taskAttemptAt_ = 0;
    RemoteSettings settings_{};
    std::atomic<bool> enabled_{false}, allowed_{false}, connected_{false};
    std::atomic<unsigned> revision_{0};
};
}
