#pragma once
#include <cstdint>

namespace openosc::companion {
class LocalName {
public:
    static constexpr char Host[] = "openosc";
    static bool matchesHttpOrigin(const char *origin, uint32_t ipv4);
    void start();
    void stop();

private:
    bool running_ = false;
};
}
