#pragma once
#include "openosc/data/memory.hpp"

namespace openosc {
// The application image's static memory use as ld/application.ld links it (Settings > Device > Memory,
// GitHub #458): each RAM bank of the STM32H7B0, then the application's Flash area. Read from linker
// symbols, so it costs no RAM and always matches the running image.
class MemoryLayout {
public:
    static void read(MemoryReport &report);
};
} // namespace openosc
