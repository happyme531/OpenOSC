#pragma once
#include <cstddef>
#include <cstdint>

namespace openosc::boot_splash {
struct Image {
    const uint16_t *colors;
    const uint8_t *commands;
    size_t size;
};

void draw(uint16_t *frame);
} // namespace openosc::boot_splash
