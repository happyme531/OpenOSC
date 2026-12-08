#pragma once
#include "openosc/companion/buzzer.hpp"

namespace openosc::companion {
class Buzzer {
public:
    bool play(const uint8_t *data, size_t size, uint32_t now);
    bool hold(const uint8_t *data, size_t size, uint32_t now);
    bool playing() const { return count_ || heldFrequency_; }
    void poll(uint32_t now);
    void stop();

private:
    bool startNote(uint32_t now);
    bool output(unsigned frequencyHz);

    BuzzerNote notes_[MaxBuzzerNotes]{};
    size_t count_ = 0, index_ = 0;
    uint32_t deadline_ = 0;
    uint16_t heldFrequency_ = 0;
    bool configured_ = false;
};
}
