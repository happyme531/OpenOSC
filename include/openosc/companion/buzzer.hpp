#pragma once
#include <cstddef>
#include <cstdint>

namespace openosc::companion {
struct BuzzerNote {
    uint16_t frequencyHz;
    uint16_t durationMs;
};

struct BuzzerStatus {
    bool available = false;
    bool playing = false;
    bool holdAvailable = false;
};

inline constexpr size_t MaxBuzzerNotes = 16;
inline constexpr size_t BuzzerNoteBytes = 4;
inline constexpr unsigned MinBuzzerHz = 100, MaxBuzzerHz = 8000;
inline constexpr unsigned MinBuzzerMs = 10, MaxBuzzerMs = 5000;

inline constexpr bool validBuzzerNote(BuzzerNote note) {
    return (!note.frequencyHz || (note.frequencyHz >= MinBuzzerHz && note.frequencyHz <= MaxBuzzerHz)) &&
           note.durationMs >= MinBuzzerMs && note.durationMs <= MaxBuzzerMs;
}

// Buzzer: notes or rests, with an empty command to stop playback.
// BuzzerHold: one nonzero note refreshed before its duration expires, or empty to release it.
inline void writeBuzzerNote(uint8_t *bytes, BuzzerNote note) {
    bytes[0] = uint8_t(note.frequencyHz);
    bytes[1] = uint8_t(note.frequencyHz >> 8);
    bytes[2] = uint8_t(note.durationMs);
    bytes[3] = uint8_t(note.durationMs >> 8);
}

inline BuzzerNote readBuzzerNote(const uint8_t *bytes) {
    return {uint16_t(bytes[0] | unsigned(bytes[1]) << 8), uint16_t(bytes[2] | unsigned(bytes[3]) << 8)};
}
}
