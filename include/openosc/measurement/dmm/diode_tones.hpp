#pragma once
#include "openosc/measurement/dmm/function.hpp"
#include <cmath>
#include <cstdint>

namespace openosc::dmm {
// Diode tones (GitHub #49): a short sound pattern for a diode-test reading, sent to a Wireless Module
// buzzer. The DMM controller's own beeper is not involved. The bands are approximate: silicon and
// Schottky junctions overlap with temperature and current, and a germanium junction reads like a
// Schottky one.
//   Short     up to 0.100 V, including a small negative input offset: a held tone
//   Junction  0.450 V .. 0.900 V, a typical silicon forward drop: one beep
//   Schottky  above 0.100 V .. below 0.450 V, a likely Schottky drop: two beeps
//   Open      OL (open probes or a reversed junction): arms the next sound
//   Other     readings outside these bands: no sound
enum class DiodeReading : uint8_t { None, Open, Short, Schottky, Junction, Other };

class DiodeTones {
public:
    static constexpr int32_t MinimumMv = -2, ShortToMv = 100, JunctionFromMv = 450, JunctionToMv = 900;
    // Consecutive new readings of one class before it counts: a probe contact settles first.
    static constexpr uint8_t Confirm = 2;
    enum class Tone : uint8_t { None, Short, Junction, Schottky };

    // The class of one reading; None for any other function.
    static DiodeReading classify(const Result &result) {
        if (Functions::identify(result) != Function::Diode) return DiodeReading::None;
        if (result.primary.status == DataStatus::Overload) return DiodeReading::Open;
        if (!result.primary.valid() || result.primary.quantity != Quantity::Voltage)
            return DiodeReading::Other;
        const double mv = std::round(result.primary.si * 1000);
        if (mv < MinimumMv || mv > JunctionToMv) return DiodeReading::Other;
        if (mv <= ShortToMv) return DiodeReading::Short;
        return mv < JunctionFromMv ? DiodeReading::Schottky : DiodeReading::Junction;
    }

    // Each fresh reading counts once. HOLD, REL and invalid data can break confirmation without
    // rearming a contact. If the buzzer is busy, a subsequent fresh reading can offer the tone again.
    Tone update(const Result &live, bool applicable) {
        if (!applicable) { count_ = 0; tracking_ = false; return Tone::None; }
        if (tracking_ && live.sequence == sequence_) return Tone::None;
        const auto reading = classify(live);
        if (reading == DiodeReading::None) { *this = {}; return Tone::None; }
        tracking_ = true;
        sequence_ = live.sequence;
        if (reading != candidate_) { candidate_ = reading; count_ = 0; }
        if (count_ < Confirm) ++count_;
        if (count_ != Confirm) return Tone::None;
        if (reading == DiodeReading::Open) { armed_ = true; return Tone::None; }
        return armed_ ? toneOf(reading) : Tone::None;
    }
    void played() { armed_ = false; }
    bool shorting() const { return count_ == Confirm && candidate_ == DiodeReading::Short; }

private:
    static Tone toneOf(DiodeReading reading) {
        switch (reading) {
        case DiodeReading::Short: return Tone::Short;
        case DiodeReading::Junction: return Tone::Junction;
        case DiodeReading::Schottky: return Tone::Schottky;
        default: return Tone::None;
        }
    }
    uint32_t sequence_ = 0;
    DiodeReading candidate_ = DiodeReading::None;
    uint8_t count_ = 0;
    bool tracking_ = false, armed_ = true;
};
} // namespace openosc::dmm
