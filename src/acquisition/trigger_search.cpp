#include "openosc/acquisition/analysis.hpp"
#include "openosc/acquisition/trigger_qualifier.hpp"
#include <algorithm>

namespace openosc::scope {
namespace {
// The sides of one edge: it starts on or below the level (rising; above, falling), crosses past it,
// and with reject is armed by a code at or beyond armLevel() on the starting side.
struct Sides {
    bool rising;
    int level, arm;
    explicit Sides(const TriggerSettings &s) : rising(s.edge == Edge::Rising), level(s.level), arm(s.armLevel()) {}
    __attribute__((always_inline)) bool starting(int v) const { return rising ? v <= level : v >= level; }
    __attribute__((always_inline)) bool arming(int v) const { return rising ? v <= arm : v >= arm; }
};
// Whether the starting-side run ending at `last` holds an arming code. When an edge must
// be confirmed by two samples, an isolated sample past the level does not end the run.
template<bool ConfirmAfter = false>
__attribute__((noinline)) bool armedBefore(const FrameView &frame, Channel channel, const Sides &sides, uint32_t last) {
    bool past = false;
    for (uint32_t i = last + 1; i-- > 0;) {
        int16_t v;
        if (!frame.signedCode(channel, i, v)) return false;
        const bool starting = sides.starting(v);
        if (!starting && (!ConfirmAfter || past)) return false;
        if (starting && sides.arming(v)) return true;
        past = !starting;
    }
    return false;
}
// Recheck the distance between runs. A block resolves the frame layout once for its samples.
constexpr uint32_t ScanRun = 512;
enum class Confirmation { None, After, Both };
// Edges in [first, last] (index i means samples i-1 -> i), the one nearest target, ties to the
// lower index: exactly what a single forward pass over the same indices keeps, the arming of a run
// begun before the window included. `earliest`: the first edge, returned at once (find()).
// The codes come in runs (Cursor::run: the layout resolved once per run); a falling edge is a
// rising one of the negated codes, so each point makes one comparison with the level.
template<Confirmation Confirm = Confirmation::None, bool Earliest = false>
bool scan(const FrameView &frame, const TriggerSettings &s, uint32_t first, uint32_t last, uint32_t target,
          uint32_t &index, uint32_t &distance) {
    const Sides sides(s);
    auto reader = frame.cursor(s.channel, first - 1);
    int16_t code;
    if (!reader.next(code)) return false;
    const int sign = sides.rising ? 1 : -1, level = sign * sides.level, arm = sign * sides.arm;
    int previous = sign * code;
    // armed: an arming code in the current starting-side run; known: that run began in the window.
    bool armed = previous <= level && previous <= arm;
    bool known = Confirm != Confirmation::After && previous > level;
    bool found = false;
    uint32_t i = first;
    const auto point = [&](int16_t c) __attribute__((always_inline)) {
        const int value = sign * c;
        bool isolated = false;
        if (__builtin_expect(previous <= level && value > level, 0)) {
            const auto confirmed = [&] {
                if constexpr (Confirm == Confirmation::None) return true;
                int16_t after;
                if (!frame.signedCode(s.channel, i + 1, after) || sides.starting(after)) return false;
                if constexpr (Confirm == Confirmation::After) return true;
                int16_t before;
                return frame.signedCode(s.channel, i - 2, before) && sides.starting(before);
            };
            const bool supported = confirmed();
            // The two ADCs can cross the level at different instants. A single sample from
            // the leading ADC leaves Noise Reject armed until the trailing ADC crosses too.
            isolated = Confirm == Confirmation::After && !supported;
            if (supported && !armed && !known)
                armed = armedBefore<Confirm == Confirmation::After>(frame, s.channel, sides, first - 1);
            if (armed && supported) {
                if constexpr (Earliest) {
                    index = i; found = true;
                } else {
                    const uint32_t delta = i > target ? i - target : target - i;
                    if (delta < distance) {
                        index = i; distance = delta; found = true;
                    }
                }
            }
        }
        if (value <= level) armed = armed || value <= arm;
        else if (!isolated) { armed = false; known = true; }
        previous = value; ++i;
    };
    if constexpr (Earliest || Confirm != Confirmation::None) {
        // Small stability windows and the first edge need no lookahead past their answer.
        while (i <= last) {
            if (!reader.next(code)) return false;
            point(code);
            if (Earliest && found) break;
        }
    } else {
        while (i <= last) {
            const uint32_t n = std::min(last - i + 1, ScanRun);
            if (reader.run(n, point) != n) return false;
            // Later indices are at least i - target away. A tie keeps the earlier edge.
            if (found && i > target && i - target >= distance) break;
        }
    }
    return found;
}
} // namespace
bool TriggerSearch::nearestStablePair(const FrameView &frame, const TriggerSettings &settings, uint32_t target,
                                      uint32_t first, uint32_t last, uint32_t &index) {
    const uint32_t samples = frame.metadata().samples;
    if (!settings.valid() || settings.qualified() || !frame.valid() || samples < 4) return false; // Edges only.
    first = std::max<uint32_t>(first, 2);
    last = std::min(last, samples - 2);
    uint32_t distance = UINT32_MAX;
    return first <= last && scan<Confirmation::Both>(frame, settings, first, last, target, index, distance);
}
bool TriggerSearch::find(const FrameView &frame, const TriggerSettings &settings, uint32_t &index) {
    if (!settings.valid() || !frame.valid() || frame.metadata().samples < 2) return false;
    if (settings.qualified()) return TriggerQualifier::find(frame, settings, index);
    return firstEdge(frame, settings, 1, frame.metadata().samples - 1, index);
}
bool TriggerSearch::firstEdge(const FrameView &frame, const TriggerSettings &settings, uint32_t first,
                              uint32_t last, uint32_t &index, bool confirmAfter) {
    const uint32_t samples = frame.metadata().samples;
    if (!settings.valid() || settings.qualified() || !frame.valid() || samples < 2) return false;
    uint32_t distance = UINT32_MAX;
    first = std::max<uint32_t>(first, 1);
    last = std::min(last, samples - (confirmAfter ? 2 : 1));
    if (first > last) return false;
    return confirmAfter ? scan<Confirmation::After, true>(frame, settings, first, last, first, index, distance)
                        : scan<Confirmation::None, true>(frame, settings, first, last, first, index, distance);
}
// The nearest edge to target among the edges at indices first..last (the whole record by default),
// found from the target outwards: windows of radius 1024, 4096, ... clipped to first..last, until
// one holds an edge no farther than its radius (every closer index was examined) or the window is
// the whole range. The result equals one pass over every index of the range; its cost follows the
// distance to the edge, and a full pass of the range remains only to prove there is none.
bool TriggerSearch::nearest(const FrameView &frame, const TriggerSettings &settings, uint32_t target, uint32_t &index) {
    return nearest(frame, settings, target, 1, UINT32_MAX, index);
}
bool TriggerSearch::nearest(const FrameView &frame, const TriggerSettings &settings, uint32_t target, uint32_t first,
                            uint32_t last, uint32_t &index) {
    if (!settings.valid() || !frame.valid()) return false;
    const uint32_t samples = frame.metadata().samples;
    if (samples < 2) return false;
    if (settings.qualified()) { // One pass from the record's start: a candidate begins before its point.
        TriggerQualifier::Window window{first, last};
        TriggerQualifier::nearest(frame, settings, target, &window, 1);
        if (window.found) index = window.index;
        return window.found;
    }
    first = std::max<uint32_t>(first, 1); last = std::min(last, samples - 1); // Edge i: samples i-1 -> i.
    if (first > last) return false;
    target = std::clamp(target, first, last);
    for (uint64_t radius = 1024;; radius *= 4) {
        const uint32_t from = uint32_t(std::max<int64_t>(first, int64_t(target) - int64_t(radius)));
        const uint32_t to = uint32_t(std::min<uint64_t>(last, target + radius));
        uint32_t distance = UINT32_MAX, at = 0;
        const bool found = scan(frame, settings, from, to, target, at, distance);
        if ((found && distance <= radius) || (from == first && to == last)) {
            if (found) index = at;
            return found;
        }
    }
}
} // namespace openosc::scope
