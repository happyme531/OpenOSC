#pragma once
#include <cstddef>
#include <cstdint>
#include <cstdio>

namespace openosc::companion {
// The fixed offset from UTC the instrument shows and stamps files with (Settings > Wireless Module >
// Time zone). The module delivers UTC; the offset is kept in quarter hours so that +05:45 and +12:45
// fit one byte (Preferences::utcOffsetQuarters). There is no daylight saving rule: choose the offset
// in force. The offsets are those of civil time zones and their daylight-saving offsets, in order from west to east.
struct TimeZone {
    static constexpr int8_t Offsets[] = {-48, -44, -40, -38, -36, -32, -28, -24, -20, -16, -14, -12, -10, -8, -4, 0,
                                         4,   8,   12,  14,  16,  18,  20,  22,  23,  24,  26,  28,  32,  35,
                                         36,  38,  40,  42,  44,  48,  51,  52,  55,  56};
    static constexpr unsigned Count = sizeof Offsets / sizeof *Offsets;
    static constexpr unsigned Utc = 15; // The index of offset 0.
    static_assert(Offsets[Utc] == 0);

    // The index of an offset in Offsets, or Count when it is not one of them.
    static constexpr unsigned index(int quarters) {
        for (unsigned i = 0; i < Count; ++i)
            if (Offsets[i] == quarters) return i;
        return Count;
    }
    static constexpr bool known(int quarters) { return index(quarters) < Count; }
    // The offset for a stored value in minutes (settings.json); an unknown one (a hand-edited file) is UTC.
    static constexpr int8_t fromMinutes(long minutes) {
        return minutes % 15 == 0 && minutes >= -720 && minutes <= 840 && known(int(minutes / 15)) ? int8_t(minutes / 15) : 0;
    }
    static constexpr int minutes(int8_t quarters) { return int(quarters) * 15; }
    // UTC seconds as local seconds; 0 represents an unset or unrepresentable time.
    static constexpr uint32_t local(uint32_t utc, int8_t quarters) {
        if (!utc) return 0;
        const int64_t adjusted = int64_t(utc) + int64_t(quarters) * 900;
        return adjusted > 0 && adjusted <= UINT32_MAX ? uint32_t(adjusted) : 0;
    }
    // "UTC", "UTC+01:00", "UTC-03:30".
    static void format(int8_t quarters, char *out, size_t size) {
        if (!size) return;
        if (!quarters) { std::snprintf(out, size, "UTC"); return; }
        const int total = minutes(quarters), magnitude = total < 0 ? -total : total;
        std::snprintf(out, size, "UTC%c%02d:%02d", total < 0 ? '-' : '+', magnitude / 60, magnitude % 60);
    }
};
}
