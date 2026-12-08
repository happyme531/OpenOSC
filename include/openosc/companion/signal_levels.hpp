#pragma once
#include <algorithm>
#include <cstddef>
#include <cstdint>

namespace openosc::companion {
inline constexpr int8_t SignalUnavailable = -128;

struct SignalLevels {
    int8_t wifi = SignalUnavailable;
    int8_t ble = SignalUnavailable;
    uint8_t apClients = 0;
};

enum class SignalQuality { Unavailable, Good, Fair, Weak };
constexpr bool signalValid(int dbm) { return dbm > SignalUnavailable && dbm <= 0; }
constexpr SignalQuality signalQuality(int dbm) {
    if (!signalValid(dbm)) return SignalQuality::Unavailable;
    if (dbm >= -60) return SignalQuality::Good;
    return dbm >= -75 ? SignalQuality::Fair : SignalQuality::Weak;
}
// The median of the last Size readings: a few outliers in a row leave it unchanged.
template <size_t Size> class SignalMedian {
public:
    static_assert(Size % 2 == 1, "an odd window has a middle reading");
    void clear() { count_ = next_ = 0; }
    int8_t add(int8_t dbm) {
        readings_[next_] = dbm;
        next_ = (next_ + 1) % Size;
        if (count_ < Size) ++count_;
        int8_t sorted[Size];
        std::copy_n(readings_, count_, sorted);
        std::nth_element(sorted, sorted + count_ / 2, sorted + count_);
        return sorted[count_ / 2];
    }

private:
    int8_t readings_[Size]{};
    size_t count_ = 0, next_ = 0;
};
}
