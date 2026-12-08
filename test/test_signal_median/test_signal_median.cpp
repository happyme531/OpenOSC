// BLE RSSI median (include/openosc/companion/signal_levels.hpp, used by src/esp32/main/bluetooth.cpp).
#include "openosc/companion/signal_levels.hpp"
#include <unity.h>

using openosc::companion::SignalMedian;

void setUp() {}
void tearDown() {}

namespace {
template <size_t Size, size_t Count> int8_t feed(SignalMedian<Size> &median, const int8_t (&readings)[Count]) {
    int8_t last = 0;
    for (const auto dbm : readings) last = median.add(dbm);
    return last;
}
} // namespace

void test_first_reading_is_reported() {
    SignalMedian<5> median;
    TEST_ASSERT_EQUAL_INT8(-64, median.add(-64));
}

void test_single_fades_are_ignored() {
    // Readings from a steady link at 5 cm: one packet on a faded hop channel reads 30-40 dB low.
    SignalMedian<5> median;
    const int8_t readings[] = {-63, -66, -103, -64, -65, -98, -66, -64};
    for (const auto dbm : readings) TEST_ASSERT_INT8_WITHIN(3, -65, median.add(dbm));
}

void test_two_fades_in_a_window_are_ignored() {
    SignalMedian<5> median;
    const int8_t readings[] = {-62, -64, -63, -84, -85};
    TEST_ASSERT_EQUAL_INT8(-64, feed(median, readings));
}

void test_a_real_drop_shows_after_three_readings() {
    SignalMedian<5> median;
    const int8_t steady[] = {-62, -62, -62, -62, -62};
    feed(median, steady);
    TEST_ASSERT_EQUAL_INT8(-62, median.add(-80));
    TEST_ASSERT_EQUAL_INT8(-62, median.add(-80));
    TEST_ASSERT_EQUAL_INT8(-80, median.add(-80));
}

void test_clear_forgets_the_previous_connection() {
    SignalMedian<5> median;
    const int8_t old[] = {-90, -90, -90, -90, -90};
    feed(median, old);
    median.clear();
    TEST_ASSERT_EQUAL_INT8(-55, median.add(-55));
    TEST_ASSERT_EQUAL_INT8(-55, median.add(-56)); // The stronger of two, not a stale -90.
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_first_reading_is_reported);
    RUN_TEST(test_single_fades_are_ignored);
    RUN_TEST(test_two_fades_in_a_window_are_ignored);
    RUN_TEST(test_a_real_drop_shows_after_three_readings);
    RUN_TEST(test_clear_forgets_the_previous_connection);
    return UNITY_END();
}
