// Wireless Module time zone (include/openosc/companion/time_zone.hpp):
// - the offsets run west to east, include UTC at Utc and every quarter-hour zone;
// - local time is UTC plus the offset, and "no time yet" (0) stays 0;
// - a stored value in minutes that is not a zone's offset reads as UTC;
// - the labels read UTC, UTC+01:00, UTC-03:30, UTC+05:45.
#include "openosc/companion/time_zone.hpp"
#include <cstring>
#include <unity.h>

using openosc::companion::TimeZone;

namespace {
void test_offsets_sorted_and_utc_indexed() {
    for (unsigned i = 0; i + 1 < TimeZone::Count; ++i) TEST_ASSERT_TRUE(TimeZone::Offsets[i] < TimeZone::Offsets[i + 1]);
    TEST_ASSERT_EQUAL_INT(0, TimeZone::Offsets[TimeZone::Utc]);
    TEST_ASSERT_EQUAL_INT(-48, TimeZone::Offsets[0]);
    TEST_ASSERT_EQUAL_INT(56, TimeZone::Offsets[TimeZone::Count - 1]);
}
void test_index_finds_listed_offsets_only() {
    for (unsigned i = 0; i < TimeZone::Count; ++i) TEST_ASSERT_EQUAL_UINT(i, TimeZone::index(TimeZone::Offsets[i]));
    TEST_ASSERT_EQUAL_UINT(TimeZone::Count, TimeZone::index(1));
    TEST_ASSERT_FALSE(TimeZone::known(57));
}
void test_local_time() {
    TEST_ASSERT_EQUAL_UINT32(1700003600u, TimeZone::local(1700000000u, 4));
    TEST_ASSERT_EQUAL_UINT32(1700000000u - 12600u, TimeZone::local(1700000000u, -14));
    TEST_ASSERT_EQUAL_UINT32(1700000000u, TimeZone::local(1700000000u, 0));
    TEST_ASSERT_EQUAL_UINT32(0u, TimeZone::local(0, 4));
    TEST_ASSERT_EQUAL_UINT32(0u, TimeZone::local(1, -4));
    TEST_ASSERT_EQUAL_UINT32(0u, TimeZone::local(UINT32_MAX, 4));
}
void test_minutes_round_trip_and_unknown_is_utc() {
    for (unsigned i = 0; i < TimeZone::Count; ++i)
        TEST_ASSERT_EQUAL_INT(TimeZone::Offsets[i], TimeZone::fromMinutes(TimeZone::minutes(TimeZone::Offsets[i])));
    TEST_ASSERT_EQUAL_INT(-10, TimeZone::fromMinutes(-150)); // Newfoundland daylight time.
    TEST_ASSERT_EQUAL_INT(55, TimeZone::fromMinutes(825)); // Chatham daylight time.
    TEST_ASSERT_EQUAL_INT(0, TimeZone::fromMinutes(61));
    TEST_ASSERT_EQUAL_INT(0, TimeZone::fromMinutes(-900));
    TEST_ASSERT_EQUAL_INT(0, TimeZone::fromMinutes(900));
    TEST_ASSERT_EQUAL_INT(0, TimeZone::fromMinutes(15)); // A multiple of 15, but no zone has it.
}
void test_labels() {
    char text[16];
    TimeZone::format(0, text, sizeof text);  TEST_ASSERT_EQUAL_STRING("UTC", text);
    TimeZone::format(4, text, sizeof text);  TEST_ASSERT_EQUAL_STRING("UTC+01:00", text);
    TimeZone::format(-14, text, sizeof text); TEST_ASSERT_EQUAL_STRING("UTC-03:30", text);
    TimeZone::format(23, text, sizeof text); TEST_ASSERT_EQUAL_STRING("UTC+05:45", text);
    TimeZone::format(-48, text, sizeof text); TEST_ASSERT_EQUAL_STRING("UTC-12:00", text);
}
}

void setUp() {}
void tearDown() {}
int main() {
    UNITY_BEGIN();
    RUN_TEST(test_offsets_sorted_and_utc_indexed);
    RUN_TEST(test_index_finds_listed_offsets_only);
    RUN_TEST(test_local_time);
    RUN_TEST(test_minutes_round_trip_and_unknown_is_utc);
    RUN_TEST(test_labels);
    return UNITY_END();
}
