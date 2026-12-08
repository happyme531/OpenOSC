// Diode tones (include/openosc/measurement/dmm/diode_tones.hpp, GitHub #49).
#include "openosc/measurement/dmm/diode_tones.hpp"
#include <cstdlib>
#include <cstring>
#include <unity.h>

using namespace openosc;
using namespace openosc::dmm;
using Tone = DiodeTones::Tone;

void setUp() {}
void tearDown() {}

namespace {
uint32_t sequence = 0;
// A diode reading as the decoder gives it: three decimals of V, or OL.
Result diode(const char *text, Kind kind = Kind::Diode) {
    Result result;
    result.kind = kind;
    result.sequence = ++sequence;
    std::strcpy(result.unit, "V");
    std::strcpy(result.mainText, text);
    result.decimals = 3;
    result.primary.quantity = Quantity::Voltage;
    if (!std::strcmp(text, "OL")) result.primary.status = DataStatus::Overload;
    else { result.primary.status = DataStatus::Ok; result.primary.si = std::atof(text); }
    return result;
}
Result open() { return diode("OL"); }
// Readings fed in turn; the tones they produce, in order, without the Nones.
struct Feed {
    DiodeTones tones;
    Tone last = Tone::None;
    unsigned count = 0;
    Tone feed(const Result &result, bool applicable = true) {
        const auto tone = tones.update(result, applicable);
        if (tone != Tone::None) { tones.played(); last = tone; ++count; }
        return tone;
    }
    void twice(const char *text) { feed(diode(text)); feed(diode(text)); }
    void opened() { feed(open()); feed(open()); }
};
} // namespace

void test_classify_bands() {
    TEST_ASSERT_EQUAL(int(DiodeReading::Open), int(DiodeTones::classify(open())));
    TEST_ASSERT_EQUAL(int(DiodeReading::Short), int(DiodeTones::classify(diode("0.000"))));
    TEST_ASSERT_EQUAL(int(DiodeReading::Short), int(DiodeTones::classify(diode("0.100"))));
    TEST_ASSERT_EQUAL(int(DiodeReading::Schottky), int(DiodeTones::classify(diode("0.101"))));
    TEST_ASSERT_EQUAL(int(DiodeReading::Schottky), int(DiodeTones::classify(diode("0.449"))));
    TEST_ASSERT_EQUAL(int(DiodeReading::Junction), int(DiodeTones::classify(diode("0.450"))));
    TEST_ASSERT_EQUAL(int(DiodeReading::Junction), int(DiodeTones::classify(diode("0.900"))));
    TEST_ASSERT_EQUAL(int(DiodeReading::Other), int(DiodeTones::classify(diode("0.901"))));
    TEST_ASSERT_EQUAL(int(DiodeReading::Other), int(DiodeTones::classify(diode("1.850")))); // An LED.
    TEST_ASSERT_EQUAL(int(DiodeReading::Other), int(DiodeTones::classify(diode("-0.600")))); // Negative.
    TEST_ASSERT_EQUAL(int(DiodeReading::Junction), int(DiodeTones::classify(diode("0.612", Kind::DiodeWithBeeper))));
}

void test_short_allows_residual_voltage_on_the_probes() {
    const char *shortReadings[] = {"-0.002", "-0.000", "0.001", "0.002", "0.003"};
    for (const char *text : shortReadings)
        TEST_ASSERT_EQUAL_MESSAGE(int(DiodeReading::Short), int(DiodeTones::classify(diode(text))), text);
    TEST_ASSERT_EQUAL(int(DiodeReading::Other), int(DiodeTones::classify(diode("-0.003"))));
}

void test_other_functions_and_unreadable_readings() {
    auto dc = diode("0.000");
    dc.kind = Kind::Dc;
    TEST_ASSERT_EQUAL(int(DiodeReading::None), int(DiodeTones::classify(dc)));
    auto continuity = diode("0.000");
    continuity.kind = Kind::Continuity;
    TEST_ASSERT_EQUAL(int(DiodeReading::None), int(DiodeTones::classify(continuity)));
    auto blank = diode("0.000");
    blank.primary.status = DataStatus::NoReading;
    TEST_ASSERT_EQUAL(int(DiodeReading::Other), int(DiodeTones::classify(blank)));
}

void test_one_tone_per_contact_after_open() {
    Feed f;
    f.opened();
    TEST_ASSERT_EQUAL(int(Tone::None), int(f.feed(diode("0.612")))); // The first reading of a contact waits.
    TEST_ASSERT_EQUAL(int(Tone::Junction), int(f.feed(diode("0.613"))));
    for (int i = 0; i < 10; ++i) f.feed(diode("0.613")); // A stable diode never repeats.
    f.twice("0.300");                                     // Nor a drift into another band.
    TEST_ASSERT_EQUAL_UINT(1, f.count);
    f.opened();
    f.twice("0.300");
    TEST_ASSERT_EQUAL(int(Tone::Schottky), int(f.last));
    f.opened();
    f.twice("0.000");
    TEST_ASSERT_EQUAL(int(Tone::Short), int(f.last));
    TEST_ASSERT_EQUAL_UINT(3, f.count);
}

void test_initial_contact_counts_once() {
    Feed f;
    f.twice("0.612"); // Already on a diode when the function, the setting or the screen came up.
    TEST_ASSERT_EQUAL_UINT(1, f.count);
    f.twice("0.612");
    TEST_ASSERT_EQUAL_UINT(1, f.count);
    f.opened();
    f.twice("0.612");
    TEST_ASSERT_EQUAL_UINT(2, f.count);
}

void test_single_readings_do_not_count() {
    Feed f;
    f.opened();
    f.feed(diode("0.612"));
    f.feed(diode("1.200")); // Contact bounce: no two readings agree.
    f.feed(diode("0.300"));
    f.feed(open());
    f.feed(diode("0.000"));
    TEST_ASSERT_EQUAL_UINT(0, f.count);
    f.feed(diode("0.000"));
    TEST_ASSERT_EQUAL(int(Tone::Short), int(f.last));
    // A lone OL within a contact does not arm another tone.
    f.feed(open());
    f.twice("0.000");
    TEST_ASSERT_EQUAL_UINT(1, f.count);
}

void test_a_repeated_packet_counts_once() {
    Feed f;
    f.opened();
    const auto same = diode("0.612");
    for (int i = 0; i < 5; ++i) f.feed(same); // A stale reading seen on every pass.
    TEST_ASSERT_EQUAL_UINT(0, f.count);
}

void test_reverse_and_unclassified_stay_silent() {
    Feed f;
    f.opened();
    f.opened(); // A reversed junction reads OL.
    f.twice("-0.600");
    f.twice("1.850");
    f.twice("0.950");
    TEST_ASSERT_EQUAL_UINT(0, f.count);
}

void test_unusable_readings_break_confirmation_without_rearming() {
    Feed f;
    f.feed(diode("0.612"));
    // HOLD, REL and stale readings cannot complete a contact.
    TEST_ASSERT_EQUAL(int(Tone::None), int(f.feed(diode("0.612"), false)));
    TEST_ASSERT_EQUAL(int(Tone::None), int(f.feed(diode("0.612"), false)));
    TEST_ASSERT_EQUAL(int(Tone::None), int(f.feed(diode("0.612"))));
    TEST_ASSERT_EQUAL(int(Tone::Junction), int(f.feed(diode("0.612"))));
    f.feed(diode("0.612"), false);
    f.twice("0.612");
    TEST_ASSERT_EQUAL_UINT(1, f.count);
    f.opened();
    f.twice("0.612");
    TEST_ASSERT_EQUAL_UINT(2, f.count);
    auto dc = diode("0.612");
    dc.kind = Kind::Dc;
    TEST_ASSERT_EQUAL(int(Tone::None), int(f.feed(dc)));
}

void test_busy_buzzer_retries_only_with_fresh_contact() {
    DiodeTones tones;
    TEST_ASSERT_EQUAL(int(Tone::None), int(tones.update(diode("0.000"), true)));
    const auto confirmed = diode("0.000");
    TEST_ASSERT_EQUAL(int(Tone::Short), int(tones.update(confirmed, true)));
    TEST_ASSERT_EQUAL(int(Tone::None), int(tones.update(confirmed, true)));
    TEST_ASSERT_EQUAL(int(Tone::Short), int(tones.update(diode("0.000"), true)));
    TEST_ASSERT_EQUAL(int(Tone::None), int(tones.update(open(), true)));
    TEST_ASSERT_EQUAL(int(Tone::None), int(tones.update(diode("0.000"), true)));
    TEST_ASSERT_EQUAL(int(Tone::Short), int(tones.update(diode("0.000"), true)));
    tones.played();
    TEST_ASSERT_EQUAL(int(Tone::None), int(tones.update(diode("0.000"), true)));
}

void test_continuous_short_releases_on_open_or_unusable_reading() {
    Feed f;
    f.feed(diode("0.001"));
    TEST_ASSERT_FALSE(f.tones.shorting());
    f.feed(diode("0.001"));
    TEST_ASSERT_TRUE(f.tones.shorting());
    f.feed(diode("0.002"));
    TEST_ASSERT_TRUE(f.tones.shorting());
    f.feed(open());
    TEST_ASSERT_FALSE(f.tones.shorting());
    f.twice("0.001");
    TEST_ASSERT_TRUE(f.tones.shorting());
    f.feed(diode("0.001"), false);
    TEST_ASSERT_FALSE(f.tones.shorting());
    f.twice("0.001");
    TEST_ASSERT_TRUE(f.tones.shorting());
    f.feed(diode("0.612"));
    TEST_ASSERT_FALSE(f.tones.shorting());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_classify_bands);
    RUN_TEST(test_short_allows_residual_voltage_on_the_probes);
    RUN_TEST(test_other_functions_and_unreadable_readings);
    RUN_TEST(test_one_tone_per_contact_after_open);
    RUN_TEST(test_initial_contact_counts_once);
    RUN_TEST(test_single_readings_do_not_count);
    RUN_TEST(test_a_repeated_packet_counts_once);
    RUN_TEST(test_reverse_and_unclassified_stay_silent);
    RUN_TEST(test_unusable_readings_break_confirmation_without_rearming);
    RUN_TEST(test_busy_buzzer_retries_only_with_fresh_contact);
    RUN_TEST(test_continuous_short_releases_on_open_or_unusable_reading);
    return UNITY_END();
}
