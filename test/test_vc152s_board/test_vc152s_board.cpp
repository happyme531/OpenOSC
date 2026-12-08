#include "openosc/acquisition/counter_window.hpp"
#include "openosc/generator/module_link.hpp"
#include "openosc/settings/preferences_json.hpp"
#include <initializer_list>
#include <unity.h>

using namespace openosc;

void setUp() {}
void tearDown() {}

void test_generator_finishes_on_transmit_and_sends_queued_off() {
    generator::ModuleLink link;
    generator::ModuleWave::Frame frame{};
    link.submit(frame);
    link.begin(0);
    link.submitOff(frame);
    TEST_ASSERT_TRUE(link.sent(534));
    TEST_ASSERT_TRUE(link.due());
    link.begin(534);
    TEST_ASSERT_TRUE(link.currentOff());
    TEST_ASSERT_TRUE(link.sent(1068));
    TEST_ASSERT_FALSE(link.busy());
}

void test_single_counter_follows_route_without_waiting_for_absent_input() {
    scope::CounterWindow window;
    uint32_t counts[2]{}, cycles = 0;
    for (auto source : {scope::Channel::Ch1, scope::Channel::Ch2}) {
        window.begin(counts, cycles, cycles / 1000, 1000000, 200000000);
        TEST_ASSERT_FALSE(window.snapshot().channels[0].valid);
        TEST_ASSERT_FALSE(window.snapshot().channels[1].valid);
        unsigned edges = source == scope::Channel::Ch1 ? 2000 : 4000;
        for (unsigned step = 0; step < scope::CounterLadder::Steps; ++step) {
            counts[0] += edges;
            cycles += 20000;
            TEST_ASSERT_TRUE(window.observe(counts, cycles, cycles / 1000, source));
        }
        const auto &channels = window.snapshot().channels;
        TEST_ASSERT_TRUE(channels[unsigned(source)].valid);
        TEST_ASSERT_DOUBLE_WITHIN(0.01, edges * 50.0, channels[unsigned(source)].hertz);
        TEST_ASSERT_FALSE(channels[1 - unsigned(source)].valid);
    }
}

void test_legacy_generator_settings_preserve_other_preferences() {
    const char json[] = R"({"schema":1,"display":{"brightness":85},
        "scope":{"timebase_ns":500000},"multimeter":{"function":"resistance"},
        "generator":{"shape":"square","frequency_millihz":500,"duty_permille":0,"amplitude_mv":3100}})";
    Preferences prefs;
    TEST_ASSERT_TRUE(PreferencesJson::parse(json, sizeof(json) - 1, prefs));
    TEST_ASSERT_EQUAL_UINT8(85, prefs.brightness);
    TEST_ASSERT_EQUAL_UINT64(500000, prefs.timebaseNs);
    TEST_ASSERT_EQUAL_STRING("resistance", MeterFunctions[prefs.meterFunction].key);
    TEST_ASSERT_EQUAL_UINT64(1000, prefs.generatorMillihertz);
    TEST_ASSERT_EQUAL_UINT16(10, prefs.generatorDutyPermille);
    TEST_ASSERT_EQUAL_UINT16(3000, prefs.generatorAmplitudeMillivolts);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_generator_finishes_on_transmit_and_sends_queued_off);
    RUN_TEST(test_single_counter_follows_route_without_waiting_for_absent_input);
    RUN_TEST(test_legacy_generator_settings_preserve_other_preferences);
    return UNITY_END();
}
