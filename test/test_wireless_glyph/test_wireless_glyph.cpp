// The status bar's wireless glyph (companion::wirelessGlyph): whether a module is fitted, the link's state
// and the module's Wi-Fi status mapped to Hidden, Joining, Idle, Connected or AccessPoint, without hardware.
#include "openosc/companion/wireless_glyph.hpp"
#include <initializer_list>
#include <unity.h>

using namespace openosc::companion;
using State = Link::State;

void setUp() {}
void tearDown() {}

namespace {
Link::Status status(Mode mode, uint8_t flags = 0) {
    Link::Status s;
    s.mode = mode;
    s.flags = flags;
    return s;
}
void expect(Wireless expected, State state, const Link::Status &s, bool installed = true) {
    TEST_ASSERT_EQUAL_UINT8(uint8_t(expected), uint8_t(wirelessGlyph(installed, state, s)));
}
} // namespace

// No module fitted (the default): no glyph in any state, whatever the last status says.
void test_hidden_without_module() {
    for (State state : {State::Off, State::Starting, State::On, State::Stopping, State::Unavailable, State::Debug}) {
        expect(Wireless::Hidden, state, status(Mode::Station, Flag::Connected), false);
        expect(Wireless::Hidden, state, status(Mode::AccessPoint), false);
        expect(Wireless::Hidden, state, status(Mode::Off), false);
    }
}

// A fitted module whose link is not On (or the development Debug state): the muted disconnected glyph,
// whatever the last status says. Power off (State::Off) hides the glyph entirely instead.
void test_idle_unless_link_on() {
    const auto connected = status(Mode::Station, Flag::Connected);
    for (State state : {State::Starting, State::Stopping, State::Unavailable})
        expect(Wireless::Idle, state, connected);
    expect(Wireless::Hidden, State::Off, connected);
    expect(Wireless::Connected, State::On, connected);
    expect(Wireless::Connected, State::Debug, connected);
}

// Wi-Fi off (BLE alone): disconnected, even with stale flags.
void test_idle_when_wifi_off() {
    expect(Wireless::Idle, State::On, status(Mode::Off));
    expect(Wireless::Idle, State::On, status(Mode::Off, Flag::Connected | Flag::Ble));
}

void test_station_states() {
    expect(Wireless::Idle, State::On, status(Mode::Station));
    expect(Wireless::Idle, State::On, status(Mode::Station, Flag::Ble | Flag::Tcp | Flag::TimeValid));
    expect(Wireless::Joining, State::On, status(Mode::Station, Flag::Joining));
    expect(Wireless::Joining, State::On, status(Mode::Station, Flag::Scanning));
    expect(Wireless::Connected, State::On, status(Mode::Station, Flag::Connected));
    // Connected wins over a scan the module runs while it stays joined.
    expect(Wireless::Connected, State::On, status(Mode::Station, Flag::Connected | Flag::Scanning));
}

// The module's own network: always the full accent glyph, whatever the station flags say.
void test_access_point() {
    expect(Wireless::AccessPoint, State::On, status(Mode::AccessPoint));
    expect(Wireless::AccessPoint, State::On, status(Mode::AccessPoint, Flag::Scanning));
    expect(Wireless::Idle, State::Starting, status(Mode::AccessPoint));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_hidden_without_module);
    RUN_TEST(test_idle_unless_link_on);
    RUN_TEST(test_idle_when_wifi_off);
    RUN_TEST(test_station_states);
    RUN_TEST(test_access_point);
    return UNITY_END();
}
