#if OPENOSC_BOARD == 152
#include "openosc/display/display.hpp"
#include "openosc/platform/board.hpp"
#include "openosc/platform/clocks.hpp"
#include "openosc/platform/power.hpp"
#include <initializer_list>

namespace openosc {
namespace {
// FMC A16 is the panel's command/data select on the 16-bit bus.
auto &command = *reinterpret_cast<volatile uint16_t *>(0x6001fffe);
auto &data = *reinterpret_cast<volatile uint16_t *>(0x60020000);
const void *front = nullptr;
bool scanning = false;

void setup(uint16_t index, std::initializer_list<uint8_t> values) {
    command = index;
    for (uint8_t value : values) data = value;
}

void initPanel() {
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_FMC_CLK_ENABLE();
    GPIO_InitTypeDef pins{};
    pins.Mode = GPIO_MODE_AF_PP;
    pins.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    pins.Alternate = GPIO_AF12_FMC;
    pins.Pin = 0xcf33; // D0/1, D4/5, D8–11, D14/15
    HAL_GPIO_Init(GPIOD, &pins);
    pins.Pin = 0xff80; // E7–15
    HAL_GPIO_Init(GPIOE, &pins);
    pins.Pin = GPIO_PIN_7; // FMC_NE1
    pins.Alternate = GPIO_AF9_FMC;
    HAL_GPIO_Init(GPIOC, &pins);

    // Factory FMC bank 1 configuration. The panel uses asynchronous writes.
    FMC_Bank1_R->BTCR[0] = 0x00001090;
    FMC_Bank1_R->BTCR[1] = 0x0def0f0f;
    FMC_Bank1_R->BTCR[0] = 0x80001091;
    pins.Pin = GPIO_PIN_13;
    pins.Mode = GPIO_MODE_OUTPUT_PP;
    pins.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    HAL_GPIO_Init(GPIOC, &pins);
    Board::delay(10);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
    Board::delay(25);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    Board::delay(120);
    setup(0x11, {});
    Board::delay(120);
    setup(0xb2, {0x0c, 0x0c, 0x00, 0x33, 0x33});
    setup(0x36, {0xb0});
    setup(0x3a, {0x05});
    setup(0xb7, {0x56});
    setup(0xbb, {0x14});
    setup(0xc0, {0x2c});
    setup(0xc2, {0x01});
    setup(0xc3, {0x0f});
    setup(0xc6, {0x0f});
    setup(0xd0, {0xa4, 0xa1});
    setup(0xd6, {0xa1});
    setup(0xe0, {0xf0, 0x1b, 0x1b, 0x08, 0x06, 0x12, 0x35, 0x43, 0x49, 0x36, 0x10, 0x12, 0x2c, 0x33});
    setup(0xe1, {0xf0, 0x12, 0x1c, 0x0c, 0x08, 0x05, 0x34, 0x33, 0x49, 0x37, 0x13, 0x14, 0x2e, 0x34});
    setup(0x21, {});
    setup(0x29, {});
}
}

bool Display::initialize(bool bootLogo) {
    PowerControl::backlight(false);
#ifndef OPENOSC_APPLICATION
    if (!ClockControl::configureDisplayClock()) return false;
#endif
    initPanel();
    scanning = true;
    if (bootLogo) {
        bootStyle_ = boot_splash::choose();
        boot_splash::draw(bootStyle_, reinterpret_cast<uint16_t *>(FrameAddress));
    } else {
        clear();
    }
    present();
    PowerControl::backlight(true);
    return true;
}

void Display::writeFrame(const void *frame) {
    front = frame;
    if (!scanning) return;
    setup(0x2a, {0, 0, (Width - 1) >> 8, (Width - 1) & 255});
    setup(0x2b, {0, 0, 0, Height - 1});
    command = 0x2c;
    const auto *pixels = static_cast<const uint16_t *>(frame);
    for (unsigned row = 0; row < Height; ++row) {
        for (unsigned x = 0; x < Width; ++x) data = *pixels++;
        Board::service();
    }
    __DSB();
}

void Display::present() { writeFrame(reinterpret_cast<const void *>(FrameAddress)); }
void Display::stopPanel() { scanning = false; }
bool Display::panelActive() { return scanning; }
bool Display::restart(const void *frame) { scanning = true; writeFrame(frame); return true; }
bool Display::scanningBootBuffer(uint32_t frame) {
    return scanning && front == reinterpret_cast<const void *>(frame);
}
void Display::offerBootFrame() const {}
bool Display::takeBootFrame(boot_splash::Style *style) {
    if (style) *style = boot_splash::Style::Count;
    return false;
}
}
#endif
