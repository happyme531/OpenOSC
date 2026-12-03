#include "openosc/board/current.hpp"
#include "openosc/platform/board.hpp"
#include "openosc/platform/input.hpp"
namespace openosc {
namespace {
constexpr board::InputPin PowerKey = board::Current::PowerKey;
constexpr uint32_t PowerMask = PowerKey.pin.mask();
constexpr bool PowerOnPortA = PowerKey.pin.port == board::Port::A;
constexpr uint32_t PowerPull = PowerKey.pull == board::Pull::Down ? GPIO_PULLDOWN
    : PowerKey.pull == board::Pull::Up ? GPIO_PULLUP : GPIO_NOPULL;
static_assert(PowerOnPortA || PowerKey.pin.port == board::Port::C);
#if OPENOSC_BOARD == 152
void keyDelay() {
    const auto start = DWT->CYCCNT;
    const auto cycles = SystemCoreClock / 1000000;
    while (uint32_t(DWT->CYCCNT - start) < cycles) __NOP();
}
#endif
}
void Keypad::initialize() {
    GPIO_InitTypeDef gpio{};
#if OPENOSC_BOARD == 152
    // The keyboard's parallel-to-serial register uses /LOAD=PC1, CLK=PC2, Q=PC3.
    GPIOC->BSRR = GPIO_PIN_1 | (uint32_t(GPIO_PIN_2) << 16);
    gpio.Pin = GPIO_PIN_1 | GPIO_PIN_2;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_Init(GPIOC, &gpio);
    gpio.Pin = GPIO_PIN_3;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOC, &gpio);
    gpio.Pin = PowerMask;
    gpio.Pull = PowerPull;
    HAL_GPIO_Init(GPIOA, &gpio);
#else
    gpio.Mode = GPIO_MODE_INPUT; gpio.Pull = GPIO_PULLUP;
    gpio.Pin = GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_5;
    HAL_GPIO_Init(GPIOC, &gpio);
    gpio.Pin = GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_14;
    HAL_GPIO_Init(GPIOB, &gpio);
#ifdef OPENOSC_APPLICATION
    gpio.Pin = GPIO_PIN_2;
    HAL_GPIO_Init(GPIOB, &gpio);
    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_2;
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin = PowerMask; gpio.Pull = PowerPull;
    HAL_GPIO_Init(PowerOnPortA ? GPIOA : GPIOC, &gpio);
#endif
#endif
}
uint32_t Keypad::read() {
#if OPENOSC_BOARD == 152
    constexpr uint32_t map[16] = {
        F2, F1, F3, Right, Back, RunStop, 0, 0,
        F4, Mode, HoldSave, AutoRange, Left, Down, Menu, Up
    };
    // Give the external shift register time to latch and settle after each edge.
    GPIOC->BSRR = GPIO_PIN_2;
    keyDelay();
    GPIOC->BSRR = uint32_t(GPIO_PIN_1) << 16;
    keyDelay();
    GPIOC->BSRR = GPIO_PIN_1;
    keyDelay();
    uint32_t value = 0;
    for (int bit = 15; bit >= 0; --bit) {
        if (!(GPIOC->IDR & GPIO_PIN_3)) value |= map[bit];
        GPIOC->BSRR = uint32_t(GPIO_PIN_2) << 16;
        if (bit) {
            keyDelay();
            GPIOC->BSRR = GPIO_PIN_2;
            keyDelay();
        }
    }
    if (GPIOA->IDR & PowerMask) value |= Relative;
#else
    const uint32_t c = GPIOC->IDR, b = GPIOB->IDR;
    uint32_t value = (!(c & GPIO_PIN_2) ? uint32_t(F1) : 0U) | (!(c & GPIO_PIN_3) ? uint32_t(F2) : 0U)
        | (!(c & GPIO_PIN_5) ? uint32_t(F3) : 0U) | (!(b & GPIO_PIN_4) ? uint32_t(F4) : 0U)
        | (!(b & GPIO_PIN_7) ? uint32_t(Menu) : 0U)
        | (!(b & GPIO_PIN_3) ? uint32_t(Up) : 0U)
        | (!(b & GPIO_PIN_6) ? uint32_t(Down) : 0U)
        | (!(c & GPIO_PIN_1) ? uint32_t(Left) : 0U)
        | (!(b & GPIO_PIN_14) ? uint32_t(Right) : 0U);
#ifdef OPENOSC_APPLICATION
    const uint32_t a = GPIOA->IDR;
    value |= (!(a & GPIO_PIN_0) ? uint32_t(Mode) : 0U)
        | (!(a & GPIO_PIN_2) ? uint32_t(HoldSave) : 0U)
        | (!(b & GPIO_PIN_2) ? uint32_t(AutoRange) : 0U)
        | (((PowerOnPortA ? a : c) & PowerMask) ? uint32_t(Relative) : 0U);
#endif
#endif
    boot_diagnostics.keys = value;
    return value;
}
uint32_t Keypad::pressed() {
    static uint32_t candidate = 0xffffffff, stable = 0xffffffff, since = 0;
    uint32_t value = read(), now = Board::milliseconds();
    if (value != candidate) { candidate = value; since = now; }
    if (candidate != stable && now - since >= 25) {
        uint32_t result = candidate & ~stable; stable = candidate; return result;
    }
    return 0;
}
}
