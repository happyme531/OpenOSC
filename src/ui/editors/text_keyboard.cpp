#include "openosc/ui/editors/text_keyboard.hpp"
#include "openosc/platform/input.hpp"
#include <cstring>

namespace openosc::ui {
const char *TextKeyboard::characters(Layer layer, unsigned row) {
    // All layers keep the digits in place. The letters and symbols together cover ASCII punctuation.
    static constexpr const char *rows[3][CharacterRows] = {
        {"abcdefghijklm", "nopqrstuvwxyz", "1234567890-_."},
        {"ABCDEFGHIJKLM", "NOPQRSTUVWXYZ", "1234567890-_."},
        {"!\"#$%&'()*+,/", ":;<=>?@[\\]^`{", "1234567890|}~"},
    };
    return rows[unsigned(layer) % 3][row % CharacterRows];
}
void TextKeyboard::begin(unsigned capacity) {
    capacity_ = uint8_t(capacity < Capacity ? capacity : Capacity);
    std::memset(text_, 0, sizeof text_);
    length_ = row_ = column_ = 0;
    layer_ = Layer::Lower;
}
TextKeyboard::Outcome TextKeyboard::type(char c) {
    if (length_ >= capacity_) return Outcome::None;
    text_[length_++] = c;
    text_[length_] = 0;
    return Outcome::Changed;
}
// Between a character row and the actions the frame keeps its place across the screen.
void TextKeyboard::moveRow(int step) {
    const unsigned next = (row_ + Rows + step) % Rows;
    if (next == CharacterRows) column_ = uint8_t(column_ * ActionCount / Columns);
    else if (row_ == CharacterRows) column_ = uint8_t((column_ * Columns + Columns / 2) / ActionCount);
    row_ = uint8_t(next);
}
TextKeyboard::Outcome TextKeyboard::keys(uint32_t keys) {
    if (keys & Keypad::F4) return Outcome::Back;
    Action action = ActionCount;
    if (keys & Keypad::F1) action = Shift;
    else if (keys & Keypad::F2) action = Symbols;
    else if (keys & Keypad::F3) action = Delete;
    else if (keys & Keypad::Menu) {
        if (row_ < CharacterRows) return type(characters(layer_, row_)[column_]);
        action = Action(column_);
    }
    switch (action) {
    case Shift:
        layer_ = layer_ == Layer::Upper ? Layer::Lower : Layer::Upper;
        return Outcome::Changed;
    case Symbols:
        layer_ = layer_ == Layer::Symbols ? Layer::Lower : Layer::Symbols;
        return Outcome::Changed;
    case Space: return type(' ');
    case Delete:
        if (!length_) return Outcome::None;
        text_[--length_] = 0;
        return Outcome::Changed;
    case Done: return Outcome::Done;
    case ActionCount: break;
    }
    const unsigned width = row_ == CharacterRows ? unsigned(ActionCount) : Columns;
    if (keys & Keypad::Up) moveRow(-1);
    else if (keys & Keypad::Down) moveRow(1);
    else if (keys & Keypad::Left) column_ = uint8_t((column_ + width - 1) % width);
    else if (keys & Keypad::Right) column_ = uint8_t((column_ + 1) % width);
    else return Outcome::None;
    return Outcome::Changed;
}
} // namespace openosc::ui
