#pragma once
#include <cstddef>
#include <cstdint>

namespace openosc::ui {
// An on-screen keyboard for a line of printable ASCII (a Wi-Fi password): three rows of 13 characters
// and a row of actions. The arrows move the frame, MENU types the framed key; F1 shifts, F2 switches to
// the symbols, F3 deletes the last character and F4 goes back. Every character from ' ' to '~' is on it.
class TextKeyboard {
public:
    enum class Layer : uint8_t { Lower, Upper, Symbols };
    enum Action : uint8_t { Shift, Symbols, Space, Delete, Done, ActionCount };
    enum class Outcome : uint8_t { None, Changed, Done, Back };
    static constexpr unsigned Columns = 13, CharacterRows = 3, Rows = CharacterRows + 1, Capacity = 63;

    void begin(unsigned capacity = Capacity);
    Outcome keys(uint32_t keys);
    const char *text() const { return text_; }
    unsigned length() const { return length_; }
    unsigned capacity() const { return capacity_; }
    Layer layer() const { return layer_; }
    unsigned row() const { return row_; }
    unsigned column() const { return column_; } // An action's index on the last row.
    static const char *characters(Layer layer, unsigned row); // `Columns` characters.

private:
    Outcome type(char c);
    void moveRow(int step);
    char text_[Capacity + 1]{};
    uint8_t length_ = 0, capacity_ = Capacity, row_ = 0, column_ = 0;
    Layer layer_ = Layer::Lower;
};
} // namespace openosc::ui
