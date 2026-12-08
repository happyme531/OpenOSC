#pragma once
#include "openosc/settings/preferences.hpp"
#include <cstddef>

namespace openosc {
class PreferencesJson {
public:
    // Compact formatting fits the file with all custom appearances, decoders and Scope
    // shortcuts. Use it when pretty formatting exceeds this limit. Storage uses the shared JSON text lease
    // (JsonWorkspace::TextCapacity, 10241 bytes; preferences_file.cpp asserts it fits).
    static constexpr size_t MaxBytes = 4800;
    // The slot and string budgets share one pool within the existing STM32 allocation.
    // The reference setting uses one more slot and its key from the previous string reserve, as do the
    // Scope's and the DMM's Adjustment pop-ups (GitHub #395, #418): their slots take 48 string bytes.
    // The optional companion object uses part of the shared reserve. The layout tests check
    // combined slot and string headroom without enlarging the SRAM4 workspace.
    static constexpr size_t DocumentSlots = 343, StringBytes = 3360, StringReserve = 136;
    static bool parse(const char* input, size_t bytes, Preferences& output);
    static size_t encode(const Preferences& values, char* output, size_t capacity,bool pretty=true);
};
}
