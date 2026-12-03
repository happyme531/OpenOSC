#pragma once
#include <cstdint>

namespace openosc {
// The application's request to Recovery, kept in DTCM across the jump (0x2001FFC0..0x20020000, 64 bytes):
// magic, ~magic, kind (0 menu, 1 install an image and start it), the CRC-32 of kind and name, the name.
// Recovery before the install request reads only the two magic words and opens its menu; a record whose
// kind or CRC does not check is the menu request too.
class RecoveryRequest {
public:
    static constexpr uint32_t Address = 0x2001ffc0, Magic = 0x52454356;
    static constexpr unsigned NameBytes = 48;
    // A Recovery that acts on an install request carries these words in its image (src/main.cpp, in a
    // .bootstrap section that ld/recovery_common.ld keeps); older ones do not.
    static constexpr uint32_t InstallMarker[4] = {0x5243534f, 0x54534e49, 0x31514552, 0xb7a2a5c4}; // "OSCRINSTREQ1"
    struct Request {
        bool recovery = false; // The application asked for Recovery (the menu, or `install`).
        bool install = false;  // Install /openosc/UPDATE/<name> and start it (a record whose CRC fails is only the menu).
        char name[NameBytes]{};
    };
    // Consumes the request: the whole record is cleared before anything else is looked at.
    static Request take();
    // Writes the record (install: the file name in /openosc/UPDATE to install and start, or nullptr for the
    // menu), the magic words last. restart() posts it and jumps to Recovery.
    static void post(const char *install);
    [[noreturn]] static void restart(const char *install = nullptr);
    static bool available();
    // The Recovery in flash (0x08020000, its 128 KiB) carries InstallMarker: it installs on request.
    static bool installSupported();
};
}
