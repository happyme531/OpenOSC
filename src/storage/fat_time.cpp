#if defined(__arm__)
#include "ff.h"
#if defined(OPENOSC_APPLICATION)
#include "openosc/companion/link.hpp"
#include "openosc/platform/board.hpp"
#include <time.h>
#endif

extern "C" DWORD get_fattime() {
#if defined(OPENOSC_APPLICATION)
    using namespace openosc;
    // FAT stores the wall clock: the module's UTC moved by the chosen time zone (Wireless Module > Time zone).
    const time_t seconds = companion::link().localTime(Board::milliseconds());
    struct tm local{};
    if (seconds > 0 && gmtime_r(&seconds, &local) && local.tm_year >= 80 && local.tm_year <= 207)
        return uint32_t(local.tm_year - 80) << 25 | uint32_t(local.tm_mon + 1) << 21 |
               uint32_t(local.tm_mday) << 16 | uint32_t(local.tm_hour) << 11 |
               uint32_t(local.tm_min) << 5 | uint32_t(local.tm_sec / 2);
#endif
    return 0; // Leave FAT timestamps unset until a clock has been synchronized.
}
#endif
