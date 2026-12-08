#pragma once
#include "sdkconfig.h"

#if CONFIG_IDF_TARGET_ESP32S3
#define COMPANION_SWCLK 13
#define COMPANION_SWDIO 12
#else
#define COMPANION_SWCLK 4
#define COMPANION_SWDIO 3
#endif
#define COMPANION_RECOVERY 5
#define COMPANION_NRST 6
