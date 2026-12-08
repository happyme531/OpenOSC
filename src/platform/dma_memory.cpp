#include "openosc/platform/dma_memory.hpp"
#include "openosc/platform/board.hpp"

namespace openosc {
void DmaMemory::initialize() {
#ifdef OPENOSC_APPLICATION
    // RM0455 §2.2: CD AHB (USB/SPI/snapshot DMA) must not wait behind
    // continuous CPU/DMA2D traffic. LTDC has the tighter scanout deadline.
    GPV->AXI_INI1_READ_QOS=8; GPV->AXI_INI1_WRITE_QOS=8;
    GPV->AXI_INI6_READ_QOS=15;
    __DSB();
#endif
    MPU->CTRL = 0;
    for (unsigned region = 0; region < ((MPU->TYPE >> 8) & 255); ++region) {
        MPU->RNR = region;
        MPU->RASR = 0;
    }
#ifdef OPENOSC_APPLICATION
    // Recovery executes from AXI SRAM. Only the application uses these XN DMA regions.
    struct Region {
        uint32_t address, size;
    };
    constexpr Region regions[] = {{0x24000000, 19}, {0x30000000, 16}, {0x38000000, 14}};
    for (unsigned i = 0; i < 3; ++i) {
        MPU->RNR = i;
        MPU->RBAR = regions[i].address;
        MPU->RASR = (1U << 28) | (3U << 24) | (1U << 19) | (1U << 18) | (regions[i].size << 1) | 1U;
    }
#endif
#if OPENOSC_BOARD == 152
    // The FMC addresses are LCD registers. Every halfword store must reach the bus.
    MPU->RNR = 3;
    MPU->RBAR = 0x60000000;
    MPU->RASR = (1U << 28) | (3U << 24) | (1U << 18) | (17U << 1) | 1U;
#endif
    MPU->CTRL = MPU_CTRL_PRIVDEFENA_Msk | MPU_CTRL_ENABLE_Msk;
    __DSB();
    __ISB();
#ifdef OPENOSC_APPLICATION
    SCB_EnableICache();
    SCB_EnableDCache();
#endif
}
} // namespace openosc
