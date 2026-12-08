#include "openosc/application/memory_layout.hpp"
#include "openosc/update/image.hpp"
#include <cstdint>

// ld/application.ld: each region's origin and limit, where its linked objects end, the program's end in
// Flash (after the load images of .data and .dma_data) and the GUI heap's pool.
extern "C" const uint8_t __openosc_dtcm_origin[], __openosc_dtcm_end[], __openosc_dtcm_limit[], __openosc_axi_origin[],
    __openosc_axi_end[], __openosc_axi_limit[], __openosc_ahb_origin[], __openosc_ahb_end[], __openosc_ahb_limit[],
    __openosc_sram4_origin[], __openosc_sram4_end[], __openosc_sram4_limit[], __openosc_itcm_origin[], __openosc_itcm_end[],
    __openosc_itcm_limit[], __openosc_flash_origin[], __openosc_flash_end[], __openosc_image_end[], __openosc_gui_heap[];

namespace openosc {
namespace {
uint32_t address(const uint8_t *symbol) { return uint32_t(reinterpret_cast<uintptr_t>(symbol)); }
struct Bank {
    const char *name;
    uint32_t start, bytes;
    const uint8_t *origin, *end, *limit;
    bool stack;
};
// The STM32H7B0's RAM banks (RM0455) around the regions the linker configures in them: ITCM's first
// 1 KiB stays unused (no object at the null address) and DTCM's last 256 bytes keep the reset and
// Recovery request records; the main stack fills DTCM from the end of .bss to the region's limit.
const Bank banks[] = {
    {"DTCM", 0x20000000, 128U << 10, __openosc_dtcm_origin, __openosc_dtcm_end, __openosc_dtcm_limit, true},
    {"AXI", 0x24000000, 1024U << 10, __openosc_axi_origin, __openosc_axi_end, __openosc_axi_limit, false},
    {"AHB", 0x30000000, 128U << 10, __openosc_ahb_origin, __openosc_ahb_end, __openosc_ahb_limit, false},
    {"SRAM4", 0x38000000, 32U << 10, __openosc_sram4_origin, __openosc_sram4_end, __openosc_sram4_limit, false},
    {"ITCM", 0x00000000, 64U << 10, __openosc_itcm_origin, __openosc_itcm_end, __openosc_itcm_limit, false},
};
} // namespace

void MemoryLayout::read(MemoryReport &report) {
    report.count = 0;
    report.heapBank = nullptr;
    const uint32_t heap = address(__openosc_gui_heap);
    for (const auto &bank : banks) {
        MemoryRegion region;
        if (!MemoryRegion::of(region, bank.name, bank.start, bank.bytes, address(bank.origin), address(bank.end),
                              address(bank.limit), bank.stack))
            continue;
        if (heap - bank.start < bank.bytes) report.heapBank = bank.name;
        report.add(region);
    }
    // The application's Flash area: Recovery's image header, the linked program, then the board trailer
    // the build appends to it (scripts/package_image.py). The rest up to the board's end is free.
    MemoryRegion flash;
    if (MemoryRegion::of(flash, "Flash", layout::ApplicationBase, layout::FlashEnd - layout::ApplicationBase,
                         address(__openosc_flash_origin), address(__openosc_image_end) + uint32_t(sizeof(ImageTrailer)),
                         address(__openosc_flash_end)))
        report.add(flash);
}
} // namespace openosc
