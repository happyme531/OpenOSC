#pragma once
#include <cstdint>

namespace openosc {
// The LVGL heap as its allocator reports it (lv_mem_monitor: one walk of the TLSF pool, run only on
// request, never per frame). Bytes; `peak` is the allocator's own high-water mark since lv_init.
struct MemorySnapshot {
    uint32_t total = 0, used = 0, peak = 0, free = 0, largestFree = 0;
    uint8_t fragmentationPct = 0; // 100 - largest free block / all free, in percent.
};
class GuiHeap {
public:
    // False, and `output` untouched, while LVGL is not initialized (headless, failed display).
    static bool read(MemorySnapshot &output);
};

// One memory bank on Settings > Device > Memory (GitHub #458), in bytes, fixed when the image is linked.
// The bank is the physical RAM or the application's Flash area; the linker configures a region
// [origin, limit) inside it and places the image's objects from `origin` up to `end`. `used` is the
// static use: every linked byte (initialized and zeroed data, NOLOAD buffers and pools, alignment gaps)
// and the bank's bytes outside the region (a guard, an image header, records shared with Recovery).
// `free` is the region above the last linked object; in the bank that holds the main stack it is the
// stack's room, and in Flash it is the room for a larger image.
struct MemoryRegion {
    const char *name = "";
    uint32_t size = 0, used = 0;
    bool stack = false;
    constexpr uint32_t free() const { return size - used; }
    // False, and `output` untouched, for bounds out of order (a layout that no longer matches its table).
    static constexpr bool of(MemoryRegion &output, const char *name, uint32_t bank, uint32_t bytes, uint32_t origin,
                             uint32_t end, uint32_t limit, bool stack = false) {
        if (!(bank <= origin && origin <= end && end <= limit && uint64_t(limit) <= uint64_t(bank) + bytes)) return false;
        output.name = name;
        output.size = bytes;
        output.used = bytes - (limit - end);
        output.stack = stack;
        return true;
    }
};
// What Settings > Device > Memory shows: the banks' static use and the GUI heap's current use. The GUI
// heap is a pool linked into `heapBank`, so its bytes are already in that bank's static use: the heap
// values say how much of that pool is taken now, never a further bank.
struct MemoryReport {
    static constexpr unsigned Capacity = 8;
    MemoryRegion regions[Capacity];
    unsigned count = 0;
    const char *heapBank = nullptr;
    MemorySnapshot heap;
    bool heapValid = false;
    bool add(const MemoryRegion &region) {
        if (count >= Capacity) return false;
        regions[count++] = region;
        return true;
    }
};
} // namespace openosc
