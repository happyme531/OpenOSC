#include "openosc/storage/fat/checker.hpp"
#include <cstring>
#include <unity.h>

namespace {
class Disk final : public openosc::SectorDevice {
public:
    uint8_t sectors[8][512]{};
    uint32_t sectorSize() const override { return 512; }
    uint32_t sectorCount() const override { return 8; }
    bool read(uint32_t n, uint8_t* data) override {
        if (n >= sectorCount()) return false;
        std::memcpy(data, sectors[n], sectorSize());
        return true;
    }
    bool write(uint32_t n, const uint8_t* data) override {
        if (n >= sectorCount()) return false;
        std::memcpy(sectors[n], data, sectorSize());
        return true;
    }
    bool sync() override { return true; }
};

class Observer final : public openosc::fat::Observer {
    void progress(const char*, uint32_t, uint32_t) override {}
};

void test_repair_preserves_live_entries_and_zeroes_unused_tail() {
    Disk disk;
    auto* boot = disk.sectors[0];
    boot[12] = 2; // 512-byte sectors, one sector per cluster, one reserved sector.
    boot[13] = boot[14] = boot[16] = 1;
    boot[17] = 32; // Two root sectors, so end-of-directory state must cross sectors.
    boot[19] = 8;
    boot[21] = 0xf8;
    boot[22] = 1;
    boot[510] = 0x55;
    boot[511] = 0xaa;
    std::memcpy(disk.sectors[1], "\xf8\xff\xff", 3);
    std::memset(disk.sectors[2], 0xff, 32); // Erased slot before a live file.
    std::memcpy(disk.sectors[2] + 32, "KEEP    TXT", 11);
    // The third entry is the end marker. The next sector has both forms seen on hardware.
    std::memset(disk.sectors[3], 0xff, 32);
    disk.sectors[3][32] = 0xe5;

    Observer observer;
    openosc::fat::Checker checker(disk, observer);
    TEST_ASSERT_TRUE(checker.check());
    TEST_ASSERT_EQUAL_UINT32(1, checker.report().files);
    TEST_ASSERT_EQUAL_UINT32(3, checker.report().erasedEntries);
    TEST_ASSERT_TRUE(checker.repair(checker.report().fingerprint));
    TEST_ASSERT_EQUAL_UINT32(1, checker.report().files);
    TEST_ASSERT_EQUAL_UINT32(0, checker.report().fixes());
    TEST_ASSERT_EQUAL_HEX8(0xe5, disk.sectors[2][0]);
    TEST_ASSERT_EQUAL_MEMORY("KEEP    TXT", disk.sectors[2] + 32, 11);
    const uint8_t zeros[64]{};
    TEST_ASSERT_EQUAL_MEMORY(zeros, disk.sectors[3], sizeof zeros);
}
}

void setUp() {}
void tearDown() {}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_repair_preserves_live_entries_and_zeroes_unused_tail);
    return UNITY_END();
}
