#include "partition_migration.hpp"
#include "boot.hpp"
#include "watchdog.hpp"
#include "esp_flash.h"
#include "esp_flash_encrypt.h"
#include "esp_flash_partitions.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_rom_md5.h"
#include "esp_secure_boot.h"
#include <algorithm>
#include <array>
#include <cstring>

namespace openosc::companion::ota {
namespace {
constexpr char Tag[] = "layout";
constexpr uint32_t FlashSize = 0x400000;
constexpr uint32_t CompanionOffset = 0xd0000;
constexpr uint32_t LegacySize = 0x180000;
constexpr uint32_t TableOffset = ESP_PARTITION_TABLE_OFFSET;
constexpr uint32_t TableSectorSize = ESP_PARTITION_TABLE_SIZE;
static_assert(TableOffset == 0x8000 && TableSectorSize == 0x1000);
static_assert(CONFIG_SPI_FLASH_DANGEROUS_WRITE_ALLOWED);

struct PartitionTable {
    esp_partition_info_t entries[4];
    uint16_t checksumMagic;
    uint8_t reserved[14];
    uint8_t digest[16];
};
static_assert(sizeof(PartitionTable) == 5 * 32);

PartitionTable table(uint32_t slotSize) {
    PartitionTable layout{
        {{ESP_PARTITION_MAGIC, ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_NVS, {0x9000, 0x5000}, "nvs", 0},
         {ESP_PARTITION_MAGIC, ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_OTA, {0xe000, 0x2000}, "otadata", 0},
         {ESP_PARTITION_MAGIC, ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_FACTORY, {0x10000, 0xc0000}, "factory", 0},
         {ESP_PARTITION_MAGIC, ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, {CompanionOffset, slotSize}, "companion", 0}},
        ESP_PARTITION_MAGIC_MD5, {}, {}};
    std::fill(std::begin(layout.reserved), std::end(layout.reserved), 0xff);
    md5_context_t md5;
    esp_rom_md5_init(&md5);
    esp_rom_md5_update(&md5, layout.entries, sizeof layout.entries);
    esp_rom_md5_final(layout.digest, &md5);
    return layout;
}

bool matches(const PartitionTable &layout) {
    static std::array<uint8_t, TableSectorSize> sector;
    return esp_flash_read(nullptr, sector.data(), TableOffset, sector.size()) == ESP_OK &&
           !std::memcmp(sector.data(), &layout, sizeof layout) &&
           std::all_of(sector.begin() + sizeof layout, sector.end(), [](uint8_t byte) { return byte == 0xff; });
}

bool tableSectorWritable() {
    const esp_flash_region_t *regions = nullptr;
    uint32_t count = 0;
    const auto result = esp_flash_get_protectable_regions(nullptr, &regions, &count);
    if (result == ESP_ERR_FLASH_UNSUPPORTED_CHIP) return true; // The flash driver still checks hardware protection.
    if (result != ESP_OK) return false;
    for (uint32_t index = 0; index < count; ++index) {
        const auto &region = regions[index];
        if (region.offset >= TableOffset + TableSectorSize || region.offset + region.size <= TableOffset) continue;
        bool locked = true;
        if (esp_flash_get_protected_region(nullptr, &region, &locked) != ESP_OK || locked) return false;
    }
    return true;
}

bool writeTable(const PartitionTable &layout) {
    for (unsigned attempt = 0; attempt < 3; ++attempt) {
        Watchdog::feed();
        if (esp_flash_erase_region(nullptr, TableOffset, TableSectorSize) == ESP_OK &&
            esp_flash_write(nullptr, &layout, TableOffset, sizeof layout) == ESP_OK && matches(layout)) return true;
    }
    return false;
}
}

PartitionMigration expandLegacyPartition() {
    const auto *app = companion();
    if (!app || app->address != CompanionOffset || app->size != LegacySize) return PartitionMigration::Unchanged;

    uint32_t physicalSize = 0, configuredSize = 0;
    const auto *factory = recovery();
    if (!factory || esp_ota_get_running_partition() != factory || esp_ota_get_boot_partition() != factory ||
        esp_flash_encryption_enabled() || esp_secure_boot_enabled() ||
        esp_flash_get_physical_size(nullptr, &physicalSize) != ESP_OK || physicalSize != FlashSize ||
        esp_flash_get_size(nullptr, &configuredSize) != ESP_OK || configuredSize != FlashSize) {
        ESP_LOGW(Tag, "The legacy layout cannot be expanded on this configuration");
        return PartitionMigration::Unchanged;
    }
    const auto legacy = table(LegacySize);
    if (!matches(legacy) || !tableSectorWritable()) {
        ESP_LOGW(Tag, "The legacy partition table is unknown or write-protected");
        return PartitionMigration::Unchanged;
    }

    if (writeTable(table(FlashSize - CompanionOffset))) return PartitionMigration::Expanded;
    ESP_LOGE(Tag, "Could not verify the expanded partition table");
    if (matches(legacy) || writeTable(legacy)) return PartitionMigration::Unchanged;
    return PartitionMigration::CannotBoot;
}
}
