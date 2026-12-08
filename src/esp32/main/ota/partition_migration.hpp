#pragma once

namespace openosc::companion::ota {
enum class PartitionMigration { Unchanged, Expanded, CannotBoot };

PartitionMigration expandLegacyPartition();
}
