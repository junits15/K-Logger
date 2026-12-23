#include "sdkconfig.h"

#include "esp_app_desc.h"

#include "firmware_name.h"

// Describes this firmware in its own file, at a fixed place near the start. Replaces the
// framework's description, which is the same for every project. The logger only installs an update
// that has this name, see firmware_update.h. FIRMWARE_VERSION comes from
// scripts/firmware_version.py.
const __attribute__((section(".rodata_desc"))) esp_app_desc_t esp_app_desc = {
    .magic_word = ESP_APP_DESC_MAGIC_WORD,
    .version = FIRMWARE_VERSION,
    .project_name = FIRMWARE_NAME,
    .time = __TIME__,
    .date = __DATE__,
    .idf_ver = IDF_VER,
    .min_efuse_blk_rev_full = CONFIG_ESP_EFUSE_BLOCK_REV_MIN_FULL,
    .max_efuse_blk_rev_full = CONFIG_ESP_EFUSE_BLOCK_REV_MAX_FULL,
    .mmu_page_size = 31 - __builtin_clz(CONFIG_MMU_PAGE_SIZE),
};
