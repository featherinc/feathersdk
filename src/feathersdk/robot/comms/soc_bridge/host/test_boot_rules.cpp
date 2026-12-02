// Host-side checks for the image rules and the boot record. Not run on the RP2040.
#include "boot_store.hpp"
#include "crc32.hpp"
#include "image_check.hpp"

#include <stdio.h>
#include <string.h>
#include <vector>

static int failures = 0;

#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "failed: %s (%s:%d)\n", #cond, __FILE__, __LINE__); \
        ++failures; \
    } \
} while (0)

static std::vector<uint8_t> make_image(uint32_t link_base, bool with_marker) {
    std::vector<uint8_t> image(APP_VECTOR_OFFSET + 64, 0xFF);
    const uint32_t sp = IMAGE_SRAM_END;
    const uint32_t reset = (link_base + APP_VECTOR_OFFSET + 8u) | 1u;
    memcpy(image.data() + APP_VECTOR_OFFSET, &sp, 4);
    memcpy(image.data() + APP_VECTOR_OFFSET + 4, &reset, 4);
    if (with_marker) {
        memcpy(image.data() + APP_VECTOR_OFFSET + 16, FW_MARKER, sizeof(FW_MARKER) - 1);
    }
    return image;
}

int main(int argc, char** argv) {
    CHECK(crc32_bytes("123456789", 9) == 0xCBF43926u);

    const std::vector<uint8_t> active = make_image(ACTIVE_ADDR, true);
    CHECK(image_can_launch(active.data(), static_cast<uint32_t>(active.size()), ACTIVE_ADDR));
    CHECK(!image_can_launch(active.data(), static_cast<uint32_t>(active.size()), BACKUP_ADDR));

    std::vector<uint8_t> bad_sp = active;
    const uint32_t odd_sp = 0x20000101u;
    memcpy(bad_sp.data() + APP_VECTOR_OFFSET, &odd_sp, 4);
    CHECK(!image_can_launch(bad_sp.data(), static_cast<uint32_t>(bad_sp.size()), ACTIVE_ADDR));

    const std::vector<uint8_t> unmarked = make_image(ACTIVE_ADDR, false);
    CHECK(!image_can_launch(unmarked.data(), static_cast<uint32_t>(unmarked.size()), ACTIVE_ADDR));

    SocBootMeta older{};
    older.magic = SOC_BOOT_META_MAGIC;
    older.seq = 1;
    set_meta_message(older, "old");
    seal_meta(older);
    SocBootMeta newer = older;
    newer.seq = 2;
    set_meta_message(newer, "new");
    seal_meta(newer);
    CHECK(meta_valid(older));
    CHECK(meta_valid(newer));
    CHECK(newer_meta_sector(older, newer) == 1);
    CHECK(newer_meta_sector(newer, older) == 0);
    newer.meta_crc ^= 1u;
    CHECK(newer_meta_sector(older, newer) == 0);

    // Sequence wrap: 0 is newer than 0xFFFFFFFF.
    older.seq = 0xFFFFFFFFu;
    seal_meta(older);
    newer.seq = 0;
    newer.meta_crc = 0;
    seal_meta(newer);
    CHECK(newer_meta_sector(older, newer) == 1);

    static_assert(offsetof(SocBootMeta, magic) == 0u, "magic");
    static_assert(offsetof(SocBootMeta, seq) == 4u, "seq");
    static_assert(offsetof(SocBootMeta, bootloader_version) == 8u, "bootloader_version");
    static_assert(offsetof(SocBootMeta, active_version) == 16u, "active_version");
    static_assert(offsetof(SocBootMeta, active_size) == 24u, "active_size");
    static_assert(offsetof(SocBootMeta, active_crc) == 28u, "active_crc");
    static_assert(offsetof(SocBootMeta, active_attempts) == 32u, "active_attempts");
    static_assert(offsetof(SocBootMeta, backup_version) == 36u, "backup_version");
    static_assert(offsetof(SocBootMeta, backup_size) == 44u, "backup_size");
    static_assert(offsetof(SocBootMeta, backup_crc) == 48u, "backup_crc");
    static_assert(offsetof(SocBootMeta, backup_attempts) == 52u, "backup_attempts");
    static_assert(offsetof(SocBootMeta, boot_state) == 56u, "boot_state");
    static_assert(offsetof(SocBootMeta, last_boot_msg) == 60u, "last_boot_msg");
    static_assert(offsetof(SocBootMeta, meta_crc) == 124u, "meta_crc");

    if (argc == 2) {
        SocBootMeta meta{};
        meta.magic = SOC_BOOT_META_MAGIC;
        meta.seq = 7;
        meta.bootloader_version = 0x10000ull;
        meta.active_size = 0x1234;
        meta.active_crc = 0xAABBCCDDu;
        meta.boot_state = SOC_BOOT_STATE_BootActive;
        set_meta_message(meta, "factory");
        seal_meta(meta);
        FILE* out = fopen(argv[1], "wb");
        if (out == nullptr) return 1;
        const size_t wrote = fwrite(&meta, 1, sizeof(meta), out);
        fclose(out);
        CHECK(wrote == sizeof(meta));
    }

    if (failures != 0) {
        fprintf(stderr, "%d checks failed\n", failures);
        return 1;
    }
    return 0;
}
