#pragma once

#include "flash_layout.hpp"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

// True when `image` is a complete Arduino-Pico binary linked to run at `link_base`.
// `image` may be a staging copy: the vector table names `link_base`, not the buffer.
inline bool image_can_launch(const uint8_t* image, uint32_t size, uint32_t link_base) {
    if (image == nullptr || size < APP_VECTOR_OFFSET + 8u || size > SLOT_SIZE) return false;

    uint32_t sp = 0;
    uint32_t reset = 0;
    memcpy(&sp, image + APP_VECTOR_OFFSET, sizeof(sp));
    memcpy(&reset, image + APP_VECTOR_OFFSET + 4u, sizeof(reset));

    // The stack pointer is the first address the image will push under, so the
    // end of SRAM is valid. A pointer into flash or a misaligned pointer is not.
    if ((sp & 3u) != 0u || sp < IMAGE_SRAM_BASE + 0x100u || sp > IMAGE_SRAM_END) return false;
    if ((reset & 1u) == 0u) return false;

    const uint32_t entry = reset & ~1u;
    if (entry < link_base + APP_VECTOR_OFFSET || entry >= link_base + size) return false;

    const uint8_t* marker = reinterpret_cast<const uint8_t*>(FW_MARKER);
    const size_t marker_len = sizeof(FW_MARKER) - 1u;
    for (uint32_t i = 0; i + marker_len <= size; ++i) {
        if (memcmp(image + i, marker, marker_len) == 0) return true;
    }
    return false;
}
