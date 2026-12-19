#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <dxgiformat.h>

namespace dxm {
struct Image {
    struct Level {
        size_t offset = 0;
        uint32_t rowBytes = 0;
        uint32_t rows = 0; // rows of 4x4 blocks for BC formats
    };
    DXGI_FORMAT format = DXGI_FORMAT_UNKNOWN;
    uint32_t width = 0, height = 0;
    float transparency = 0; // share of the texels with alpha below one half; an estimate for BC7
    std::vector<Level> levels;
    std::vector<uint8_t> pixels;

    bool empty() const { return levels.empty(); }
};

// The calling thread must have COM initialised for formats other than DDS and TGA.
bool DecodeImage(const void* data, size_t size, Image& out, std::string& error);
}
