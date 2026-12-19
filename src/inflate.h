#pragma once
#include <cstddef>
#include <cstdint>

namespace dxm::detail {
bool ZlibInflate(const uint8_t* src, size_t srcLen, uint8_t* dst, size_t dstLen, bool verifyAdler32);

uint32_t Adler32(const uint8_t* data, size_t len);
}
