#pragma once

#include <cstddef>
#include <string>

namespace dxm {
// if (auto r = dxm::Load(path, model); !r) puts(r.error.c_str());
struct Result {
    bool ok = true;
    std::string error;
    size_t offset = 0; // byte in the file where reading stopped

    explicit operator bool() const { return ok; }
};
}
