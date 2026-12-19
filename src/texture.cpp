#include "dx12model/model.h"

#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <objbase.h>

#include <algorithm>
#include <atomic>
#include <filesystem>
#include <fstream>
#include <thread>

namespace dxm {
namespace {
namespace fs = std::filesystem;

bool ReadFile(const fs::path& path, std::vector<uint8_t>& out)
{
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    const std::streamoff size = f ? std::streamoff(f.tellg()) : -1;
    if (size <= 0) return false;
    out.resize(size_t(size));
    f.seekg(0);
    return bool(f.read(reinterpret_cast<char*>(out.data()), size));
}

// FBX files often carry paths from the artist's PC, so the bare file name is also looked up in the
// model's folder and in searchDirs, and a converted .dds next to the original counts as a match.
fs::path FindFile(const std::string& stored, const fs::path& modelDir, const std::vector<fs::path>& searchDirs)
{
    std::string s = stored;
    std::replace(s.begin(), s.end(), '\\', '/');
    fs::path p;
    try {
        p = fs::u8path(s);
    } catch (const std::exception&) {
        return {};
    }
    std::vector<fs::path> candidates;
    // never open a network path named by a file: that would contact the other machine
    if (s.compare(0, 2, "//") != 0) candidates.push_back(p.is_absolute() ? p : modelDir / p);
    candidates.push_back(modelDir / p.filename());
    for (const fs::path& dir : searchDirs) candidates.push_back(dir / p.filename());
    for (const fs::path& c : candidates)
        for (const fs::path& file : {c, fs::path(c).replace_extension(".dds")}) {
            std::error_code ec;
            if (fs::is_regular_file(file, ec)) return file;
        }
    return {};
}

std::string LoadTexture(Texture& t, const fs::path& modelDir, const std::vector<fs::path>& searchDirs)
{
    std::string error;
    if (!t.embedded.empty() && DecodeImage(t.embedded.data(), t.embedded.size(), t.image, error)) return {};
    const fs::path file = FindFile(t.path, modelDir, searchDirs);
    t.file = file.native();
    if (file.empty()) return error.empty() ? "texture file not found" : "embedded texture: " + error;
    std::vector<uint8_t> bytes;
    if (!ReadFile(file, bytes)) return "texture file cannot be read";
    return DecodeImage(bytes.data(), bytes.size(), t.image, error) ? std::string{} : "texture: " + error;
}
}

void LoadTextures(Model& model, const std::wstring& modelFile, const ModelOptions& options)
{
    const fs::path modelDir = fs::path(modelFile).parent_path();
    const std::vector<fs::path> searchDirs(options.textureDirs.begin(), options.textureDirs.end());
    std::vector<std::string> problems(model.textures.size());
    std::atomic<size_t> next{0};
    const auto work = [&] {
        const bool com = SUCCEEDED(CoInitializeEx(nullptr, COINIT_MULTITHREADED));
        for (size_t i; (i = next++) < model.textures.size();) {
            try {
                problems[i] = LoadTexture(model.textures[i], modelDir, searchDirs);
            } catch (const std::exception&) {
                model.textures[i].image = {};
                problems[i] = "texture could not be loaded";
            }
        }
        if (com) CoUninitialize();
    };
    // always on worker threads, so the caller's own COM mode does not matter
    std::vector<std::thread> threads(std::min<size_t>({model.textures.size(), std::max(1u, std::thread::hardware_concurrency()), 8}));
    for (std::thread& t : threads) t = std::thread(work);
    for (std::thread& t : threads) t.join();

    for (size_t i = 0; i < problems.size(); ++i) {
        model.textures[i].embedded = {};
        if (!problems[i].empty()) model.warnings.push_back({model.textures[i].path, problems[i], 1});
    }
    for (Material& m : model.materials) {
        if (m.detectAlpha && m.alphaMode == AlphaMode::Opaque && m.diffuseTexture < model.textures.size()) {
            // Below the range it is compression noise. Above it the whole picture would vanish, so the
            // channel holds something other than opacity.
            const float holes = model.textures[m.diffuseTexture].image.transparency;
            if (holes >= 0.005f && holes < 0.98f) m.alphaMode = AlphaMode::Mask;
        }
        m.detectAlpha = false;
    }
}
}
