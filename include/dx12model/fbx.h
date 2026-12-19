// Everything a Document hands out (names, strings, arrays) lives as long as the Document.
#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace dxm::fbx {
template <class T>
struct Span {
    const T* data = nullptr;
    size_t size = 0;

    const T* begin() const { return data; }
    const T* end() const { return data + size; }
    const T& operator[](size_t i) const { return data[i]; }
    bool empty() const { return size == 0; }
};

enum class PropType : char {
    Int16 = 'Y', Bool = 'C', Int32 = 'I', Float = 'F', Double = 'D', Int64 = 'L',
    FloatArray = 'f', DoubleArray = 'd', Int64Array = 'l', Int32Array = 'i', BoolArray = 'b',
    String = 'S', Raw = 'R',
};

struct Property {
    PropType type{};
    uint32_t count = 0;
    union {
        int64_t i;
        double d;
    } scalar{};
    const void* data = nullptr;

    bool IsArray() const;
    bool IsInteger() const;
    bool IsReal() const;

    int64_t AsInt(int64_t fallback = 0) const;
    double AsDouble(double fallback = 0.0) const;
    std::string_view AsString() const;

    Span<float> AsFloats() const;
    Span<double> AsDoubles() const;
    Span<int32_t> AsInt32s() const;
    Span<int64_t> AsInt64s() const;
    Span<uint8_t> AsBools() const;
};

constexpr uint32_t kNoNode = 0xFFFFFFFFu;

struct Node {
    std::string_view name;
    uint32_t firstProp = 0;
    uint32_t propCount = 0;
    uint32_t parent = kNoNode;
    uint32_t firstChild = kNoNode;
    uint32_t nextSibling = kNoNode;
};

struct LoadOptions {
    unsigned threads = 0;
    bool verifyChecksums = true;
};

struct LoadStats {
    size_t fileBytes = 0;
    size_t nodeCount = 0;
    size_t propCount = 0;
    size_t arrayCount = 0;
    size_t compressedArrayCount = 0;
    size_t arrayBytes = 0;
    unsigned threadsUsed = 0;
    double readMs = 0, parseMs = 0, inflateMs = 0;
};

struct Result {
    bool ok = true;
    std::string error;
    size_t offset = 0;

    explicit operator bool() const { return ok; }
};

class Document;
Result LoadFile(const std::filesystem::path& path, Document& out, const LoadOptions& options = {});
Result LoadMemory(const void* data, size_t size, Document& out, const LoadOptions& options = {});

class Document {
public:
    Document();
    ~Document();
    Document(Document&&) noexcept;
    Document& operator=(Document&&) noexcept;
    Document(const Document&) = delete;
    Document& operator=(const Document&) = delete;

    uint32_t Version() const { return version_; }
    const Node& Root() const { return nodes_[0]; }
    const Node& At(uint32_t index) const { return nodes_[index]; }
    uint32_t IndexOf(const Node& n) const { return uint32_t(&n - nodes_.data()); }
    size_t NodeCount() const { return nodes_.size(); }

    const Node* FirstChild(const Node& n) const { return Get(n.firstChild); }
    const Node* NextSibling(const Node& n) const { return Get(n.nextSibling); }
    const Node* Parent(const Node& n) const { return Get(n.parent); }
    const Node* FindChild(const Node& parent, std::string_view name) const;
    const Node* FindNext(const Node& after, std::string_view name) const;

    Span<Property> Props(const Node& n) const { return {props_.data() + n.firstProp, n.propCount}; }
    const Property* Prop(const Node& n, uint32_t i) const { return i < n.propCount ? &props_[n.firstProp + i] : nullptr; }

    const LoadStats& Stats() const { return stats_; }

private:
    friend class Parser;
    friend Result LoadFile(const std::filesystem::path&, Document&, const LoadOptions&);
    friend Result LoadMemory(const void*, size_t, Document&, const LoadOptions&);
    const Node* Get(uint32_t i) const { return i == kNoNode ? nullptr : &nodes_[i]; }
    void Clear();
    void* AllocArray(size_t bytes);

    uint32_t version_ = 0;
    std::unique_ptr<uint8_t[]> file_;
    size_t fileSize_ = 0;
    std::vector<Node> nodes_;
    std::vector<Property> props_;
    std::vector<std::unique_ptr<uint8_t[]>> blocks_;
    uint8_t* block_ = nullptr;
    size_t blockUsed_ = 0, blockCap_ = 0;
    LoadStats stats_;
};
}
