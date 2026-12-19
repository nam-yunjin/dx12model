#include "dx12model/fbx.h"

#include "inflate.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <thread>

namespace dxm::fbx {
bool Property::IsArray() const
{
    switch (type) {
    case PropType::FloatArray: case PropType::DoubleArray: case PropType::Int64Array:
    case PropType::Int32Array: case PropType::BoolArray: return true;
    default: return false;
    }
}

bool Property::IsInteger() const
{
    return type == PropType::Int16 || type == PropType::Bool || type == PropType::Int32 || type == PropType::Int64;
}

bool Property::IsReal() const { return type == PropType::Float || type == PropType::Double; }

int64_t Property::AsInt(int64_t fallback) const
{
    if (IsInteger()) return scalar.i;
    if (IsReal()) return int64_t(scalar.d);
    return fallback;
}

double Property::AsDouble(double fallback) const
{
    if (IsReal()) return scalar.d;
    if (IsInteger()) return double(scalar.i);
    return fallback;
}

std::string_view Property::AsString() const
{
    if (type != PropType::String && type != PropType::Raw) return {};
    return {static_cast<const char*>(data), count};
}

template <class T>
static Span<T> ArrayAs(const Property& p, PropType want)
{
    if (p.type != want) return {};
    return {static_cast<const T*>(p.data), p.count};
}

Span<float> Property::AsFloats() const { return ArrayAs<float>(*this, PropType::FloatArray); }
Span<double> Property::AsDoubles() const { return ArrayAs<double>(*this, PropType::DoubleArray); }
Span<int32_t> Property::AsInt32s() const { return ArrayAs<int32_t>(*this, PropType::Int32Array); }
Span<int64_t> Property::AsInt64s() const { return ArrayAs<int64_t>(*this, PropType::Int64Array); }
Span<uint8_t> Property::AsBools() const { return ArrayAs<uint8_t>(*this, PropType::BoolArray); }

Document::Document() { Clear(); }
Document::~Document() = default;
Document::Document(Document&&) noexcept = default;
Document& Document::operator=(Document&&) noexcept = default;

void Document::Clear()
{
    version_ = 0;
    file_.reset();
    fileSize_ = 0;
    nodes_.clear();
    nodes_.push_back(Node{});
    props_.clear();
    blocks_.clear();
    block_ = nullptr;
    blockUsed_ = blockCap_ = 0;
    stats_ = {};
}

void* Document::AllocArray(size_t bytes)
{
    if (bytes == 0) return nullptr;
    const size_t need = (bytes + 15) & ~size_t(15); // new[] is 16-byte aligned on x64; keep offsets aligned too
    constexpr size_t kBlock = 256 * 1024;
    if (need >= kBlock / 4) {
        blocks_.emplace_back(new uint8_t[need]);
        return blocks_.back().get();
    }
    if (blockUsed_ + need > blockCap_) {
        blocks_.emplace_back(new uint8_t[kBlock]);
        block_ = blocks_.back().get();
        blockUsed_ = 0;
        blockCap_ = kBlock;
    }
    void* p = block_ + blockUsed_;
    blockUsed_ += need;
    return p;
}

const Node* Document::FindChild(const Node& parent, std::string_view name) const
{
    for (const Node* c = FirstChild(parent); c; c = NextSibling(*c))
        if (c->name == name) return c;
    return nullptr;
}

const Node* Document::FindNext(const Node& after, std::string_view name) const
{
    for (const Node* c = NextSibling(after); c; c = NextSibling(*c))
        if (c->name == name) return c;
    return nullptr;
}

namespace {
constexpr char kMagic[21] = "Kaydara FBX Binary  ";
constexpr size_t kHeaderSize = 27;
constexpr int kMaxDepth = 64;

struct InflateJob {
    const uint8_t* src;
    size_t srcLen;
    uint8_t* dst;
    size_t dstLen;
    size_t fileOffset;
};

double MsSince(std::chrono::steady_clock::time_point t0)
{
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}
}

class Parser {
public:
    Parser(Document& doc, const LoadOptions& opt) : doc_(doc), opt_(opt) {}

    Result Run()
    {
        base_ = doc_.file_.get();
        size_ = doc_.fileSize_;

        auto t0 = std::chrono::steady_clock::now();
        if (!ParseHeader() || !ParseTopLevel()) return Error();
        doc_.stats_.parseMs = MsSince(t0);

        t0 = std::chrono::steady_clock::now();
        if (!RunInflateJobs()) return Error();
        doc_.stats_.inflateMs = MsSince(t0);

        LoadStats& s = doc_.stats_;
        s.fileBytes = size_;
        s.nodeCount = doc_.nodes_.size() - 1;
        s.propCount = doc_.props_.size();
        return {};
    }

private:
    Result Error() const { return Result{false, error_, errorOffset_}; }

    bool Fail(size_t offset, const char* fmt, ...)
    {
        char buf[256];
        va_list ap;
        va_start(ap, fmt);
        std::vsnprintf(buf, sizeof buf, fmt, ap);
        va_end(ap);
        error_ = buf;
        errorOffset_ = offset;
        return false;
    }

    bool Has(size_t pos, uint64_t n) const { return pos <= size_ && n <= size_ - pos; }

    template <class T>
    bool Read(size_t& pos, T& v)
    {
        if (!Has(pos, sizeof(T))) return Fail(pos, "unexpected end of file");
        std::memcpy(&v, base_ + pos, sizeof(T));
        pos += sizeof(T);
        return true;
    }

    bool ReadOffset(size_t& pos, uint64_t& v)
    {
        if (wide_) return Read(pos, v);
        uint32_t v32;
        if (!Read(pos, v32)) return false;
        v = v32;
        return true;
    }

    bool ParseHeader()
    {
        if (size_ < kHeaderSize || std::memcmp(base_, kMagic, sizeof kMagic) != 0) {
            if (size_ >= 5 && std::memcmp(base_, "; FBX", 5) == 0)
                return Fail(0, "ASCII FBX is not supported yet; export as binary");
            return Fail(0, "not a binary FBX file (bad magic)");
        }
        size_t pos = 23;
        uint32_t version;
        Read(pos, version);
        if (version < 7000 || version >= 8000) return Fail(23, "unsupported FBX version %u", version);
        doc_.version_ = version;
        wide_ = version >= 7500;
        return true;
    }

    bool ParseTopLevel()
    {
        size_t pos = kHeaderSize;
        uint32_t prev = kNoNode;
        while (pos < size_) {
            uint32_t idx;
            bool isNull;
            if (!ParseNode(pos, size_, 0, 0, idx, isNull)) return false;
            if (isNull) break;
            Link(0, prev, idx);
            prev = idx;
        }
        return true;
    }

    void Link(uint32_t parent, uint32_t prev, uint32_t idx)
    {
        if (prev == kNoNode) doc_.nodes_[parent].firstChild = idx;
        else doc_.nodes_[prev].nextSibling = idx;
    }

    bool ParseNode(size_t& pos, size_t limit, uint32_t parent, int depth, uint32_t& outIdx, bool& isNull)
    {
        const size_t start = pos;
        uint64_t endOffset, numProps, propListLen;
        uint8_t nameLen;
        if (!ReadOffset(pos, endOffset) || !ReadOffset(pos, numProps) || !ReadOffset(pos, propListLen) ||
            !Read(pos, nameLen))
            return false;

        isNull = endOffset == 0 && numProps == 0 && propListLen == 0 && nameLen == 0;
        if (isNull) return true;

        if (endOffset <= start || endOffset > limit) return Fail(start, "node end offset %llu out of range", (unsigned long long)endOffset);
        if (depth >= kMaxDepth) return Fail(start, "nodes nested deeper than %d", kMaxDepth);
        if (!Has(pos, nameLen)) return Fail(pos, "node name runs past end of file");

        outIdx = uint32_t(doc_.nodes_.size());
        Node node;
        node.name = std::string_view(reinterpret_cast<const char*>(base_ + pos), nameLen);
        node.parent = parent;
        node.firstProp = uint32_t(doc_.props_.size());
        node.propCount = uint32_t(numProps);
        pos += nameLen;

        const size_t propsEnd = pos + propListLen;
        if (propListLen > endOffset - pos || numProps > propListLen) // every property takes at least 1 byte
            return Fail(start, "node '%.*s': property list does not fit in the node", int(nameLen), node.name.data());
        doc_.nodes_.push_back(node);

        for (uint64_t i = 0; i < numProps; ++i)
            if (!ParseProperty(pos, propsEnd)) return false;
        if (pos != propsEnd)
            return Fail(pos, "node '%.*s': property list length mismatch", int(nameLen), node.name.data());

        uint32_t prev = kNoNode;
        while (pos < endOffset) {
            uint32_t child;
            bool childNull;
            if (!ParseNode(pos, size_t(endOffset), outIdx, depth + 1, child, childNull)) return false;
            if (childNull) break;
            Link(outIdx, prev, child);
            prev = child;
        }
        if (pos != endOffset)
            return Fail(pos, "node '%.*s': children do not end at the node's end offset", int(nameLen), node.name.data());
        return true;
    }

    bool ParseProperty(size_t& pos, size_t end)
    {
        const size_t start = pos;
        if (pos >= end) return Fail(pos, "property runs past its node");
        Property p;
        const char t = char(base_[pos++]);
        p.type = PropType(t);
        switch (t) {
        case 'Y': { int16_t v; if (!Read(pos, v)) return false; p.scalar.i = v; break; }
        case 'C': { uint8_t v; if (!Read(pos, v)) return false; p.scalar.i = v; break; }
        case 'I': { int32_t v; if (!Read(pos, v)) return false; p.scalar.i = v; break; }
        case 'L': { int64_t v; if (!Read(pos, v)) return false; p.scalar.i = v; break; }
        case 'F': { float v; if (!Read(pos, v)) return false; p.scalar.d = v; break; }
        case 'D': { double v; if (!Read(pos, v)) return false; p.scalar.d = v; break; }
        case 'S':
        case 'R': {
            uint32_t len;
            if (!Read(pos, len)) return false;
            if (!Has(pos, len)) return Fail(pos, "string runs past end of file");
            p.data = base_ + pos;
            p.count = len;
            pos += len;
            break;
        }
        case 'f': case 'd': case 'l': case 'i': case 'b': {
            const size_t elem = (t == 'd' || t == 'l') ? 8 : (t == 'b' ? 1 : 4);
            uint32_t count, encoding, stored;
            if (!Read(pos, count) || !Read(pos, encoding) || !Read(pos, stored)) return false;
            const uint64_t bytes = uint64_t(count) * elem;
            if (!Has(pos, stored)) return Fail(pos, "array data runs past end of file");
            if (bytes > (uint64_t(1) << 32)) return Fail(start, "array of %u elements is too large", count);
            uint8_t* dst = static_cast<uint8_t*>(doc_.AllocArray(size_t(bytes)));
            if (encoding == 0) {
                if (stored != bytes) return Fail(start, "uncompressed array size mismatch");
                if (bytes) std::memcpy(dst, base_ + pos, size_t(bytes));
            } else if (encoding == 1) {
                // a deflate stream cannot expand data by more than ~1032:1
                if (bytes / 1032 > uint64_t(stored) + 1) return Fail(start, "compressed array claims an impossible size");
                jobs_.push_back({base_ + pos, stored, dst, size_t(bytes), start});
                totalCompressed_ += bytes;
                doc_.stats_.compressedArrayCount++;
            } else {
                return Fail(start, "unknown array encoding %u", encoding);
            }
            p.data = dst;
            p.count = count;
            pos += stored;
            doc_.stats_.arrayCount++;
            doc_.stats_.arrayBytes += size_t(bytes);
            break;
        }
        default:
            return Fail(start, "unknown property type 0x%02X", unsigned(uint8_t(t)));
        }
        if (pos > end) return Fail(start, "property runs past its node");
        doc_.props_.push_back(p);
        return true;
    }

    bool RunInflateJobs()
    {
        if (jobs_.empty()) {
            doc_.stats_.threadsUsed = 0;
            return true;
        }
        unsigned threads = opt_.threads ? opt_.threads : std::max(1u, std::thread::hardware_concurrency());
        if (totalCompressed_ < 512 * 1024) threads = 1;
        threads = unsigned(std::min<size_t>(threads, jobs_.size()));
        doc_.stats_.threadsUsed = threads;

        std::sort(jobs_.begin(), jobs_.end(), [](const InflateJob& a, const InflateJob& b) { return a.dstLen > b.dstLen; });

        std::atomic<size_t> next{0};
        std::atomic<size_t> badOffset{SIZE_MAX};
        const bool verify = opt_.verifyChecksums;
        auto worker = [&] {
            for (size_t i; (i = next.fetch_add(1)) < jobs_.size();) {
                const InflateJob& j = jobs_[i];
                if (!detail::ZlibInflate(j.src, j.srcLen, j.dst, j.dstLen, verify)) {
                    size_t cur = badOffset.load();
                    while (j.fileOffset < cur && !badOffset.compare_exchange_weak(cur, j.fileOffset)) {}
                }
            }
        };
        if (threads == 1) {
            worker();
        } else {
            std::vector<std::thread> pool;
            pool.reserve(threads - 1);
            for (unsigned i = 1; i < threads; ++i) pool.emplace_back(worker);
            worker();
            for (auto& th : pool) th.join();
        }
        if (badOffset != SIZE_MAX) return Fail(badOffset, "corrupt compressed array");
        return true;
    }

    Document& doc_;
    const LoadOptions& opt_;
    const uint8_t* base_ = nullptr;
    size_t size_ = 0;
    bool wide_ = false;
    std::vector<InflateJob> jobs_;
    uint64_t totalCompressed_ = 0;
    std::string error_;
    size_t errorOffset_ = 0;
};

Result LoadFile(const std::filesystem::path& path, Document& out, const LoadOptions& options)
{
    out.Clear();
    const auto t0 = std::chrono::steady_clock::now();
#ifdef _WIN32
    std::FILE* f = nullptr;
    if (_wfopen_s(&f, path.c_str(), L"rb") != 0) f = nullptr;
#else
    std::FILE* f = std::fopen(path.c_str(), "rb");
#endif
    if (!f) return {false, "cannot open file: " + path.u8string(), 0};
    std::fseek(f, 0, SEEK_END);
#ifdef _WIN32
    const long long size = _ftelli64(f);
#else
    const long long size = ftello(f);
#endif
    std::fseek(f, 0, SEEK_SET);
    if (size < 0) {
        std::fclose(f);
        return {false, "cannot read file size: " + path.u8string(), 0};
    }
    out.file_.reset(new uint8_t[size_t(size) + 1]);
    out.fileSize_ = size_t(size);
    const size_t got = std::fread(out.file_.get(), 1, out.fileSize_, f);
    std::fclose(f);
    if (got != out.fileSize_) {
        out.Clear();
        return {false, "short read: " + path.u8string(), got};
    }
    const double readMs = MsSince(t0);

    Parser parser(out, options);
    Result r = parser.Run();
    out.stats_.readMs = readMs;
    if (!r) {
        const uint32_t version = out.version_;
        out.Clear();
        out.version_ = version;
    }
    return r;
}

Result LoadMemory(const void* data, size_t size, Document& out, const LoadOptions& options)
{
    out.Clear();
    out.file_.reset(new uint8_t[size + 1]);
    out.fileSize_ = size;
    if (size) std::memcpy(out.file_.get(), data, size);
    Parser parser(out, options);
    Result r = parser.Run();
    if (!r) out.Clear();
    return r;
}
}
