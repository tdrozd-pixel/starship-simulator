#include "sim/server/ground/Archive.hpp"

#include <algorithm>
#include <bit>
#include <cstring>
#include <system_error>

namespace sim::server::ground {
namespace {

constexpr std::size_t kCacheBytes = 64U * 1024U;

constexpr std::array<std::uint16_t, 256> makeCrcTable() {
    std::array<std::uint16_t, 256> t{};
    for (std::uint32_t i = 0; i < 256U; ++i) {
        auto c = static_cast<std::uint16_t>(i << 8);
        for (int b = 0; b < 8; ++b) {
            c = static_cast<std::uint16_t>((c & 0x8000U) != 0U ? ((static_cast<std::uint32_t>(c) << 1) ^ 0x1021U) : (static_cast<std::uint32_t>(c) << 1));
        }
        t[i] = c;
    }
    return t;
}
constexpr std::array<std::uint16_t, 256> kCrcTable = makeCrcTable();

void putU16(std::uint8_t* p, std::uint16_t v) {
    p[0] = static_cast<std::uint8_t>(v & 0xFFU);
    p[1] = static_cast<std::uint8_t>((v >> 8) & 0xFFU);
}
void putU32(std::uint8_t* p, std::uint32_t v) {
    for (int i = 0; i < 4; ++i) {
        p[i] = static_cast<std::uint8_t>((v >> (8 * i)) & 0xFFU);
    }
}
void putU64(std::uint8_t* p, std::uint64_t v) {
    for (int i = 0; i < 8; ++i) {
        p[i] = static_cast<std::uint8_t>((v >> (8 * i)) & 0xFFU);
    }
}
std::uint16_t getU16(const std::uint8_t* p) { return static_cast<std::uint16_t>(p[0] | (p[1] << 8)); }
std::uint32_t getU32(const std::uint8_t* p) {
    std::uint32_t v = 0;
    for (int i = 0; i < 4; ++i) {
        v |= static_cast<std::uint32_t>(p[i]) << (8 * i);
    }
    return v;
}
std::uint64_t getU64(const std::uint8_t* p) {
    std::uint64_t v = 0;
    for (int i = 0; i < 8; ++i) {
        v |= static_cast<std::uint64_t>(p[i]) << (8 * i);
    }
    return v;
}

void encodeHeader(const ArchiveHeader& h, std::uint8_t* out) {
    std::memset(out, 0, kArchiveHeaderSize);
    std::memcpy(out, kArchiveMagic, sizeof kArchiveMagic);
    putU16(out + 8, h.formatVersion);
    putU16(out + 10, h.headerSize);
    putU32(out + 12, h.runId);
    putU64(out + 16, h.seed);
    putU32(out + 24, h.dictionaryVersion);
    putU32(out + 28, h.dictionaryHash);
    putU64(out + 32, std::bit_cast<std::uint64_t>(h.timeScale));
    putU64(out + 40, static_cast<std::uint64_t>(h.startUnix));
    putU32(out + 48, h.flags);
}

}  // namespace

std::uint16_t crc16(const std::uint8_t* data, std::size_t n, std::uint16_t crc) noexcept {
    for (std::size_t i = 0; i < n; ++i) {
        crc = static_cast<std::uint16_t>((crc << 8) ^ kCrcTable[static_cast<std::uint8_t>((crc >> 8) ^ data[i])]);
    }
    return crc;
}

// ---------------------------------------------------------------------------------------------
// Writer

bool ArchiveWriter::open(const std::filesystem::path& path, const ArchiveHeader& header, std::string* error) {
    close();
    path_ = path;
    file_.open(path, std::ios::binary | std::ios::trunc | std::ios::out);
    if (!file_.is_open()) {
        if (error != nullptr) {
            *error = "cannot create " + path.string();
        }
        return false;
    }
    std::uint8_t buf[kArchiveHeaderSize];
    ArchiveHeader h = header;
    h.formatVersion = kArchiveFormatVersion;
    h.headerSize = static_cast<std::uint16_t>(kArchiveHeaderSize);
    encodeHeader(h, buf);
    file_.write(reinterpret_cast<const char*>(buf), static_cast<std::streamsize>(kArchiveHeaderSize));
    written_ = kArchiveHeaderSize;
    records_ = 0;
    index_.clear();
    index_.reserve(1024);
    committed_.store(0, std::memory_order_release);
    if (!flush()) {
        if (error != nullptr) {
            *error = "cannot write header of " + path.string();
        }
        file_.close();
        return false;
    }
    return true;
}

bool ArchiveWriter::append(double groundTime, const std::uint8_t* packet, std::size_t length) noexcept {
    if (!file_.is_open() || packet == nullptr || length == 0 || length > kMaxArchivePacket) {
        return false;
    }
    std::uint8_t buf[kRecordHeaderSize + kMaxArchivePacket];
    putU16(buf, kRecordSync);
    putU16(buf + 2, static_cast<std::uint16_t>(length));
    putU64(buf + 4, std::bit_cast<std::uint64_t>(groundTime));
    std::memcpy(buf + kRecordHeaderSize, packet, length);
    std::uint16_t crc = crc16(buf + 2, 10);
    crc = crc16(packet, length, crc);
    putU16(buf + 12, crc);
    file_.write(reinterpret_cast<const char*>(buf), static_cast<std::streamsize>(kRecordHeaderSize + length));
    if (!file_) {
        return false;
    }
    if (records_ % kIndexStride == 0) {
        index_.push_back({groundTime, written_});
    }
    ++records_;
    written_ += kRecordHeaderSize + length;
    return true;
}

bool ArchiveWriter::flush() noexcept {
    if (!file_.is_open()) {
        return false;
    }
    file_.flush();
    if (!file_) {
        return false;
    }
    committed_.store(written_, std::memory_order_release);
    return true;
}

void ArchiveWriter::close() noexcept {
    if (file_.is_open()) {
        flush();
        file_.close();
    }
}

// ---------------------------------------------------------------------------------------------
// Reader

ArchiveStatus ArchiveReader::open(const std::filesystem::path& path, std::uint64_t limitBytes) {
    file_.close();
    file_.clear();
    header_ = ArchiveHeader{};
    stats_ = ArchiveStats{};
    index_.clear();
    cache_.clear();
    cacheOffset_ = 0;
    file_.open(path, std::ios::binary | std::ios::in);
    if (!file_.is_open()) {
        return ArchiveStatus::CannotOpen;
    }
    std::error_code ec;
    const std::uint64_t size = std::filesystem::file_size(path, ec);
    if (ec) {
        file_.close();
        return ArchiveStatus::CannotOpen;
    }
    std::uint8_t buf[kArchiveHeaderSize] = {};
    file_.read(reinterpret_cast<char*>(buf), static_cast<std::streamsize>(kArchiveHeaderSize));
    const auto got = static_cast<std::size_t>(file_.gcount());
    file_.clear();
    if (got < 12U) {
        file_.close();
        return ArchiveStatus::TruncatedHeader;
    }
    if (std::memcmp(buf, kArchiveMagic, sizeof kArchiveMagic) != 0) {
        file_.close();
        return ArchiveStatus::BadMagic;
    }
    header_.formatVersion = getU16(buf + 8);
    header_.headerSize = getU16(buf + 10);
    if (header_.formatVersion > kArchiveFormatVersion) {
        file_.close();
        return ArchiveStatus::UnsupportedVersion;
    }
    if (header_.headerSize < kArchiveHeaderSize) {
        file_.close();
        return ArchiveStatus::BadHeaderSize;
    }
    if (got < kArchiveHeaderSize) {
        file_.close();
        return ArchiveStatus::TruncatedHeader;
    }
    header_.runId = getU32(buf + 12);
    header_.seed = getU64(buf + 16);
    header_.dictionaryVersion = getU32(buf + 24);
    header_.dictionaryHash = getU32(buf + 28);
    header_.timeScale = std::bit_cast<double>(getU64(buf + 32));
    header_.startUnix = static_cast<std::int64_t>(getU64(buf + 40));
    header_.flags = getU32(buf + 48);
    limit_ = std::min(limitBytes, size);
    pos_ = header_.headerSize;
    scanPos_ = header_.headerSize;
    scan();
    return ArchiveStatus::Ok;
}

void ArchiveReader::refresh(std::uint64_t limitBytes) {
    if (!file_.is_open()) {
        return;
    }
    file_.clear();
    file_.seekg(0, std::ios::end);
    const auto end = file_.tellg();
    if (end < 0) {
        return;
    }
    const std::uint64_t target = std::min(limitBytes, static_cast<std::uint64_t>(end));
    if (target > limit_) {
        limit_ = target;
        scan();
    }
}

void ArchiveReader::seekTime(double groundTime) noexcept {
    pos_ = header_.headerSize;
    // last index entry with groundTime <= t
    std::size_t lo = 0;
    std::size_t hi = index_.size();
    while (lo < hi) {
        const std::size_t mid = lo + (hi - lo) / 2;
        if (index_[mid].groundTime <= groundTime) {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    if (lo > 0) {
        pos_ = index_[lo - 1].offset;
    }
}

bool ArchiveReader::fetch(std::uint64_t offset, std::size_t n, std::uint8_t* dst) {
    if (offset > limit_ || n > limit_ - offset) {
        return false;
    }
    const bool inCache = offset >= cacheOffset_ && offset + n <= cacheOffset_ + cache_.size();
    if (!inCache) {
        const auto want = static_cast<std::size_t>(std::min<std::uint64_t>(kCacheBytes, limit_ - offset));
        cache_.resize(kCacheBytes);  // capacity is retained after the first call
        file_.clear();
        file_.seekg(static_cast<std::streamoff>(offset));
        file_.read(reinterpret_cast<char*>(cache_.data()), static_cast<std::streamsize>(want));
        cache_.resize(static_cast<std::size_t>(file_.gcount()));
        file_.clear();
        cacheOffset_ = offset;
        if (cache_.size() < n) {
            return false;
        }
    }
    std::memcpy(dst, cache_.data() + (offset - cacheOffset_), n);
    return true;
}

bool ArchiveReader::parseAt(std::uint64_t offset, ArchiveRecord& out) {
    std::uint8_t hdr[kRecordHeaderSize];
    if (!fetch(offset, kRecordHeaderSize, hdr) || getU16(hdr) != kRecordSync) {
        return false;
    }
    const std::uint16_t length = getU16(hdr + 2);
    if (length == 0 || length > kMaxArchivePacket) {
        return false;
    }
    if (!fetch(offset + kRecordHeaderSize, length, out.bytes.data())) {
        return false;
    }
    std::uint16_t crc = crc16(hdr + 2, 10);
    crc = crc16(out.bytes.data(), length, crc);
    if (crc != getU16(hdr + 12)) {
        return false;
    }
    out.offset = offset;
    out.length = length;
    out.groundTime = std::bit_cast<double>(getU64(hdr + 4));
    return true;
}

bool ArchiveReader::findRecord(std::uint64_t from, ArchiveRecord& out, std::uint64_t& skipped) {
    std::uint64_t p = from;
    while (p + kRecordHeaderSize <= limit_) {
        if (parseAt(p, out)) {
            skipped = p - from;
            return true;
        }
        ++p;
    }
    skipped = 0;
    return false;
}

bool ArchiveReader::next(ArchiveRecord& out) {
    std::uint64_t skipped = 0;
    if (!findRecord(pos_, out, skipped)) {
        pos_ = limit_;
        return false;
    }
    pos_ = out.offset + kRecordHeaderSize + out.length;
    return true;
}

bool ArchiveReader::readAt(std::uint64_t offset, ArchiveRecord& out) { return parseAt(offset, out); }

void ArchiveReader::scan() {
    ArchiveRecord rec;
    std::uint64_t skipped = 0;
    while (findRecord(scanPos_, rec, skipped)) {
        stats_.skippedBytes += skipped;
        if (stats_.records % kIndexStride == 0) {
            index_.push_back({rec.groundTime, rec.offset});
        }
        if (stats_.records == 0) {
            stats_.firstGroundTime = rec.groundTime;
        }
        stats_.lastGroundTime = rec.groundTime;
        ++stats_.records;
        scanPos_ = rec.offset + kRecordHeaderSize + rec.length;
    }
    stats_.tailBytes = limit_ > scanPos_ ? limit_ - scanPos_ : 0;
    stats_.truncatedTail = stats_.tailBytes > 0;
}

}  // namespace sim::server::ground
