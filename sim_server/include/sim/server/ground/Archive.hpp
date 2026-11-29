#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

// Telemetry archive, the .tlmarc format of docs/ground_segment_plan.md section 5. Little-endian,
// append-only: a 64-byte header, then records of a 14-byte header plus one CCSDS packet. All fields
// are serialised byte by byte (no struct copies). This format is a contract; change it only with a
// formatVersion bump and tests.
namespace sim::server::ground {

inline constexpr char kArchiveMagic[8] = {'S', 'T', 'L', 'M', 'A', 'R', 'C', '1'};
inline constexpr std::uint16_t kArchiveFormatVersion = 1;
inline constexpr std::size_t kArchiveHeaderSize = 64;
inline constexpr std::size_t kRecordHeaderSize = 14;
inline constexpr std::uint16_t kRecordSync = 0xA55A;
inline constexpr std::size_t kMaxArchivePacket = 256;  // [bytes] equals vehicle::kMaxTelemetryPacket
inline constexpr std::size_t kIndexStride = 256;       // one in-memory index entry per this many records
inline constexpr std::uint32_t kArchiveFlagIdeal = 1U;
inline constexpr std::uint32_t kArchiveFlagCatch = 2U;
inline constexpr std::uint64_t kNoLimit = std::numeric_limits<std::uint64_t>::max();

// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final xor. crc16("123456789") = 0x29B1.
std::uint16_t crc16(const std::uint8_t* data, std::size_t n, std::uint16_t crc = 0xFFFFU) noexcept;

struct ArchiveHeader {
    std::uint16_t formatVersion = kArchiveFormatVersion;
    std::uint16_t headerSize = static_cast<std::uint16_t>(kArchiveHeaderSize);
    std::uint32_t runId = 0;
    std::uint64_t seed = 0;
    std::uint32_t dictionaryVersion = 0;
    std::uint32_t dictionaryHash = 0;
    double timeScale = 1.0;
    std::int64_t startUnix = 0;  // [s] informational wall time
    std::uint32_t flags = 0;
};

struct IndexEntry {
    double groundTime = 0.0;   // [s]
    std::uint64_t offset = 0;  // [bytes] of the record in the file
};

// Appends records. One writer thread; committedBytes() may be read from any thread.
class ArchiveWriter {
public:
    ArchiveWriter() = default;
    ArchiveWriter(const ArchiveWriter&) = delete;
    ArchiveWriter& operator=(const ArchiveWriter&) = delete;

    // Creates (truncates) the file, writes and flushes the header. On failure returns false and fills `error`.
    bool open(const std::filesystem::path& path, const ArchiveHeader& header, std::string* error = nullptr);
    // Appends one record. False when closed, the packet is empty or longer than kMaxArchivePacket, or the
    // stream failed. Does not allocate except when the sparse index grows (one entry per 256 records).
    bool append(double groundTime, const std::uint8_t* packet, std::size_t length) noexcept;
    // Flushes to the OS and publishes the new committed size to readers.
    bool flush() noexcept;
    void close() noexcept;

    bool isOpen() const noexcept { return file_.is_open(); }
    // Bytes of the file that are complete records (or the header) and flushed. Readers must not look past it.
    std::uint64_t committedBytes() const noexcept { return committed_.load(std::memory_order_acquire); }
    std::uint64_t recordCount() const noexcept { return records_; }
    const std::vector<IndexEntry>& index() const noexcept { return index_; }  // writer thread only
    const std::filesystem::path& path() const noexcept { return path_; }

private:
    std::ofstream file_;
    std::filesystem::path path_;
    std::atomic<std::uint64_t> committed_{0};
    std::uint64_t written_ = 0;
    std::uint64_t records_ = 0;
    std::vector<IndexEntry> index_;
};

enum class ArchiveStatus : std::uint8_t { Ok, CannotOpen, TruncatedHeader, BadMagic, UnsupportedVersion, BadHeaderSize };

struct ArchiveRecord {
    std::uint64_t offset = 0;
    double groundTime = 0.0;
    std::uint16_t length = 0;
    std::array<std::uint8_t, kMaxArchivePacket> bytes{};
};

struct ArchiveStats {
    std::uint64_t records = 0;       // valid records found
    std::uint64_t skippedBytes = 0;  // bytes skipped to resynchronise after mid-file damage
    bool truncatedTail = false;      // bytes after the last valid record that do not form one
    std::uint64_t tailBytes = 0;     // size of that tail
    double firstGroundTime = 0.0;
    double lastGroundTime = 0.0;
};

// Random-access reader. open() scans the readable range once to build the sparse index and the
// statistics; refresh() extends that scan when the writer has committed more. Reads never go past `limit`.
class ArchiveReader {
public:
    ArchiveReader() = default;
    ArchiveReader(const ArchiveReader&) = delete;
    ArchiveReader& operator=(const ArchiveReader&) = delete;

    // `limitBytes`: do not read beyond this offset (pass the writer's committedBytes() for a live file).
    ArchiveStatus open(const std::filesystem::path& path, std::uint64_t limitBytes = kNoLimit);
    // Raises the limit (never lowers it) and scans the new bytes, extending index and stats.
    void refresh(std::uint64_t limitBytes);

    const ArchiveHeader& header() const noexcept { return header_; }
    const ArchiveStats& stats() const noexcept { return stats_; }
    const std::vector<IndexEntry>& index() const noexcept { return index_; }
    std::uint64_t limit() const noexcept { return limit_; }

    // Cursor control for next(): the first record, or the latest index entry with groundTime <= t.
    void seekStart() noexcept { pos_ = header_.headerSize; }
    void seekTime(double groundTime) noexcept;
    // Reads the next valid record at or after the cursor (resynchronising over damage). False at the end.
    bool next(ArchiveRecord& out);
    // Reads the record at exactly `offset` (an offset previously returned in ArchiveRecord::offset).
    bool readAt(std::uint64_t offset, ArchiveRecord& out);

private:
    bool fetch(std::uint64_t offset, std::size_t n, std::uint8_t* dst);
    bool parseAt(std::uint64_t offset, ArchiveRecord& out);
    // Finds the next valid record at or after `from`; `skipped` receives the bytes passed over.
    bool findRecord(std::uint64_t from, ArchiveRecord& out, std::uint64_t& skipped);
    void scan();

    std::ifstream file_;
    ArchiveHeader header_;
    ArchiveStats stats_;
    std::vector<IndexEntry> index_;
    std::vector<std::uint8_t> cache_;
    std::uint64_t cacheOffset_ = 0;
    std::uint64_t limit_ = 0;
    std::uint64_t pos_ = 0;      // cursor for next()
    std::uint64_t scanPos_ = 0;  // end of the last valid record found by scan()
};

}  // namespace sim::server::ground
