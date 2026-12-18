#pragma once

// The file `ihrs bag` records topics into and plays them back from.
//
// A file is the 8 bytes "IHRSBAG1", then records, each one: kind (u8), length of the rest
// (u32), the rest. Integers are in the machine's byte order (Linux on x86-64 and ARM64:
// little-endian). Strings are a u16 length and the bytes.
//
//   kTopic:  id (u16), element size (u32), ring depth (u32), segment, topic, type
//   kSample: id (u16), time since the recording started in ns (i64), element-size bytes
//
// A topic comes before its samples, and samples are in time order. A recording cut short
// (the recorder was killed) ends at its last whole record.

#include <cstddef>
#include <cstdint>
#include <algorithm>
#include <cstring>
#include <fstream>
#include <span>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

namespace ihrs::tools {

inline constexpr char kBagMagic[8] = {'I', 'H', 'R', 'S', 'B', 'A', 'G', '1'};

struct BagTopic {
    std::uint16_t id = 0;
    std::uint32_t element_size = 0;
    std::uint32_t depth = 0;
    std::string segment;
    std::string topic;
    std::string type;
};

struct BagSample {
    std::uint16_t id = 0;
    std::int64_t time_ns = 0;
    std::vector<std::byte> data;
};

class BagWriter {
public:
    /// Creates or empties `path`. Throws std::runtime_error if it cannot.
    explicit BagWriter(const std::string& path) : out_(path, std::ios::binary | std::ios::trunc) {
        if (!out_) {
            throw std::runtime_error("cannot write " + path);
        }
        out_.write(kBagMagic, sizeof kBagMagic);
    }

    /// Returns the topic's id, to give to add_sample().
    std::uint16_t add_topic(std::uint32_t element_size, std::uint32_t depth,
                            const std::string& segment, const std::string& topic,
                            const std::string& type) {
        if (sizes_.size() == 0xFFFF) {
            throw std::runtime_error("too many topics in one recording");
        }
        const auto id = static_cast<std::uint16_t>(sizes_.size());
        sizes_.push_back(element_size);
        std::vector<std::byte> rest;
        put(rest, id);
        put(rest, element_size);
        put(rest, depth);
        put_string(rest, segment);
        put_string(rest, topic);
        put_string(rest, type);
        write(kTopic, rest, {});
        return id;
    }

    /// `data` must be the topic's element size (otherwise std::invalid_argument).
    void add_sample(std::uint16_t id, std::int64_t time_ns, std::span<const std::byte> data) {
        if (id >= sizes_.size() || data.size() != sizes_[id]) {
            throw std::invalid_argument("sample of the wrong size or unknown topic");
        }
        std::vector<std::byte> head;
        put(head, id);
        put(head, time_ns);
        write(kSample, head, data);
    }

    void flush() { out_.flush(); }

private:
    static constexpr std::uint8_t kTopic = 1;
    static constexpr std::uint8_t kSample = 2;
    friend class BagReader;

    template <typename T>
    static void put(std::vector<std::byte>& out, T value) {
        const auto* p = reinterpret_cast<const std::byte*>(&value);
        out.insert(out.end(), p, p + sizeof value);
    }
    static void put_string(std::vector<std::byte>& out, const std::string& s) {
        const auto n = static_cast<std::uint16_t>(std::min<std::size_t>(s.size(), 0xFFFF));
        put(out, n);
        const auto* p = reinterpret_cast<const std::byte*>(s.data());
        out.insert(out.end(), p, p + n);
    }
    void write(std::uint8_t kind, const std::vector<std::byte>& head,
               std::span<const std::byte> tail) {
        const auto length = static_cast<std::uint32_t>(head.size() + tail.size());
        out_.put(static_cast<char>(kind));
        out_.write(reinterpret_cast<const char*>(&length), sizeof length);
        out_.write(reinterpret_cast<const char*>(head.data()),
                   static_cast<std::streamsize>(head.size()));
        out_.write(reinterpret_cast<const char*>(tail.data()),
                   static_cast<std::streamsize>(tail.size()));
        if (!out_) {
            throw std::runtime_error("cannot write the recording (disk full?)");
        }
    }

    std::ofstream out_;
    std::vector<std::uint32_t> sizes_; // element size, by topic id
};

class BagReader {
public:
    using Entry = std::variant<BagTopic, BagSample>;

    /// Throws std::runtime_error if `path` cannot be read or is not a recording.
    explicit BagReader(const std::string& path) : in_(path, std::ios::binary) {
        char magic[sizeof kBagMagic] = {};
        if (!in_ || !in_.read(magic, sizeof magic) ||
            std::memcmp(magic, kBagMagic, sizeof magic) != 0) {
            throw std::runtime_error(path + " is not an ihrs recording");
        }
    }

    /// The next topic or sample; false at the end. Throws std::runtime_error if a record
    /// is malformed (as opposed to cut short, which ends the recording: see truncated()).
    bool next(Entry& entry) {
        std::uint8_t kind = 0;
        std::uint32_t length = 0;
        if (!in_.read(reinterpret_cast<char*>(&kind), 1)) {
            return false; // the end
        }
        if (!in_.read(reinterpret_cast<char*>(&length), sizeof length)) {
            truncated_ = true;
            return false;
        }
        if (length > kMaxRecord) {
            throw std::runtime_error("malformed recording: record of " + std::to_string(length) +
                                     " bytes");
        }
        buffer_.resize(length);
        if (!in_.read(reinterpret_cast<char*>(buffer_.data()), length)) {
            truncated_ = true;
            return false;
        }
        std::size_t at = 0;
        if (kind == BagWriter::kTopic) {
            BagTopic t;
            t.id = get<std::uint16_t>(at);
            t.element_size = get<std::uint32_t>(at);
            t.depth = get<std::uint32_t>(at);
            t.segment = get_string(at);
            t.topic = get_string(at);
            t.type = get_string(at);
            if (t.id != sizes_.size()) {
                throw std::runtime_error("malformed recording: topics out of order");
            }
            sizes_.push_back(t.element_size);
            entry = std::move(t);
            return true;
        }
        if (kind == BagWriter::kSample) {
            BagSample s;
            s.id = get<std::uint16_t>(at);
            s.time_ns = get<std::int64_t>(at);
            if (s.id >= sizes_.size() || length - at != sizes_[s.id]) {
                throw std::runtime_error("malformed recording: sample of an unknown topic or "
                                         "of the wrong size");
            }
            s.data.assign(buffer_.begin() + static_cast<std::ptrdiff_t>(at), buffer_.end());
            entry = std::move(s);
            return true;
        }
        throw std::runtime_error("malformed recording: unknown record kind " +
                                 std::to_string(kind));
    }

    /// True if the recording ended in the middle of a record.
    [[nodiscard]] bool truncated() const { return truncated_; }

private:
    static constexpr std::uint32_t kMaxRecord = (1U << 30) + (1U << 20); // rings' largest + room

    template <typename T>
    T get(std::size_t& at) const {
        if (at + sizeof(T) > buffer_.size()) {
            throw std::runtime_error("malformed recording: record too short");
        }
        T value;
        std::memcpy(&value, buffer_.data() + at, sizeof value);
        at += sizeof value;
        return value;
    }
    std::string get_string(std::size_t& at) const {
        const auto n = get<std::uint16_t>(at);
        if (at + n > buffer_.size()) {
            throw std::runtime_error("malformed recording: record too short");
        }
        std::string s(reinterpret_cast<const char*>(buffer_.data() + at), n);
        at += n;
        return s;
    }

    std::ifstream in_;
    std::vector<std::byte> buffer_;
    std::vector<std::uint32_t> sizes_;
    bool truncated_ = false;
};

} // namespace ihrs::tools
