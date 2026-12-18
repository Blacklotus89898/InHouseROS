#pragma once

#include <algorithm>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

/// `text` with everything but printable ASCII replaced by '.', so that data
/// cannot send control codes to the terminal.
inline std::string printable(std::string_view text) {
    std::string out(text);
    std::replace_if(out.begin(), out.end(), [](char c) { return c < 0x20 || c > 0x7e; }, '.');
    return out;
}

/// Prints raw samples from a description of their fields, such as
/// "f64x3,i32,str16": comma-separated, in order, laid out like a C++ struct.
///
/// Fields: i8 u8 i16 u16 i32 u32 i64 u64 f32 f64 and strN (char[N]), each with
/// an optional repeat count xN. Throws std::invalid_argument for anything else.
class FieldFormat {
public:
    explicit FieldFormat(std::string_view spec) {
        std::size_t align = 1;
        for (bool more = true; more;) {
            const std::size_t comma = spec.find(',');
            const Field field = parse_field(spec.substr(0, comma));
            size_ = round_up(size_, field.align);
            fields_.push_back(field);
            fields_.back().offset = size_;
            size_ += field.size * field.count;
            align = std::max(align, field.align);
            more = comma != std::string_view::npos;
            spec.remove_prefix(more ? comma + 1 : spec.size());
        }
        size_ = round_up(size_, align);
    }

    /// Size of the struct, with its padding.
    [[nodiscard]] std::size_t size() const noexcept { return size_; }

    /// The values, separated by spaces. `digits` is the most significant digits
    /// of f32 and f64; 0 prints them exactly. Throws if `sample` is not size() bytes.
    [[nodiscard]] std::string print(const std::vector<std::byte>& sample,
                                    int digits = 0) const {
        if (sample.size() != size_) {
            throw std::invalid_argument("the format describes " + std::to_string(size_) +
                                        " bytes, but a sample has " +
                                        std::to_string(sample.size()));
        }
        std::string out;
        for (const Field& f : fields_) {
            for (std::size_t i = 0; i < f.count; ++i) {
                out += out.empty() ? "" : " ";
                out += f.print(sample.data() + f.offset + i * f.size, f.size, digits);
            }
        }
        return out;
    }

    /// How many values parse() takes: one per number, one per string field.
    [[nodiscard]] std::size_t value_count() const noexcept {
        std::size_t n = 0;
        for (const Field& f : fields_) {
            n += f.count;
        }
        return n;
    }

    /// A sample of size() bytes holding `values`, in the order print() shows them.
    /// Padding is zero. Throws std::invalid_argument for a wrong count, a value
    /// that is not a number of its type or out of its range, or a string that
    /// does not fit (strN takes up to N - 1 characters).
    [[nodiscard]] std::vector<std::byte> parse(const std::vector<std::string>& values) const {
        if (values.size() != value_count()) {
            throw std::invalid_argument("the format takes " + std::to_string(value_count()) +
                                        " values, got " + std::to_string(values.size()));
        }
        std::vector<std::byte> sample(size_);
        std::size_t next = 0;
        for (const Field& f : fields_) {
            for (std::size_t i = 0; i < f.count; ++i) {
                f.parse(values[next++], sample.data() + f.offset + i * f.size, f.size);
            }
        }
        return sample;
    }

private:
    using Print = std::string (*)(const std::byte*, std::size_t, int digits);
    using Parse = void (*)(std::string_view text, std::byte* out, std::size_t size);

    struct Field {
        std::size_t size;
        std::size_t align;
        Print print;
        Parse parse;
        std::size_t count = 1;
        std::size_t offset = 0;
    };

    static constexpr std::size_t kMaxCount = 1 << 20; // also keeps size_ from overflowing

    static std::size_t round_up(std::size_t n, std::size_t align) {
        return (n + align - 1) / align * align;
    }

    template <typename T>
    static std::string print_number(const std::byte* data, std::size_t,
                                    [[maybe_unused]] int digits) {
        T value;
        std::memcpy(&value, data, sizeof(T));
        char text[32]; // the shortest form of any double fits
        if constexpr (std::is_floating_point_v<T>) {
            if (digits > 0) {
                const auto end = std::to_chars(std::begin(text), std::end(text), value,
                                               std::chars_format::general, std::min(digits, 17))
                                     .ptr;
                return {text, end};
            }
        }
        const auto end = std::to_chars(std::begin(text), std::end(text), value).ptr;
        return {text, end};
    }

    template <typename T>
    static void parse_number(std::string_view text, std::byte* out, std::size_t) {
        T value{};
        const char* end = text.data() + text.size();
        const char* begin = text.data();
        if constexpr (std::is_unsigned_v<T>) {
            if (!text.empty() && text.front() == '-') {
                bad_value(text, "a number 0 or above");
            }
        }
        if (text.size() > 1 && text[0] == '+' && text[1] != '-') {
            ++begin; // from_chars does not take a plus sign
        }
        const auto [ptr, error] = std::from_chars(begin, end, value);
        if (error != std::errc{} || ptr != end || begin == end) {
            bad_value(text, std::is_floating_point_v<T> ? "a number" : "a whole number in range");
        }
        std::memcpy(out, &value, sizeof(T));
    }

    static void parse_text(std::string_view text, std::byte* out, std::size_t size) {
        if (text.size() >= size) {
            bad_value(text, "at most " + std::to_string(size - 1) + " characters");
        }
        std::memcpy(out, text.data(), text.size()); // the rest stays zero
    }

    [[noreturn]] static void bad_value(std::string_view text, const std::string& expected) {
        throw std::invalid_argument("bad value '" + std::string(text) + "' (expected " +
                                    expected + ")");
    }

    static std::string print_text(const std::byte* data, std::size_t size, int) {
        const std::string_view all(reinterpret_cast<const char*>(data), size);
        return '"' + printable(all.substr(0, all.find('\0'))) + '"';
    }

    template <typename T>
    static Field number() {
        return {sizeof(T), alignof(T), &print_number<T>, &parse_number<T>};
    }

    static std::size_t parse_count(std::string_view digits, std::string_view field) {
        std::size_t n = 0;
        const char* end = digits.data() + digits.size();
        const auto [ptr, error] = std::from_chars(digits.data(), end, n);
        if (error != std::errc{} || ptr != end || n == 0 || n > kMaxCount) {
            fail(field);
        }
        return n;
    }

    [[noreturn]] static void fail(std::string_view field) {
        throw std::invalid_argument("bad field '" + std::string(field) +
                                    "' (expected e.g. f64, i32x3 or str16)");
    }

    static Field parse_field(std::string_view field) {
        const std::size_t x = field.find('x');
        Field out = parse_type(field.substr(0, x), field);
        if (x != std::string_view::npos) {
            out.count = parse_count(field.substr(x + 1), field);
        }
        return out;
    }

    static Field parse_type(std::string_view type, std::string_view field) {
        struct Named {
            std::string_view name;
            Field field;
        };
        static const Named kNumbers[] = {
            {"i8", number<std::int8_t>()},    {"u8", number<std::uint8_t>()},
            {"i16", number<std::int16_t>()},  {"u16", number<std::uint16_t>()},
            {"i32", number<std::int32_t>()},  {"u32", number<std::uint32_t>()},
            {"i64", number<std::int64_t>()},  {"u64", number<std::uint64_t>()},
            {"f32", number<float>()},         {"f64", number<double>()},
        };
        for (const Named& n : kNumbers) {
            if (n.name == type) {
                return n.field;
            }
        }
        if (type.substr(0, 3) != "str") {
            fail(field);
        }
        return {parse_count(type.substr(3), field), 1, &print_text, &parse_text};
    }

    std::vector<Field> fields_;
    std::size_t size_ = 0;
};

/// Offset, 16 bytes in hex and as text, one line per 16 bytes.
inline std::string hex_dump(const std::vector<std::byte>& data) {
    static constexpr std::string_view kDigits = "0123456789abcdef";
    static constexpr std::size_t kPerLine = 16;
    std::string out;
    for (std::size_t line = 0; line < data.size(); line += kPerLine) {
        for (int shift = line > 0xffff ? 28 : 12; shift >= 0; shift -= 4) {
            out += kDigits[(line >> shift) & 0xf];
        }
        out += "  ";
        std::string text;
        for (std::size_t i = line; i < std::min(line + kPerLine, data.size()); ++i) {
            const auto byte = std::to_integer<unsigned>(data[i]);
            out += kDigits[byte >> 4];
            out += kDigits[byte & 0xf];
            out += ' ';
            text += static_cast<char>(byte);
        }
        out.append((kPerLine - text.size()) * 3, ' ');
        out += " |" + printable(text) + "|\n";
    }
    return out;
}

/// The first `most` bytes in hex, with "..." if there are more.
inline std::string hex_bytes(const std::vector<std::byte>& data, std::size_t most) {
    static constexpr std::string_view kDigits = "0123456789abcdef";
    std::string out;
    for (std::size_t i = 0; i < std::min(most, data.size()); ++i) {
        const auto byte = std::to_integer<unsigned>(data[i]);
        out += i == 0 ? "" : " ";
        out += kDigits[byte >> 4];
        out += kDigits[byte & 0xf];
    }
    return data.size() > most ? out + " ..." : out;
}
