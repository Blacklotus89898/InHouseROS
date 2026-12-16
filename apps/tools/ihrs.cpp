// Looks at the topics of other processes: list, echo, hz.
#include "field_format.hpp"

#include <ihrs/ipc/ring_info.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace {

using namespace std::chrono_literals;
using ihrs::ipc::Recv;
using ihrs::ipc::RingInfo;

constexpr std::string_view kUsage =
    "Usage: ihrs topic <command>\n"
    "\n"
    "Looks at topics that other processes publish through shared-memory rings.\n"
    "\n"
    "  list                        all topics of this user on this machine\n"
    "  echo <topic> [options]      print samples as they arrive\n"
    "  hz <topic> [--for seconds]  samples per second, measured every second\n"
    "\n"
    "Options of echo:\n"
    "  --count n     stop after n samples\n"
    "  --as fields   decode samples instead of printing hex, for example\n"
    "                --as f64x3,i32 for struct { double v[3]; int seq; }\n"
    "                fields: i8 u8 i16 u16 i32 u32 i64 u64 f32 f64 strN\n"
    "\n"
    "<topic> is a name from `list`: the topic or its segment.\n";

struct UsageError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

std::uint64_t parse_positive(std::string_view option, std::string_view text) {
    std::uint64_t n = 0;
    const char* end = text.data() + text.size();
    const auto [ptr, error] = std::from_chars(text.data(), end, n);
    if (error != std::errc{} || ptr != end || n == 0) {
        throw UsageError(std::string(option) + " needs a whole number above 0, got '" +
                         std::string(text) + "'");
    }
    return n;
}

/// The segment of the topic (or segment) called `name`.
std::string find_segment(const std::string& name) {
    std::vector<RingInfo> found = ihrs::ipc::list_rings();
    std::erase_if(found,
                  [&](const RingInfo& r) { return r.segment != name && r.topic != name; });
    // A segment name is unique, and a live publisher beats one that died.
    for (const RingInfo& r : found) {
        if (r.segment == name) {
            return r.segment;
        }
    }
    if (std::any_of(found.begin(), found.end(), [](const auto& r) { return r.publisher_alive; })) {
        std::erase_if(found, [](const RingInfo& r) { return !r.publisher_alive; });
    }
    if (found.empty()) {
        throw std::runtime_error("no topic '" + name + "' (see `ihrs topic list`)");
    }
    if (found.size() > 1) {
        std::string message = "several rings carry '" + name + "'; name one segment:";
        for (const RingInfo& r : found) {
            message += " " + r.segment;
        }
        throw std::runtime_error(message);
    }
    return found.front().segment;
}

void list() {
    using Row = std::array<std::string, 7>;
    std::vector<Row> rows{{"TOPIC", "TYPE", "BYTES", "DEPTH", "SENT", "PUBLISHER", "SEGMENT"}};
    for (const RingInfo& r : ihrs::ipc::list_rings()) {
        rows.push_back({r.topic.empty() ? "-" : printable(r.topic), printable(r.type),
                        std::to_string(r.element_size), std::to_string(r.capacity),
                        std::to_string(r.published), r.publisher_alive ? "alive" : "dead",
                        printable(r.segment)});
    }
    if (rows.size() == 1) {
        std::cout << "No topics.\n";
        return;
    }
    Row widest;
    for (std::size_t column = 0; column < widest.size(); ++column) {
        for (const Row& row : rows) {
            widest[column].resize(std::max(widest[column].size(), row[column].size()), ' ');
        }
    }
    for (const Row& row : rows) {
        for (std::size_t column = 0; column + 1 < row.size(); ++column) {
            std::cout << std::left << std::setw(static_cast<int>(widest[column].size() + 2))
                      << row[column];
        }
        std::cout << row.back() << "\n";
    }
}

void echo(const std::string& topic, std::optional<std::uint64_t> count,
          const std::optional<FieldFormat>& format) {
    ihrs::ipc::RawRingSubscriber sub(find_segment(topic));
    if (format && format->size() != sub.info().element_size) {
        throw std::runtime_error("--as describes " + std::to_string(format->size()) +
                                 " bytes, but samples have " +
                                 std::to_string(sub.info().element_size));
    }
    std::vector<std::byte> sample;
    for (std::uint64_t printed = 0; !count || printed < *count;) {
        const std::uint64_t lost_before = sub.dropped();
        const Recv r = sub.receive(sample, 500ms);
        if (r == Recv::Disconnected) {
            throw std::runtime_error("the publisher is gone");
        }
        if (r == Recv::Empty) {
            continue;
        }
        if (r == Recv::Overwritten) {
            std::cerr << "(missed " << sub.dropped() - lost_before << ")\n";
        }
        std::cout << (format ? format->print(sample) + "\n" : hex_dump(sample) + "---\n")
                  << std::flush;
        ++printed;
    }
}

void hz(const std::string& topic, std::optional<std::uint64_t> seconds) {
    using clock = std::chrono::steady_clock;
    // Counts what was published, so it misses nothing and slows nobody down.
    const ihrs::ipc::RawRingSubscriber sub(find_segment(topic));
    auto then = clock::now();
    std::uint64_t before = sub.info().published;
    for (std::uint64_t i = 0; !seconds || i < *seconds; ++i) {
        std::this_thread::sleep_for(1s);
        const auto now = clock::now();
        const RingInfo info = sub.info();
        const double elapsed = std::chrono::duration<double>(now - then).count();
        std::cout << std::fixed << std::setprecision(1)
                  << static_cast<double>(info.published - before) / elapsed << " Hz" << std::endl;
        if (!info.publisher_alive) {
            throw std::runtime_error("the publisher is gone");
        }
        then = now;
        before = info.published;
    }
}

void run(const std::vector<std::string>& args) {
    if (args.size() < 2 || args[0] != "topic") {
        throw UsageError("expected a command");
    }
    const std::string& command = args[1];
    if (command == "list" && args.size() == 2) {
        list();
        return;
    }
    if ((command != "echo" && command != "hz") || args.size() < 3) {
        throw UsageError("unknown or incomplete command '" + command + "'");
    }
    std::optional<std::uint64_t> limit;
    std::optional<FieldFormat> format;
    for (std::size_t i = 3; i < args.size(); i += 2) {
        const std::string& option = args[i];
        if (i + 1 == args.size()) {
            throw UsageError(option + " needs a value");
        }
        if (option == (command == "echo" ? "--count" : "--for")) {
            limit = parse_positive(option, args[i + 1]);
        } else if (command == "echo" && option == "--as") {
            format.emplace(args[i + 1]);
        } else {
            throw UsageError("unknown option " + option);
        }
    }
    command == "echo" ? echo(args[2], limit, format) : hz(args[2], limit);
}

} // namespace

int main(int argc, char** argv) {
    const std::vector<std::string> args(argv + 1, argv + argc);
    if (!args.empty() && (args[0] == "--help" || args[0] == "-h")) {
        std::cout << kUsage;
        return 0;
    }
    try {
        run(args);
        return 0;
    } catch (const UsageError& e) {
        std::cerr << "ihrs: " << e.what() << "\n\n" << kUsage;
    } catch (const std::exception& e) {
        std::cerr << "ihrs: " << e.what() << "\n";
    }
    return 1;
}
