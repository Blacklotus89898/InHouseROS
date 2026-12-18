// Looks at the topics of other processes: list, top, echo, hz.
#include "field_format.hpp"

#include <ihrs/ipc/ring_info.hpp>

#include <algorithm>
#include <atomic>
#include <charconv>
#include <csignal>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>
#include <utility>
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
    "  top [options]               all topics with their rate and latest sample, live\n"
    "  echo <topic> [options]      print samples as they arrive\n"
    "  hz <topic> [--for seconds]  samples per second, measured every second\n"
    "  pub <topic> <values...> [options]\n"
    "                              publish the same sample again and again\n"
    "\n"
    "Options of echo:\n"
    "  --count n     stop after n samples\n"
    "  --as fields   decode samples instead of printing hex, for example\n"
    "                --as f64x3,i32 for struct { double v[3]; int seq; }\n"
    "                fields: i8 u8 i16 u16 i32 u32 i64 u64 f32 f64 strN\n"
    "\n"
    "Options of top:\n"
    "  --as topic=fields  decode the samples of one topic; may be repeated\n"
    "  --for seconds      stop after this time\n"
    "\n"
    "Options of pub:\n"
    "  --as fields     the fields of the values; needed for a new topic, and checked\n"
    "                  against the size of an existing one\n"
    "  --rate hz       samples per second (default 10)\n"
    "  --count n       stop after n samples (default: at Ctrl+C)\n"
    "  --segment name  the shared-memory segment of a new topic (default: the topic)\n"
    "  --depth n       samples the ring of a new topic keeps (default 16)\n"
    "pub takes over a topic whose publisher has died, and refuses one that has a\n"
    "live publisher. Values may be negative: -0.5.\n"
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

using Row = std::vector<std::string>;

/// One line per row, with aligned columns. All rows have the same length.
std::vector<std::string> table(const std::vector<Row>& rows) {
    std::vector<std::size_t> widest(rows.front().size(), 0);
    for (const Row& row : rows) {
        for (std::size_t column = 0; column < row.size(); ++column) {
            widest[column] = std::max(widest[column], row[column].size());
        }
    }
    std::vector<std::string> lines;
    for (const Row& row : rows) {
        std::string line;
        for (std::size_t column = 0; column + 1 < row.size(); ++column) {
            line += row[column] + std::string(widest[column] + 2 - row[column].size(), ' ');
        }
        lines.push_back(line + row.back());
    }
    return lines;
}

void list() {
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
    for (const std::string& line : table(rows)) {
        std::cout << line << "\n";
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

std::atomic<bool> g_stop{false}; // set by Ctrl+C

struct PubOptions {
    std::vector<std::string> values;
    std::optional<FieldFormat> format;
    std::string format_text;
    double rate = 10;
    std::optional<std::uint64_t> count;
    std::optional<std::string> segment;
    std::uint64_t depth = 16;
};

PubOptions parse_pub(const std::vector<std::string>& args) {
    PubOptions o;
    for (std::size_t i = 0; i < args.size(); ++i) {
        const std::string& arg = args[i];
        if (arg.rfind("--", 0) != 0) {
            o.values.push_back(arg);
            continue;
        }
        if (i + 1 == args.size()) {
            throw UsageError(arg + " needs a value");
        }
        const std::string& value = args[++i];
        if (arg == "--as") {
            o.format.emplace(value);
            o.format_text = value;
        } else if (arg == "--rate") {
            double hz = 0;
            const char* end = value.data() + value.size();
            const auto [ptr, error] = std::from_chars(value.data(), end, hz);
            if (error != std::errc{} || ptr != end || !(hz > 0) || hz > 1e6) {
                throw UsageError("--rate needs a number of samples per second above 0, got '" +
                                 value + "'");
            }
            o.rate = hz;
        } else if (arg == "--count") {
            o.count = parse_positive(arg, value);
        } else if (arg == "--segment") {
            o.segment = value;
        } else if (arg == "--depth") {
            o.depth = parse_positive(arg, value);
        } else {
            throw UsageError("unknown option " + arg);
        }
    }
    return o;
}

/// Where `pub` writes, and what.
struct PubTarget {
    std::string segment;
    std::uint64_t depth;
    std::string topic;
    std::string type;
    FieldFormat format;
};

/// The dead ring carrying `name`, or a new one.
PubTarget find_pub_target(const std::string& name, const PubOptions& o) {
    std::vector<RingInfo> found = ihrs::ipc::list_rings();
    std::erase_if(found, [&](const RingInfo& r) {
        return r.segment != name && r.topic != name && (!o.segment || r.segment != *o.segment);
    });
    for (const RingInfo& r : found) {
        if (r.publisher_alive) {
            throw std::runtime_error("'" + name + "' already has a publisher (segment " +
                                     r.segment + "); stop it first");
        }
    }
    if (found.size() > 1) {
        throw std::runtime_error("several dead rings carry '" + name +
                                 "'; name one segment with --segment");
    }
    if (found.empty()) {
        if (!o.format) {
            throw std::runtime_error("no topic '" + name + "' yet: say what to send with --as");
        }
        const std::string segment = o.segment.value_or(name);
        if (segment.size() < 2 || segment[0] != '/' ||
            segment.find('/', 1) != std::string::npos) {
            throw UsageError("a segment name is '/' and a name without '/', got '" + segment +
                             "'; pick one with --segment");
        }
        return {segment, o.depth, name, o.format_text, *o.format};
    }
    const RingInfo& r = found.front();
    std::optional<FieldFormat> format = o.format;
    if (!format) {
        try {
            format.emplace(r.type); // a ring made by `pub` is typed by its fields
        } catch (const std::invalid_argument&) {
            throw std::runtime_error("the type of '" + name + "' is " + printable(r.type) +
                                     ": say what to send with --as");
        }
    }
    if (format->size() != r.element_size) {
        throw std::runtime_error("the fields describe " + std::to_string(format->size()) +
                                 " bytes, but '" + name + "' carries " +
                                 std::to_string(r.element_size));
    }
    return {r.segment, r.capacity, r.topic, r.type, *format};
}

/// `args` are the arguments after `topic pub <topic>`.
void pub(const std::string& name, const std::vector<std::string>& args) {
    using Clock = std::chrono::steady_clock;
    const PubOptions o = parse_pub(args);
    const PubTarget target = find_pub_target(name, o);
    const std::vector<std::byte> sample = target.format.parse(o.values);
    ihrs::ipc::RawRingPublisher ring(target.segment, target.depth, sample.size(), target.topic,
                                     target.type);

    std::signal(SIGINT, [](int) { g_stop = true; });
    std::signal(SIGTERM, [](int) { g_stop = true; });
    const auto period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1.0 / o.rate));
    auto next = Clock::now();
    for (std::uint64_t sent = 0; !g_stop && (!o.count || sent < *o.count); ++sent) {
        ring.publish(sample);
        next += period;
        // Short sleeps, so that Ctrl+C stops it at once at any rate.
        while (!g_stop && Clock::now() < next) {
            std::this_thread::sleep_until(std::min(next, Clock::now() + 50ms));
        }
    }
}

/// All topics at once, redrawn in place on a terminal.
class Top {
public:
    using Formats = std::map<std::string, FieldFormat>; // by topic or segment name

    explicit Top(Formats formats) : formats_(std::move(formats)) {}

    void run(std::optional<std::uint64_t> seconds) {
        const bool terminal = ::isatty(STDOUT_FILENO) == 1;
        const Clock::duration period = terminal ? Clock::duration(200ms) : Clock::duration(1s);
        auto next = Clock::now();
        const auto end = next + std::chrono::seconds(seconds.value_or(0));
        std::vector<std::string> lines = table(rows());
        if (terminal) {
            std::cout << "\x1b[2J"; // clear the screen
            draw(lines);
        }
        while (!seconds || next < end) {
            next += period;
            std::this_thread::sleep_until(next);
            lines = table(rows());
            if (terminal) {
                draw(lines);
                continue;
            }
            for (const std::string& line : lines) {
                std::cout << line << "\n";
            }
            std::cout << std::endl;
        }
    }

private:
    using Clock = std::chrono::steady_clock;

    struct Rate {
        Clock::time_point since;
        std::uint64_t published; // at `since`
        std::string text = "-";  // not known yet
    };

    std::vector<Row> rows() {
        std::vector<Row> out{{"TOPIC", "TYPE", "HZ", "SENT", "PUBLISHER", "LATEST"}};
        std::set<std::string> missing;
        for (const auto& [name, format] : formats_) {
            missing.insert(name);
        }
        for (const RingInfo& r : ihrs::ipc::list_rings()) {
            missing.erase(r.topic);
            missing.erase(r.segment);
            out.push_back({printable(r.topic.empty() ? r.segment : r.topic), printable(r.type),
                           rate(r), std::to_string(r.published),
                           r.publisher_alive ? "alive" : "dead", latest(r)});
        }
        for (const std::string& name : missing) {
            out.push_back({printable(name), "-", "-", "-", "missing", ""});
        }
        return out;
    }

    /// Samples per second, measured anew every second.
    std::string rate(const RingInfo& r) {
        const auto now = Clock::now();
        const auto [it, added] = rates_.try_emplace(r.segment, Rate{now, r.published});
        Rate& rate = it->second;
        if (r.published < rate.published) {
            rate = {now, r.published}; // a new publisher
        }
        const double elapsed = std::chrono::duration<double>(now - rate.since).count();
        if (elapsed > 0.95) {
            std::ostringstream text;
            text << std::fixed << std::setprecision(1)
                 << static_cast<double>(r.published - rate.published) / elapsed;
            rate = {now, r.published, text.str()};
        }
        return rate.text;
    }

    [[nodiscard]] std::string latest(const RingInfo& r) const {
        std::vector<std::byte> sample;
        try {
            // Attached anew each time: so it never lags and follows restarts.
            ihrs::ipc::RawRingSubscriber sub(r.segment, 0ms, ihrs::ipc::Start::Latest);
            const Recv got = sub.receive(sample, 0ms);
            if (got != Recv::Got && got != Recv::Overwritten) {
                return "";
            }
        } catch (const std::runtime_error&) {
            return ""; // it has just ended
        }
        auto format = formats_.find(r.topic);
        if (format == formats_.end()) {
            format = formats_.find(r.segment);
        }
        if (format == formats_.end()) {
            return hex_bytes(sample, 16);
        }
        if (format->second.size() != sample.size()) {
            return "(--as describes " + std::to_string(format->second.size()) +
                   " bytes, samples have " + std::to_string(sample.size()) + ")";
        }
        return format->second.print(sample, 5);
    }

    /// Cut to the terminal's size, so that nothing wraps or scrolls.
    static void draw(const std::vector<std::string>& lines) {
        winsize size{};
        if (::ioctl(STDOUT_FILENO, TIOCGWINSZ, &size) != 0 || size.ws_row < 2) {
            size = {24, 80, 0, 0};
        }
        std::string out = "\x1b[H"; // go to the top left
        for (std::size_t i = 0; i < std::min<std::size_t>(lines.size(), size.ws_row - 1U); ++i) {
            out += lines[i].substr(0, size.ws_col) + "\x1b[K\n"; // clear the rest of the line
        }
        std::cout << out << "\x1b[J" << std::flush; // and of the screen
    }

    Formats formats_;
    std::map<std::string, Rate> rates_; // by segment
};

/// `args` are the options after `topic top`.
void top(const std::vector<std::string>& args) {
    Top::Formats formats;
    std::optional<std::uint64_t> seconds;
    for (std::size_t i = 0; i < args.size(); i += 2) {
        const std::string& option = args[i];
        if (i + 1 == args.size()) {
            throw UsageError("unknown or incomplete option " + option);
        }
        const std::string& value = args[i + 1];
        if (option == "--for") {
            seconds = parse_positive(option, value);
        } else if (option == "--as") {
            const std::size_t equals = value.rfind('='); // names may contain one, fields not
            if (equals == std::string::npos || equals == 0) {
                throw UsageError("--as needs topic=fields, got '" + value + "'");
            }
            formats.insert_or_assign(value.substr(0, equals),
                                     FieldFormat(value.substr(equals + 1)));
        } else {
            throw UsageError("unknown option " + option);
        }
    }
    Top(std::move(formats)).run(seconds);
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
    if (command == "top") {
        top({args.begin() + 2, args.end()});
        return;
    }
    if (command == "pub" && args.size() >= 3) {
        pub(args[2], {args.begin() + 3, args.end()});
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
