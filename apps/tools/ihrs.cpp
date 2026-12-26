// Looks at the topics of other processes (list, top, echo, hz, pub), and records and
// plays them back (bag record, play, info).
#include "bag.hpp"
#include "field_format.hpp"
#include "launch.hpp"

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
#include <memory>
#include <mutex>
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
    "       ihrs bag <command>\n"
    "       ihrs launch <file> [name=value ...]\n"
    "\n"
    "Looks at topics that other processes publish through shared-memory rings, and\n"
    "launch starts a robot's programs from a file, restarting those that crash or stall\n"
    "(docs/design/launch.md); name=value changes a value of the file's [set].\n"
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
    "  --segment name  the shared-memory segment to publish on (default: the topic's,\n"
    "                  or one named after a new topic); other rings of the topic are\n"
    "                  left alone\n"
    "  --depth n       samples the ring of a new topic keeps (default 16)\n"
    "pub takes over a topic whose publisher has died, and refuses one that has a\n"
    "live publisher. Values may be negative: -0.5.\n"
    "\n"
    "<topic> is a name from `list`: the topic or its segment.\n"
    "\n"
    "Records topics into a file and publishes them again later:\n"
    "\n"
    "  record <file> [topics...] [--for seconds]\n"
    "                    the topics named (default: all), including those that start\n"
    "                    later, until Ctrl+C or the time is up\n"
    "  play <file> [--rate r] [--loop] [--topic t]...\n"
    "                    publish them again with their original timing, r times as\n"
    "                    fast (default 1); only the topics named, if any are\n"
    "  info <file>       topics, sample counts and length of a recording\n"
    "play refuses topics that have a live publisher: stop the robot first.\n";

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

/// "alive", "dead", or "stalled 3.2s": alive, but its last beat is over a second old.
std::string publisher_state(const RingInfo& r) {
    if (!r.publisher_alive) {
        return "dead";
    }
    if (!r.beat_age || *r.beat_age <= 1s) {
        return "alive";
    }
    std::ostringstream out;
    out << "stalled " << std::fixed << std::setprecision(1)
        << std::chrono::duration<double>(*r.beat_age).count() << "s";
    return out.str();
}

void list() {
    std::vector<Row> rows{{"TOPIC", "TYPE", "BYTES", "DEPTH", "SENT", "PUBLISHER", "SEGMENT"}};
    for (const RingInfo& r : ihrs::ipc::list_rings()) {
        rows.push_back({r.topic.empty() ? "-" : printable(r.topic), printable(r.type),
                        std::to_string(r.element_size), std::to_string(r.capacity),
                        std::to_string(r.published), publisher_state(r),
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

void on_ctrl_c() {
    std::signal(SIGINT, [](int) { g_stop = true; });
    std::signal(SIGTERM, [](int) { g_stop = true; });
}

/// Sleeps until `until`, in short steps so that Ctrl+C stops it at once. False if stopped.
bool sleep_until(std::chrono::steady_clock::time_point until) {
    while (!g_stop && std::chrono::steady_clock::now() < until) {
        std::this_thread::sleep_until(std::min(until, std::chrono::steady_clock::now() + 50ms));
    }
    return !g_stop;
}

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
    // With --segment, only that segment counts: other rings may carry the same topic, for
    // example those of a second robot with its own segments.
    std::erase_if(found, [&](const RingInfo& r) {
        return o.segment ? r.segment != *o.segment : r.segment != name && r.topic != name;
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

    on_ctrl_c();
    const auto period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1.0 / o.rate));
    auto next = Clock::now();
    for (std::uint64_t sent = 0; !g_stop && (!o.count || sent < *o.count); ++sent) {
        ring.publish(sample);
        next += period;
        sleep_until(next);
    }
}

/// Writes samples of many rings into one recording, each ring read by its own thread.
class Recorder {
public:
    explicit Recorder(const std::string& path) : bag_(path) {}

    ~Recorder() { stop(); }

    /// Stops reading: after this, the recording is complete.
    void stop() {
        stop_ = true;
        for (auto& [segment, reader] : readers_) {
            reader->thread.join();
        }
        readers_.clear();
    }

    /// Starts reading every live ring that matches and is not being read yet.
    void attach(const std::vector<std::string>& names) {
        reap();
        for (const RingInfo& r : ihrs::ipc::list_rings()) {
            const bool wanted =
                names.empty() || std::find(names.begin(), names.end(), r.topic) != names.end() ||
                std::find(names.begin(), names.end(), r.segment) != names.end();
            if (wanted && r.publisher_alive && !readers_.contains(r.segment)) {
                auto reader = std::make_unique<Reader>();
                Reader* raw = reader.get();
                reader->thread = std::thread([this, raw, segment = r.segment] { read(*raw, segment); });
                readers_.emplace(r.segment, std::move(reader));
            }
        }
    }

    /// What was recorded, one line per ring, for the end.
    void report(std::ostream& out) {
        reap();
        std::lock_guard lock(mutex_);
        for (const auto& [name, count] : counts_) {
            out << "  " << name << ": " << count.first << " samples";
            if (count.second > 0) {
                out << ", " << count.second << " lost (the recorder was too slow)";
            }
            out << "\n";
        }
    }

private:
    struct Reader {
        std::thread thread;
        std::atomic<bool> done{false};
    };

    /// Joins the threads of rings whose publisher went away; a new one is read again.
    void reap() {
        for (auto it = readers_.begin(); it != readers_.end();) {
            if (it->second->done) {
                it->second->thread.join();
                it = readers_.erase(it);
            } else {
                ++it;
            }
        }
    }

    void read(Reader& reader, const std::string& segment) {
        try {
            // Latest: also the last sample of topics that are published rarely, like a map.
            ihrs::ipc::RawRingSubscriber ring(segment, 500ms, ihrs::ipc::Start::Latest);
            const RingInfo info = ring.info();
            const std::string name = info.topic.empty() ? info.segment : info.topic;
            std::uint16_t id = 0;
            {
                std::lock_guard lock(mutex_);
                id = bag_.add_topic(static_cast<std::uint32_t>(info.element_size),
                                    static_cast<std::uint32_t>(info.capacity), info.segment,
                                    info.topic, info.type);
            }
            std::vector<std::byte> sample;
            while (!stop_) {
                const Recv got = ring.receive(sample, 100ms);
                if (got == Recv::Disconnected) {
                    break;
                }
                if (got == Recv::Got || got == Recv::Overwritten) {
                    std::lock_guard lock(mutex_);
                    const auto t = std::chrono::steady_clock::now() - start_;
                    bag_.add_sample(id, std::chrono::nanoseconds(t).count(), sample);
                    auto& count = counts_[name];
                    ++count.first;
                    count.second = ring.dropped();
                }
            }
        } catch (const std::exception&) {
            // The ring went away before it could be read: it is tried again if it comes back.
        }
        reader.done = true;
    }

    std::mutex mutex_; // guards bag_ and counts_
    ihrs::tools::BagWriter bag_;
    std::map<std::string, std::pair<std::uint64_t, std::uint64_t>> counts_; // samples, lost
    const std::chrono::steady_clock::time_point start_ = std::chrono::steady_clock::now();
    std::atomic<bool> stop_{false};
    std::map<std::string, std::unique_ptr<Reader>> readers_; // by segment
};

/// `args` are the arguments after `bag record <file>`.
void record(const std::string& path, const std::vector<std::string>& args) {
    std::vector<std::string> names;
    std::optional<std::uint64_t> seconds;
    for (std::size_t i = 0; i < args.size(); ++i) {
        if (args[i] == "--for") {
            if (i + 1 == args.size()) {
                throw UsageError("--for needs a value");
            }
            seconds = parse_positive("--for", args[++i]);
        } else if (args[i].starts_with("--")) {
            throw UsageError("unknown option " + args[i]);
        } else {
            names.push_back(args[i]);
        }
    }
    on_ctrl_c();
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(seconds.value_or(0));
    {
        Recorder recorder(path);
        std::cerr << "recording into " << path << " until Ctrl+C\n";
        while (!g_stop && (!seconds || std::chrono::steady_clock::now() < end)) {
            recorder.attach(names); // also topics that start later, or start again
            sleep_until(std::min(std::chrono::steady_clock::now() + 200ms,
                                 seconds ? end : std::chrono::steady_clock::time_point::max()));
        }
        recorder.stop();
        std::cerr << "recorded:\n";
        recorder.report(std::cerr);
    }
}

/// Topics of a recording, and how many samples each has.
struct BagSummary {
    std::vector<ihrs::tools::BagTopic> topics;
    std::vector<std::uint64_t> counts;
    std::int64_t end_ns = 0;
    bool truncated = false;
};

BagSummary summarize(const std::string& path) {
    ihrs::tools::BagReader bag(path);
    BagSummary s;
    ihrs::tools::BagReader::Entry entry;
    while (bag.next(entry)) {
        if (auto* topic = std::get_if<ihrs::tools::BagTopic>(&entry)) {
            s.topics.push_back(*topic);
            s.counts.push_back(0);
        } else {
            const auto& sample = std::get<ihrs::tools::BagSample>(entry);
            ++s.counts[sample.id];
            s.end_ns = sample.time_ns;
        }
    }
    s.truncated = bag.truncated();
    return s;
}

void info(const std::string& path) {
    const BagSummary s = summarize(path);
    const double seconds = static_cast<double>(s.end_ns) / 1e9;
    std::ostringstream length;
    length << std::fixed << std::setprecision(1) << seconds;
    std::cout << path << ": " << length.str() << " s"
              << (s.truncated ? " (cut short: ends at its last whole sample)" : "") << "\n\n";
    std::vector<Row> rows;
    for (std::size_t i = 0; i < s.topics.size(); ++i) {
        const auto& t = s.topics[i];
        std::ostringstream hz;
        hz << std::fixed << std::setprecision(1)
           << (seconds > 0 ? static_cast<double>(s.counts[i]) / seconds : 0.0);
        rows.push_back({t.topic.empty() ? "-" : t.topic, t.type.empty() ? "-" : t.type,
                        std::to_string(t.element_size), std::to_string(s.counts[i]), hz.str(),
                        t.segment});
    }
    std::sort(rows.begin(), rows.end());
    rows.insert(rows.begin(), Row{"TOPIC", "TYPE", "BYTES", "SAMPLES", "HZ", "SEGMENT"});
    for (const std::string& line : table(rows)) {
        std::cout << line << "\n";
    }
}

/// `args` are the arguments after `bag play <file>`.
void play(const std::string& path, const std::vector<std::string>& args) {
    double rate = 1.0;
    bool loop = false;
    std::set<std::string> only;
    for (std::size_t i = 0; i < args.size(); ++i) {
        if (args[i] == "--loop") {
            loop = true;
            continue;
        }
        if (args[i] != "--rate" && args[i] != "--topic") {
            throw UsageError("unknown option " + args[i]);
        }
        if (i + 1 == args.size()) {
            throw UsageError(args[i] + " needs a value");
        }
        const std::string& value = args[++i];
        if (args[i - 1] == "--topic") {
            only.insert(value);
            continue;
        }
        char* end = nullptr;
        rate = std::strtod(value.c_str(), &end);
        if (end != value.c_str() + value.size() || !(rate > 0) || rate > 1e6) {
            throw UsageError("--rate takes a number above 0, not '" + value + "'");
        }
    }

    // Check everything before publishing anything.
    const BagSummary summary = summarize(path);
    const auto wanted = [&](const ihrs::tools::BagTopic& t) {
        return only.empty() || only.contains(t.topic) || only.contains(t.segment);
    };
    std::vector<std::string> busy;
    for (const auto& t : summary.topics) {
        if (wanted(t)) {
            const auto ring = ihrs::ipc::inspect_ring(t.segment);
            if (ring && ring->publisher_alive) {
                busy.push_back(t.topic.empty() ? t.segment : t.topic);
            }
        }
    }
    if (!busy.empty()) {
        std::string message = "these topics have a live publisher; stop it first:";
        for (const auto& name : busy) {
            message += " " + name;
        }
        throw std::runtime_error(message);
    }

    on_ctrl_c();
    std::map<std::string, std::unique_ptr<ihrs::ipc::RawRingPublisher>> rings; // by segment
    std::vector<ihrs::ipc::RawRingPublisher*> by_id;
    std::uint64_t sent = 0;
    do {
        ihrs::tools::BagReader bag(path);
        ihrs::tools::BagReader::Entry entry;
        by_id.clear();
        const auto start = std::chrono::steady_clock::now();
        while (!g_stop && bag.next(entry)) {
            if (auto* t = std::get_if<ihrs::tools::BagTopic>(&entry)) {
                ihrs::ipc::RawRingPublisher* ring = nullptr;
                if (wanted(*t)) {
                    auto& slot = rings[t->segment];
                    if (!slot || slot->element_size() != t->element_size) {
                        // A topic recorded twice keeps its ring, unless its size changed:
                        // then the samples of the old size are not played any more.
                        std::replace(by_id.begin(), by_id.end(), slot.get(),
                                     static_cast<ihrs::ipc::RawRingPublisher*>(nullptr));
                        slot.reset();
                        slot = std::make_unique<ihrs::ipc::RawRingPublisher>(
                            t->segment, t->depth, t->element_size, t->topic, t->type);
                    }
                    ring = slot.get();
                }
                by_id.push_back(ring);
                continue;
            }
            const auto& sample = std::get<ihrs::tools::BagSample>(entry);
            if (by_id[sample.id] == nullptr) {
                continue;
            }
            const auto due = start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                         std::chrono::duration<double, std::nano>(
                                             static_cast<double>(sample.time_ns) / rate));
            if (!sleep_until(due)) {
                break;
            }
            by_id[sample.id]->publish(sample.data);
            ++sent;
        }
    } while (loop && !g_stop);
    std::cerr << "played " << sent << " samples\n";
}

void run_bag(const std::vector<std::string>& args) {
    if (args.size() < 3) {
        throw UsageError("expected: bag record|play|info <file>");
    }
    const std::vector<std::string> rest(args.begin() + 3, args.end());
    if (args[1] == "record") {
        record(args[2], rest);
    } else if (args[1] == "play") {
        play(args[2], rest);
    } else if (args[1] == "info" && rest.empty()) {
        info(args[2]);
    } else {
        throw UsageError("unknown or incomplete command 'bag " + args[1] + "'");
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
                           publisher_state(r), latest(r)});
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
    if (!args.empty() && args[0] == "bag") {
        run_bag(args);
        return;
    }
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
        if (!args.empty() && args[0] == "launch") {
            return ihrs::tools::run_launch(args);
        }
        run(args);
        return 0;
    } catch (const UsageError& e) {
        std::cerr << "ihrs: " << e.what() << "\n\n" << kUsage;
    } catch (const std::exception& e) {
        std::cerr << "ihrs: " << e.what() << "\n";
    }
    return 1;
}
