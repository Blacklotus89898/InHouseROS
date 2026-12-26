#include "ihrs/core/log.hpp"

#include <atomic>
#include <cerrno>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <memory>
#include <mutex>
#include <unistd.h>

namespace ihrs::core::log {

namespace {

using Sink = std::function<void(const Record&)>;

constexpr std::size_t kLongest = 4096; // bytes of message text, "..." included

struct State {
    State() {
        const char* level_text = std::getenv("IHRS_LOG");
        if (level_text != nullptr) {
            if (const std::optional<Level> l = parse_level(level_text)) {
                level = *l;
            } else {
                bad_level = level_text;
            }
        }
        const char* node = std::getenv("IHRS_NODE");
        name = node != nullptr && *node != '\0' ? node : program_invocation_short_name;
    }

    std::atomic<Level> level{Level::info};
    std::string bad_level; // IHRS_LOG when it named no level
    std::mutex mutex;      // guards name and sink, never held while writing
    std::string name;
    std::shared_ptr<const Sink> sink;
};

void write_all(const std::string& line) {
    const char* p = line.data();
    std::size_t left = line.size();
    while (left > 0) {
        const ssize_t n = ::write(STDERR_FILENO, p, left);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return; // stderr closed or broken: nowhere to say so
        }
        p += n;
        left -= static_cast<std::size_t>(n);
    }
}

/// Hands the text on, to the sink or to stderr. Takes the state so that it can run while the
/// state is being set up.
void emit(State& s, Level level, std::string_view text) {
    std::shared_ptr<const Sink> sink;
    std::string name;
    {
        const std::lock_guard lock(s.mutex);
        sink = s.sink;
        name = s.name;
    }
    const Record record{level, name, std::chrono::system_clock::now(), text};
    if (sink) {
        (*sink)(record);
    } else {
        write_all(format_line(record));
    }
}

State& state() {
    // Never destroyed: objects destroyed after main may still log.
    static State& s = *new State;
    static const bool warned = [] {
        if (!s.bad_level.empty()) {
            emit(s, Level::warn,
                 "IHRS_LOG='" + s.bad_level +
                     "' is not debug, info, warn, error or off: using info");
        }
        return true;
    }();
    (void)warned;
    return s;
}

void log_v(Level level, const char* format, va_list args) {
    State& s = state();
    if (level < s.level.load(std::memory_order_relaxed)) {
        return;
    }
    char text[kLongest];
    const int n = std::vsnprintf(text, sizeof(text), format, args);
    if (n < 0) {
        return;
    }
    std::size_t size = static_cast<std::size_t>(n);
    if (size >= sizeof(text)) { // cut: end in "..."
        size = sizeof(text) - 1;
        text[size - 3] = text[size - 2] = text[size - 1] = '.';
    }
    emit(s, level, std::string_view(text, size));
}

const char* level_name(Level level) {
    switch (level) {
    case Level::debug:
        return "debug";
    case Level::info:
        return "info";
    case Level::warn:
        return "warn";
    case Level::error:
        return "error";
    case Level::off:
        break;
    }
    return "off";
}

} // namespace

void debug(const char* format, ...) {
    va_list args;
    va_start(args, format);
    log_v(Level::debug, format, args);
    va_end(args);
}

void info(const char* format, ...) {
    va_list args;
    va_start(args, format);
    log_v(Level::info, format, args);
    va_end(args);
}

void warn(const char* format, ...) {
    va_list args;
    va_start(args, format);
    log_v(Level::warn, format, args);
    va_end(args);
}

void error(const char* format, ...) {
    va_list args;
    va_start(args, format);
    log_v(Level::error, format, args);
    va_end(args);
}

bool enabled(Level level) {
    return level != Level::off && level >= state().level.load(std::memory_order_relaxed);
}

Level level() {
    return state().level.load(std::memory_order_relaxed);
}

void set_level(Level level) {
    state().level.store(level, std::memory_order_relaxed);
}

void set_name(std::string name) {
    State& s = state();
    const std::lock_guard lock(s.mutex);
    s.name = std::move(name);
}

void set_sink(std::function<void(const Record&)> sink) {
    State& s = state();
    std::shared_ptr<const Sink> next =
        sink ? std::make_shared<const Sink>(std::move(sink)) : nullptr;
    const std::lock_guard lock(s.mutex);
    s.sink = std::move(next);
}

std::optional<Level> parse_level(std::string_view text) {
    for (Level l : {Level::debug, Level::info, Level::warn, Level::error, Level::off}) {
        if (text == level_name(l)) {
            return l;
        }
    }
    return std::nullopt;
}

std::string format_line(const Record& record) {
    const std::time_t seconds = std::chrono::system_clock::to_time_t(record.time);
    const auto ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(record.time.time_since_epoch()) %
        1000;
    std::tm local{};
    ::localtime_r(&seconds, &local);
    char stamp[32];
    std::snprintf(stamp, sizeof(stamp), " %02d:%02d:%02d.%03d %-5s ", local.tm_hour, local.tm_min,
                  local.tm_sec, static_cast<int>(ms.count()), level_name(record.level));
    std::string line;
    line.reserve(record.name.size() + record.text.size() + 24);
    line += '[';
    line += record.name;
    line += ']';
    line += stamp;
    line += record.text;
    line += '\n';
    return line;
}

} // namespace ihrs::core::log
