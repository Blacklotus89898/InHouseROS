#pragma once

#include <chrono>
#include <functional>
#include <optional>
#include <string>
#include <string_view>

/// The log of the InHouseROS libraries and the programs built on them: one line per message on
/// stderr, `[name] HH:MM:SS.mmm level message`. See docs/design/logging.md.
///
/// The level comes from IHRS_LOG (debug, info, warn, error or off; default info), the name
/// from IHRS_NODE or else the program's name. Safe from any thread: a line is written with one
/// write(2) call, and no lock is held while writing or while a sink runs.
namespace ihrs::core::log {

enum class Level { debug, info, warn, error, off };

/// One message, as a sink gets it. The views last only for the call.
struct Record {
    Level level;
    std::string_view name;
    std::chrono::system_clock::time_point time;
    std::string_view text;
};

/// printf-style messages; ones longer than 4 KiB are cut and end in "...".
void debug(const char* format, ...) __attribute__((format(printf, 1, 2)));
void info(const char* format, ...) __attribute__((format(printf, 1, 2)));
void warn(const char* format, ...) __attribute__((format(printf, 1, 2)));
void error(const char* format, ...) __attribute__((format(printf, 1, 2)));

/// Whether a message at this level would be kept: to skip building an expensive one.
bool enabled(Level level);
Level level();
void set_level(Level level);

/// The name in front of every line, in place of IHRS_NODE or the program's name.
void set_name(std::string name);

/// Sends records to `sink` instead of stderr; an empty function restores stderr. The sink
/// may be called from several threads at once, and may log.
void set_sink(std::function<void(const Record&)> sink);

/// "debug", "info", "warn", "error" or "off"; nothing for anything else.
std::optional<Level> parse_level(std::string_view text);

/// The line written to stderr for a record, ending in '\n'.
std::string format_line(const Record& record);

} // namespace ihrs::core::log
