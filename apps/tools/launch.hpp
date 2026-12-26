// `ihrs launch`: the launch file and the restart rules. The processes are in launch.cpp.
//
// A launch file lists a robot's programs, one [section] each:
//
//   [set]                  values for ${name}; `ihrs launch f.launch map=truth` overrides them
//   map = sensors
//   [defaults]             applies to every program unless it says otherwise
//   restart = on-failure   always | on-failure | never
//   tries = 5              restarts allowed within 60 s, then the program is given up on
//   path = build           where programs are looked up first, relative to the file
//   [sim3d]
//   run = sim3d --map ${map}
//   after = /odom          start once this topic has a live publisher (at most 10 s)
//   watch = /odom 2s       restart if this topic's publisher stops beating for 2 s
//   required = true        given up on: stop everything
//   optional = true        not found: skipped
//
// See docs/design/launch.md.
#pragma once

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <deque>
#include <filesystem>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace ihrs::tools {

enum class Restart { Always, OnFailure, Never };

struct Watch {
    std::string topic;
    std::chrono::milliseconds limit{0};
};

struct ProgramSpec {
    std::string name;
    std::vector<std::string> argv;
    Restart restart = Restart::OnFailure;
    int tries = 5;
    std::optional<std::string> after;
    std::optional<Watch> watch;
    bool required = false;
    bool optional = false;
    int line = 0; // of its [section]
};

struct LaunchSpec {
    std::filesystem::path path_dir; // where programs are looked up first
    std::vector<ProgramSpec> programs;
};

class LaunchError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

namespace detail {

inline std::string_view trim(std::string_view s) {
    const auto first = s.find_first_not_of(" \t\r");
    if (first == std::string_view::npos) {
        return {};
    }
    return s.substr(first, s.find_last_not_of(" \t\r") - first + 1);
}

inline std::vector<std::string> split_words(std::string_view s) {
    std::vector<std::string> words;
    std::size_t i = 0;
    while (i < s.size()) {
        const auto start = s.find_first_not_of(" \t", i);
        if (start == std::string_view::npos) {
            break;
        }
        const auto end = std::min(s.find_first_of(" \t", start), s.size());
        words.emplace_back(s.substr(start, end - start));
        i = end;
    }
    return words;
}

struct Line {
    int number;
    std::string_view section; // set on [section] lines
    std::string_view key;     // set on key = value lines
    std::string_view value;
};

/// Splits a file into its [section] and key = value lines; comments and blank lines dropped.
inline std::vector<Line> read_lines(std::string_view text, const std::string& where) {
    std::vector<Line> lines;
    int number = 0;
    while (!text.empty()) {
        const auto end = std::min(text.find('\n'), text.size());
        std::string_view line = text.substr(0, end);
        text.remove_prefix(std::min(end + 1, text.size()));
        ++number;
        line = trim(line.substr(0, line.find('#')));
        if (line.empty()) {
            continue;
        }
        const std::string at = where + ":" + std::to_string(number) + ": ";
        if (line.front() == '[') {
            if (line.back() != ']' || trim(line.substr(1, line.size() - 2)).empty()) {
                throw LaunchError(at + "expected [section]");
            }
            lines.push_back({number, trim(line.substr(1, line.size() - 2)), {}, {}});
            continue;
        }
        const auto equals = line.find('=');
        if (equals == std::string_view::npos || trim(line.substr(0, equals)).empty()) {
            throw LaunchError(at + "expected key = value");
        }
        if (lines.empty()) {
            throw LaunchError(at + "expected [section]");
        }
        lines.push_back({number, {}, trim(line.substr(0, equals)), trim(line.substr(equals + 1))});
    }
    return lines;
}

/// Replaces every ${name} in `s` with its value.
inline std::string substitute(std::string_view s, const std::map<std::string, std::string>& values,
                              const std::string& at) {
    std::string out;
    while (true) {
        const auto open = s.find("${");
        if (open == std::string_view::npos) {
            return out + std::string(s);
        }
        const auto close = s.find('}', open);
        if (close == std::string_view::npos) {
            throw LaunchError(at + "${ without }");
        }
        const std::string name(s.substr(open + 2, close - open - 2));
        const auto found = values.find(name);
        if (found == values.end()) {
            throw LaunchError(at + "${" + name + "} is not set");
        }
        out += s.substr(0, open);
        out += found->second;
        s.remove_prefix(close + 1);
    }
}

/// "500ms" or "2s"; nothing if it is neither or not above 0.
inline std::optional<std::chrono::milliseconds> parse_time(std::string_view s) {
    const bool ms = s.ends_with("ms");
    if (!ms && !s.ends_with("s")) {
        return std::nullopt;
    }
    s.remove_suffix(ms ? 2 : 1);
    if (s.empty() || s.size() > 9 || s.find_first_not_of("0123456789") != std::string_view::npos) {
        return std::nullopt;
    }
    const long n = std::stol(std::string(s));
    if (n <= 0) {
        return std::nullopt;
    }
    return std::chrono::milliseconds(ms ? n : n * 1000);
}

/// Applies one key of a program, or of [defaults] (where run, after and watch make no sense).
inline void apply_key(ProgramSpec& p, std::string_view key, const std::string& value,
                      const std::string& at, bool defaults) {
    const auto boolean = [&](std::string_view name) {
        if (value != "true" && value != "false") {
            throw LaunchError(at + std::string(name) + " must be true or false");
        }
        return value == "true";
    };
    if (key == "restart") {
        if (value == "always") {
            p.restart = Restart::Always;
        } else if (value == "on-failure") {
            p.restart = Restart::OnFailure;
        } else if (value == "never") {
            p.restart = Restart::Never;
        } else {
            throw LaunchError(at + "restart must be always, on-failure or never");
        }
    } else if (key == "tries") {
        if (value.empty() || value.size() > 4 ||
            value.find_first_not_of("0123456789") != std::string::npos) {
            throw LaunchError(at + "tries must be a number from 0 to 9999");
        }
        p.tries = std::stoi(value);
    } else if (key == "required") {
        p.required = boolean(key);
    } else if (key == "optional") {
        p.optional = boolean(key);
    } else if (!defaults && key == "run") {
        p.argv = split_words(value);
    } else if (!defaults && key == "after") {
        if (value.empty()) {
            throw LaunchError(at + "after needs a topic");
        }
        p.after = value;
    } else if (!defaults && key == "watch") {
        const auto words = split_words(value);
        const auto limit = words.size() == 2 ? parse_time(words[1]) : std::nullopt;
        if (!limit) {
            throw LaunchError(at + "watch must be '<topic> <time>', for example '/odom 2s'");
        }
        p.watch = Watch{words[0], *limit};
    } else {
        throw LaunchError(at + "unknown key '" + std::string(key) + "'");
    }
}

} // namespace detail

/// Reads a launch file. `file_name` names it in errors, `file_dir` is the folder `path` is
/// relative to, and `overrides` replace values of [set]. Throws LaunchError, naming the line.
inline LaunchSpec parse_launch(std::string_view text, std::string_view file_name,
                               const std::filesystem::path& file_dir,
                               const std::map<std::string, std::string>& overrides) {
    const std::string where(file_name);
    const auto lines = detail::read_lines(text, where);
    const auto at = [&](int number) { return where + ":" + std::to_string(number) + ": "; };

    // First [set] and [defaults], wherever they are: programs above them use them too.
    std::map<std::string, std::string> values;
    ProgramSpec defaults;
    std::filesystem::path path_dir = file_dir;
    std::string_view section;
    for (const auto& line : lines) {
        if (!line.section.empty()) {
            section = line.section;
        } else if (section == "set") {
            values[std::string(line.key)] = detail::substitute(line.value, values, at(line.number));
        }
    }
    for (const auto& [name, value] : overrides) {
        if (!values.contains(name)) {
            throw LaunchError(name + " is not in [set] of " + where);
        }
    }
    // Overrides win, and values that use them follow: substitute again with them in place.
    if (!overrides.empty()) {
        std::map<std::string, std::string> again;
        for (const auto& line : lines) {
            if (!line.section.empty()) {
                section = line.section;
            } else if (section == "set") {
                const std::string key(line.key);
                const auto found = overrides.find(key);
                again[key] = found != overrides.end()
                                 ? found->second
                                 : detail::substitute(line.value, again, at(line.number));
            }
        }
        values = std::move(again);
    }
    for (const auto& line : lines) {
        if (!line.section.empty()) {
            section = line.section;
        } else if (section == "defaults") {
            const std::string value = detail::substitute(line.value, values, at(line.number));
            if (line.key == "path") {
                path_dir = file_dir / value;
            } else {
                detail::apply_key(defaults, line.key, value, at(line.number), true);
            }
        }
    }

    // Then the programs, in file order.
    LaunchSpec spec{path_dir, {}};
    std::set<std::string_view> seen;
    for (const auto& line : lines) {
        if (!line.section.empty()) {
            if (!seen.insert(line.section).second) {
                throw LaunchError(at(line.number) + "duplicate section [" +
                                  std::string(line.section) + "]");
            }
            section = line.section;
            if (section != "set" && section != "defaults") {
                ProgramSpec p = defaults;
                p.name = section;
                p.line = line.number;
                spec.programs.push_back(std::move(p));
            }
        } else if (section != "set" && section != "defaults") {
            const std::string value = detail::substitute(line.value, values, at(line.number));
            detail::apply_key(spec.programs.back(), line.key, value, at(line.number), false);
        }
    }
    for (const auto& p : spec.programs) {
        if (p.argv.empty()) {
            throw LaunchError(at(p.line) + "[" + p.name + "] has no run");
        }
    }
    return spec;
}

/// `ihrs launch <file> [name=value ...]`: runs until Ctrl+C, SIGTERM or SIGHUP (then 0), until every
/// program has ended (0 if none failed, else 1), or until a required program is given up on
/// (1). In launch.cpp. Throws LaunchError for a bad file or arguments.
int run_launch(const std::vector<std::string>& args);

/// How a program's run ended. A stall counts as a failure.
enum class Ended { Success, Failure };

struct Decision {
    enum Kind { Restart, Leave, GiveUp } kind = Leave;
    std::chrono::milliseconds wait{0}; // before restarting
};

/// When to restart one program: waits of 0.5 s doubling up to 8 s, back to 0.5 s after a
/// run of 60 s or more, and given up on after more than `tries` restarts within 60 s.
/// Times are given, so that tests need no clock.
class RestartPolicy {
public:
    using Clock = std::chrono::steady_clock;

    RestartPolicy(Restart rule, int tries) : rule_(rule), tries_(tries) {}

    void started(Clock::time_point now) { started_ = now; }

    Decision ended(Clock::time_point now, Ended how) {
        using namespace std::chrono_literals;
        const bool again =
            rule_ == ihrs::tools::Restart::Always ||
            (rule_ == ihrs::tools::Restart::OnFailure && how == Ended::Failure);
        if (!again) {
            return {Decision::Leave, 0ms};
        }
        while (!restarts_.empty() && now - restarts_.front() >= kWindow) {
            restarts_.pop_front();
        }
        if (static_cast<int>(restarts_.size()) >= tries_) {
            return {Decision::GiveUp, 0ms};
        }
        restarts_.push_back(now);
        if (now - started_ >= kWindow) {
            next_wait_ = kFirstWait;
        }
        const std::chrono::milliseconds wait = next_wait_;
        next_wait_ = std::min(next_wait_ * 2, kLongestWait);
        return {Decision::Restart, wait};
    }

    [[nodiscard]] int restarts() const noexcept { return static_cast<int>(restarts_.size()); }

    static constexpr std::chrono::milliseconds kFirstWait{500};
    static constexpr std::chrono::milliseconds kLongestWait{8000};
    static constexpr std::chrono::seconds kWindow{60};

private:
    ihrs::tools::Restart rule_;
    int tries_;
    Clock::time_point started_{};
    std::deque<Clock::time_point> restarts_;
    std::chrono::milliseconds next_wait_ = kFirstWait;
};

} // namespace ihrs::tools
