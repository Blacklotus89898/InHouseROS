// `ihrs launch`: starts a launch file's programs, restarts those that crash or stall, and stops
// them all on Ctrl+C. One thread: a poll loop over the programs' output pipes and a self-pipe
// that the signal handler writes to. Each program runs in its own process group, so signals
// reach its children too, and Ctrl+C in the terminal reaches only the supervisor.
#include "launch.hpp"

#include <ihrs/ipc/ring_info.hpp>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <fcntl.h>
#include <poll.h>
#include <sys/wait.h>
#include <unistd.h>

namespace ihrs::tools {
namespace {

using Clock = RestartPolicy::Clock;
using namespace std::chrono_literals;

constexpr auto kPollPeriod = 100ms;
constexpr auto kAfterLimit = 10s;
constexpr auto kStopGrace = 3s;  // after SIGINT, before SIGKILL
constexpr auto kStallGrace = 2s; // after SIGTERM, before SIGKILL

int g_signal_pipe[2] = {-1, -1};

void on_signal(int) {
    const char byte = 1;
    [[maybe_unused]] const auto n = ::write(g_signal_pipe[1], &byte, 1);
}

void say(const std::string& line) {
    const std::string out = line + "\n";
    std::fwrite(out.data(), 1, out.size(), stdout);
    std::fflush(stdout);
}

std::string seconds(Clock::duration d) {
    char text[32];
    std::snprintf(text, sizeof(text), "%.1fs", std::chrono::duration<double>(d).count());
    return text;
}

bool is_executable(const std::filesystem::path& p) {
    std::error_code error;
    return std::filesystem::is_regular_file(p, error) && ::access(p.c_str(), X_OK) == 0;
}

/// The program's path: in `dir` first, then in PATH. Empty if not found.
std::string find_program(const std::string& name, const std::filesystem::path& dir) {
    if (name.find('/') != std::string::npos) {
        const std::filesystem::path p = dir / name; // an absolute name stays as it is
        return is_executable(p) ? p.string() : "";
    }
    if (is_executable(dir / name)) {
        return (dir / name).string();
    }
    const char* path = std::getenv("PATH");
    std::stringstream folders(path != nullptr ? path : "/usr/bin:/bin");
    std::string folder;
    while (std::getline(folders, folder, ':')) {
        const std::filesystem::path p = std::filesystem::path(folder.empty() ? "." : folder) / name;
        if (is_executable(p)) {
            return p.string();
        }
    }
    return "";
}

struct Program {
    Program(ProgramSpec s, std::string e)
        : spec(std::move(s)), exe(std::move(e)), policy(spec.restart, spec.tries) {}

    ProgramSpec spec;
    std::string exe; // empty: optional and not found
    RestartPolicy policy;
    enum class State { Waiting, Running, Done } state = State::Waiting;
    pid_t pid = -1;
    int out = -1; // its stdout and stderr
    std::string partial;
    Clock::time_point start_at{};
    bool stalled = false;
    Clock::time_point kill_at{};
    bool failed = false; // its last run
};

class Supervisor {
public:
    explicit Supervisor(LaunchSpec spec) {
        for (auto& p : spec.programs) {
            std::string exe = find_program(p.argv[0], spec.path_dir);
            if (exe.empty() && !p.optional) {
                throw LaunchError("[" + p.name + "]: program '" + p.argv[0] + "' not found");
            }
            programs_.emplace_back(std::move(p), std::move(exe));
        }
    }

    int run() {
        turn_since_ = Clock::now();
        while (!stop_requested_ && !give_up_all_) {
            poll_once();
            const auto now = Clock::now();
            reap(now);
            check_watches(now);
            start_due(now);
            if (!stop_requested_ && !give_up_all_ && all_done()) {
                return any_failed() ? 1 : 0;
            }
        }
        shut_down();
        return give_up_all_ ? 1 : 0;
    }

private:
    void poll_once() {
        std::vector<pollfd> fds{{g_signal_pipe[0], POLLIN, 0}};
        for (const auto& p : programs_) {
            if (p.out >= 0) {
                fds.push_back({p.out, POLLIN, 0});
            }
        }
        if (::poll(fds.data(), fds.size(), static_cast<int>(kPollPeriod.count())) <= 0) {
            return;
        }
        if (fds[0].revents != 0) {
            char bytes[16];
            [[maybe_unused]] const auto n = ::read(g_signal_pipe[0], bytes, sizeof(bytes));
            stop_requested_ = true;
        }
        for (auto& p : programs_) {
            if (p.out >= 0) {
                drain(p);
            }
        }
    }

    /// A line of the program's with "[name] " in front, unless ihrs::core::log already put it
    /// there (the program got IHRS_NODE=name).
    static std::string prefixed(const Program& p, const std::string& line) {
        const std::string prefix = "[" + p.spec.name + "] ";
        return line.rfind(prefix, 0) == 0 ? line : prefix + line;
    }

    /// Prints what the program wrote, whole lines only; closes its pipe at its end.
    void drain(Program& p) {
        char buffer[4096];
        while (true) {
            const ssize_t n = ::read(p.out, buffer, sizeof(buffer));
            if (n > 0) {
                p.partial.append(buffer, static_cast<std::size_t>(n));
                std::size_t end;
                while ((end = p.partial.find('\n')) != std::string::npos) {
                    say(prefixed(p, p.partial.substr(0, end)));
                    p.partial.erase(0, end + 1);
                }
                continue;
            }
            if (n < 0 && (errno == EAGAIN || errno == EINTR)) {
                return;
            }
            if (!p.partial.empty()) { // the end, with a last line without '\n'
                say(prefixed(p, p.partial));
                p.partial.clear();
            }
            ::close(p.out);
            p.out = -1;
            return;
        }
    }

    void reap(Clock::time_point now) {
        int status = 0;
        pid_t pid;
        while ((pid = ::waitpid(-1, &status, WNOHANG)) > 0) {
            for (auto& p : programs_) {
                if (p.state == Program::State::Running && p.pid == pid) {
                    ended(p, status, now);
                }
            }
        }
    }

    void ended(Program& p, int status, Clock::time_point now) {
        if (p.out >= 0) {
            drain(p); // its last lines before the line saying it exited
        }
        if (WIFEXITED(status)) {
            say("launch: " + p.spec.name + " exited with status " +
                std::to_string(WEXITSTATUS(status)));
        } else {
            say("launch: " + p.spec.name + " killed by signal " +
                std::to_string(WTERMSIG(status)));
        }
        // What it left running in its group goes too: shells start background commands with
        // SIGINT ignored, and a restart must not find the last run's children still there.
        ::kill(-p.pid, SIGKILL);
        p.failed = p.stalled || !WIFEXITED(status) || WEXITSTATUS(status) != 0;
        p.state = Program::State::Done;
        p.pid = -1;
        p.stalled = false;
        if (stop_requested_) {
            return;
        }
        const Decision d = p.policy.ended(now, p.failed ? Ended::Failure : Ended::Success);
        if (d.kind == Decision::Restart) {
            say("launch: " + p.spec.name + " restarting in " + seconds(d.wait));
            p.state = Program::State::Waiting;
            p.start_at = now + d.wait;
        } else if (d.kind == Decision::GiveUp) {
            p.failed = true;
            say("launch: " + p.spec.name + " gave up after " + std::to_string(p.policy.restarts()) +
                " restarts in 60 s");
            if (p.spec.required) {
                say("launch: " + p.spec.name + " is required: stopping everything");
                give_up_all_ = true;
            }
        }
    }

    void check_watches(Clock::time_point now) {
        bool any = false;
        for (const auto& p : programs_) {
            any = any || (p.state == Program::State::Running && p.spec.watch && !p.stalled);
        }
        if (any) {
            const auto rings = ihrs::ipc::list_rings();
            for (auto& p : programs_) {
                if (p.state != Program::State::Running || !p.spec.watch || p.stalled) {
                    continue;
                }
                for (const auto& r : rings) {
                    if (r.topic == p.spec.watch->topic && r.publisher_alive && r.beat_age &&
                        *r.beat_age > p.spec.watch->limit) {
                        say("launch: " + p.spec.name + " stalled: " + r.topic + " silent for " +
                            seconds(*r.beat_age));
                        p.stalled = true;
                        p.kill_at = now + kStallGrace;
                        ::kill(-p.pid, SIGTERM);
                        break;
                    }
                }
            }
        }
        for (auto& p : programs_) {
            if (p.state == Program::State::Running && p.stalled && now >= p.kill_at) {
                ::kill(-p.pid, SIGKILL);
                p.kill_at = now + 1h; // once
            }
        }
    }

    [[nodiscard]] static bool topic_ready(const std::string& topic) {
        const auto rings = ihrs::ipc::list_rings();
        return std::any_of(rings.begin(), rings.end(), [&](const ihrs::ipc::RingInfo& r) {
            return r.topic == topic && r.publisher_alive;
        });
    }

    void start_due(Clock::time_point now) {
        // The first start of each program, in file order, each after its `after` topic.
        while (next_ < programs_.size()) {
            Program& p = programs_[next_];
            if (p.exe.empty()) {
                say("launch: " + p.spec.name + " not found, skipped (optional)");
                p.state = Program::State::Done;
            } else {
                if (p.spec.after && !topic_ready(*p.spec.after)) {
                    if (now - turn_since_ < kAfterLimit) {
                        break;
                    }
                    say("launch: " + *p.spec.after + " not ready after 10 s, starting " +
                        p.spec.name + " anyway");
                }
                start(p, now);
            }
            ++next_;
            turn_since_ = now;
        }
        // Restarts, once their wait is over.
        for (std::size_t i = 0; i < next_; ++i) {
            Program& p = programs_[i];
            if (p.state == Program::State::Waiting && now >= p.start_at) {
                start(p, now);
            }
        }
    }

    void start(Program& p, Clock::time_point now) {
        if (p.out >= 0) { // a child of the last run still holds the pipe: stop reading it
            ::close(p.out);
            p.out = -1;
            p.partial.clear();
        }
        int fds[2];
        if (::pipe2(fds, O_CLOEXEC) != 0) {
            throw std::runtime_error("pipe2 failed");
        }
        std::vector<char*> argv;
        for (auto& word : p.spec.argv) {
            argv.push_back(word.data());
        }
        argv.push_back(nullptr);
        const pid_t pid = ::fork();
        if (pid < 0) {
            throw std::runtime_error("fork failed");
        }
        if (pid == 0) {
            ::setpgid(0, 0);
            const int null = ::open("/dev/null", O_RDONLY);
            ::dup2(null, 0);
            ::dup2(fds[1], 1);
            ::dup2(fds[1], 2);
            sigset_t none;
            sigemptyset(&none);
            ::sigprocmask(SIG_SETMASK, &none, nullptr);
            std::signal(SIGINT, SIG_DFL);
            std::signal(SIGTERM, SIG_DFL);
            std::signal(SIGHUP, SIG_DFL);
            std::signal(SIGPIPE, SIG_DFL); // ignored here, and exec keeps it ignored
            ::setenv("IHRS_NODE", p.spec.name.c_str(), 1); // its name in ihrs::core::log lines
            ::execv(p.exe.c_str(), argv.data());
            std::fprintf(stderr, "cannot run %s\n", p.exe.c_str());
            ::_exit(127);
        }
        ::setpgid(pid, pid); // also here: signals may be sent before the child gets to it
        ::close(fds[1]);
        ::fcntl(fds[0], F_SETFL, O_NONBLOCK);
        p.out = fds[0];
        p.pid = pid;
        p.state = Program::State::Running;
        p.stalled = false;
        p.policy.started(now);
        say("launch: " + p.spec.name + " started (pid " + std::to_string(pid) + ")");
    }

    [[nodiscard]] bool all_done() const {
        return next_ == programs_.size() &&
               std::all_of(programs_.begin(), programs_.end(),
                           [](const Program& p) { return p.state == Program::State::Done; });
    }

    [[nodiscard]] bool any_failed() const {
        return std::any_of(programs_.begin(), programs_.end(),
                           [](const Program& p) { return p.failed; });
    }

    [[nodiscard]] bool any_running() const {
        return std::any_of(programs_.begin(), programs_.end(), [](const Program& p) {
            return p.state == Program::State::Running;
        });
    }

    /// SIGINT to every program, SIGKILL to those still running after kStopGrace.
    void shut_down() {
        stop_requested_ = true;
        for (const auto& p : programs_) {
            if (p.state == Program::State::Running) {
                ::kill(-p.pid, SIGINT);
            }
        }
        const auto kill_at = Clock::now() + kStopGrace;
        while (any_running() && Clock::now() < kill_at) {
            poll_once();
            reap(Clock::now());
        }
        for (const auto& p : programs_) {
            if (p.state == Program::State::Running) {
                say("launch: " + p.spec.name + " did not stop: killing it");
                ::kill(-p.pid, SIGKILL);
            }
        }
        while (any_running()) {
            int status = 0;
            const pid_t pid = ::waitpid(-1, &status, 0);
            if (pid < 0) {
                break;
            }
            for (auto& p : programs_) {
                if (p.state == Program::State::Running && p.pid == pid) {
                    ended(p, status, Clock::now());
                }
            }
        }
        for (auto& p : programs_) {
            if (p.out >= 0) {
                ::close(p.out);
                p.out = -1;
            }
        }
    }

    std::vector<Program> programs_;
    std::size_t next_ = 0;         // the next program to start for the first time
    Clock::time_point turn_since_; // when that program's turn began
    bool stop_requested_ = false;
    bool give_up_all_ = false;
};

} // namespace

int run_launch(const std::vector<std::string>& args) {
    if (args.size() < 2) {
        throw LaunchError("launch needs a file: ihrs launch <file> [name=value ...]");
    }
    const std::filesystem::path file = args[1];
    std::map<std::string, std::string> overrides;
    for (std::size_t i = 2; i < args.size(); ++i) {
        const auto equals = args[i].find('=');
        if (equals == std::string::npos || equals == 0) {
            throw LaunchError("expected name=value, got '" + args[i] + "'");
        }
        overrides[args[i].substr(0, equals)] = args[i].substr(equals + 1);
    }
    std::ifstream in(file);
    if (!in) {
        throw LaunchError("cannot read " + file.string());
    }
    std::stringstream text;
    text << in.rdbuf();
    const std::filesystem::path dir = file.has_parent_path() ? file.parent_path() : ".";
    Supervisor supervisor(parse_launch(text.str(), file.string(), dir, overrides));

    if (::pipe2(g_signal_pipe, O_CLOEXEC | O_NONBLOCK) != 0) {
        throw std::runtime_error("pipe2 failed");
    }
    struct sigaction action {};
    action.sa_handler = on_signal;
    sigemptyset(&action.sa_mask);
    ::sigaction(SIGINT, &action, nullptr);
    ::sigaction(SIGTERM, &action, nullptr);
    ::sigaction(SIGHUP, &action, nullptr); // its terminal closed: its programs would live on
    std::signal(SIGPIPE, SIG_IGN);
    return supervisor.run();
}

} // namespace ihrs::tools
