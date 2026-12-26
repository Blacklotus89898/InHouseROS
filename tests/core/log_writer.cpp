// Logs for test_log.cpp: `log_writer lines` logs one line per level, `log_writer threads`
// logs 200 lines from each of 8 threads at once, `log_writer exit` logs from the destructor
// of a global object, after main.
#include "ihrs/core/log.hpp"

#include <string>
#include <thread>
#include <vector>

using namespace ihrs::core; // not `namespace log = ...`: ::log from <cmath> would clash

namespace {
/// Built before main, so destroyed after everything main started, the log's state included.
struct LogsAtExit {
    bool armed = false;
    ~LogsAtExit() {
        if (armed) {
            log::info("after main");
        }
    }
} logs_at_exit;
} // namespace

int main(int argc, char** argv) {
    const std::string what = argc > 1 ? argv[1] : "";
    if (what == "lines") {
        log::debug("zero");
        log::info("one");
        log::warn("two");
        log::error("%d", 3);
    } else if (what == "threads") {
        std::vector<std::thread> threads;
        for (int t = 0; t < 8; ++t) {
            threads.emplace_back([t] {
                for (int n = 0; n < 200; ++n) {
                    log::info("t%d n%d", t, n);
                }
            });
        }
        for (std::thread& thread : threads) {
            thread.join();
        }
    } else if (what == "exit") {
        log::set_name("a name too long to be stored inside the string");
        log::info("in main");
        logs_at_exit.armed = true;
    } else {
        return 2;
    }
    return 0;
}
