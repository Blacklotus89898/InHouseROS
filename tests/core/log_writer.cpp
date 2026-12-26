// Logs for test_log.cpp: `log_writer lines` logs one line per level, `log_writer threads`
// logs 200 lines from each of 8 threads at once.
#include "ihrs/core/log.hpp"

#include <string>
#include <thread>
#include <vector>

using namespace ihrs::core; // not `namespace log = ...`: ::log from <cmath> would clash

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
    } else {
        return 2;
    }
    return 0;
}
