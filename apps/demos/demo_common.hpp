#pragma once

#include <atomic>
#include <csignal>
#include <cstddef>
#include <string_view>

/// What the shared-memory and TCP text demos exchange.
struct Text64 {
    char text[64]{};

    static Text64 of(std::string_view s) {
        Text64 t;
        s.copy(t.text, sizeof(t.text) - 1); // keeps the terminator
        return t;
    }
};

/// What the struct and WebRTC demos exchange, and where.
struct Reading {
    int id{0};
    float value{0.0f};
};
inline constexpr const char* kReadingSegment = "/ihrs_reading";

inline std::atomic<bool> g_interrupted{false};

/// Ctrl+C sets g_interrupted instead of killing the process, so that
/// destructors run and remove the shared-memory segments.
inline void catch_ctrl_c() {
    struct sigaction action {};
    action.sa_handler = [](int) { g_interrupted = true; };
    ::sigaction(SIGINT, &action, nullptr);
}
