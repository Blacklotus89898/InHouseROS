#pragma once

namespace ihrs::ipc {

/// The first sample a new subscriber gets.
enum class Start {
    Next,   // the first one published after it attached
    Latest, // the newest one already there, if any: for maps, goals, settings
};

} // namespace ihrs::ipc
