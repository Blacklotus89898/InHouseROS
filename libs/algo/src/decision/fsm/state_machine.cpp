#include "ihrs/algo/decision/fsm/state_machine.hpp"
#include <ihrs/core/log.hpp>

namespace ihrs::algo::decision {

    void StateMachine::addState(const std::string& name, std::shared_ptr<State> state) {
        states_[name] = state;
        state->machine = this;
    }

    void StateMachine::changeState(const std::string& name) {
        if (states_.find(name) == states_.end()) {
            core::log::error("state machine: no state '%s'", name.c_str());
            return;
        }

        // 1. Exit old state
        if (current_state_) {
            current_state_->onExit();
        }

        // 2. Swap
        current_state_ = states_[name];
        current_state_name_ = name;

        // 3. Enter new state
        if (current_state_) {
            core::log::debug("state machine: entering %s", name.c_str());
            current_state_->onEnter();
        }
    }

    void StateMachine::update(double dt) {
        if (!current_state_) return;

        // Run logic
        std::string next_state = current_state_->update(dt);

        // Check for transition
        if (!next_state.empty() && next_state != current_state_name_) {
            changeState(next_state);
        }
    }
}
