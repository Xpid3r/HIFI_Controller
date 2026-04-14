#include "bluetooth/BtModeStateMachine.h"

void BtModeStateMachine::init() {
    requestedMode_ = bt_protocol::BtMode::Idle;
    state_ = bt_protocol::BtState::Booting;
    initialized_ = true;
    if (!classicBtService_.init()) {
        state_ = bt_protocol::BtState::Fault;
        return;
    }

    state_ = classicBtService_.reportedState(requestedMode_);
}

bool BtModeStateMachine::poll() {
    if (!initialized_) {
        init();
        return true;
    }

    classicBtService_.poll();
    return refreshReportedState();
}

bool BtModeStateMachine::setRequestedMode(const bt_protocol::BtMode mode) {
    if (requestedMode_ == mode) {
        return false;
    }

    requestedMode_ = mode;
    classicBtService_.setRequestedMode(mode);
    return refreshReportedState();
}

bt_protocol::BtMode BtModeStateMachine::requestedMode() const {
    return requestedMode_;
}

bt_protocol::BtState BtModeStateMachine::state() const {
    return state_;
}

bool BtModeStateMachine::refreshReportedState() {
    return setState(classicBtService_.reportedState(requestedMode_));
}

bool BtModeStateMachine::setState(const bt_protocol::BtState state) {
    if (state_ == state) {
        return false;
    }

    state_ = state;
    return true;
}
