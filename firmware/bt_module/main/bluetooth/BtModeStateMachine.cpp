#include "bluetooth/BtModeStateMachine.h"

namespace {
constexpr TickType_t kBootingTicks = pdMS_TO_TICKS(1500);
constexpr TickType_t kReadyConnectTicks = pdMS_TO_TICKS(2000);
constexpr TickType_t kReadyStreamTicks = pdMS_TO_TICKS(2500);
constexpr TickType_t kPairingConnectTicks = pdMS_TO_TICKS(4000);
}

void BtModeStateMachine::init() {
    requestedMode_ = bt_protocol::BtMode::Idle;
    state_ = bt_protocol::BtState::Booting;
    bootCompleteTick_ = xTaskGetTickCount() + kBootingTicks;
    transitionDeadlineTick_ = 0;
    initialized_ = true;
}

bool BtModeStateMachine::poll() {
    if (!initialized_) {
        init();
        return true;
    }

    const TickType_t nowTicks = xTaskGetTickCount();
    if (state_ == bt_protocol::BtState::Booting && nowTicks >= bootCompleteTick_) {
        return applyRequestedMode(nowTicks);
    }

    return handleScheduledTransitions(nowTicks);
}

bool BtModeStateMachine::setRequestedMode(const bt_protocol::BtMode mode) {
    if (requestedMode_ == mode) {
        return false;
    }

    requestedMode_ = mode;
    if (state_ == bt_protocol::BtState::Booting) {
        return false;
    }

    return applyRequestedMode(xTaskGetTickCount());
}

bt_protocol::BtMode BtModeStateMachine::requestedMode() const {
    return requestedMode_;
}

bt_protocol::BtState BtModeStateMachine::state() const {
    return state_;
}

bool BtModeStateMachine::applyRequestedMode(const TickType_t nowTicks) {
    switch (requestedMode_) {
        case bt_protocol::BtMode::Idle:
            transitionDeadlineTick_ = 0;
            return setState(bt_protocol::BtState::Idle);

        case bt_protocol::BtMode::Ready:
            scheduleTransition(nowTicks, kReadyConnectTicks);
            return setState(bt_protocol::BtState::Idle);

        case bt_protocol::BtMode::Pairing:
        default:
            scheduleTransition(nowTicks, kPairingConnectTicks);
            return setState(bt_protocol::BtState::Pairing);
    }
}

bool BtModeStateMachine::handleScheduledTransitions(const TickType_t nowTicks) {
    if (transitionDeadlineTick_ == 0 || nowTicks < transitionDeadlineTick_) {
        return false;
    }

    switch (requestedMode_) {
        case bt_protocol::BtMode::Ready:
            if (state_ == bt_protocol::BtState::Idle) {
                scheduleTransition(nowTicks, kReadyStreamTicks);
                return setState(bt_protocol::BtState::Connected);
            }
            if (state_ == bt_protocol::BtState::Connected) {
                transitionDeadlineTick_ = 0;
                return setState(bt_protocol::BtState::Streaming);
            }
            break;

        case bt_protocol::BtMode::Pairing:
            transitionDeadlineTick_ = 0;
            if (state_ == bt_protocol::BtState::Pairing) {
                return setState(bt_protocol::BtState::Connected);
            }
            break;

        case bt_protocol::BtMode::Idle:
        default:
            transitionDeadlineTick_ = 0;
            break;
    }

    return false;
}

void BtModeStateMachine::scheduleTransition(const TickType_t nowTicks, const TickType_t delayTicks) {
    transitionDeadlineTick_ = nowTicks + delayTicks;
}

bool BtModeStateMachine::setState(const bt_protocol::BtState state) {
    if (state_ == state) {
        return false;
    }

    state_ = state;
    return true;
}
