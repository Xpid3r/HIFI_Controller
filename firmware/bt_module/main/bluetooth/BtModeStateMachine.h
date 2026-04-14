#pragma once

#include "BtProtocol.h"
#include "freertos/FreeRTOS.h"

class BtModeStateMachine {
public:
    void init();
    bool poll();
    bool setRequestedMode(bt_protocol::BtMode mode);

    [[nodiscard]] bt_protocol::BtMode requestedMode() const;
    [[nodiscard]] bt_protocol::BtState state() const;

private:
    bool applyRequestedMode(TickType_t nowTicks);
    bool handleScheduledTransitions(TickType_t nowTicks);
    void scheduleTransition(TickType_t nowTicks, TickType_t delayTicks);
    bool setState(bt_protocol::BtState state);

    bt_protocol::BtMode requestedMode_ {bt_protocol::BtMode::Idle};
    bt_protocol::BtState state_ {bt_protocol::BtState::Booting};
    TickType_t bootCompleteTick_ {0};
    TickType_t transitionDeadlineTick_ {0};
    bool initialized_ {false};
};
