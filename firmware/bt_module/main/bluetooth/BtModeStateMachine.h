#pragma once

#include "BtProtocol.h"
#include "bluetooth/ClassicBtService.h"
#include "freertos/FreeRTOS.h"

class BtModeStateMachine {
public:
    void init();
    bool poll();
    bool setRequestedMode(bt_protocol::BtMode mode);

    [[nodiscard]] bt_protocol::BtMode requestedMode() const;
    [[nodiscard]] bt_protocol::BtState state() const;

private:
    bool refreshReportedState();
    bool setState(bt_protocol::BtState state);

    bt_protocol::BtMode requestedMode_ {bt_protocol::BtMode::Idle};
    bt_protocol::BtState state_ {bt_protocol::BtState::Booting};
    bool initialized_ {false};
    ClassicBtService classicBtService_ {};
};
