#pragma once

#include "BtProtocol.h"
#include "bluetooth/ClassicBtService.h"
#include "freertos/FreeRTOS.h"

class BtModeStateMachine {
public:
    void init();
    bool poll();
    bool setRequestedMode(bt_protocol::BtMode mode);
    bool sendMediaCommand(bt_protocol::BtMediaCommand command);
    bool takePendingSeamEvent(bt_protocol::SeamEventPayload* payload);

    [[nodiscard]] bt_protocol::BtMode requestedMode() const;
    [[nodiscard]] bt_protocol::BtState state() const;
    [[nodiscard]] bt_protocol::BtPlaybackState playbackState() const;
    [[nodiscard]] std::uint16_t sampleRateHz() const;
    [[nodiscard]] bt_protocol::MetadataPayload metadata() const;

private:
    bool refreshReportedState();
    bool setState(bt_protocol::BtState state);

    bt_protocol::BtMode requestedMode_ {bt_protocol::BtMode::Idle};
    bt_protocol::BtState state_ {bt_protocol::BtState::Booting};
    std::uint32_t lastChangeRevision_ {0};
    bool initialized_ {false};
    ClassicBtService classicBtService_ {};
};
