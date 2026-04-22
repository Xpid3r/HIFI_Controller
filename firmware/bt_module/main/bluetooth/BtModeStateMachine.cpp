#include "bluetooth/BtModeStateMachine.h"

void BtModeStateMachine::init() {
    requestedMode_ = bt_protocol::BtMode::Idle;
    state_ = bt_protocol::BtState::Booting;
    lastChangeRevision_ = 0;
    initialized_ = true;
    if (!classicBtService_.init()) {
        state_ = bt_protocol::BtState::Fault;
        return;
    }

    lastChangeRevision_ = classicBtService_.changeRevision();
    state_ = classicBtService_.reportedState(requestedMode_);
}

bool BtModeStateMachine::poll() {
    if (!initialized_) {
        init();
        return true;
    }

    classicBtService_.poll();
    const bool stateChanged = refreshReportedState();
    const std::uint32_t revision = classicBtService_.changeRevision();
    const bool metadataChanged = revision != lastChangeRevision_;
    lastChangeRevision_ = revision;
    return stateChanged || metadataChanged;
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

bool BtModeStateMachine::sendMediaCommand(const bt_protocol::BtMediaCommand command) {
    return classicBtService_.sendMediaCommand(command);
}

bt_protocol::BtPlaybackState BtModeStateMachine::playbackState() const {
    return classicBtService_.playbackState();
}

std::uint16_t BtModeStateMachine::sampleRateHz() const {
    return classicBtService_.sampleRateHz();
}

bt_protocol::MetadataPayload BtModeStateMachine::metadata() const {
    bt_protocol::MetadataPayload payload {};
    classicBtService_.fillMetadataPayload(&payload);
    return payload;
}

bt_protocol::PeerInfoPayload BtModeStateMachine::peerInfo() const {
    bt_protocol::PeerInfoPayload payload {};
    classicBtService_.fillPeerInfoPayload(&payload);
    return payload;
}

bt_protocol::ProgressPayload BtModeStateMachine::progress() const {
    bt_protocol::ProgressPayload payload {};
    classicBtService_.fillProgressPayload(&payload);
    return payload;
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
