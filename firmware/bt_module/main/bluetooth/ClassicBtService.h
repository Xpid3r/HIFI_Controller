#pragma once

#include <array>
#include <cstdint>

#include "BtProtocol.h"
#include "esp_a2dp_api.h"
#include "esp_gap_bt_api.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

class ClassicBtService {
public:
    bool init();
    void poll();
    void setRequestedMode(bt_protocol::BtMode mode);

    [[nodiscard]] bt_protocol::BtState reportedState(bt_protocol::BtMode requestedMode) const;

private:
    static void gapCallback(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param);
    static void a2dpCallback(esp_a2d_cb_event_t event, esp_a2d_cb_param_t* param);
    static void a2dpAudioDataCallback(esp_a2d_conn_hdl_t connHandle, esp_a2d_audio_buff_t* audioBuffer);

    bool initializeStack();
    void handleGapEvent(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param);
    void handleA2dpEvent(esp_a2d_cb_event_t event, esp_a2d_cb_param_t* param);
    void handleAudioData(esp_a2d_conn_hdl_t connHandle, esp_a2d_audio_buff_t* audioBuffer);
    void applyPendingMode();
    bool applyScanMode(bt_protocol::BtMode mode);
    void requestDisconnectForIdle();
    void markFault(const char* step, int errorCode);
    void clearConnectionStateLocked();

    mutable portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    bool initialized_ {false};
    bool stackReady_ {false};
    bool faulted_ {false};
    bool modeDirty_ {false};
    bool disconnectRequested_ {false};
    bool a2dpConnected_ {false};
    bool audioStreaming_ {false};
    bt_protocol::BtMode requestedMode_ {bt_protocol::BtMode::Idle};
    std::array<std::uint8_t, 6> remoteAddress_ {};
    bool remoteAddressValid_ {false};

    static ClassicBtService* instance_;
};
