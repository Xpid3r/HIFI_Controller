#include "bluetooth/ClassicBtService.h"

#include <cstdio>
#include <cstring>

#include "esp_a2dp_api.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_err.h"
#include "esp_log.h"
#include "nvs_flash.h"

namespace {
constexpr const char* TAG = "ClassicBt";
constexpr const char* kDeviceName = "HIFI Controller";
constexpr char kFixedPinCode[] = "1234";
constexpr std::uint8_t kFixedPinLength = 4;

const char* formatBdAddr(const std::uint8_t* address, char* buffer, const std::size_t bufferBytes) {
    if (address == nullptr || buffer == nullptr || bufferBytes < 18U) {
        return "??:??:??:??:??:??";
    }

    std::snprintf(buffer,
                  bufferBytes,
                  "%02X:%02X:%02X:%02X:%02X:%02X",
                  address[0],
                  address[1],
                  address[2],
                  address[3],
                  address[4],
                  address[5]);
    return buffer;
}

esp_bt_connection_mode_t connectionModeFor(const bt_protocol::BtMode mode) {
    return mode == bt_protocol::BtMode::Idle ? ESP_BT_NON_CONNECTABLE : ESP_BT_CONNECTABLE;
}

esp_bt_discovery_mode_t discoveryModeFor(const bt_protocol::BtMode mode) {
    return mode == bt_protocol::BtMode::Pairing ? ESP_BT_GENERAL_DISCOVERABLE : ESP_BT_NON_DISCOVERABLE;
}
}  // namespace

ClassicBtService* ClassicBtService::instance_ = nullptr;

bool ClassicBtService::init() {
    if (initialized_) {
        return !faulted_;
    }

    {
        portENTER_CRITICAL(&lock_);
        initialized_ = true;
        stackReady_ = false;
        faulted_ = false;
        modeDirty_ = false;
        disconnectRequested_ = false;
        a2dpConnected_ = false;
        audioStreaming_ = false;
        requestedMode_ = bt_protocol::BtMode::Idle;
        remoteAddress_.fill(0);
        remoteAddressValid_ = false;
        portEXIT_CRITICAL(&lock_);
    }

    instance_ = this;
    return initializeStack();
}

void ClassicBtService::poll() {
    applyPendingMode();
}

void ClassicBtService::setRequestedMode(const bt_protocol::BtMode mode) {
    portENTER_CRITICAL(&lock_);
    requestedMode_ = mode;
    modeDirty_ = true;
    portEXIT_CRITICAL(&lock_);
}

bt_protocol::BtState ClassicBtService::reportedState(const bt_protocol::BtMode requestedMode) const {
    portENTER_CRITICAL(&lock_);
    const bool faulted = faulted_;
    const bool stackReady = stackReady_;
    const bool audioStreaming = audioStreaming_;
    const bool a2dpConnected = a2dpConnected_;
    portEXIT_CRITICAL(&lock_);

    if (faulted) {
        return bt_protocol::BtState::Fault;
    }
    if (!stackReady) {
        return bt_protocol::BtState::Booting;
    }
    if (audioStreaming) {
        return bt_protocol::BtState::Streaming;
    }
    if (a2dpConnected) {
        return bt_protocol::BtState::Connected;
    }
    if (requestedMode == bt_protocol::BtMode::Pairing) {
        return bt_protocol::BtState::Pairing;
    }
    return bt_protocol::BtState::Idle;
}

void ClassicBtService::gapCallback(const esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param) {
    if (instance_ != nullptr) {
        instance_->handleGapEvent(event, param);
    }
}

void ClassicBtService::a2dpCallback(const esp_a2d_cb_event_t event, esp_a2d_cb_param_t* param) {
    if (instance_ != nullptr) {
        instance_->handleA2dpEvent(event, param);
    }
}

void ClassicBtService::a2dpAudioDataCallback(const esp_a2d_conn_hdl_t connHandle, esp_a2d_audio_buff_t* audioBuffer) {
    if (instance_ != nullptr) {
        instance_->handleAudioData(connHandle, audioBuffer);
    }
}

bool ClassicBtService::initializeStack() {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS init returned %s, erasing and retrying", esp_err_to_name(err));
        const esp_err_t eraseErr = nvs_flash_erase();
        if (eraseErr != ESP_OK) {
            markFault("nvs_flash_erase", eraseErr);
            return false;
        }
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        markFault("nvs_flash_init", err);
        return false;
    }

    err = esp_bt_controller_mem_release(ESP_BT_MODE_BLE);
    if (err != ESP_OK && err != ESP_ERR_NOT_FOUND) {
        markFault("esp_bt_controller_mem_release", err);
        return false;
    }

    esp_bt_controller_config_t controllerConfig = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    err = esp_bt_controller_init(&controllerConfig);
    if (err != ESP_OK) {
        markFault("esp_bt_controller_init", err);
        return false;
    }

    err = esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT);
    if (err != ESP_OK) {
        markFault("esp_bt_controller_enable", err);
        return false;
    }

    esp_bluedroid_config_t bluedroidConfig = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
    err = esp_bluedroid_init_with_cfg(&bluedroidConfig);
    if (err != ESP_OK) {
        markFault("esp_bluedroid_init_with_cfg", err);
        return false;
    }

    err = esp_bluedroid_enable();
    if (err != ESP_OK) {
        markFault("esp_bluedroid_enable", err);
        return false;
    }

    esp_bt_io_cap_t ioCapability = ESP_BT_IO_CAP_NONE;
    err = esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &ioCapability, sizeof(ioCapability));
    if (err != ESP_OK) {
        markFault("esp_bt_gap_set_security_param", err);
        return false;
    }

    esp_bt_pin_code_t pinCode {};
    std::memcpy(pinCode, kFixedPinCode, kFixedPinLength);
    err = esp_bt_gap_set_pin(ESP_BT_PIN_TYPE_FIXED, kFixedPinLength, pinCode);
    if (err != ESP_OK) {
        markFault("esp_bt_gap_set_pin", err);
        return false;
    }

    err = esp_bt_gap_register_callback(&ClassicBtService::gapCallback);
    if (err != ESP_OK) {
        markFault("esp_bt_gap_register_callback", err);
        return false;
    }

    err = esp_bt_gap_set_device_name(kDeviceName);
    if (err != ESP_OK) {
        markFault("esp_bt_gap_set_device_name", err);
        return false;
    }

    err = esp_a2d_register_callback(&ClassicBtService::a2dpCallback);
    if (err != ESP_OK) {
        markFault("esp_a2d_register_callback", err);
        return false;
    }

    err = esp_a2d_sink_init();
    if (err != ESP_OK) {
        markFault("esp_a2d_sink_init", err);
        return false;
    }

    err = esp_a2d_sink_register_audio_data_callback(&ClassicBtService::a2dpAudioDataCallback);
    if (err != ESP_OK) {
        markFault("esp_a2d_sink_register_audio_data_callback", err);
        return false;
    }

    ESP_LOGI(TAG, "Classic BT stack init requested, waiting for A2DP sink to come up");
    return true;
}

void ClassicBtService::handleGapEvent(const esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t* param) {
    if (param == nullptr) {
        return;
    }

    char addressBuffer[18] {};

    switch (event) {
        case ESP_BT_GAP_AUTH_CMPL_EVT:
            if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
                ESP_LOGI(TAG,
                         "Pairing complete with %s (%s)",
                         formatBdAddr(param->auth_cmpl.bda, addressBuffer, sizeof(addressBuffer)),
                         reinterpret_cast<const char*>(param->auth_cmpl.device_name));
            } else {
                ESP_LOGW(TAG,
                         "Pairing failed with %s: status=%d",
                         formatBdAddr(param->auth_cmpl.bda, addressBuffer, sizeof(addressBuffer)),
                         static_cast<int>(param->auth_cmpl.stat));
            }
            break;

        case ESP_BT_GAP_PIN_REQ_EVT: {
            esp_bt_pin_code_t pinCode {};
            std::memcpy(pinCode, kFixedPinCode, kFixedPinLength);
            const esp_err_t err =
                esp_bt_gap_pin_reply(param->pin_req.bda, true, kFixedPinLength, pinCode);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "Failed to answer legacy PIN request: %s", esp_err_to_name(err));
            }
            ESP_LOGI(TAG,
                     "Legacy PIN request from %s answered with fixed PIN",
                     formatBdAddr(param->pin_req.bda, addressBuffer, sizeof(addressBuffer)));
            break;
        }

        case ESP_BT_GAP_CFM_REQ_EVT: {
            const esp_err_t err = esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "Failed to answer SSP confirm request: %s", esp_err_to_name(err));
            }
            ESP_LOGI(TAG,
                     "SSP confirm request from %s accepted (passkey=%lu)",
                     formatBdAddr(param->cfm_req.bda, addressBuffer, sizeof(addressBuffer)),
                     static_cast<unsigned long>(param->cfm_req.num_val));
            break;
        }

        case ESP_BT_GAP_KEY_NOTIF_EVT:
            ESP_LOGI(TAG,
                     "Passkey notification from %s: %06lu",
                     formatBdAddr(param->key_notif.bda, addressBuffer, sizeof(addressBuffer)),
                     static_cast<unsigned long>(param->key_notif.passkey));
            break;

        case ESP_BT_GAP_KEY_REQ_EVT:
            ESP_LOGI(TAG,
                     "Peer %s requested passkey entry, waiting for pairing failure/success",
                     formatBdAddr(param->key_req.bda, addressBuffer, sizeof(addressBuffer)));
            break;

        case ESP_BT_GAP_MODE_CHG_EVT:
            ESP_LOGI(TAG,
                     "Link mode changed for %s: mode=%u interval=%u",
                     formatBdAddr(param->mode_chg.bda, addressBuffer, sizeof(addressBuffer)),
                     static_cast<unsigned>(param->mode_chg.mode),
                     static_cast<unsigned>(param->mode_chg.interval));
            break;

        case ESP_BT_GAP_ACL_CONN_CMPL_STAT_EVT:
            ESP_LOGI(TAG,
                     "ACL connected to %s: status=%d handle=%u",
                     formatBdAddr(param->acl_conn_cmpl_stat.bda, addressBuffer, sizeof(addressBuffer)),
                     static_cast<int>(param->acl_conn_cmpl_stat.stat),
                     static_cast<unsigned>(param->acl_conn_cmpl_stat.handle));
            break;

        case ESP_BT_GAP_ACL_DISCONN_CMPL_STAT_EVT:
            ESP_LOGI(TAG,
                     "ACL disconnected from %s: reason=%d handle=%u",
                     formatBdAddr(param->acl_disconn_cmpl_stat.bda, addressBuffer, sizeof(addressBuffer)),
                     static_cast<int>(param->acl_disconn_cmpl_stat.reason),
                     static_cast<unsigned>(param->acl_disconn_cmpl_stat.handle));
            break;

        default:
            break;
    }
}

void ClassicBtService::handleA2dpEvent(const esp_a2d_cb_event_t event, esp_a2d_cb_param_t* param) {
    if (param == nullptr) {
        return;
    }

    char addressBuffer[18] {};

    switch (event) {
        case ESP_A2D_PROF_STATE_EVT:
            if (param->a2d_prof_stat.init_state == ESP_A2D_INIT_SUCCESS) {
                portENTER_CRITICAL(&lock_);
                stackReady_ = true;
                modeDirty_ = true;
                portEXIT_CRITICAL(&lock_);
                ESP_LOGI(TAG, "A2DP sink is ready");
            } else {
                markFault("A2DP profile init", static_cast<int>(param->a2d_prof_stat.init_state));
            }
            break;

        case ESP_A2D_CONNECTION_STATE_EVT:
            portENTER_CRITICAL(&lock_);
            switch (param->conn_stat.state) {
                case ESP_A2D_CONNECTION_STATE_CONNECTED:
                    a2dpConnected_ = true;
                    audioStreaming_ = false;
                    disconnectRequested_ = false;
                    std::memcpy(remoteAddress_.data(), param->conn_stat.remote_bda, remoteAddress_.size());
                    remoteAddressValid_ = true;
                    break;

                case ESP_A2D_CONNECTION_STATE_DISCONNECTED:
                    clearConnectionStateLocked();
                    break;

                case ESP_A2D_CONNECTION_STATE_CONNECTING:
                case ESP_A2D_CONNECTION_STATE_DISCONNECTING:
                default:
                    break;
            }
            portEXIT_CRITICAL(&lock_);

            ESP_LOGI(TAG,
                     "A2DP connection -> %u with %s (mtu=%u reason=%u)",
                     static_cast<unsigned>(param->conn_stat.state),
                     formatBdAddr(param->conn_stat.remote_bda, addressBuffer, sizeof(addressBuffer)),
                     static_cast<unsigned>(param->conn_stat.audio_mtu),
                     static_cast<unsigned>(param->conn_stat.disc_rsn));
            break;

        case ESP_A2D_AUDIO_STATE_EVT:
            portENTER_CRITICAL(&lock_);
            audioStreaming_ = (param->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED);
            portEXIT_CRITICAL(&lock_);

            ESP_LOGI(TAG,
                     "A2DP audio -> %u from %s",
                     static_cast<unsigned>(param->audio_stat.state),
                     formatBdAddr(param->audio_stat.remote_bda, addressBuffer, sizeof(addressBuffer)));
            break;

        case ESP_A2D_AUDIO_CFG_EVT:
            ESP_LOGI(TAG,
                     "A2DP codec configured by %s (codec=%u)",
                     formatBdAddr(param->audio_cfg.remote_bda, addressBuffer, sizeof(addressBuffer)),
                     static_cast<unsigned>(param->audio_cfg.mcc.type));
            break;

        default:
            break;
    }
}

void ClassicBtService::handleAudioData(const esp_a2d_conn_hdl_t connHandle, esp_a2d_audio_buff_t* audioBuffer) {
    if (audioBuffer == nullptr) {
        return;
    }

    (void)connHandle;
    esp_a2d_audio_buff_free(audioBuffer);
}

void ClassicBtService::applyPendingMode() {
    bt_protocol::BtMode requestedMode = bt_protocol::BtMode::Idle;
    bool shouldApply = false;

    portENTER_CRITICAL(&lock_);
    shouldApply = initialized_ && !faulted_ && stackReady_ && modeDirty_;
    requestedMode = requestedMode_;
    portEXIT_CRITICAL(&lock_);

    if (!shouldApply) {
        return;
    }

    bool applied = applyScanMode(requestedMode);
    if (applied && requestedMode == bt_protocol::BtMode::Idle) {
        requestDisconnectForIdle();
    }

    portENTER_CRITICAL(&lock_);
    if (applied && requestedMode_ == requestedMode) {
        modeDirty_ = false;
    }
    portEXIT_CRITICAL(&lock_);
}

bool ClassicBtService::applyScanMode(const bt_protocol::BtMode mode) {
    const esp_err_t err = esp_bt_gap_set_scan_mode(connectionModeFor(mode), discoveryModeFor(mode));
    if (err != ESP_OK) {
        markFault("esp_bt_gap_set_scan_mode", err);
        return false;
    }

    ESP_LOGI(TAG,
             "BT mode %s applied: connectable=%s discoverable=%s",
             bt_protocol::toString(mode),
             connectionModeFor(mode) == ESP_BT_CONNECTABLE ? "yes" : "no",
             discoveryModeFor(mode) == ESP_BT_GENERAL_DISCOVERABLE ? "yes" : "no");
    return true;
}

void ClassicBtService::requestDisconnectForIdle() {
    std::array<std::uint8_t, 6> remoteAddress {};
    bool shouldDisconnect = false;

    portENTER_CRITICAL(&lock_);
    shouldDisconnect = a2dpConnected_ && remoteAddressValid_ && !disconnectRequested_;
    if (shouldDisconnect) {
        remoteAddress = remoteAddress_;
        disconnectRequested_ = true;
    }
    portEXIT_CRITICAL(&lock_);

    if (!shouldDisconnect) {
        return;
    }

    const esp_err_t err = esp_a2d_sink_disconnect(remoteAddress.data());
    if (err != ESP_OK) {
        portENTER_CRITICAL(&lock_);
        disconnectRequested_ = false;
        portEXIT_CRITICAL(&lock_);
        ESP_LOGW(TAG, "Failed to disconnect A2DP link while entering Idle: %s", esp_err_to_name(err));
        return;
    }

    char addressBuffer[18] {};
    ESP_LOGI(TAG,
             "Requested A2DP disconnect for %s while entering Idle",
             formatBdAddr(remoteAddress.data(), addressBuffer, sizeof(addressBuffer)));
}

void ClassicBtService::markFault(const char* step, const int errorCode) {
    portENTER_CRITICAL(&lock_);
    faulted_ = true;
    modeDirty_ = false;
    portEXIT_CRITICAL(&lock_);

    ESP_LOGE(TAG, "%s failed: %s (%d)", step, esp_err_to_name(static_cast<esp_err_t>(errorCode)), errorCode);
}

void ClassicBtService::clearConnectionStateLocked() {
    a2dpConnected_ = false;
    audioStreaming_ = false;
    disconnectRequested_ = false;
    remoteAddress_.fill(0);
    remoteAddressValid_ = false;
}
