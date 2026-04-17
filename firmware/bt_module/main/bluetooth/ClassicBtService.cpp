#include "bluetooth/ClassicBtService.h"

#include <algorithm>
#include <cstdio>
#include <cstring>

#include "esp_a2dp_api.h"
#include "esp_avrc_api.h"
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
constexpr std::uint8_t kMetadataAttributeMask = ESP_AVRC_MD_ATTR_TITLE | ESP_AVRC_MD_ATTR_ARTIST;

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

const char* a2dpInitStateText(const esp_a2d_init_state_t state) {
    switch (state) {
        case ESP_A2D_INIT_SUCCESS:
            return "ESP_A2D_INIT_SUCCESS";
        default:
            return "ESP_A2D_INIT_UNKNOWN";
    }
}

const char* avrcInitStateText(const esp_avrc_init_state_t state) {
    switch (state) {
        case ESP_AVRC_INIT_SUCCESS:
            return "ESP_AVRC_INIT_SUCCESS";
        case ESP_AVRC_INIT_ALREADY:
            return "ESP_AVRC_INIT_ALREADY";
        case ESP_AVRC_INIT_FAIL:
            return "ESP_AVRC_INIT_FAIL";
        case ESP_AVRC_DEINIT_SUCCESS:
            return "ESP_AVRC_DEINIT_SUCCESS";
        case ESP_AVRC_DEINIT_ALREADY:
            return "ESP_AVRC_DEINIT_ALREADY";
        case ESP_AVRC_DEINIT_FAIL:
            return "ESP_AVRC_DEINIT_FAIL";
        default:
            return "ESP_AVRC_INIT_UNKNOWN";
    }
}

esp_bt_connection_mode_t connectionModeFor(const bt_protocol::BtMode mode) {
    return mode == bt_protocol::BtMode::Idle ? ESP_BT_NON_CONNECTABLE : ESP_BT_CONNECTABLE;
}

esp_bt_discovery_mode_t discoveryModeFor(const bt_protocol::BtMode mode) {
    return mode == bt_protocol::BtMode::Pairing ? ESP_BT_GENERAL_DISCOVERABLE : ESP_BT_NON_DISCOVERABLE;
}

bt_protocol::BtPlaybackState playbackStateFromEsp(const esp_avrc_playback_stat_t state) {
    switch (state) {
        case ESP_AVRC_PLAYBACK_STOPPED:
            return bt_protocol::BtPlaybackState::Stopped;
        case ESP_AVRC_PLAYBACK_PLAYING:
            return bt_protocol::BtPlaybackState::Playing;
        case ESP_AVRC_PLAYBACK_PAUSED:
            return bt_protocol::BtPlaybackState::Paused;
        case ESP_AVRC_PLAYBACK_FWD_SEEK:
            return bt_protocol::BtPlaybackState::SeekingForward;
        case ESP_AVRC_PLAYBACK_REV_SEEK:
            return bt_protocol::BtPlaybackState::SeekingReverse;
        case ESP_AVRC_PLAYBACK_ERROR:
            return bt_protocol::BtPlaybackState::Error;
        default:
            return bt_protocol::BtPlaybackState::Unknown;
    }
}

esp_avrc_pt_cmd_t mediaCommandToEsp(const bt_protocol::BtMediaCommand command) {
    switch (command) {
        case bt_protocol::BtMediaCommand::Play:
            return ESP_AVRC_PT_CMD_PLAY;
        case bt_protocol::BtMediaCommand::Pause:
            return ESP_AVRC_PT_CMD_PAUSE;
        case bt_protocol::BtMediaCommand::Next:
            return ESP_AVRC_PT_CMD_FORWARD;
        case bt_protocol::BtMediaCommand::Previous:
        default:
            return ESP_AVRC_PT_CMD_BACKWARD;
    }
}

template <std::size_t N>
bool copyMetadataText(const std::uint8_t* source, const int sourceLength, std::array<char, N>* destination) {
    if (destination == nullptr) {
        return false;
    }

    std::array<char, N> nextValue {};
    if (source != nullptr && sourceLength > 0) {
        const std::size_t bytesToCopy = std::min<std::size_t>(static_cast<std::size_t>(sourceLength), N - 1U);
        std::memcpy(nextValue.data(), source, bytesToCopy);
    }

    if (*destination == nextValue) {
        return false;
    }

    *destination = nextValue;
    return true;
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
        avrcConnected_ = false;
        requestedMode_ = bt_protocol::BtMode::Idle;
        playbackState_ = bt_protocol::BtPlaybackState::Unknown;
        sampleRateHz_ = 0;
        remoteAddress_.fill(0);
        remoteAddressValid_ = false;
        title_.fill('\0');
        artist_.fill('\0');
        changeRevision_ = 0;
        avrcTransactionLabel_ = 0;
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
    if (requestedMode_ != mode) {
        requestedMode_ = mode;
        modeDirty_ = true;
    }
    portEXIT_CRITICAL(&lock_);
}

bool ClassicBtService::sendMediaCommand(const bt_protocol::BtMediaCommand command) {
    portENTER_CRITICAL(&lock_);
    const bool canSend = initialized_ && stackReady_ && !faulted_ && avrcConnected_;
    portEXIT_CRITICAL(&lock_);

    if (!canSend) {
        ESP_LOGW(TAG, "Ignoring media command %s because AVRCP is not connected", bt_protocol::toString(command));
        return false;
    }

    const std::uint8_t label = nextTransactionLabel();
    const esp_avrc_pt_cmd_t espCommand = mediaCommandToEsp(command);
    esp_err_t err =
        esp_avrc_ct_send_passthrough_cmd(label, espCommand, ESP_AVRC_PT_CMD_STATE_PRESSED);
    if (err == ESP_OK) {
        err = esp_avrc_ct_send_passthrough_cmd(label, espCommand, ESP_AVRC_PT_CMD_STATE_RELEASED);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to send %s passthrough command: %s", bt_protocol::toString(command), esp_err_to_name(err));
        return false;
    }

    ESP_LOGI(TAG, "AVRCP passthrough -> %s", bt_protocol::toString(command));
    return true;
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

bt_protocol::BtPlaybackState ClassicBtService::playbackState() const {
    portENTER_CRITICAL(&lock_);
    const bt_protocol::BtPlaybackState state = playbackState_;
    portEXIT_CRITICAL(&lock_);
    return state;
}

std::uint16_t ClassicBtService::sampleRateHz() const {
    portENTER_CRITICAL(&lock_);
    const std::uint16_t sampleRateHz = sampleRateHz_;
    portEXIT_CRITICAL(&lock_);
    return sampleRateHz;
}

std::uint32_t ClassicBtService::changeRevision() const {
    portENTER_CRITICAL(&lock_);
    const std::uint32_t revision = changeRevision_;
    portEXIT_CRITICAL(&lock_);
    return revision;
}

void ClassicBtService::fillMetadataPayload(bt_protocol::MetadataPayload* payload) const {
    if (payload == nullptr) {
        return;
    }

    portENTER_CRITICAL(&lock_);
    *payload = bt_protocol::MetadataPayload {};
    payload->playbackState = playbackState_;
    payload->titleLength = static_cast<std::uint8_t>(std::strlen(title_.data()));
    payload->artistLength = static_cast<std::uint8_t>(std::strlen(artist_.data()));
    std::memcpy(payload->title, title_.data(), bt_protocol::kMetadataTitleBytes);
    std::memcpy(payload->artist, artist_.data(), bt_protocol::kMetadataArtistBytes);
    portEXIT_CRITICAL(&lock_);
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

void ClassicBtService::a2dpDataCallback(const std::uint8_t* data, const std::uint32_t len) {
    if (instance_ != nullptr) {
        instance_->handlePcmData(data, len);
    }
}

void ClassicBtService::avrcCallback(const esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t* param) {
    if (instance_ != nullptr) {
        instance_->handleAvrcEvent(event, param);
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

    err = esp_avrc_ct_register_callback(&ClassicBtService::avrcCallback);
    if (err != ESP_OK) {
        markFault("esp_avrc_ct_register_callback", err);
        return false;
    }

    err = esp_avrc_ct_init();
    if (err != ESP_OK) {
        markFault("esp_avrc_ct_init", err);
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

    if (!audioOutput_.init()) {
        markFault("BtAudioOutput::init", ESP_FAIL);
        return false;
    }
    audioOutput_.setEnabled(false);

    err = esp_a2d_sink_register_data_callback(&ClassicBtService::a2dpDataCallback);
    if (err != ESP_OK) {
        markFault("esp_a2d_sink_register_data_callback", err);
        return false;
    }

    ESP_LOGI(TAG, "Classic BT stack init requested, waiting for AVRCP/A2DP profiles to come up");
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
                markChangedLocked();
                portEXIT_CRITICAL(&lock_);
                ESP_LOGI(TAG, "A2DP sink is ready");
            } else {
                markFault("A2DP profile init",
                          static_cast<int>(param->a2d_prof_stat.init_state),
                          a2dpInitStateText(param->a2d_prof_stat.init_state));
            }
            break;

        case ESP_A2D_CONNECTION_STATE_EVT: {
            bool connectionChanged = false;
            portENTER_CRITICAL(&lock_);
            switch (param->conn_stat.state) {
                case ESP_A2D_CONNECTION_STATE_CONNECTED:
                    a2dpConnected_ = true;
                    audioStreaming_ = false;
                    disconnectRequested_ = false;
                    playbackState_ = bt_protocol::BtPlaybackState::Stopped;
                    std::memcpy(remoteAddress_.data(), param->conn_stat.remote_bda, remoteAddress_.size());
                    remoteAddressValid_ = true;
                    markChangedLocked();
                    connectionChanged = true;
                    break;

                case ESP_A2D_CONNECTION_STATE_DISCONNECTED:
                    clearConnectionStateLocked();
                    markChangedLocked();
                    connectionChanged = true;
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
            if (connectionChanged && param->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTED) {
                requestMetadata();
                requestPlayStatus();
            } else if (connectionChanged && param->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
                audioOutput_.clearBufferedAudio();
            }
            break;
        }

        case ESP_A2D_AUDIO_STATE_EVT: {
            bool restartingStream = false;
            portENTER_CRITICAL(&lock_);
            restartingStream = !audioStreaming_ && (param->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED);
            audioStreaming_ = (param->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED);
            if (audioStreaming_) {
                playbackState_ = bt_protocol::BtPlaybackState::Playing;
            } else if (a2dpConnected_) {
                playbackState_ = bt_protocol::BtPlaybackState::Paused;
            } else {
                playbackState_ = bt_protocol::BtPlaybackState::Unknown;
            }
            markChangedLocked();
            portEXIT_CRITICAL(&lock_);

            ESP_LOGI(TAG,
                     "A2DP audio -> %u from %s",
                     static_cast<unsigned>(param->audio_stat.state),
                     formatBdAddr(param->audio_stat.remote_bda, addressBuffer, sizeof(addressBuffer)));
            if (restartingStream) {
                audioOutput_.restartStream();
            }
            break;
        }

        case ESP_A2D_AUDIO_CFG_EVT: {
            std::uint16_t sampleRateHz = 0;
            if (param->audio_cfg.mcc.type == ESP_A2D_MCT_SBC) {
                sampleRateHz = 16000;
                if (param->audio_cfg.mcc.cie.sbc_info.samp_freq & ESP_A2D_SBC_CIE_SF_32K) {
                    sampleRateHz = 32000;
                } else if (param->audio_cfg.mcc.cie.sbc_info.samp_freq & ESP_A2D_SBC_CIE_SF_44K) {
                    sampleRateHz = 44100;
                } else if (param->audio_cfg.mcc.cie.sbc_info.samp_freq & ESP_A2D_SBC_CIE_SF_48K) {
                    sampleRateHz = 48000;
                }
            }

            if (sampleRateHz != 0) {
                portENTER_CRITICAL(&lock_);
                if (sampleRateHz_ != sampleRateHz) {
                    sampleRateHz_ = sampleRateHz;
                    markChangedLocked();
                }
                portEXIT_CRITICAL(&lock_);
                audioOutput_.setSampleRateHz(sampleRateHz);
            }

            ESP_LOGI(TAG,
                     "A2DP codec configured by %s (codec=%u sampleRate=%u Hz)",
                     formatBdAddr(param->audio_cfg.remote_bda, addressBuffer, sizeof(addressBuffer)),
                     static_cast<unsigned>(param->audio_cfg.mcc.type),
                     static_cast<unsigned>(sampleRateHz));
            break;
        }

        default:
            break;
    }
}

void ClassicBtService::handlePcmData(const std::uint8_t* const data, const std::uint32_t len) {
    if (data == nullptr || len == 0) {
        return;
    }
    audioOutput_.queuePcmFrames(data, len);
}

void ClassicBtService::handleAvrcEvent(const esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t* param) {
    if (param == nullptr) {
        return;
    }

    char addressBuffer[18] {};

    switch (event) {
        case ESP_AVRC_CT_PROF_STATE_EVT:
            if (param->avrc_ct_init_stat.state == ESP_AVRC_INIT_SUCCESS) {
                ESP_LOGI(TAG, "AVRCP controller is ready");
            } else if (param->avrc_ct_init_stat.state != ESP_AVRC_INIT_ALREADY) {
                markFault("AVRCP controller init",
                          static_cast<int>(param->avrc_ct_init_stat.state),
                          avrcInitStateText(param->avrc_ct_init_stat.state));
            }
            break;

        case ESP_AVRC_CT_CONNECTION_STATE_EVT:
            portENTER_CRITICAL(&lock_);
            avrcConnected_ = param->conn_stat.connected;
            if (avrcConnected_) {
                std::memcpy(remoteAddress_.data(), param->conn_stat.remote_bda, remoteAddress_.size());
                remoteAddressValid_ = true;
                if (!a2dpConnected_) {
                    playbackState_ = bt_protocol::BtPlaybackState::Stopped;
                }
            } else {
                clearPlaybackDetailsLocked();
                if (!a2dpConnected_) {
                    remoteAddress_.fill(0);
                    remoteAddressValid_ = false;
                }
            }
            markChangedLocked();
            portEXIT_CRITICAL(&lock_);

            ESP_LOGI(TAG,
                     "AVRCP connection -> %s with %s",
                     param->conn_stat.connected ? "connected" : "disconnected",
                     formatBdAddr(param->conn_stat.remote_bda, addressBuffer, sizeof(addressBuffer)));

            if (param->conn_stat.connected) {
                const std::uint8_t label = nextTransactionLabel();
                const esp_err_t err = esp_avrc_ct_send_get_rn_capabilities_cmd(label);
                if (err != ESP_OK) {
                    ESP_LOGW(TAG, "Failed to query AVRCP notification capabilities: %s", esp_err_to_name(err));
                }
                requestMetadata();
                requestPlayStatus();
            }
            break;

        case ESP_AVRC_CT_REMOTE_FEATURES_EVT:
            ESP_LOGI(TAG,
                     "AVRCP remote features from %s: feat=0x%08lx tg=0x%04x",
                     formatBdAddr(param->rmt_feats.remote_bda, addressBuffer, sizeof(addressBuffer)),
                     static_cast<unsigned long>(param->rmt_feats.feat_mask),
                     static_cast<unsigned>(param->rmt_feats.tg_feat_flag));
            break;

        case ESP_AVRC_CT_GET_RN_CAPABILITIES_RSP_EVT: {
            ESP_LOGI(TAG,
                     "AVRCP notifications supported by peer: count=%u bits=0x%04x",
                     static_cast<unsigned>(param->get_rn_caps_rsp.cap_count),
                     static_cast<unsigned>(param->get_rn_caps_rsp.evt_set.bits));

            esp_avrc_rn_evt_cap_mask_t events = param->get_rn_caps_rsp.evt_set;
            if (esp_avrc_rn_evt_bit_mask_operation(
                    ESP_AVRC_BIT_MASK_OP_TEST, &events, ESP_AVRC_RN_PLAY_STATUS_CHANGE)) {
                registerNotification(ESP_AVRC_RN_PLAY_STATUS_CHANGE);
            }
            if (esp_avrc_rn_evt_bit_mask_operation(
                    ESP_AVRC_BIT_MASK_OP_TEST, &events, ESP_AVRC_RN_TRACK_CHANGE)) {
                registerNotification(ESP_AVRC_RN_TRACK_CHANGE);
            }
            if (esp_avrc_rn_evt_bit_mask_operation(
                    ESP_AVRC_BIT_MASK_OP_TEST, &events, ESP_AVRC_RN_NOW_PLAYING_CHANGE)) {
                registerNotification(ESP_AVRC_RN_NOW_PLAYING_CHANGE);
            }
            break;
        }

        case ESP_AVRC_CT_CHANGE_NOTIFY_EVT:
            ESP_LOGI(TAG, "AVRCP notify -> %u", static_cast<unsigned>(param->change_ntf.event_id));
            switch (param->change_ntf.event_id) {
                case ESP_AVRC_RN_PLAY_STATUS_CHANGE:
                    portENTER_CRITICAL(&lock_);
                    playbackState_ = playbackStateFromEsp(param->change_ntf.event_parameter.playback);
                    markChangedLocked();
                    portEXIT_CRITICAL(&lock_);
                    registerNotification(ESP_AVRC_RN_PLAY_STATUS_CHANGE);
                    break;

                case ESP_AVRC_RN_TRACK_CHANGE:
                case ESP_AVRC_RN_NOW_PLAYING_CHANGE:
                    requestMetadata();
                    requestPlayStatus();
                    registerNotification(static_cast<std::uint8_t>(param->change_ntf.event_id));
                    break;

                default:
                    break;
            }
            break;

        case ESP_AVRC_CT_PLAY_STATUS_RSP_EVT:
            portENTER_CRITICAL(&lock_);
            playbackState_ = playbackStateFromEsp(param->play_status_rsp.play_status);
            markChangedLocked();
            portEXIT_CRITICAL(&lock_);
            ESP_LOGI(TAG,
                     "AVRCP play status -> %s pos=%lu len=%lu",
                     bt_protocol::toString(playbackStateFromEsp(param->play_status_rsp.play_status)),
                     static_cast<unsigned long>(param->play_status_rsp.song_position),
                     static_cast<unsigned long>(param->play_status_rsp.song_length));
            break;

        case ESP_AVRC_CT_METADATA_RSP_EVT: {
            bool metadataChanged = false;
            portENTER_CRITICAL(&lock_);
            switch (param->meta_rsp.attr_id) {
                case ESP_AVRC_MD_ATTR_TITLE:
                    metadataChanged =
                        copyMetadataText(param->meta_rsp.attr_text, param->meta_rsp.attr_length, &title_);
                    break;
                case ESP_AVRC_MD_ATTR_ARTIST:
                    metadataChanged =
                        copyMetadataText(param->meta_rsp.attr_text, param->meta_rsp.attr_length, &artist_);
                    break;
                default:
                    break;
            }
            if (metadataChanged) {
                markChangedLocked();
            }
            portEXIT_CRITICAL(&lock_);

            ESP_LOGI(TAG,
                     "AVRCP metadata attr %u len=%d changed=%d",
                     static_cast<unsigned>(param->meta_rsp.attr_id),
                     param->meta_rsp.attr_length,
                     metadataChanged ? 1 : 0);
            break;
        }

        case ESP_AVRC_CT_PASSTHROUGH_RSP_EVT:
            ESP_LOGI(TAG,
                     "AVRCP passthrough rsp: key=%u state=%u rsp=%u",
                     static_cast<unsigned>(param->psth_rsp.key_code),
                     static_cast<unsigned>(param->psth_rsp.key_state),
                     static_cast<unsigned>(param->psth_rsp.rsp_code));
            break;

        default:
            break;
    }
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
    if (applied) {
        audioOutput_.setEnabled(requestedMode != bt_protocol::BtMode::Idle);
    }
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

void ClassicBtService::requestMetadata() {
    portENTER_CRITICAL(&lock_);
    const bool canRequest = avrcConnected_ && !faulted_;
    portEXIT_CRITICAL(&lock_);
    if (!canRequest) {
        return;
    }

    const esp_err_t err = esp_avrc_ct_send_metadata_cmd(nextTransactionLabel(), kMetadataAttributeMask);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to request AVRCP metadata: %s", esp_err_to_name(err));
    }
}

void ClassicBtService::requestPlayStatus() {
    portENTER_CRITICAL(&lock_);
    const bool canRequest = avrcConnected_ && !faulted_;
    portEXIT_CRITICAL(&lock_);
    if (!canRequest) {
        return;
    }

    const esp_err_t err = esp_avrc_ct_send_get_play_status_cmd(nextTransactionLabel());
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to request AVRCP play status: %s", esp_err_to_name(err));
    }
}

void ClassicBtService::registerNotification(const std::uint8_t eventId) {
    portENTER_CRITICAL(&lock_);
    const bool canRequest = avrcConnected_ && !faulted_;
    portEXIT_CRITICAL(&lock_);
    if (!canRequest) {
        return;
    }

    const esp_err_t err = esp_avrc_ct_send_register_notification_cmd(nextTransactionLabel(), eventId, 0);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to register AVRCP notification %u: %s", static_cast<unsigned>(eventId), esp_err_to_name(err));
    }
}

std::uint8_t ClassicBtService::nextTransactionLabel() {
    portENTER_CRITICAL(&lock_);
    const std::uint8_t label = static_cast<std::uint8_t>(avrcTransactionLabel_ & 0x0FU);
    avrcTransactionLabel_ = static_cast<std::uint8_t>((avrcTransactionLabel_ + 1U) & 0x0FU);
    portEXIT_CRITICAL(&lock_);
    return label;
}

void ClassicBtService::markFault(const char* step, const int errorCode, const char* errorName) {
    audioOutput_.setEnabled(false);

    portENTER_CRITICAL(&lock_);
    faulted_ = true;
    modeDirty_ = false;
    markChangedLocked();
    portEXIT_CRITICAL(&lock_);

    ESP_LOGE(TAG,
             "%s failed: %s (%d)",
             step,
             errorName != nullptr ? errorName : esp_err_to_name(static_cast<esp_err_t>(errorCode)),
             errorCode);
}

void ClassicBtService::clearConnectionStateLocked() {
    a2dpConnected_ = false;
    audioStreaming_ = false;
    avrcConnected_ = false;
    disconnectRequested_ = false;
    sampleRateHz_ = 0;
    remoteAddress_.fill(0);
    remoteAddressValid_ = false;
    clearPlaybackDetailsLocked();
}

void ClassicBtService::clearPlaybackDetailsLocked() {
    playbackState_ = bt_protocol::BtPlaybackState::Unknown;
    title_.fill('\0');
    artist_.fill('\0');
}

void ClassicBtService::markChangedLocked() {
    ++changeRevision_;
}
