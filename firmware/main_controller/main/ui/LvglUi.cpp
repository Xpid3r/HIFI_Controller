#include "ui/LvglUi.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "CommandBus.h"
#include "config.h"
#include "display/Display.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "touch/Ft6206Touch.h"

namespace {

constexpr const char* TAG = "LvglUi";

constexpr std::size_t kDrawBufferLines = 40;
constexpr int kTickPeriodMs = 5;
constexpr int kScreenMargin = 10;
constexpr int kHeaderTop = 8;
constexpr int kHeaderGap = 8;
constexpr int kCardTop = 36;
constexpr int kCardPadding = 10;
constexpr int kButtonWidth = 78;
constexpr int kButtonHeight = 32;
constexpr int kButtonGap = 6;
constexpr int kButtonTopOffset = 16;
constexpr int kButtonFooterGap = 10;
constexpr int kDebugButtonCount = 4;
constexpr int kStatusLineSpacing = 19;
constexpr int kMainStatusLineSpacing = 18;
constexpr int kMainButtonHeight = 32;
constexpr int kMainButtonGap = 8;
constexpr int kMainSliderHeight = 18;
constexpr int kMainSliderInset = 4;
constexpr int kMainTopButtonY = 10;
constexpr int kMainTopButtonSize = 34;
constexpr int kMainValueTop = 44;
constexpr int kMainNudgeButtonWidth = 36;
constexpr int kMainNudgeButtonHeight = 36;
constexpr int kMainValueButtonOffsetX = 74;
constexpr int kMainSideButtonWidth = 56;
constexpr int kMainSideButtonHeight = 48;
constexpr int kMainSideButtonGap = 14;
constexpr int kMainCenterSliderWidth = 152;
constexpr int kMainCenterSliderTop = 96;
constexpr int kMainSourceRowTop = 146;
constexpr int kMainSourceSwitchWidth = 58;
constexpr int kMainSourceSwitchHeight = 30;
constexpr int kMainSourceLabelGap = 12;
constexpr int kMainMetadataBottomInset = 12;
constexpr int kSettingsPagePadding = 8;
constexpr int kSettingsBackButtonWidth = 92;
constexpr int kSettingsBackButtonHeight = 34;
constexpr uint32_t kLiveVolumeUpdateIntervalMs = 40;
constexpr uint32_t kEqInactivityTimeoutMs = 60000;
constexpr int kEqHeaderButtonY = 6;
constexpr int kEqPresetX = 82;
constexpr int kEqPresetWidth = 120;
constexpr int kEqSaveButtonX = 208;
constexpr int kEqSaveButtonWidth = 54;
constexpr int kEqBackArrowX = 286;
constexpr int kEqControlButtonX = 272;
constexpr int kEqControlButtonWidth = 36;
constexpr int kEqControlButtonHeight = 52;
constexpr int kEqControlPlusY = 78;
constexpr int kEqControlMinusY = 140;
constexpr int kEqChartTop = 46;
constexpr int kEqChartHeight = 148;
constexpr int kEqChartBottom = kEqChartTop + kEqChartHeight;
constexpr int kEqAxisLabelX = 6;
constexpr int kEqAxisLabelWidth = 28;
constexpr int kEqBarsLeft = 40;
constexpr int kEqBarWidth = 20;
constexpr int kEqBarGap = 12;
constexpr int kEqTitleTop = 206;
constexpr int kEqTitleButtonWidth = 30;
constexpr int kEqTitleButtonHeight = 22;
constexpr int kEqSliderMin = -120;
constexpr int kEqSliderMax = 120;
constexpr float kMainNudgeStepDb = 0.5f;
constexpr int kMainVolumeSliderMax =
    static_cast<int>((config::kVolumeMaxDb - config::kVolumeMinDb) / kMainNudgeStepDb);
constexpr float kEqNudgeStepDb = 0.5f;
constexpr std::array<const char*, config::kEqBandCount> kEqBandNames = {"63", "160", "400", "1k",
                                                                         "2.5k", "6.3k", "16k"};

struct EqPreset {
    const char* name;
    std::array<float, config::kEqBandCount> gainsDb;
};

constexpr std::array<EqPreset, 6> kEqPresets = {{
    {"Zero", {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}},
    {"Bass Boost", {4.5f, 3.0f, 1.0f, 0.0f, -0.5f, -1.0f, -1.0f}},
    {"Treble Boost", {-1.5f, -1.0f, 0.0f, 0.0f, 1.5f, 3.5f, 4.5f}},
    {"Vocal", {-2.0f, -1.0f, 1.5f, 3.0f, 2.0f, 0.5f, -1.0f}},
    {"Loudness", {3.0f, 2.0f, 0.5f, 0.0f, 1.0f, 2.0f, 2.5f}},
    {"V Shape", {3.5f, 2.0f, -1.0f, -2.0f, -0.5f, 2.0f, 3.5f}},
}};

constexpr uint16_t kEqPresetCustomIndex = static_cast<uint16_t>(kEqPresets.size());
constexpr const char* kEqPresetOptions =
    "Zero\nBass Boost\nTreble Boost\nVocal\nLoudness\nV Shape\nCustom";
constexpr uint32_t kEqNavigationPulsePeriodMs = config::kFrontPanelLedBreathPeriodMs;
constexpr uint32_t kEqNavigationPulseUpdateIntervalMs = 33;

bool floatEquals(const float left, const float right) {
    return left == right || (std::isnan(left) && std::isnan(right));
}

bool temperatureReadingEquals(const TemperatureReading& left, const TemperatureReading& right) {
    return left.valid == right.valid && floatEquals(left.celsius, right.celsius);
}

bool eqBandGainsEqual(const std::array<float, config::kEqBandCount>& left,
                      const std::array<float, config::kEqBandCount>& right) {
    for (std::size_t index = 0; index < left.size(); ++index) {
        if (!floatEquals(left[index], right[index])) {
            return false;
        }
    }
    return true;
}

uint16_t matchingEqPresetIndex(const std::array<float, config::kEqBandCount>& gainsDb,
                               const std::array<float, config::kEqBandCount>& customGainsDb,
                               const bool customPresetSaved) {
    if (customPresetSaved && eqBandGainsEqual(gainsDb, customGainsDb)) {
        return kEqPresetCustomIndex;
    }

    for (std::size_t index = 0; index < kEqPresets.size(); ++index) {
        if (eqBandGainsEqual(gainsDb, kEqPresets[index].gainsDb)) {
            return static_cast<uint16_t>(index);
        }
    }
    return kEqPresetCustomIndex;
}

lv_color_t eqSliderColorForGainDb(const float gainDb) {
    const float clampedGainDb = std::clamp(gainDb, config::kEqBandMinDb, config::kEqBandMaxDb);
    const std::array<lv_color_t, 7> kRainbowStops = {
        lv_color_hex(0x8F00FF),  // violet
        lv_color_hex(0x4B0082),  // indigo
        lv_color_hex(0x0047FF),  // blue
        lv_color_hex(0x00A651),  // green
        lv_color_hex(0xFFD200),  // yellow
        lv_color_hex(0xFF7A00),  // orange
        lv_color_hex(0xE53935),  // red
    };

    const float normalized =
        (clampedGainDb - config::kEqBandMinDb) / (config::kEqBandMaxDb - config::kEqBandMinDb);
    const float centered = (normalized * 2.0f) - 1.0f;
    const float centerWeighted =
        0.5f + (0.5f * std::copysign(std::pow(std::fabs(centered), 1.4f), centered));
    const float scaledIndex = centerWeighted * static_cast<float>(kRainbowStops.size() - 1U);
    const std::size_t lowerIndex = static_cast<std::size_t>(std::floor(scaledIndex));
    const std::size_t upperIndex = std::min<std::size_t>(lowerIndex + 1U, kRainbowStops.size() - 1U);
    const float blend = scaledIndex - static_cast<float>(lowerIndex);

    if (lowerIndex == upperIndex) {
        return kRainbowStops[lowerIndex];
    }

    return lv_color_mix(kRainbowStops[upperIndex],
                        kRainbowStops[lowerIndex],
                        static_cast<uint8_t>(std::lround(blend * 255.0f)));
}

lv_color_t interpolateColorStops(const float value,
                                 const std::array<float, 4>& positions,
                                 const std::array<lv_color_t, 4>& colors) {
    const float clampedValue = std::clamp(value, positions.front(), positions.back());
    for (std::size_t index = 1; index < positions.size(); ++index) {
        if (clampedValue <= positions[index]) {
            const float segmentStart = positions[index - 1];
            const float segmentEnd = positions[index];
            const float segmentRange = std::max(segmentEnd - segmentStart, 0.001f);
            const float blend = (clampedValue - segmentStart) / segmentRange;
            return lv_color_mix(colors[index],
                                colors[index - 1],
                                static_cast<uint8_t>(std::lround(blend * 255.0f)));
        }
    }

    return colors.back();
}

lv_color_t mainVolumeColorForDb(const float volumeDb) {
    constexpr std::array<float, 4> kVolumeStops = {
        config::kVolumeMinDb,
        -36.0f,
        0.0f,
        config::kVolumeMaxDb,
    };
    const std::array<lv_color_t, 4> kVolumeColors = {
        lv_color_hex(0x2C7CFF),
        lv_color_hex(0x2FCB71),
        lv_color_hex(0xF3A23C),
        lv_color_hex(0xE24739),
    };
    return interpolateColorStops(volumeDb, kVolumeStops, kVolumeColors);
}

lv_color_t mainVolumeTrailColorForDb(const float volumeDb) {
    return lv_color_mix(mainVolumeColorForDb(volumeDb), lv_color_hex(0x16212C), 96);
}

int eqBarX(const std::size_t bandIndex) {
    return kEqBarsLeft + static_cast<int>(bandIndex) * (kEqBarWidth + kEqBarGap);
}

int eqAxisYForDb(const float gainDb) {
    const float clampedGainDb = std::clamp(gainDb, config::kEqBandMinDb, config::kEqBandMaxDb);
    const float normalized =
        (config::kEqBandMaxDb - clampedGainDb) / (config::kEqBandMaxDb - config::kEqBandMinDb);
    return kEqChartTop + static_cast<int>(std::lround(normalized * static_cast<float>(kEqChartHeight)));
}

uint8_t navigationPulseMix(const uint32_t nowMs) {
    const uint32_t periodMs = std::max<uint32_t>(kEqNavigationPulsePeriodMs, 300U);
    const uint32_t halfPeriodMs = std::max<uint32_t>(periodMs / 2U, 1U);
    const uint32_t elapsedMs = nowMs % periodMs;
    const uint32_t rampMs = elapsedMs < halfPeriodMs ? elapsedMs : (periodMs - elapsedMs);
    const float normalized = static_cast<float>(rampMs) / static_cast<float>(halfPeriodMs);
    return static_cast<uint8_t>(std::lround(80.0f + (175.0f * normalized)));
}

const char* bluetoothLinkText(const AppState& state) {
    if (!state.relay.btPowerEnabled) {
        return "off";
    }
    return state.bluetooth.linkOnline ? "up" : "down";
}

bt_protocol::BtMediaCommand playPauseCommandFor(const AppState& state) {
    switch (state.bluetooth.playbackState) {
        case bt_protocol::BtPlaybackState::Playing:
        case bt_protocol::BtPlaybackState::SeekingForward:
        case bt_protocol::BtPlaybackState::SeekingReverse:
            return bt_protocol::BtMediaCommand::Pause;
        case bt_protocol::BtPlaybackState::Unknown:
        case bt_protocol::BtPlaybackState::Stopped:
        case bt_protocol::BtPlaybackState::Paused:
        case bt_protocol::BtPlaybackState::Error:
        default:
            return bt_protocol::BtMediaCommand::Play;
    }
}

const char* metadataTextOrDefault(const char* const text) {
    return (text != nullptr && text[0] != '\0') ? text : "--";
}

bool displayedStateEquals(const AppState& left, const AppState& right) {
    return left.powerState == right.powerState && left.selectedSource == right.selectedSource &&
           left.mute.state == right.mute.state &&
           left.bluetooth.requestedMode == right.bluetooth.requestedMode &&
           left.bluetooth.reportedState == right.bluetooth.reportedState &&
           left.bluetooth.playbackState == right.bluetooth.playbackState &&
           left.bluetooth.sampleRateHz == right.bluetooth.sampleRateHz &&
           left.bluetooth.title == right.bluetooth.title && left.bluetooth.artist == right.bluetooth.artist &&
           left.bluetooth.linkOnline == right.bluetooth.linkOnline &&
           left.fanState == right.fanState && left.faults.activeFlags == right.faults.activeFlags &&
           temperatureReadingEquals(left.temperatures.sensors[0], right.temperatures.sensors[0]) &&
           temperatureReadingEquals(left.temperatures.sensors[1], right.temperatures.sensors[1]) &&
           temperatureReadingEquals(left.temperatures.sensors[2], right.temperatures.sensors[2]) &&
           left.relay.ampEnabled == right.relay.ampEnabled &&
           left.relay.speakerMuted == right.relay.speakerMuted &&
           left.relay.inrushEnabled == right.relay.inrushEnabled &&
           left.relay.btPowerEnabled == right.relay.btPowerEnabled &&
           left.relay.fanEnabled == right.relay.fanEnabled &&
           left.frontPanel.powerButtonAvailable == right.frontPanel.powerButtonAvailable &&
           left.frontPanel.powerButtonPressed == right.frontPanel.powerButtonPressed &&
           left.frontPanel.powerLedMode == right.frontPanel.powerLedMode && left.audioReady == right.audioReady &&
           left.audioSignalPresent == right.audioSignalPresent &&
           left.audioInputPeakPermille == right.audioInputPeakPermille &&
           left.audioClipWarning == right.audioClipWarning &&
           left.audioTestToneActive == right.audioTestToneActive && left.eqEnabled == right.eqEnabled &&
           eqBandGainsEqual(left.eqBandGainDb, right.eqBandGainDb) &&
           floatEquals(left.volumeDb, right.volumeDb);
}

void setLabelTextIfChanged(lv_obj_t* const label, const char* const text) {
    if (label == nullptr || text == nullptr) {
        return;
    }

    const char* const currentText = lv_label_get_text(label);
    if (currentText != nullptr && std::strcmp(currentText, text) == 0) {
        return;
    }

    lv_label_set_text(label, text);
}

void styleFlatControlButton(lv_obj_t* const button,
                            const lv_color_t backgroundColor,
                            const lv_color_t borderColor,
                            const lv_coord_t radius) {
    if (button == nullptr) {
        return;
    }

    lv_obj_set_style_radius(button, radius, 0);
    lv_obj_set_style_shadow_width(button, 0, 0);
    lv_obj_set_style_bg_color(button, backgroundColor, 0);
    lv_obj_set_style_bg_opa(button, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(button, 1, 0);
    lv_obj_set_style_border_color(button, borderColor, 0);
    lv_obj_set_style_text_color(button, lv_color_hex(0xEAF1F8), 0);
}

lv_obj_t* createSettingsMenuItem(lv_obj_t* const parent, const char* const icon, const char* const text) {
    lv_obj_t* item = lv_menu_cont_create(parent);
    if (item == nullptr) {
        return nullptr;
    }

    if (icon != nullptr) {
        lv_obj_t* image = lv_image_create(item);
        lv_image_set_src(image, icon);
    }

    lv_obj_t* label = lv_label_create(item);
    lv_label_set_text(label, text == nullptr ? "" : text);
    lv_label_set_long_mode(label, LV_LABEL_LONG_MODE_CLIP);
    lv_obj_set_flex_grow(label, 1);
    lv_obj_set_style_text_color(label, lv_color_hex(0xEAF1F8), 0);
    return item;
}

void addSettingsPlaceholderText(lv_obj_t* const page, const char* const text) {
    if (page == nullptr) {
        return;
    }

    lv_obj_t* section = lv_menu_section_create(page);
    lv_obj_t* item = lv_menu_cont_create(section);
    lv_obj_set_style_pad_ver(item, 10, 0);

    lv_obj_t* label = lv_label_create(item);
    lv_obj_set_width(label, LV_PCT(100));
    lv_label_set_text(label, text == nullptr ? "" : text);
    lv_label_set_long_mode(label, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_style_text_color(label, lv_color_hex(0xA9B7C4), 0);
}

}  // namespace

bool LvglUi::init(Display* display, Ft6206Touch* touch, CommandBus* commandBus) {
    if (initialized_) {
        return true;
    }
    if (display == nullptr) {
        ESP_LOGE(TAG, "LVGL init requires a display");
        return false;
    }

    display_ = display;
    touch_ = touch;
    commandBus_ = commandBus;

    lv_init();

    if (!createDisplayDriver()) {
        return false;
    }
    if (!createTouchInput()) {
        return false;
    }
    if (!createWidgets()) {
        return false;
    }

    esp_timer_create_args_t tickTimerArgs {};
    tickTimerArgs.callback = &LvglUi::incrementTick;
    tickTimerArgs.arg = this;
    tickTimerArgs.name = "lvgl_tick";

    esp_err_t err = esp_timer_create(&tickTimerArgs, &tickTimer_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create LVGL tick timer: %s", esp_err_to_name(err));
        return false;
    }

    err = esp_timer_start_periodic(tickTimer_, kTickPeriodMs * 1000);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start LVGL tick timer: %s", esp_err_to_name(err));
        return false;
    }

    lastState_ = AppState {};
    volumePreviewDb_ = lastState_.volumeDb;
    lastVolumeCommandDb_ = volumePreviewDb_;
    eqPreviewGainDb_ = lastState_.eqBandGainDb;
    eqVisualGainDb_ = lastState_.eqBandGainDb;
    lastEqBandCommandDb_ = eqPreviewGainDb_;
    lastEqBandCommandMs_.fill(0);
    eqBandPreviewActive_.fill(false);
    lastEqInteractionMs_ = static_cast<uint32_t>(xTaskGetTickCount() * portTICK_PERIOD_MS);
    activeView_ = View::Main;
    setActiveView(activeView_);
    updateStateLabels(lastState_);
    updateTouchStatusLabel();

    initialized_ = true;
    ESP_LOGI(TAG, "LVGL bring-up screen ready");
    return true;
}

void LvglUi::updateState(const AppState& state) {
    if (!initialized_) {
        return;
    }

    if (state.uiBackRequestCount != lastUiBackRequestCount_) {
        lastUiBackRequestCount_ = state.uiBackRequestCount;
        if (activeView_ == View::Eq || activeView_ == View::Settings) {
            navigateBackFromActiveView("Panel");
        }
    }

    if (volumePreviewActive_) {
        const bool volumeCommitted = floatEquals(state.volumeDb, volumePreviewDb_);
        const bool appVolumeChanged = !floatEquals(state.volumeDb, lastState_.volumeDb);
        if (volumeCommitted || appVolumeChanged) {
            volumePreviewActive_ = false;
        }
    }

    if (!volumePreviewActive_) {
        volumePreviewDb_ = state.volumeDb;
        lastVolumeCommandDb_ = state.volumeDb;
        syncVolumeSliderFromState(state);
    }

    for (std::size_t index = 0; index < eqBandPreviewActive_.size(); ++index) {
        if (eqBandPreviewActive_[index]) {
            const bool gainCommitted = floatEquals(state.eqBandGainDb[index], eqPreviewGainDb_[index]);
            const bool appGainChanged = !floatEquals(state.eqBandGainDb[index], lastState_.eqBandGainDb[index]);
            if (gainCommitted || appGainChanged) {
                eqBandPreviewActive_[index] = false;
            }
        }
        if (!eqBandPreviewActive_[index]) {
            eqPreviewGainDb_[index] = state.eqBandGainDb[index];
            lastEqBandCommandDb_[index] = state.eqBandGainDb[index];
            eqVisualGainDb_[index] = state.eqBandGainDb[index];
        }
    }
    syncEqSlidersFromState(state);
    syncEqPresetDropdown(state);

    if (displayedStateEquals(lastState_, state)) {
        lastState_ = state;
        return;
    }

    lastState_ = state;
    updateStateLabels(lastState_);
}

uint32_t LvglUi::process() {
    if (!initialized_) {
        return config::kUiRefreshMinMs;
    }

    uint32_t nextDelayMs = lv_timer_handler();
    updateEqNavigationCueAnimation();

    const uint32_t nowMs = static_cast<uint32_t>(xTaskGetTickCount() * portTICK_PERIOD_MS);
    if (activeView_ == View::Eq && (nowMs - lastEqInteractionMs_) >= kEqInactivityTimeoutMs) {
        navigateBackFromActiveView("EQ idle");
        lastEqInteractionMs_ = nowMs;
    }

    updateTouchStatusLabel();

    if (touchPressed_) {
        return config::kUiRefreshMinMs;
    }

    if (nextDelayMs == LV_NO_TIMER_READY) {
        nextDelayMs = config::kUiRefreshMaxMs;
    }

    return std::clamp(nextDelayMs, config::kUiRefreshMinMs, config::kUiRefreshMaxMs);
}

void LvglUi::flushDisplay(lv_display_t* display, const lv_area_t* area, uint8_t* pixelMap) {
    auto* self = static_cast<LvglUi*>(lv_display_get_user_data(display));
    if (self == nullptr || self->display_ == nullptr) {
        lv_display_flush_ready(display);
        return;
    }

    if (!self->display_->queueBitmap(area->x1, area->y1, area->x2 + 1, area->y2 + 1, pixelMap)) {
        lv_display_flush_ready(display);
        return;
    }
}

bool LvglUi::onDisplayTransferDone(void* const userContext) {
    auto* display = static_cast<lv_display_t*>(userContext);
    if (display == nullptr) {
        return false;
    }

    lv_display_flush_ready(display);
    return false;
}

void LvglUi::readTouch(lv_indev_t* indev, lv_indev_data_t* data) {
    auto* self = static_cast<LvglUi*>(lv_indev_get_user_data(indev));
    if (self == nullptr || self->touch_ == nullptr) {
        data->state = LV_INDEV_STATE_RELEASED;
        return;
    }

    TouchPoint point {};
    if (!self->touch_->readPoint(&point)) {
        self->touchPressed_ = false;
        data->state = LV_INDEV_STATE_RELEASED;
        return;
    }

    self->touchPressed_ = point.touched;
    if (point.touched) {
        self->lastTouchX_ = point.x;
        self->lastTouchY_ = point.y;
        data->point.x = point.x;
        data->point.y = point.y;
        data->state = LV_INDEV_STATE_PRESSED;
    } else {
        data->state = LV_INDEV_STATE_RELEASED;
    }
}

void LvglUi::onSourceButtonClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr) {
        return;
    }

    Command command {};
    command.type = CommandType::SetSource;
    command.source = self->nextSelectableSource(self->lastState_.selectedSource);
    self->postCommand(command);
    self->recordUiAction("Source");
}

void LvglUi::onSourceSwitchChanged(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr || self->mainSourceSwitch_ == nullptr || lv_event_get_code(event) != LV_EVENT_VALUE_CHANGED) {
        return;
    }

    Command command {};
    command.type = CommandType::SetSource;
    command.source =
        lv_obj_has_state(self->mainSourceSwitch_, LV_STATE_CHECKED) ? AudioSource::LineIn1 : AudioSource::Bluetooth;
    self->postCommand(command);
    self->recordUiAction(command.source == AudioSource::Bluetooth ? "Source BT" : "Source Line");
}

void LvglUi::onMuteButtonClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr) {
        return;
    }

    Command command {};
    command.type = CommandType::SetMuteState;
    command.muteState = self->lastState_.mute.state == MuteState::Muted ? MuteState::Unmuted : MuteState::Muted;
    self->postCommand(command);
    self->recordUiAction("Mute");
}

void LvglUi::onToneButtonClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr) {
        return;
    }

    Command command {};
    command.type = CommandType::PlayAudioTestTone;
    self->postCommand(command);
    self->recordUiAction("Tone");
}

void LvglUi::onBtModeButtonClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr) {
        return;
    }

    Command command {};
    command.type = CommandType::SetBtMode;
    command.btMode = self->nextBtMode(self->lastState_.bluetooth.requestedMode);
    self->postCommand(command);
    self->recordUiAction(bt_protocol::toString(command.btMode));
}

void LvglUi::onBtPrevButtonClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr) {
        return;
    }

    Command command {};
    command.type = CommandType::BtMediaControl;
    command.btMediaCommand = bt_protocol::BtMediaCommand::Previous;
    self->postCommand(command);
    self->recordUiAction("Prev");
}

void LvglUi::onBtPlayPauseButtonClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr) {
        return;
    }

    Command command {};
    command.type = CommandType::BtMediaControl;
    command.btMediaCommand = playPauseCommandFor(self->lastState_);
    self->postCommand(command);
    self->recordUiAction(bt_protocol::toString(command.btMediaCommand));
}

void LvglUi::onBtNextButtonClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr) {
        return;
    }

    Command command {};
    command.type = CommandType::BtMediaControl;
    command.btMediaCommand = bt_protocol::BtMediaCommand::Next;
    self->postCommand(command);
    self->recordUiAction("Next");
}

void LvglUi::onMainVolumeNudgeButtonClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr) {
        return;
    }

    lv_obj_t* const button = static_cast<lv_obj_t*>(lv_event_get_target(event));
    if (button == nullptr) {
        return;
    }

    if (button == self->mainVolumeMinusButton_) {
        self->applyVolumeDelta(-kMainNudgeStepDb, "Vol -");
    } else if (button == self->mainVolumePlusButton_) {
        self->applyVolumeDelta(kMainNudgeStepDb, "Vol +");
    }
}

void LvglUi::onEqButtonClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr) {
        return;
    }

    self->noteEqInteraction();
    self->setActiveView(View::Eq);
    self->recordUiAction("EQ");
}

void LvglUi::onSettingsButtonClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr) {
        return;
    }

    self->setActiveView(View::Settings);
    self->recordUiAction("Settings");
}

void LvglUi::onSettingsBackButtonClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr || self->settingsMenu_ == nullptr || self->settingsBackButton_ == nullptr) {
        return;
    }

    if (lv_menu_back_button_is_root(self->settingsMenu_, self->settingsBackButton_)) {
        lv_menu_clear_history(self->settingsMenu_);
        if (self->settingsRootPage_ != nullptr) {
            lv_menu_set_page(self->settingsMenu_, self->settingsRootPage_);
        }
        self->setActiveView(View::Main);
        self->recordUiAction("Back");
    }
}

void LvglUi::onEqToggleSwitchChanged(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr || self->eqToggleSwitch_ == nullptr) {
        return;
    }

    const lv_event_code_t code = lv_event_get_code(event);
    if (code != LV_EVENT_VALUE_CHANGED) {
        return;
    }

    Command command {};
    command.type = CommandType::SetEqEnabled;
    command.enabled = lv_obj_has_state(self->eqToggleSwitch_, LV_STATE_CHECKED);
    self->postCommand(command);
    self->recordUiAction(command.enabled ? "EQ On" : "EQ Off");
}

void LvglUi::onEqPresetDropdownChanged(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr || self->eqPresetDropdown_ == nullptr || self->eqPresetDropdownSyncing_) {
        return;
    }

    if (lv_event_get_code(event) != LV_EVENT_VALUE_CHANGED) {
        return;
    }

    const uint16_t selected = lv_dropdown_get_selected(self->eqPresetDropdown_);
    if (selected < kEqPresets.size()) {
        self->applyEqPresetGains(kEqPresets[selected].gainsDb, kEqPresets[selected].name);
        return;
    }
    if (selected == kEqPresetCustomIndex) {
        self->applyEqPresetGains(self->lastState_.settings.customEqBandGainDb, "Custom");
    }
}

void LvglUi::onEqSaveButtonClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr) {
        return;
    }

    if (!self->eqCustomPresetDirty(self->lastState_)) {
        return;
    }

    self->noteEqInteraction();
    self->setEqSaveConfirmVisible(true);
    self->recordUiAction("Save?");
}

void LvglUi::onEqSaveConfirmClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr) {
        return;
    }

    Command command {};
    command.type = CommandType::SaveEqCustomPreset;
    command.eqBandGainsDb = self->currentEqGainsForUi();
    self->postCommand(command);
    self->noteEqInteraction();
    self->setEqSaveConfirmVisible(false);

    if (self->eqPresetDropdown_ != nullptr) {
        self->eqPresetDropdownSyncing_ = true;
        lv_dropdown_set_selected(self->eqPresetDropdown_, kEqPresetCustomIndex);
        self->eqPresetDropdownSyncing_ = false;
    }

    self->recordUiAction("Save EQ");
}

void LvglUi::onEqSaveCancelClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr) {
        return;
    }

    self->noteEqInteraction();
    self->setEqSaveConfirmVisible(false);
    self->recordUiAction("Save no");
}

void LvglUi::onEqBandTitleClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr) {
        return;
    }

    lv_obj_t* const button = static_cast<lv_obj_t*>(lv_event_get_target(event));
    if (button == nullptr) {
        return;
    }

    for (std::size_t index = 0; index < config::kEqBandCount; ++index) {
        if (self->eqBandTitleButtons_[index] == button) {
            self->noteEqInteraction();
            self->selectedEqBandIndex_ = index;
            self->refreshEqLabels(self->lastState_);
            self->recordUiAction(kEqBandNames[index]);
            return;
        }
    }
}

void LvglUi::onEqBandNudgeButtonClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr) {
        return;
    }

    lv_obj_t* const button = static_cast<lv_obj_t*>(lv_event_get_target(event));
    if (button == nullptr) {
        return;
    }

    float deltaDb = 0.0f;
    if (button == self->eqAdjustMinusButton_) {
        deltaDb = -kEqNudgeStepDb;
    } else if (button == self->eqAdjustPlusButton_) {
        deltaDb = kEqNudgeStepDb;
    }

    const std::size_t bandIndex = self->selectedEqBandIndex_;
    if (bandIndex >= config::kEqBandCount || deltaDb == 0.0f) {
        return;
    }

    self->noteEqInteraction();
    const float currentGainDb = self->eqBandPreviewActive_[bandIndex] ? self->eqPreviewGainDb_[bandIndex]
                                                                       : self->lastState_.eqBandGainDb[bandIndex];
    const float nextGainDb =
        std::clamp(currentGainDb + deltaDb, config::kEqBandMinDb, config::kEqBandMaxDb);
    if (floatEquals(nextGainDb, currentGainDb)) {
        return;
    }

    self->eqBandPreviewActive_[bandIndex] = true;
    self->eqPreviewGainDb_[bandIndex] = nextGainDb;
    self->eqVisualGainDb_[bandIndex] = nextGainDb;
    self->lastEqBandCommandDb_[bandIndex] = nextGainDb;
    self->lastEqBandCommandMs_[bandIndex] = esp_log_timestamp();

    if (self->eqBandSliders_[bandIndex] != nullptr) {
        lv_slider_set_value(self->eqBandSliders_[bandIndex], self->eqGainDbToSliderValue(nextGainDb), LV_ANIM_OFF);
    }

    Command command {};
    command.type = CommandType::SetEqBandGain;
    command.eqBandIndex = static_cast<uint8_t>(bandIndex);
    command.eqBandGainDb = nextGainDb;
    self->postCommand(command);
    self->refreshEqLabels(self->lastState_);
    self->recordUiAction(deltaDb < 0.0f ? "EQ -" : "EQ +");
}

void LvglUi::onEqBandSliderEvent(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr) {
        return;
    }

    lv_obj_t* const slider = static_cast<lv_obj_t*>(lv_event_get_target(event));
    if (slider == nullptr) {
        return;
    }

    std::size_t bandIndex = self->eqBandSliders_.size();
    for (std::size_t index = 0; index < self->eqBandSliders_.size(); ++index) {
        if (self->eqBandSliders_[index] == slider) {
            bandIndex = index;
            break;
        }
    }
    if (bandIndex >= self->eqBandSliders_.size()) {
        return;
    }

      const lv_event_code_t code = lv_event_get_code(event);
      if (code != LV_EVENT_VALUE_CHANGED && code != LV_EVENT_RELEASED) {
          return;
      }

      const bool wasSelected = self->selectedEqBandIndex_ == bandIndex;
      if (!wasSelected) {
          self->noteEqInteraction();
          self->selectedEqBandIndex_ = bandIndex;
          const float currentGainDb = self->eqBandPreviewActive_[bandIndex] ? self->eqPreviewGainDb_[bandIndex]
                                                                            : self->lastState_.eqBandGainDb[bandIndex];
          const int currentSliderValue = self->eqGainDbToSliderValue(currentGainDb);
          if (lv_slider_get_value(slider) != currentSliderValue) {
              lv_slider_set_value(slider, currentSliderValue, LV_ANIM_OFF);
          }
          self->refreshEqLabels(self->lastState_);
          if (code == LV_EVENT_RELEASED) {
              self->recordUiAction(kEqBandNames[bandIndex]);
          }
          return;
      }

      self->noteEqInteraction();
      self->selectedEqBandIndex_ = bandIndex;
      self->eqBandPreviewActive_[bandIndex] = true;
      self->eqPreviewGainDb_[bandIndex] = self->sliderValueToEqGainDb(lv_slider_get_value(slider));

    const bool gainChanged = !floatEquals(self->eqPreviewGainDb_[bandIndex], self->lastEqBandCommandDb_[bandIndex]);
    const uint32_t nowMs = esp_log_timestamp();
    const bool liveIntervalElapsed = self->lastEqBandCommandMs_[bandIndex] == 0 ||
                                     (nowMs - self->lastEqBandCommandMs_[bandIndex]) >=
                                         kLiveVolumeUpdateIntervalMs;

    if (code == LV_EVENT_VALUE_CHANGED && gainChanged && liveIntervalElapsed && self->commandBus_ != nullptr) {
        Command command {};
        command.type = CommandType::SetEqBandGain;
        command.eqBandIndex = static_cast<uint8_t>(bandIndex);
        command.eqBandGainDb = self->eqPreviewGainDb_[bandIndex];
        if (self->commandBus_->post(command, 0)) {
            self->lastEqBandCommandDb_[bandIndex] = self->eqPreviewGainDb_[bandIndex];
            self->lastEqBandCommandMs_[bandIndex] = nowMs;
        }
    }

    if (code == LV_EVENT_RELEASED) {
        self->eqVisualGainDb_[bandIndex] = self->eqPreviewGainDb_[bandIndex];
        self->refreshEqLabels(self->lastState_);
        if (gainChanged) {
            Command command {};
            command.type = CommandType::SetEqBandGain;
            command.eqBandIndex = static_cast<uint8_t>(bandIndex);
            command.eqBandGainDb = self->eqPreviewGainDb_[bandIndex];
            self->postCommand(command);
            self->lastEqBandCommandDb_[bandIndex] = self->eqPreviewGainDb_[bandIndex];
            self->lastEqBandCommandMs_[bandIndex] = nowMs;
        }
        self->recordUiAction(kEqBandNames[bandIndex]);
    }
}

void LvglUi::onDebugButtonClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr) {
        return;
    }

    self->setActiveView(View::Debug);
    self->recordUiAction("Debug");
}

void LvglUi::onBackButtonClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr) {
        return;
    }

    self->setActiveView(View::Main);
    self->recordUiAction("Back");
}

void LvglUi::onVolumeSliderEvent(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr || self->mainVolumeSlider_ == nullptr) {
        return;
    }

    const lv_event_code_t code = lv_event_get_code(event);
    if (code != LV_EVENT_VALUE_CHANGED && code != LV_EVENT_RELEASED) {
        return;
    }

    self->volumePreviewActive_ = true;
    self->volumePreviewDb_ = self->sliderValueToVolumeDb(lv_slider_get_value(self->mainVolumeSlider_));
    self->refreshMainVolumeLabel();
    self->refreshMainVolumeVisual();

    const bool volumeChanged = !floatEquals(self->volumePreviewDb_, self->lastVolumeCommandDb_);
    const uint32_t nowMs = esp_log_timestamp();
    const bool liveIntervalElapsed = self->lastVolumeCommandMs_ == 0 ||
                                     (nowMs - self->lastVolumeCommandMs_) >= kLiveVolumeUpdateIntervalMs;

    if (code == LV_EVENT_VALUE_CHANGED && volumeChanged && liveIntervalElapsed && self->commandBus_ != nullptr) {
        Command command {};
        command.type = CommandType::SetVolume;
        command.volumeDb = self->volumePreviewDb_;
        if (self->commandBus_->post(command, 0)) {
            self->lastVolumeCommandDb_ = self->volumePreviewDb_;
            self->lastVolumeCommandMs_ = nowMs;
        }
    }

    if (code == LV_EVENT_RELEASED) {
        if (volumeChanged) {
            Command command {};
            command.type = CommandType::SetVolume;
            command.volumeDb = self->volumePreviewDb_;
            self->postCommand(command);
            self->lastVolumeCommandDb_ = self->volumePreviewDb_;
            self->lastVolumeCommandMs_ = nowMs;
        }
        self->recordUiAction("Volume");
    }
}

void LvglUi::incrementTick(void* userContext) {
    (void)userContext;
    lv_tick_inc(kTickPeriodMs);
}

bool LvglUi::createDisplayDriver() {
    if (display_ == nullptr) {
        return false;
    }

    lvDisplay_ = lv_display_create(display_->width(), display_->height());
    if (lvDisplay_ == nullptr) {
        ESP_LOGE(TAG, "lv_display_create failed");
        return false;
    }

    const std::size_t drawBufferSize =
        static_cast<std::size_t>(display_->width()) * kDrawBufferLines * sizeof(lv_color16_t);

    drawBuffer1_ = display_->allocateDmaBuffer(drawBufferSize);
    drawBuffer2_ = display_->allocateDmaBuffer(drawBufferSize);
    if (drawBuffer1_ == nullptr || drawBuffer2_ == nullptr) {
        ESP_LOGE(TAG, "Failed to allocate LVGL draw buffers");
        return false;
    }

    lv_display_set_buffers(
        lvDisplay_, drawBuffer1_, drawBuffer2_, drawBufferSize, LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_color_format(lvDisplay_, LV_COLOR_FORMAT_RGB565_SWAPPED);
    lv_display_set_user_data(lvDisplay_, this);
    lv_display_set_flush_cb(lvDisplay_, &LvglUi::flushDisplay);
    display_->setTransferDoneCallback(&LvglUi::onDisplayTransferDone, lvDisplay_);

    return true;
}

bool LvglUi::createTouchInput() {
    if (touch_ == nullptr || !touch_->initialized()) {
        ESP_LOGI(TAG, "LVGL touch input not attached");
        return true;
    }

    touchIndev_ = lv_indev_create();
    if (touchIndev_ == nullptr) {
        ESP_LOGE(TAG, "lv_indev_create failed");
        return false;
    }

    lv_indev_set_type(touchIndev_, LV_INDEV_TYPE_POINTER);
    lv_indev_set_display(touchIndev_, lvDisplay_);
    lv_indev_set_user_data(touchIndev_, this);
    lv_indev_set_read_cb(touchIndev_, &LvglUi::readTouch);
    return true;
}

bool LvglUi::createWidgets() {
    if (lvDisplay_ == nullptr) {
        return false;
    }

    const int screenWidth = display_ != nullptr ? display_->width() : 320;
    const int screenHeight = display_ != nullptr ? display_->height() : 240;
    const int mainCenterX = screenWidth / 2;
    const int mainSliderLeft = mainCenterX - (kMainCenterSliderWidth / 2);
    const int mainSideButtonTop = kMainCenterSliderTop - ((kMainSideButtonHeight - kMainSliderHeight) / 2) - 2;
    const int mainMuteButtonLeft = mainSliderLeft - kMainSideButtonGap - kMainSideButtonWidth;
    const int mainEqButtonLeft = mainSliderLeft + kMainCenterSliderWidth + kMainSideButtonGap;
    const int mainMetadataWidth = screenWidth - (kScreenMargin * 2);
    const int buttonColumnX = screenWidth - kScreenMargin - kButtonWidth;
      const int debugCardWidth = buttonColumnX - (kScreenMargin * 2);
      const int debugCardHeight = screenHeight - kCardTop - kScreenMargin;
    const int debugStatusLabelWidth = debugCardWidth - (kCardPadding * 2);
    const int buttonStackHeight = (kButtonHeight * kDebugButtonCount) + (kButtonGap * (kDebugButtonCount - 1));
    const int buttonTop = kCardTop + kButtonTopOffset;
    const int footerTop = buttonTop + buttonStackHeight + kButtonFooterGap;

    lv_theme_default_init(
        lvDisplay_, lv_color_hex(0xDF8F22), lv_color_hex(0x3AA7D8), true, LV_FONT_DEFAULT);

    lv_obj_t* screen = lv_display_get_screen_active(lvDisplay_);
    lv_obj_set_style_bg_color(screen, lv_color_hex(0x0B1117), 0);
    lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, 0);
    lv_obj_set_scrollbar_mode(screen, LV_SCROLLBAR_MODE_OFF);
    lv_obj_clear_flag(screen, LV_OBJ_FLAG_SCROLLABLE);

    mainPanel_ = lv_obj_create(screen);
    lv_obj_set_size(mainPanel_, screenWidth, screenHeight);
    lv_obj_align(mainPanel_, LV_ALIGN_TOP_LEFT, 0, 0);
    lv_obj_set_style_bg_opa(mainPanel_, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(mainPanel_, 0, 0);
    lv_obj_set_style_radius(mainPanel_, 0, 0);
    lv_obj_set_style_pad_all(mainPanel_, 0, 0);
    lv_obj_set_scrollbar_mode(mainPanel_, LV_SCROLLBAR_MODE_OFF);
    lv_obj_clear_flag(mainPanel_, LV_OBJ_FLAG_SCROLLABLE);

    mainSettingsButton_ = lv_button_create(mainPanel_);
    lv_obj_set_size(mainSettingsButton_, kMainTopButtonSize, kMainTopButtonSize);
    lv_obj_align(mainSettingsButton_, LV_ALIGN_TOP_RIGHT, -kScreenMargin, kMainTopButtonY);
    styleFlatControlButton(mainSettingsButton_, lv_color_hex(0x18212A), lv_color_hex(0x4A6175), 18);
    lv_obj_add_event_cb(mainSettingsButton_, &LvglUi::onSettingsButtonClicked, LV_EVENT_CLICKED, this);
    lv_obj_t* settingsButtonLabel = lv_label_create(mainSettingsButton_);
    lv_label_set_text_static(settingsButtonLabel, LV_SYMBOL_SETTINGS);
    lv_obj_center(settingsButtonLabel);

    mainVolumeLabel_ = lv_label_create(mainPanel_);
    lv_obj_set_width(mainVolumeLabel_, 96);
    lv_obj_align(mainVolumeLabel_, LV_ALIGN_TOP_MID, 0, kMainValueTop);
    lv_obj_set_style_text_align(mainVolumeLabel_, LV_TEXT_ALIGN_CENTER, 0);
#if defined(LV_FONT_MONTSERRAT_20) && LV_FONT_MONTSERRAT_20
    lv_obj_set_style_text_font(mainVolumeLabel_, &lv_font_montserrat_20, 0);
#endif

    mainVolumeMinusButton_ = lv_button_create(mainPanel_);
    lv_obj_set_size(mainVolumeMinusButton_, kMainNudgeButtonWidth, kMainNudgeButtonHeight);
    lv_obj_align(mainVolumeMinusButton_, LV_ALIGN_TOP_MID, -kMainValueButtonOffsetX, kMainValueTop - 4);
    styleFlatControlButton(mainVolumeMinusButton_, lv_color_hex(0x1A2530), lv_color_hex(0x314252), 16);
    lv_obj_add_event_cb(mainVolumeMinusButton_, &LvglUi::onMainVolumeNudgeButtonClicked, LV_EVENT_CLICKED, this);
    lv_obj_add_event_cb(mainVolumeMinusButton_,
                        &LvglUi::onMainVolumeNudgeButtonClicked,
                        LV_EVENT_LONG_PRESSED_REPEAT,
                        this);
    lv_obj_t* mainVolumeMinusLabel = lv_label_create(mainVolumeMinusButton_);
    lv_label_set_text_static(mainVolumeMinusLabel, "-");
    lv_obj_center(mainVolumeMinusLabel);

    mainVolumePlusButton_ = lv_button_create(mainPanel_);
    lv_obj_set_size(mainVolumePlusButton_, kMainNudgeButtonWidth, kMainNudgeButtonHeight);
    lv_obj_align(mainVolumePlusButton_, LV_ALIGN_TOP_MID, kMainValueButtonOffsetX, kMainValueTop - 4);
    styleFlatControlButton(mainVolumePlusButton_, lv_color_hex(0x1A2530), lv_color_hex(0x314252), 16);
    lv_obj_add_event_cb(mainVolumePlusButton_, &LvglUi::onMainVolumeNudgeButtonClicked, LV_EVENT_CLICKED, this);
    lv_obj_add_event_cb(mainVolumePlusButton_,
                        &LvglUi::onMainVolumeNudgeButtonClicked,
                        LV_EVENT_LONG_PRESSED_REPEAT,
                        this);
    lv_obj_t* mainVolumePlusLabel = lv_label_create(mainVolumePlusButton_);
    lv_label_set_text_static(mainVolumePlusLabel, "+");
    lv_obj_center(mainVolumePlusLabel);

    mainMuteButton_ = lv_button_create(mainPanel_);
    lv_obj_set_size(mainMuteButton_, kMainSideButtonWidth, kMainSideButtonHeight);
    lv_obj_align(mainMuteButton_, LV_ALIGN_TOP_LEFT, mainMuteButtonLeft, mainSideButtonTop);
    styleFlatControlButton(mainMuteButton_, lv_color_hex(0x1A2530), lv_color_hex(0x314252), 18);
    lv_obj_add_event_cb(mainMuteButton_, &LvglUi::onMuteButtonClicked, LV_EVENT_CLICKED, this);
    mainMuteButtonLabel_ = lv_label_create(mainMuteButton_);
    lv_label_set_text_static(mainMuteButtonLabel_, "Mute");
    lv_obj_center(mainMuteButtonLabel_);

    mainVolumeSlider_ = lv_slider_create(mainPanel_);
    lv_obj_set_size(mainVolumeSlider_, kMainCenterSliderWidth, kMainSliderHeight);
    lv_obj_align(mainVolumeSlider_, LV_ALIGN_TOP_MID, 0, kMainCenterSliderTop);
    lv_slider_set_range(mainVolumeSlider_, 0, kMainVolumeSliderMax);
    lv_obj_set_style_radius(mainVolumeSlider_, kMainSliderHeight / 2, 0);
    lv_obj_set_style_bg_color(mainVolumeSlider_, lv_color_hex(0x202B36), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(mainVolumeSlider_, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_bg_color(mainVolumeSlider_, lv_color_hex(0x275E9A), LV_PART_INDICATOR);
    lv_obj_set_style_bg_grad_color(mainVolumeSlider_, lv_color_hex(0x3AA7D8), LV_PART_INDICATOR);
    lv_obj_set_style_bg_grad_dir(mainVolumeSlider_, LV_GRAD_DIR_HOR, LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(mainVolumeSlider_, LV_OPA_COVER, LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(mainVolumeSlider_, lv_color_hex(0xEAF1F8), LV_PART_KNOB);
    lv_obj_set_style_bg_opa(mainVolumeSlider_, LV_OPA_COVER, LV_PART_KNOB);
    lv_obj_set_style_border_width(mainVolumeSlider_, 0, LV_PART_KNOB);
    lv_obj_set_style_shadow_width(mainVolumeSlider_, 0, LV_PART_KNOB);
    lv_obj_add_event_cb(mainVolumeSlider_, &LvglUi::onVolumeSliderEvent, LV_EVENT_VALUE_CHANGED, this);
    lv_obj_add_event_cb(mainVolumeSlider_, &LvglUi::onVolumeSliderEvent, LV_EVENT_RELEASED, this);

    mainEqButton_ = lv_button_create(mainPanel_);
    lv_obj_set_size(mainEqButton_, kMainSideButtonWidth, kMainSideButtonHeight);
    lv_obj_align(mainEqButton_, LV_ALIGN_TOP_LEFT, mainEqButtonLeft, mainSideButtonTop);
    styleFlatControlButton(mainEqButton_, lv_color_hex(0x1A2530), lv_color_hex(0x314252), 18);
    lv_obj_add_event_cb(mainEqButton_, &LvglUi::onEqButtonClicked, LV_EVENT_CLICKED, this);
    lv_obj_t* mainEqButtonLabel = lv_label_create(mainEqButton_);
    lv_label_set_text_static(mainEqButtonLabel, "EQ");
    lv_obj_center(mainEqButtonLabel);

    mainSourceSwitch_ = lv_switch_create(mainPanel_);
    lv_obj_set_size(mainSourceSwitch_, kMainSourceSwitchWidth, kMainSourceSwitchHeight);
    lv_obj_align(mainSourceSwitch_, LV_ALIGN_TOP_MID, 0, kMainSourceRowTop);
    lv_obj_set_style_bg_color(mainSourceSwitch_, lv_color_hex(0x202B36), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(mainSourceSwitch_, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(mainSourceSwitch_, 1, LV_PART_MAIN);
    lv_obj_set_style_border_color(mainSourceSwitch_, lv_color_hex(0x4A6175), LV_PART_MAIN);
    lv_obj_set_style_bg_color(mainSourceSwitch_, lv_color_hex(0x3AA7D8), LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(mainSourceSwitch_, LV_OPA_COVER, LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(mainSourceSwitch_, lv_color_hex(0xEAF1F8), LV_PART_KNOB);
    lv_obj_set_style_bg_opa(mainSourceSwitch_, LV_OPA_COVER, LV_PART_KNOB);
    lv_obj_add_event_cb(mainSourceSwitch_, &LvglUi::onSourceSwitchChanged, LV_EVENT_VALUE_CHANGED, this);

    mainSourceBtLabel_ = lv_label_create(mainPanel_);
    lv_label_set_text_static(mainSourceBtLabel_, LV_SYMBOL_BLUETOOTH);
#if defined(LV_FONT_MONTSERRAT_12) && LV_FONT_MONTSERRAT_12
    lv_obj_set_style_text_font(mainSourceBtLabel_, &lv_font_montserrat_12, 0);
#endif
    lv_obj_align_to(mainSourceBtLabel_, mainSourceSwitch_, LV_ALIGN_OUT_LEFT_MID, -kMainSourceLabelGap, 0);

    mainSourceLineLabel_ = lv_label_create(mainPanel_);
    lv_label_set_text_static(mainSourceLineLabel_, LV_SYMBOL_AUDIO);
#if defined(LV_FONT_MONTSERRAT_12) && LV_FONT_MONTSERRAT_12
    lv_obj_set_style_text_font(mainSourceLineLabel_, &lv_font_montserrat_12, 0);
#endif
    lv_obj_align_to(mainSourceLineLabel_, mainSourceSwitch_, LV_ALIGN_OUT_RIGHT_MID, kMainSourceLabelGap, 0);

    mainMetadataClip_ = lv_obj_create(mainPanel_);
    lv_obj_set_size(mainMetadataClip_, mainMetadataWidth, 20);
    lv_obj_align(mainMetadataClip_, LV_ALIGN_BOTTOM_MID, 0, -kMainMetadataBottomInset);
    lv_obj_set_style_bg_opa(mainMetadataClip_, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(mainMetadataClip_, 0, 0);
    lv_obj_set_style_radius(mainMetadataClip_, 0, 0);
    lv_obj_set_style_pad_all(mainMetadataClip_, 0, 0);
    lv_obj_set_scrollbar_mode(mainMetadataClip_, LV_SCROLLBAR_MODE_OFF);
    lv_obj_clear_flag(mainMetadataClip_, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(mainMetadataClip_, LV_OBJ_FLAG_HIDDEN);

    mainMetadataLabel_ = lv_label_create(mainMetadataClip_);
    lv_obj_set_width(mainMetadataLabel_, mainMetadataWidth);
    lv_obj_align(mainMetadataLabel_, LV_ALIGN_LEFT_MID, 0, 0);
    lv_label_set_long_mode(mainMetadataLabel_, LV_LABEL_LONG_MODE_SCROLL_CIRCULAR);
    lv_obj_set_style_text_align(mainMetadataLabel_, LV_TEXT_ALIGN_LEFT, 0);
    lv_obj_set_style_text_color(mainMetadataLabel_, lv_color_hex(0xD2DDE8), 0);
#if defined(LV_FONT_MONTSERRAT_12) && LV_FONT_MONTSERRAT_12
    lv_obj_set_style_text_font(mainMetadataLabel_, &lv_font_montserrat_12, 0);
#endif

    eqPanel_ = lv_obj_create(screen);
    lv_obj_set_size(eqPanel_, screenWidth, screenHeight);
    lv_obj_align(eqPanel_, LV_ALIGN_TOP_LEFT, 0, 0);
    lv_obj_set_style_bg_opa(eqPanel_, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(eqPanel_, 0, 0);
    lv_obj_set_style_radius(eqPanel_, 0, 0);
    lv_obj_set_style_pad_all(eqPanel_, 0, 0);
    lv_obj_set_scrollbar_mode(eqPanel_, LV_SCROLLBAR_MODE_OFF);
    lv_obj_clear_flag(eqPanel_, LV_OBJ_FLAG_SCROLLABLE);

    eqToggleSwitch_ = lv_switch_create(eqPanel_);
    lv_obj_set_size(eqToggleSwitch_, 56, 30);
    lv_obj_align(eqToggleSwitch_, LV_ALIGN_TOP_LEFT, kScreenMargin, kEqHeaderButtonY);
    lv_obj_add_event_cb(eqToggleSwitch_, &LvglUi::onEqToggleSwitchChanged, LV_EVENT_VALUE_CHANGED, this);
    const lv_style_selector_t eqSwitchOnIndicatorSelector =
        static_cast<lv_style_selector_t>(static_cast<uint32_t>(LV_PART_INDICATOR) |
                                         static_cast<uint32_t>(LV_STATE_CHECKED));
    lv_obj_set_style_bg_color(eqToggleSwitch_, lv_color_hex(0xA63B2E), LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(eqToggleSwitch_, LV_OPA_COVER, LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(eqToggleSwitch_, lv_color_hex(0x4E8F45), eqSwitchOnIndicatorSelector);
    lv_obj_set_style_bg_opa(eqToggleSwitch_, LV_OPA_COVER, eqSwitchOnIndicatorSelector);
    lv_obj_set_style_bg_color(eqToggleSwitch_, lv_color_hex(0xE6EEF5), LV_PART_KNOB);
    lv_obj_set_style_bg_opa(eqToggleSwitch_, LV_OPA_COVER, LV_PART_KNOB);

    eqPresetDropdown_ = lv_dropdown_create(eqPanel_);
    lv_obj_set_size(eqPresetDropdown_, kEqPresetWidth, 30);
    lv_obj_align(eqPresetDropdown_, LV_ALIGN_TOP_LEFT, kEqPresetX, kEqHeaderButtonY);
    lv_dropdown_set_options_static(eqPresetDropdown_, kEqPresetOptions);
    lv_dropdown_set_selected(eqPresetDropdown_, 0);
    lv_obj_add_event_cb(eqPresetDropdown_, &LvglUi::onEqPresetDropdownChanged, LV_EVENT_VALUE_CHANGED, this);

    eqSaveButton_ = lv_button_create(eqPanel_);
    lv_obj_set_size(eqSaveButton_, kEqSaveButtonWidth, 32);
    lv_obj_align(eqSaveButton_, LV_ALIGN_TOP_LEFT, kEqSaveButtonX, kEqHeaderButtonY);
    lv_obj_set_style_radius(eqSaveButton_, 16, 0);
    lv_obj_set_style_shadow_width(eqSaveButton_, 0, 0);
    lv_obj_set_style_bg_color(eqSaveButton_, lv_color_hex(0x1A2A3A), 0);
    lv_obj_set_style_bg_opa(eqSaveButton_, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(eqSaveButton_, 1, 0);
    lv_obj_set_style_border_color(eqSaveButton_, lv_color_hex(0x35526F), 0);
    lv_obj_set_style_text_color(eqSaveButton_, lv_color_hex(0xE8EEF5), 0);
    lv_obj_add_event_cb(eqSaveButton_, &LvglUi::onEqSaveButtonClicked, LV_EVENT_CLICKED, this);

    lv_obj_t* eqSaveButtonLabel = lv_label_create(eqSaveButton_);
    lv_label_set_text_static(eqSaveButtonLabel, "Save");
    lv_obj_center(eqSaveButtonLabel);

    eqBackArrowLabel_ = lv_label_create(eqPanel_);
    lv_label_set_text_static(eqBackArrowLabel_, LV_SYMBOL_LEFT);
    lv_obj_align(eqBackArrowLabel_, LV_ALIGN_TOP_LEFT, kEqBackArrowX, 9);
    lv_obj_set_style_text_color(eqBackArrowLabel_, lv_color_hex(0x2F7CFF), 0);
    lv_obj_set_style_text_opa(eqBackArrowLabel_, LV_OPA_COVER, 0);
#if defined(LV_FONT_MONTSERRAT_20) && LV_FONT_MONTSERRAT_20
    lv_obj_set_style_text_font(eqBackArrowLabel_, &lv_font_montserrat_20, 0);
#endif

    eqAdjustMinusButton_ = lv_button_create(eqPanel_);
    lv_obj_set_size(eqAdjustMinusButton_, kEqControlButtonWidth, kEqControlButtonHeight);
    lv_obj_align(eqAdjustMinusButton_, LV_ALIGN_TOP_LEFT, kEqControlButtonX, kEqControlMinusY);
    lv_obj_set_style_radius(eqAdjustMinusButton_, 16, 0);
    lv_obj_set_style_shadow_width(eqAdjustMinusButton_, 0, 0);
    lv_obj_set_style_bg_color(eqAdjustMinusButton_, lv_color_hex(0x1A2530), 0);
    lv_obj_set_style_bg_opa(eqAdjustMinusButton_, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(eqAdjustMinusButton_, 1, 0);
    lv_obj_set_style_border_color(eqAdjustMinusButton_, lv_color_hex(0x314252), 0);
    lv_obj_set_style_text_color(eqAdjustMinusButton_, lv_color_hex(0xE8EEF5), 0);
    lv_obj_add_event_cb(eqAdjustMinusButton_, &LvglUi::onEqBandNudgeButtonClicked, LV_EVENT_CLICKED, this);
    lv_obj_add_event_cb(eqAdjustMinusButton_, &LvglUi::onEqBandNudgeButtonClicked, LV_EVENT_LONG_PRESSED_REPEAT, this);

    lv_obj_t* eqAdjustMinusLabel = lv_label_create(eqAdjustMinusButton_);
    lv_label_set_text_static(eqAdjustMinusLabel, "-");
    lv_obj_center(eqAdjustMinusLabel);

    eqAdjustPlusButton_ = lv_button_create(eqPanel_);
    lv_obj_set_size(eqAdjustPlusButton_, kEqControlButtonWidth, kEqControlButtonHeight);
    lv_obj_align(eqAdjustPlusButton_, LV_ALIGN_TOP_LEFT, kEqControlButtonX, kEqControlPlusY);
    lv_obj_set_style_radius(eqAdjustPlusButton_, 16, 0);
    lv_obj_set_style_shadow_width(eqAdjustPlusButton_, 0, 0);
    lv_obj_set_style_bg_color(eqAdjustPlusButton_, lv_color_hex(0x1A2530), 0);
    lv_obj_set_style_bg_opa(eqAdjustPlusButton_, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(eqAdjustPlusButton_, 1, 0);
    lv_obj_set_style_border_color(eqAdjustPlusButton_, lv_color_hex(0x314252), 0);
    lv_obj_set_style_text_color(eqAdjustPlusButton_, lv_color_hex(0xE8EEF5), 0);
    lv_obj_add_event_cb(eqAdjustPlusButton_, &LvglUi::onEqBandNudgeButtonClicked, LV_EVENT_CLICKED, this);
    lv_obj_add_event_cb(eqAdjustPlusButton_, &LvglUi::onEqBandNudgeButtonClicked, LV_EVENT_LONG_PRESSED_REPEAT, this);

    lv_obj_t* eqAdjustPlusLabel = lv_label_create(eqAdjustPlusButton_);
    lv_label_set_text_static(eqAdjustPlusLabel, "+");
    lv_obj_center(eqAdjustPlusLabel);

    const std::array<float, 3> axisMarksDb = {12.0f, 0.0f, -12.0f};
    for (const float markDb : axisMarksDb) {
        lv_obj_t* axisLabel = lv_label_create(eqPanel_);
        char axisText[16] = {};
        if (markDb > 0.0f) {
            std::snprintf(axisText, sizeof(axisText), "+%.0f", static_cast<double>(markDb));
        } else {
            std::snprintf(axisText, sizeof(axisText), "%.0f", static_cast<double>(markDb));
        }
        lv_label_set_text(axisLabel, axisText);
        lv_obj_set_width(axisLabel, kEqAxisLabelWidth);
        lv_obj_align(axisLabel, LV_ALIGN_TOP_LEFT, kEqAxisLabelX, eqAxisYForDb(markDb) - 8);
        lv_obj_set_style_text_align(axisLabel, LV_TEXT_ALIGN_RIGHT, 0);
        lv_obj_set_style_text_color(axisLabel, lv_color_hex(0x8FA0B2), 0);
        lv_obj_set_style_text_letter_space(axisLabel, -1, 0);
#if defined(LV_FONT_MONTSERRAT_12) && LV_FONT_MONTSERRAT_12
        lv_obj_set_style_text_font(axisLabel, &lv_font_montserrat_12, 0);
#endif
    }

    for (std::size_t index = 0; index < config::kEqBandCount; ++index) {
        const int barX = eqBarX(index);

        eqBandSliders_[index] = lv_slider_create(eqPanel_);
        lv_obj_set_size(eqBandSliders_[index], kEqBarWidth, kEqChartHeight);
        lv_obj_align(eqBandSliders_[index], LV_ALIGN_TOP_LEFT, barX, kEqChartTop);
        lv_slider_set_range(eqBandSliders_[index], kEqSliderMin, kEqSliderMax);
        lv_slider_set_mode(eqBandSliders_[index], LV_SLIDER_MODE_SYMMETRICAL);
        lv_obj_set_style_radius(eqBandSliders_[index], 8, 0);
        lv_obj_set_style_bg_color(eqBandSliders_[index], lv_color_hex(0x202B36), LV_PART_MAIN);
        lv_obj_set_style_bg_opa(eqBandSliders_[index], LV_OPA_COVER, LV_PART_MAIN);
        lv_obj_set_style_bg_opa(eqBandSliders_[index], LV_OPA_TRANSP, LV_PART_KNOB);
        lv_obj_set_style_border_width(eqBandSliders_[index], 0, LV_PART_KNOB);
        lv_obj_set_style_pad_all(eqBandSliders_[index], 0, LV_PART_KNOB);
        lv_obj_add_event_cb(eqBandSliders_[index], &LvglUi::onEqBandSliderEvent, LV_EVENT_VALUE_CHANGED, this);
        lv_obj_add_event_cb(eqBandSliders_[index], &LvglUi::onEqBandSliderEvent, LV_EVENT_RELEASED, this);

        eqBandTitleButtons_[index] = lv_button_create(eqPanel_);
        lv_obj_set_size(eqBandTitleButtons_[index], kEqTitleButtonWidth, kEqTitleButtonHeight);
        lv_obj_align(eqBandTitleButtons_[index], LV_ALIGN_TOP_LEFT, barX - 5, kEqTitleTop);
        lv_obj_set_style_radius(eqBandTitleButtons_[index], 10, 0);
        lv_obj_set_style_shadow_width(eqBandTitleButtons_[index], 0, 0);
        lv_obj_add_event_cb(eqBandTitleButtons_[index], &LvglUi::onEqBandTitleClicked, LV_EVENT_CLICKED, this);

        eqBandTitleLabels_[index] = lv_label_create(eqBandTitleButtons_[index]);
        lv_label_set_text_static(eqBandTitleLabels_[index], kEqBandNames[index]);
        lv_obj_set_style_text_letter_space(eqBandTitleLabels_[index], -1, 0);
#if defined(LV_FONT_MONTSERRAT_12) && LV_FONT_MONTSERRAT_12
        lv_obj_set_style_text_font(eqBandTitleLabels_[index], &lv_font_montserrat_12, 0);
#endif
        lv_obj_center(eqBandTitleLabels_[index]);
    }

    eqSaveConfirmOverlay_ = lv_obj_create(eqPanel_);
    lv_obj_set_size(eqSaveConfirmOverlay_, screenWidth, screenHeight);
    lv_obj_align(eqSaveConfirmOverlay_, LV_ALIGN_TOP_LEFT, 0, 0);
    lv_obj_set_style_bg_color(eqSaveConfirmOverlay_, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(eqSaveConfirmOverlay_, LV_OPA_60, 0);
    lv_obj_set_style_border_width(eqSaveConfirmOverlay_, 0, 0);
    lv_obj_set_style_radius(eqSaveConfirmOverlay_, 0, 0);
    lv_obj_set_style_pad_all(eqSaveConfirmOverlay_, 0, 0);
    lv_obj_clear_flag(eqSaveConfirmOverlay_, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(eqSaveConfirmOverlay_, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t* eqSaveConfirmCard = lv_obj_create(eqSaveConfirmOverlay_);
    lv_obj_set_size(eqSaveConfirmCard, 224, 94);
    lv_obj_center(eqSaveConfirmCard);
    lv_obj_set_style_bg_color(eqSaveConfirmCard, lv_color_hex(0x141D26), 0);
    lv_obj_set_style_bg_opa(eqSaveConfirmCard, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(eqSaveConfirmCard, 1, 0);
    lv_obj_set_style_border_color(eqSaveConfirmCard, lv_color_hex(0x2B3947), 0);
    lv_obj_set_style_radius(eqSaveConfirmCard, 18, 0);
    lv_obj_set_style_pad_all(eqSaveConfirmCard, 12, 0);
    lv_obj_clear_flag(eqSaveConfirmCard, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t* eqSaveConfirmTitle = lv_label_create(eqSaveConfirmCard);
    lv_label_set_text_static(eqSaveConfirmTitle, "Save Custom preset?");
    lv_obj_set_style_text_color(eqSaveConfirmTitle, lv_color_hex(0xF2F6FA), 0);
    lv_obj_align(eqSaveConfirmTitle, LV_ALIGN_TOP_MID, 0, 2);

    lv_obj_t* eqSaveCancelButton = lv_button_create(eqSaveConfirmCard);
    lv_obj_set_size(eqSaveCancelButton, 84, 32);
    lv_obj_align(eqSaveCancelButton, LV_ALIGN_BOTTOM_LEFT, 10, -6);
    lv_obj_set_style_radius(eqSaveCancelButton, 16, 0);
    lv_obj_set_style_shadow_width(eqSaveCancelButton, 0, 0);
    lv_obj_set_style_bg_color(eqSaveCancelButton, lv_color_hex(0x1A2530), 0);
    lv_obj_set_style_bg_opa(eqSaveCancelButton, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(eqSaveCancelButton, 1, 0);
    lv_obj_set_style_border_color(eqSaveCancelButton, lv_color_hex(0x314252), 0);
    lv_obj_add_event_cb(eqSaveCancelButton, &LvglUi::onEqSaveCancelClicked, LV_EVENT_CLICKED, this);
    lv_obj_t* eqSaveCancelLabel = lv_label_create(eqSaveCancelButton);
    lv_label_set_text_static(eqSaveCancelLabel, "Cancel");
    lv_obj_center(eqSaveCancelLabel);

    lv_obj_t* eqSaveConfirmButton = lv_button_create(eqSaveConfirmCard);
    lv_obj_set_size(eqSaveConfirmButton, 84, 32);
    lv_obj_align(eqSaveConfirmButton, LV_ALIGN_BOTTOM_RIGHT, -10, -6);
    lv_obj_set_style_radius(eqSaveConfirmButton, 16, 0);
    lv_obj_set_style_shadow_width(eqSaveConfirmButton, 0, 0);
    lv_obj_set_style_bg_color(eqSaveConfirmButton, lv_color_hex(0x1A2A3A), 0);
    lv_obj_set_style_bg_opa(eqSaveConfirmButton, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(eqSaveConfirmButton, 1, 0);
    lv_obj_set_style_border_color(eqSaveConfirmButton, lv_color_hex(0x3A5F84), 0);
    lv_obj_add_event_cb(eqSaveConfirmButton, &LvglUi::onEqSaveConfirmClicked, LV_EVENT_CLICKED, this);
    lv_obj_t* eqSaveConfirmLabel = lv_label_create(eqSaveConfirmButton);
    lv_label_set_text_static(eqSaveConfirmLabel, "Save");
    lv_obj_center(eqSaveConfirmLabel);

    settingsPanel_ = lv_obj_create(screen);
    lv_obj_set_size(settingsPanel_, screenWidth, screenHeight);
    lv_obj_align(settingsPanel_, LV_ALIGN_TOP_LEFT, 0, 0);
    lv_obj_set_style_bg_opa(settingsPanel_, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(settingsPanel_, 0, 0);
    lv_obj_set_style_radius(settingsPanel_, 0, 0);
    lv_obj_set_style_pad_all(settingsPanel_, 0, 0);
    lv_obj_set_scrollbar_mode(settingsPanel_, LV_SCROLLBAR_MODE_OFF);
    lv_obj_clear_flag(settingsPanel_, LV_OBJ_FLAG_SCROLLABLE);

    settingsMenu_ = lv_menu_create(settingsPanel_);
    lv_obj_set_size(settingsMenu_, screenWidth, screenHeight);
    lv_obj_align(settingsMenu_, LV_ALIGN_TOP_LEFT, 0, 0);
    lv_obj_set_style_bg_color(settingsMenu_, lv_color_hex(0x0B1117), 0);
    lv_obj_set_style_bg_opa(settingsMenu_, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(settingsMenu_, 0, 0);
    lv_obj_set_style_pad_all(settingsMenu_, 0, 0);
    lv_menu_set_mode_root_back_button(settingsMenu_, LV_MENU_ROOT_BACK_BUTTON_ENABLED);
    lv_menu_set_mode_header(settingsMenu_, LV_MENU_HEADER_TOP_FIXED);

    lv_obj_t* settingsHeader = lv_menu_get_main_header(settingsMenu_);
    if (settingsHeader != nullptr) {
        lv_obj_set_style_bg_color(settingsHeader, lv_color_hex(0x141D26), 0);
        lv_obj_set_style_bg_opa(settingsHeader, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(settingsHeader, 1, 0);
        lv_obj_set_style_border_color(settingsHeader, lv_color_hex(0x27313B), 0);
    }

    settingsBackButton_ = lv_menu_get_main_header_back_button(settingsMenu_);
    if (settingsBackButton_ != nullptr) {
        styleFlatControlButton(settingsBackButton_, lv_color_hex(0x18212A), lv_color_hex(0x4A6175), 16);
        lv_obj_set_size(settingsBackButton_, kSettingsBackButtonWidth, kSettingsBackButtonHeight);
        lv_obj_set_style_pad_hor(settingsBackButton_, 10, 0);
        lv_obj_set_style_pad_ver(settingsBackButton_, 4, 0);
        lv_obj_set_flex_flow(settingsBackButton_, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(settingsBackButton_, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_clean(settingsBackButton_);
        lv_obj_t* settingsBackArrow = lv_label_create(settingsBackButton_);
        lv_label_set_text_static(settingsBackArrow, LV_SYMBOL_LEFT);
        lv_obj_set_style_pad_right(settingsBackArrow, 6, 0);
        lv_obj_t* settingsBackLabel = lv_label_create(settingsBackButton_);
        lv_label_set_text_static(settingsBackLabel, "Back");
        lv_obj_add_event_cb(settingsBackButton_, &LvglUi::onSettingsBackButtonClicked, LV_EVENT_CLICKED, this);
    }

    settingsRootPage_ = lv_menu_page_create(settingsMenu_, "Settings");
    lv_obj_set_style_bg_color(settingsRootPage_, lv_color_hex(0x0B1117), 0);
    lv_obj_set_style_bg_opa(settingsRootPage_, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(settingsRootPage_, 0, 0);
    lv_obj_set_style_pad_hor(settingsRootPage_, kSettingsPagePadding, 0);

    lv_obj_t* pairPage = lv_menu_page_create(settingsMenu_, "Pair device");
    lv_obj_t* calibrationPage = lv_menu_page_create(settingsMenu_, "Touch calibration");
    lv_obj_t* displayPage = lv_menu_page_create(settingsMenu_, "Display & lights");
    lv_obj_t* diagnosticsPage = lv_menu_page_create(settingsMenu_, "Diagnostics");
    settingsDiagnosticsPage_ = diagnosticsPage;
    lv_obj_t* aboutPage = lv_menu_page_create(settingsMenu_, "About / system");

    const std::array<lv_obj_t*, 5> settingsPages = {pairPage, calibrationPage, displayPage, diagnosticsPage, aboutPage};
    for (lv_obj_t* page : settingsPages) {
        lv_obj_set_style_bg_color(page, lv_color_hex(0x0B1117), 0);
        lv_obj_set_style_bg_opa(page, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(page, 0, 0);
        lv_obj_set_style_pad_hor(page, kSettingsPagePadding, 0);
    }

    addSettingsPlaceholderText(pairPage, "Placeholder for Bluetooth pairing controls.");
    addSettingsPlaceholderText(calibrationPage, "Placeholder for touch calibration tools.");
    addSettingsPlaceholderText(displayPage, "Placeholder for brightness and front-panel lighting options.");
    addSettingsPlaceholderText(aboutPage, "Placeholder for firmware, board, and build information.");

    lv_obj_t* diagnosticsPrimarySection = lv_menu_section_create(diagnosticsPage);
    settingsDiagnosticsPrimaryLabel_ = lv_label_create(diagnosticsPrimarySection);
    lv_obj_set_width(settingsDiagnosticsPrimaryLabel_, LV_PCT(100));
    lv_label_set_long_mode(settingsDiagnosticsPrimaryLabel_, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_style_text_color(settingsDiagnosticsPrimaryLabel_, lv_color_hex(0xD7E2EC), 0);
    lv_obj_set_style_pad_bottom(settingsDiagnosticsPrimaryLabel_, 8, 0);

    lv_obj_t* diagnosticsSecondarySection = lv_menu_section_create(diagnosticsPage);
    settingsDiagnosticsSecondaryLabel_ = lv_label_create(diagnosticsSecondarySection);
    lv_obj_set_width(settingsDiagnosticsSecondaryLabel_, LV_PCT(100));
    lv_label_set_long_mode(settingsDiagnosticsSecondaryLabel_, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_style_text_color(settingsDiagnosticsSecondaryLabel_, lv_color_hex(0xD7E2EC), 0);

    lv_obj_t* settingsPrimarySection = lv_menu_section_create(settingsRootPage_);
    lv_obj_t* settingsItem = createSettingsMenuItem(settingsPrimarySection, LV_SYMBOL_BLUETOOTH, "Pair device");
    lv_menu_set_load_page_event(settingsMenu_, settingsItem, pairPage);
    settingsItem = createSettingsMenuItem(settingsPrimarySection, LV_SYMBOL_EDIT, "Touch calibration");
    lv_menu_set_load_page_event(settingsMenu_, settingsItem, calibrationPage);
    settingsItem = createSettingsMenuItem(settingsPrimarySection, LV_SYMBOL_EYE_OPEN, "Display & lights");
    lv_menu_set_load_page_event(settingsMenu_, settingsItem, displayPage);

    lv_obj_t* settingsSecondarySection = lv_menu_section_create(settingsRootPage_);
    settingsItem = createSettingsMenuItem(settingsSecondarySection, LV_SYMBOL_LIST, "Diagnostics");
    lv_menu_set_load_page_event(settingsMenu_, settingsItem, diagnosticsPage);
    settingsItem = createSettingsMenuItem(settingsSecondarySection, LV_SYMBOL_SETTINGS, "About / system");
    lv_menu_set_load_page_event(settingsMenu_, settingsItem, aboutPage);

    lv_menu_set_page(settingsMenu_, settingsRootPage_);

    debugPanel_ = lv_obj_create(screen);
    lv_obj_set_size(debugPanel_, screenWidth, screenHeight);
    lv_obj_align(debugPanel_, LV_ALIGN_TOP_LEFT, 0, 0);
    lv_obj_set_style_bg_opa(debugPanel_, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(debugPanel_, 0, 0);
    lv_obj_set_style_radius(debugPanel_, 0, 0);
    lv_obj_set_style_pad_all(debugPanel_, 0, 0);
    lv_obj_set_scrollbar_mode(debugPanel_, LV_SCROLLBAR_MODE_OFF);
    lv_obj_clear_flag(debugPanel_, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t* debugTitle = lv_label_create(debugPanel_);
    lv_label_set_text_static(debugTitle, "HIFI Controller");
    lv_obj_set_style_text_font(debugTitle, LV_FONT_DEFAULT, 0);
    lv_obj_align(debugTitle, LV_ALIGN_TOP_LEFT, kScreenMargin, kHeaderTop);

    lv_obj_t* debugSubtitle = lv_label_create(debugPanel_);
    lv_label_set_text_static(debugSubtitle, "Debug view");
    lv_obj_set_style_text_color(debugSubtitle, lv_color_hex(0x9BA7B4), 0);
    lv_obj_align_to(debugSubtitle, debugTitle, LV_ALIGN_OUT_RIGHT_MID, kHeaderGap, 0);

    lv_obj_t* backButton = lv_button_create(debugPanel_);
    lv_obj_set_size(backButton, 72, 32);
    lv_obj_align(backButton, LV_ALIGN_TOP_RIGHT, -kScreenMargin, 6);
    lv_obj_set_style_radius(backButton, 16, 0);
    lv_obj_set_style_shadow_width(backButton, 0, 0);
    lv_obj_add_event_cb(backButton, &LvglUi::onBackButtonClicked, LV_EVENT_CLICKED, this);

    lv_obj_t* backButtonLabel = lv_label_create(backButton);
    lv_label_set_text_static(backButtonLabel, "Back");
    lv_obj_center(backButtonLabel);

    lv_obj_t* statusCard = lv_obj_create(debugPanel_);
    lv_obj_set_size(statusCard, debugCardWidth, debugCardHeight);
    lv_obj_align(statusCard, LV_ALIGN_TOP_LEFT, kScreenMargin, kCardTop);
    lv_obj_set_style_radius(statusCard, 18, 0);
    lv_obj_set_style_border_width(statusCard, 1, 0);
    lv_obj_set_style_border_color(statusCard, lv_color_hex(0x27313B), 0);
    lv_obj_set_style_bg_color(statusCard, lv_color_hex(0x141D26), 0);
    lv_obj_set_style_bg_opa(statusCard, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(statusCard, kCardPadding, 0);
    lv_obj_set_scrollbar_mode(statusCard, LV_SCROLLBAR_MODE_OFF);
    lv_obj_clear_flag(statusCard, LV_OBJ_FLAG_SCROLLABLE);

    powerLabel_ = lv_label_create(statusCard);
    lv_obj_set_width(powerLabel_, debugStatusLabelWidth);
    lv_obj_align(powerLabel_, LV_ALIGN_TOP_LEFT, 0, 0);

    sourceLabel_ = lv_label_create(statusCard);
    lv_obj_set_width(sourceLabel_, debugStatusLabelWidth);
    lv_obj_align(sourceLabel_, LV_ALIGN_TOP_LEFT, 0, kStatusLineSpacing * 1);

    audioLabel_ = lv_label_create(statusCard);
    lv_obj_set_width(audioLabel_, debugStatusLabelWidth);
    lv_obj_align(audioLabel_, LV_ALIGN_TOP_LEFT, 0, kStatusLineSpacing * 2);

    volumeLabel_ = lv_label_create(statusCard);
    lv_obj_set_width(volumeLabel_, debugStatusLabelWidth);
    lv_obj_align(volumeLabel_, LV_ALIGN_TOP_LEFT, 0, kStatusLineSpacing * 3);

    temperatureLabel_ = lv_label_create(statusCard);
    lv_obj_set_width(temperatureLabel_, debugStatusLabelWidth);
    lv_obj_align(temperatureLabel_, LV_ALIGN_TOP_LEFT, 0, kStatusLineSpacing * 4);

    btLabel_ = lv_label_create(statusCard);
    lv_obj_set_width(btLabel_, debugStatusLabelWidth);
    lv_obj_align(btLabel_, LV_ALIGN_TOP_LEFT, 0, kStatusLineSpacing * 5);

    faultLabel_ = lv_label_create(statusCard);
    lv_obj_set_width(faultLabel_, debugStatusLabelWidth);
    lv_obj_align(faultLabel_, LV_ALIGN_TOP_LEFT, 0, kStatusLineSpacing * 6);

    relayLabel_ = lv_label_create(statusCard);
    lv_obj_set_width(relayLabel_, debugStatusLabelWidth);
    lv_obj_align(relayLabel_, LV_ALIGN_TOP_LEFT, 0, kStatusLineSpacing * 7);

    frontPanelLabel_ = lv_label_create(statusCard);
    lv_obj_set_width(frontPanelLabel_, debugStatusLabelWidth);
    lv_obj_align(frontPanelLabel_, LV_ALIGN_TOP_LEFT, 0, kStatusLineSpacing * 8);

    touchLabel_ = lv_label_create(statusCard);
    lv_obj_set_width(touchLabel_, debugStatusLabelWidth);
    lv_obj_align(touchLabel_, LV_ALIGN_TOP_LEFT, 0, kStatusLineSpacing * 9);

    lv_obj_t* sourceButton = lv_button_create(debugPanel_);
    lv_obj_set_size(sourceButton, kButtonWidth, kButtonHeight);
    lv_obj_align(sourceButton, LV_ALIGN_TOP_RIGHT, -kScreenMargin, buttonTop);
    lv_obj_set_style_radius(sourceButton, 20, 0);
    lv_obj_set_style_shadow_width(sourceButton, 0, 0);
    lv_obj_add_event_cb(sourceButton, &LvglUi::onSourceButtonClicked, LV_EVENT_CLICKED, this);

    lv_obj_t* sourceButtonLabel = lv_label_create(sourceButton);
    lv_label_set_text_static(sourceButtonLabel, "Source");
    lv_obj_center(sourceButtonLabel);

    lv_obj_t* muteButton = lv_button_create(debugPanel_);
    lv_obj_set_size(muteButton, kButtonWidth, kButtonHeight);
    lv_obj_align(muteButton, LV_ALIGN_TOP_RIGHT, -kScreenMargin, buttonTop + kButtonHeight + kButtonGap);
    lv_obj_set_style_radius(muteButton, 20, 0);
    lv_obj_set_style_shadow_width(muteButton, 0, 0);
    lv_obj_add_event_cb(muteButton, &LvglUi::onMuteButtonClicked, LV_EVENT_CLICKED, this);

    lv_obj_t* muteButtonLabel = lv_label_create(muteButton);
    lv_label_set_text_static(muteButtonLabel, "Mute");
    lv_obj_center(muteButtonLabel);

    toneButton_ = lv_button_create(debugPanel_);
    lv_obj_set_size(toneButton_, kButtonWidth, kButtonHeight);
    lv_obj_align(toneButton_, LV_ALIGN_TOP_RIGHT, -kScreenMargin, buttonTop + ((kButtonHeight + kButtonGap) * 2));
    lv_obj_set_style_radius(toneButton_, 20, 0);
    lv_obj_set_style_shadow_width(toneButton_, 0, 0);
    lv_obj_add_event_cb(toneButton_, &LvglUi::onToneButtonClicked, LV_EVENT_CLICKED, this);

    toneButtonLabel_ = lv_label_create(toneButton_);
    lv_label_set_text_static(toneButtonLabel_, "Tone 1s");
    lv_obj_center(toneButtonLabel_);

    btModeButton_ = lv_button_create(debugPanel_);
    lv_obj_set_size(btModeButton_, kButtonWidth, kButtonHeight);
    lv_obj_align(btModeButton_,
                 LV_ALIGN_TOP_RIGHT,
                 -kScreenMargin,
                 buttonTop + ((kButtonHeight + kButtonGap) * 3));
    lv_obj_set_style_radius(btModeButton_, 20, 0);
    lv_obj_set_style_shadow_width(btModeButton_, 0, 0);
    lv_obj_add_event_cb(btModeButton_, &LvglUi::onBtModeButtonClicked, LV_EVENT_CLICKED, this);

    btModeButtonLabel_ = lv_label_create(btModeButton_);
    lv_label_set_text_static(btModeButtonLabel_, "BT Ready");
    lv_obj_center(btModeButtonLabel_);

    footerLabel_ = lv_label_create(debugPanel_);
    lv_label_set_text_static(footerLabel_, "UI\nactions\n0");
    lv_obj_set_style_text_color(footerLabel_, lv_color_hex(0x9BA7B4), 0);
    lv_obj_set_style_text_align(footerLabel_, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(footerLabel_, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(footerLabel_, kButtonWidth);
    lv_obj_align(footerLabel_, LV_ALIGN_TOP_RIGHT, -kScreenMargin, footerTop);

    setActiveView(View::Main);
    syncVolumeSliderFromState(lastState_);
    refreshBtModeButton();

    return true;
}

void LvglUi::setActiveView(const View view) {
    const View previousView = activeView_;
    activeView_ = view;

    if (view == View::Eq) {
        noteEqInteraction();
    }

    if (mainPanel_ != nullptr) {
        if (view == View::Main) {
            lv_obj_clear_flag(mainPanel_, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(mainPanel_, LV_OBJ_FLAG_HIDDEN);
        }
    }

    if (eqPanel_ != nullptr) {
        if (view == View::Eq) {
            lv_obj_clear_flag(eqPanel_, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(eqPanel_, LV_OBJ_FLAG_HIDDEN);
            setEqSaveConfirmVisible(false);
        }
    }

    if (settingsPanel_ != nullptr) {
        if (view == View::Settings) {
            lv_obj_clear_flag(settingsPanel_, LV_OBJ_FLAG_HIDDEN);
            if (settingsMenu_ != nullptr && settingsRootPage_ != nullptr) {
                lv_menu_clear_history(settingsMenu_);
                lv_menu_set_page(settingsMenu_, settingsRootPage_);
            }
            refreshSettingsDiagnosticsPage(lastState_);
        } else {
            lv_obj_add_flag(settingsPanel_, LV_OBJ_FLAG_HIDDEN);
        }
    }

    if (debugPanel_ != nullptr) {
        if (view == View::Debug) {
            lv_obj_clear_flag(debugPanel_, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(debugPanel_, LV_OBJ_FLAG_HIDDEN);
        }
    }

    if (initialized_ && commandBus_ != nullptr) {
        const bool eqWasActive = previousView == View::Eq;
        const bool eqIsActive = view == View::Eq;
        if (eqWasActive != eqIsActive) {
            Command command {};
            command.type = CommandType::SetUiEqScreenActive;
            command.enabled = eqIsActive;
            postCommand(command);
        }
    }
}

void LvglUi::syncVolumeSliderFromState(const AppState& state) {
    if (mainVolumeSlider_ == nullptr || volumePreviewActive_) {
        return;
    }

    const int sliderValue = volumeDbToSliderValue(state.volumeDb);
    if (lv_slider_get_value(mainVolumeSlider_) != sliderValue) {
        lv_slider_set_value(mainVolumeSlider_, sliderValue, LV_ANIM_OFF);
    }
}

void LvglUi::syncEqSlidersFromState(const AppState& state) {
    for (std::size_t index = 0; index < eqBandSliders_.size(); ++index) {
        if (eqBandSliders_[index] == nullptr) {
            continue;
        }

        const float gainDb = eqBandPreviewActive_[index] ? eqPreviewGainDb_[index] : state.eqBandGainDb[index];
        if (!eqBandPreviewActive_[index]) {
            const int sliderValue = eqGainDbToSliderValue(gainDb);
            if (lv_slider_get_value(eqBandSliders_[index]) != sliderValue) {
                lv_slider_set_value(eqBandSliders_[index], sliderValue, LV_ANIM_OFF);
            }
        }
        applyEqSliderVisual(index, eqVisualGainDb_[index]);
    }
}

void LvglUi::syncEqPresetDropdown(const AppState& state) {
    if (eqPresetDropdown_ == nullptr) {
        return;
    }

    bool anyPreviewActive = false;
    for (const bool previewActive : eqBandPreviewActive_) {
        if (previewActive) {
            anyPreviewActive = true;
            break;
        }
    }
    if (anyPreviewActive) {
        return;
    }

    const uint16_t presetIndex =
        matchingEqPresetIndex(state.eqBandGainDb, state.settings.customEqBandGainDb, state.settings.customEqPresetSaved);
    if (lv_dropdown_get_selected(eqPresetDropdown_) == presetIndex) {
        return;
    }

    eqPresetDropdownSyncing_ = true;
    lv_dropdown_set_selected(eqPresetDropdown_, presetIndex);
    eqPresetDropdownSyncing_ = false;
}

void LvglUi::setEqSaveConfirmVisible(const bool visible) {
    if (eqSaveConfirmOverlay_ == nullptr) {
        return;
    }

    if (visible) {
        lv_obj_clear_flag(eqSaveConfirmOverlay_, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(eqSaveConfirmOverlay_, LV_OBJ_FLAG_HIDDEN);
    }
}

void LvglUi::updateEqSaveButtonVisibility(const AppState& state) {
    if (eqSaveButton_ == nullptr) {
        return;
    }

    if (eqCustomPresetDirty(state)) {
        lv_obj_clear_flag(eqSaveButton_, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(eqSaveButton_, LV_OBJ_FLAG_HIDDEN);
    }
}

bool LvglUi::eqCustomPresetDirty(const AppState& state) const {
    const auto currentGainsDb = currentEqGainsForUi();

    if (state.settings.customEqPresetSaved && eqBandGainsEqual(currentGainsDb, state.settings.customEqBandGainDb)) {
        return false;
    }

    for (const EqPreset& preset : kEqPresets) {
        if (eqBandGainsEqual(currentGainsDb, preset.gainsDb)) {
            return false;
        }
    }

    return true;
}

void LvglUi::noteEqInteraction() {
    lastEqInteractionMs_ = static_cast<uint32_t>(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

void LvglUi::updateEqNavigationCueAnimation() {
    if (eqBackArrowLabel_ == nullptr || activeView_ != View::Eq) {
        return;
    }

    const uint32_t nowMs = static_cast<uint32_t>(xTaskGetTickCount() * portTICK_PERIOD_MS);
    if (lastEqNavigationCueUpdateMs_ != 0 &&
        (nowMs - lastEqNavigationCueUpdateMs_) < kEqNavigationPulseUpdateIntervalMs) {
        return;
    }

    const uint8_t mix = navigationPulseMix(nowMs);
    if (lastEqNavigationCueUpdateMs_ != 0 && mix == lastEqNavigationCueMix_) {
        return;
    }

    const lv_color_t arrowColor = lv_color_mix(lv_color_hex(0x8EC6FF), lv_color_hex(0x1E5CFF), mix);
    lv_obj_set_style_text_color(eqBackArrowLabel_, arrowColor, 0);
    lv_obj_set_style_text_opa(eqBackArrowLabel_, mix, 0);
    lastEqNavigationCueMix_ = mix;
    lastEqNavigationCueUpdateMs_ = nowMs;
}

void LvglUi::navigateBackFromActiveView(const char* const actionName) {
    if (activeView_ == View::Eq) {
        setEqSaveConfirmVisible(false);
        setActiveView(View::Main);
        recordUiAction(actionName == nullptr ? "Back" : actionName);
        return;
    }

    if (activeView_ == View::Settings) {
        setActiveView(View::Main);
        recordUiAction(actionName == nullptr ? "Back" : actionName);
    }
}

void LvglUi::applyEqPresetGains(const std::array<float, config::kEqBandCount>& gainsDb, const char* const actionName) {
    eqBandPreviewActive_.fill(false);
    eqPreviewGainDb_ = gainsDb;
    eqVisualGainDb_ = gainsDb;
    lastEqBandCommandDb_ = gainsDb;
    syncEqSlidersFromState(lastState_);
    refreshEqLabels(lastState_);

    Command command {};
    command.type = CommandType::SetEqBandGains;
    command.eqBandGainsDb = gainsDb;
    postCommand(command);
    recordUiAction(actionName);
}

std::array<float, config::kEqBandCount> LvglUi::currentEqGainsForUi() const {
    std::array<float, config::kEqBandCount> gainsDb = lastState_.eqBandGainDb;
    for (std::size_t index = 0; index < gainsDb.size(); ++index) {
        if (eqBandPreviewActive_[index]) {
            gainsDb[index] = eqPreviewGainDb_[index];
        }
    }
    return gainsDb;
}

void LvglUi::refreshMainVolumeLabel() {
    if (mainVolumeLabel_ == nullptr) {
        return;
    }

    char text[64] = {};
    std::snprintf(
        text, sizeof(text), "%.1f dB%s", static_cast<double>(volumePreviewDb_), lastState_.audioClipWarning ? " CLIP" : "");
    setLabelTextIfChanged(mainVolumeLabel_, text);
}

void LvglUi::refreshMainVolumeVisual() {
    if (mainVolumeSlider_ == nullptr) {
        return;
    }

    const bool aboveZeroDb = volumePreviewDb_ > 0.0f;
    const lv_color_t leadColor = aboveZeroDb ? lv_color_hex(0xE24739) : mainVolumeColorForDb(volumePreviewDb_);
    const lv_color_t trailColor = aboveZeroDb ? lv_color_hex(0xE24739) : mainVolumeTrailColorForDb(volumePreviewDb_);
    lv_obj_set_style_bg_color(mainVolumeSlider_, trailColor, LV_PART_INDICATOR);
    lv_obj_set_style_bg_grad_color(mainVolumeSlider_, leadColor, LV_PART_INDICATOR);
    lv_obj_set_style_bg_grad_dir(mainVolumeSlider_, LV_GRAD_DIR_HOR, LV_PART_INDICATOR);
}

void LvglUi::refreshMainSourceSwitch(const AppState& state) {
    if (mainSourceSwitch_ == nullptr || mainSourceBtLabel_ == nullptr || mainSourceLineLabel_ == nullptr) {
        return;
    }

    const bool lineSelected = normalizeSelectableAudioSource(state.selectedSource) == AudioSource::LineIn1;
    if (lineSelected) {
        lv_obj_add_state(mainSourceSwitch_, LV_STATE_CHECKED);
    } else {
        lv_obj_remove_state(mainSourceSwitch_, LV_STATE_CHECKED);
    }

    lv_obj_set_style_text_color(
        mainSourceBtLabel_, lineSelected ? lv_color_hex(0x6B7784) : lv_color_hex(0x8FD4FF), 0);
    lv_obj_set_style_text_color(
        mainSourceLineLabel_, lineSelected ? lv_color_hex(0xF0D29E) : lv_color_hex(0x6B7784), 0);
}

void LvglUi::refreshSettingsDiagnosticsPage(const AppState& state) {
    if (settingsDiagnosticsPrimaryLabel_ == nullptr || settingsDiagnosticsSecondaryLabel_ == nullptr) {
        return;
    }

    char metadataText[96] = {};
    char primaryText[512] = {};
    char secondaryText[320] = {};
    char faultText[32] = {};

    const auto& sensors = state.temperatures.sensors;
    char sensor0[12] = "--";
    char sensor1[12] = "--";
    char sensor2[12] = "--";
    if (sensors[0].valid) {
        std::snprintf(sensor0, sizeof(sensor0), "%.1f", static_cast<double>(sensors[0].celsius));
    }
    if (sensors[1].valid) {
        std::snprintf(sensor1, sizeof(sensor1), "%.1f", static_cast<double>(sensors[1].celsius));
    }
    if (sensors[2].valid) {
        std::snprintf(sensor2, sizeof(sensor2), "%.1f", static_cast<double>(sensors[2].celsius));
    }

    if (state.bluetooth.artist[0] != '\0' || state.bluetooth.title[0] != '\0') {
        std::snprintf(metadataText,
                      sizeof(metadataText),
                      "%.36s%s%.36s",
                      metadataTextOrDefault(state.bluetooth.artist.data()),
                      (state.bluetooth.artist[0] != '\0' && state.bluetooth.title[0] != '\0') ? " - " : "",
                      metadataTextOrDefault(state.bluetooth.title.data()));
    } else {
        std::snprintf(metadataText, sizeof(metadataText), "--");
    }

    if (!state.faults.any()) {
        std::snprintf(faultText, sizeof(faultText), "%s", "none");
    } else if (state.faults.has(FaultFlag::Overtemperature)) {
        std::snprintf(faultText, sizeof(faultText), "%s", toString(FaultFlag::Overtemperature));
    } else if (state.faults.has(FaultFlag::SensorFault)) {
        std::snprintf(faultText, sizeof(faultText), "%s", toString(FaultFlag::SensorFault));
    } else if (state.faults.has(FaultFlag::BluetoothLink)) {
        std::snprintf(faultText, sizeof(faultText), "%s", toString(FaultFlag::BluetoothLink));
    } else {
        std::snprintf(faultText, sizeof(faultText), "%s", "active");
    }

    std::snprintf(primaryText,
                  sizeof(primaryText),
                  "Runtime: pwr=%s  mute=%s  src=%s\n"
                  "Volume: %.1f dB  EQ=%s  clip=%s\n"
                  "Audio: %s  sig=%s  peak=%u%%  tone=%s\n"
                  "Temps: %s / %s / %s C  fan=%s\n"
                  "Bluetooth: %s  st=%s  req=%s\n"
                  "Playback: %s  sr=%u Hz\n"
                  "Metadata: %s",
                  toString(state.powerState),
                  toString(state.mute.state),
                  toString(state.selectedSource),
                  static_cast<double>(state.volumeDb),
                  state.eqEnabled ? "on" : "off",
                  state.audioClipWarning ? "yes" : "no",
                  state.audioReady ? "ready" : "idle",
                  state.audioSignalPresent ? "yes" : "no",
                  static_cast<unsigned>((state.audioInputPeakPermille + 5U) / 10U),
                  state.audioTestToneActive ? "on" : "off",
                  sensor0,
                  sensor1,
                  sensor2,
                  toString(state.fanState),
                  bluetoothLinkText(state),
                  bt_protocol::toString(state.bluetooth.reportedState),
                  bt_protocol::toString(state.bluetooth.requestedMode),
                  bt_protocol::toString(state.bluetooth.playbackState),
                  static_cast<unsigned>(state.bluetooth.sampleRateHz),
                  metadataText);
    setLabelTextIfChanged(settingsDiagnosticsPrimaryLabel_, primaryText);

    std::snprintf(secondaryText,
                  sizeof(secondaryText),
                  "Fault: %s\n"
                  "Relays: A%d  M%d  I%d  B%d  F%d\n"
                  "EQ gains: %.1f / %.1f / %.1f / %.1f / %.1f / %.1f / %.1f\n"
                  "Panel: sw=%s  led=%s  lights=%s  touch=%s",
                  faultText,
                  state.relay.ampEnabled ? 1 : 0,
                  state.relay.speakerMuted ? 1 : 0,
                  state.relay.inrushEnabled ? 1 : 0,
                  state.relay.btPowerEnabled ? 1 : 0,
                  state.relay.fanEnabled ? 1 : 0,
                  static_cast<double>(state.eqBandGainDb[0]),
                  static_cast<double>(state.eqBandGainDb[1]),
                  static_cast<double>(state.eqBandGainDb[2]),
                  static_cast<double>(state.eqBandGainDb[3]),
                  static_cast<double>(state.eqBandGainDb[4]),
                  static_cast<double>(state.eqBandGainDb[5]),
                  static_cast<double>(state.eqBandGainDb[6]),
                  !state.frontPanel.powerButtonAvailable
                      ? "na"
                      : (state.frontPanel.powerButtonPressed ? "prs" : "idle"),
                  toString(state.frontPanel.powerLedMode),
                  state.settings.lightsEnabled ? "on" : "off",
                  (touch_ != nullptr && touch_->initialized()) ? "ready" : "na");
    setLabelTextIfChanged(settingsDiagnosticsSecondaryLabel_, secondaryText);
}

void LvglUi::refreshEqLabels(const AppState& state) {
    if (eqToggleSwitch_ == nullptr) {
        return;
    }

    if (state.eqEnabled) {
        lv_obj_add_state(eqToggleSwitch_, LV_STATE_CHECKED);
    } else {
        lv_obj_remove_state(eqToggleSwitch_, LV_STATE_CHECKED);
    }

    for (std::size_t index = 0; index < eqBandSliders_.size(); ++index) {
        const float gainDb = eqVisualGainDb_[index];
        applyEqSliderVisual(index, gainDb);

        if (index < eqBandTitleButtons_.size() && eqBandTitleButtons_[index] != nullptr) {
            const bool selected = index == selectedEqBandIndex_;
            lv_obj_set_style_bg_color(eqBandTitleButtons_[index],
                                      selected ? eqSliderColorForGainDb(gainDb) : lv_color_hex(0x1A2530),
                                      0);
            lv_obj_set_style_bg_opa(eqBandTitleButtons_[index], LV_OPA_COVER, 0);
            lv_obj_set_style_border_width(eqBandTitleButtons_[index], selected ? 2 : 1, 0);
            lv_obj_set_style_border_color(eqBandTitleButtons_[index],
                                          selected ? lv_color_hex(0xE8EEF5) : lv_color_hex(0x2D3A46),
                                          0);
        }
        if (index < eqBandTitleLabels_.size() && eqBandTitleLabels_[index] != nullptr) {
            lv_obj_set_style_text_color(eqBandTitleLabels_[index],
                                        index == selectedEqBandIndex_ ? lv_color_hex(0xF7FAFD)
                                                                      : lv_color_hex(0xB7C4D1),
                                        0);
        }
    }

    updateEqSaveButtonVisibility(state);
}

void LvglUi::applyEqSliderVisual(const std::size_t bandIndex, const float gainDb) {
    if (bandIndex >= eqBandSliders_.size() || eqBandSliders_[bandIndex] == nullptr) {
        return;
    }

    const lv_color_t accentColor = eqSliderColorForGainDb(gainDb);
    lv_obj_set_style_bg_color(eqBandSliders_[bandIndex], accentColor, LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(eqBandSliders_[bandIndex], LV_OPA_COVER, LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(eqBandSliders_[bandIndex], accentColor, LV_PART_KNOB);
    lv_obj_set_style_border_width(eqBandSliders_[bandIndex], bandIndex == selectedEqBandIndex_ ? 2 : 0, LV_PART_MAIN);
    lv_obj_set_style_border_color(eqBandSliders_[bandIndex], lv_color_hex(0xE8EEF5), LV_PART_MAIN);
}

void LvglUi::refreshBtModeButton() {
    if (btModeButton_ == nullptr || btModeButtonLabel_ == nullptr) {
        return;
    }

    const bt_protocol::BtMode nextMode = nextBtMode(lastState_.bluetooth.requestedMode);
    char text[32] = {};
    std::snprintf(text, sizeof(text), "BT %s", bt_protocol::toString(nextMode));
    setLabelTextIfChanged(btModeButtonLabel_, text);
}

int LvglUi::volumeDbToSliderValue(const float volumeDb) const {
    const float clampedVolume = std::clamp(volumeDb, config::kVolumeMinDb, config::kVolumeMaxDb);
    return static_cast<int>(std::lround((clampedVolume - config::kVolumeMinDb) / kMainNudgeStepDb));
}

float LvglUi::sliderValueToVolumeDb(const int sliderValue) const {
    const int clampedValue = std::clamp(sliderValue, 0, kMainVolumeSliderMax);
    return config::kVolumeMinDb + (static_cast<float>(clampedValue) * kMainNudgeStepDb);
}

int LvglUi::eqGainDbToSliderValue(const float gainDb) const {
    const float clampedGainDb = std::clamp(gainDb, config::kEqBandMinDb, config::kEqBandMaxDb);
    return static_cast<int>(std::lround(clampedGainDb * 10.0f));
}

float LvglUi::sliderValueToEqGainDb(const int sliderValue) const {
    const int clampedValue = std::clamp(sliderValue, kEqSliderMin, kEqSliderMax);
    return static_cast<float>(clampedValue) / 10.0f;
}

void LvglUi::updateStateLabels(const AppState& state) {
    if (powerLabel_ == nullptr || sourceLabel_ == nullptr || audioLabel_ == nullptr || volumeLabel_ == nullptr ||
        temperatureLabel_ == nullptr || btLabel_ == nullptr || faultLabel_ == nullptr || relayLabel_ == nullptr ||
        frontPanelLabel_ == nullptr || touchLabel_ == nullptr || toneButton_ == nullptr || toneButtonLabel_ == nullptr ||
        mainVolumeLabel_ == nullptr || mainVolumeSlider_ == nullptr || mainMuteButton_ == nullptr ||
        mainMuteButtonLabel_ == nullptr || mainEqButton_ == nullptr || mainSourceSwitch_ == nullptr ||
        mainSourceBtLabel_ == nullptr || mainSourceLineLabel_ == nullptr || mainMetadataLabel_ == nullptr ||
        eqPanel_ == nullptr || eqToggleSwitch_ == nullptr || eqSaveButton_ == nullptr || eqBackArrowLabel_ == nullptr ||
        btModeButton_ == nullptr || btModeButtonLabel_ == nullptr) {
        return;
    }

    char text[96] = {};

    if (!volumePreviewActive_) {
        volumePreviewDb_ = sliderValueToVolumeDb(volumeDbToSliderValue(state.volumeDb));
    }
    refreshMainVolumeLabel();
    refreshMainVolumeVisual();
    lv_obj_set_style_text_color(mainVolumeLabel_,
                                state.audioClipWarning ? lv_color_hex(0xF66E5B) : lv_color_hex(0xEAF1F8),
                                0);

    const bool manualMuted = state.mute.state == MuteState::Muted;
    setLabelTextIfChanged(mainMuteButtonLabel_, manualMuted ? "Unmute" : "Mute");
    styleFlatControlButton(mainMuteButton_,
                           manualMuted ? lv_color_hex(0xA63B2E) : lv_color_hex(0x1A2530),
                           manualMuted ? lv_color_hex(0xD86758) : lv_color_hex(0x314252),
                           18);
    styleFlatControlButton(mainEqButton_,
                           state.eqEnabled ? lv_color_hex(0x29503A) : lv_color_hex(0x1A2530),
                           state.eqEnabled ? lv_color_hex(0x6BC766) : lv_color_hex(0x314252),
                           18);
    refreshMainSourceSwitch(state);

    const bool showMetadata = state.selectedSource == AudioSource::Bluetooth;
    if (showMetadata) {
        const bool hasArtist = state.bluetooth.artist[0] != '\0';
        const bool hasTitle = state.bluetooth.title[0] != '\0';
        if (hasArtist && hasTitle) {
            std::snprintf(text,
                          sizeof(text),
                          "%s - %s",
                          metadataTextOrDefault(state.bluetooth.artist.data()),
                          metadataTextOrDefault(state.bluetooth.title.data()));
        } else if (hasArtist) {
            std::snprintf(text, sizeof(text), "%s", metadataTextOrDefault(state.bluetooth.artist.data()));
        } else if (hasTitle) {
            std::snprintf(text, sizeof(text), "%s", metadataTextOrDefault(state.bluetooth.title.data()));
        } else {
            std::snprintf(text, sizeof(text), "--");
        }
        setLabelTextIfChanged(mainMetadataLabel_, text);
        if (mainMetadataClip_ != nullptr) {
            lv_obj_clear_flag(mainMetadataClip_, LV_OBJ_FLAG_HIDDEN);
        }
    } else {
        setLabelTextIfChanged(mainMetadataLabel_, "");
        if (mainMetadataClip_ != nullptr) {
            lv_obj_add_flag(mainMetadataClip_, LV_OBJ_FLAG_HIDDEN);
        }
    }

    std::snprintf(text, sizeof(text), "Pwr: %s  Mute: %s", toString(state.powerState), toString(state.mute.state));
    setLabelTextIfChanged(powerLabel_, text);

    std::snprintf(text, sizeof(text), "Src: %s", toString(state.selectedSource));
    setLabelTextIfChanged(sourceLabel_, text);

    std::snprintf(text,
                  sizeof(text),
                  "Aud: %s Sig:%s Pk:%u%%",
                  state.audioReady ? "ready" : "idle",
                  state.audioSignalPresent ? "yes" : "no",
                  static_cast<unsigned>((state.audioInputPeakPermille + 5U) / 10U));
    setLabelTextIfChanged(audioLabel_, text);

    std::snprintf(text,
                  sizeof(text),
                  "Vol: %.1f dB%s",
                  static_cast<double>(state.volumeDb),
                  state.audioClipWarning ? " CLIP" : "");
    setLabelTextIfChanged(volumeLabel_, text);

    const auto& sensors = state.temperatures.sensors;
    char sensor0[12] = "--";
    char sensor1[12] = "--";
    char sensor2[12] = "--";
    if (sensors[0].valid) {
        std::snprintf(sensor0, sizeof(sensor0), "%.1f", static_cast<double>(sensors[0].celsius));
    }
    if (sensors[1].valid) {
        std::snprintf(sensor1, sizeof(sensor1), "%.1f", static_cast<double>(sensors[1].celsius));
    }
    if (sensors[2].valid) {
        std::snprintf(sensor2, sizeof(sensor2), "%.1f", static_cast<double>(sensors[2].celsius));
    }
    std::snprintf(text, sizeof(text), "Temps: %s / %s / %s C", sensor0, sensor1, sensor2);
    setLabelTextIfChanged(temperatureLabel_, text);

    std::snprintf(text,
                  sizeof(text),
                  "BT: %s st:%s rq:%s pb:%s sr:%u",
                  bluetoothLinkText(state),
                  bt_protocol::toString(state.bluetooth.reportedState),
                  bt_protocol::toString(state.bluetooth.requestedMode),
                  bt_protocol::toString(state.bluetooth.playbackState),
                  static_cast<unsigned>(state.bluetooth.sampleRateHz));
    setLabelTextIfChanged(btLabel_, text);

    if (!state.faults.any()) {
        std::snprintf(text, sizeof(text), "Fault: none");
    } else if (state.faults.has(FaultFlag::Overtemperature)) {
        std::snprintf(text, sizeof(text), "Fault: %s", toString(FaultFlag::Overtemperature));
    } else if (state.faults.has(FaultFlag::SensorFault)) {
        std::snprintf(text, sizeof(text), "Fault: %s", toString(FaultFlag::SensorFault));
    } else if (state.faults.has(FaultFlag::BluetoothLink)) {
        std::snprintf(text, sizeof(text), "Fault: %s", toString(FaultFlag::BluetoothLink));
    } else {
        std::snprintf(text, sizeof(text), "Fault: active");
    }
    setLabelTextIfChanged(faultLabel_, text);

    std::snprintf(text,
                  sizeof(text),
                  "Relays: A%d M%d I%d B%d F%d",
                  state.relay.ampEnabled ? 1 : 0,
                  state.relay.speakerMuted ? 1 : 0,
                  state.relay.inrushEnabled ? 1 : 0,
                  state.relay.btPowerEnabled ? 1 : 0,
                  state.relay.fanEnabled ? 1 : 0);
    setLabelTextIfChanged(relayLabel_, text);

    std::snprintf(text,
                  sizeof(text),
                  "Sw:%s Led:%s",
                  !state.frontPanel.powerButtonAvailable
                      ? "na"
                      : (state.frontPanel.powerButtonPressed ? "prs" : "idle"),
                  toString(state.frontPanel.powerLedMode));
    setLabelTextIfChanged(frontPanelLabel_, text);

    const bool toneAvailable =
        state.powerState == PowerState::Run && state.selectedSource == AudioSource::LineIn1 && !state.faults.any() &&
        state.mute.state == MuteState::Unmuted;
    const bool toneShouldBeDisabled = !toneAvailable || state.audioTestToneActive;
    const bool toneIsDisabled = lv_obj_has_state(toneButton_, LV_STATE_DISABLED);
    if (toneShouldBeDisabled && !toneIsDisabled) {
        lv_obj_add_state(toneButton_, LV_STATE_DISABLED);
    } else if (!toneShouldBeDisabled && toneIsDisabled) {
        lv_obj_clear_state(toneButton_, LV_STATE_DISABLED);
    }

    lv_obj_set_style_bg_color(
        toneButton_, state.audioTestToneActive ? lv_color_hex(0xD96C06) : lv_color_hex(0x3AA7D8), 0);
    lv_obj_set_style_bg_opa(toneButton_, LV_OPA_COVER, 0);
    setLabelTextIfChanged(toneButtonLabel_, state.audioTestToneActive ? "Tone..." : "Tone 1s");

    const bool btModeAvailable =
        state.powerState == PowerState::Run && state.selectedSource == AudioSource::Bluetooth && state.relay.btPowerEnabled &&
        !state.faults.any();
    const bool btModeDisabled = lv_obj_has_state(btModeButton_, LV_STATE_DISABLED);
    if (btModeAvailable && btModeDisabled) {
        lv_obj_clear_state(btModeButton_, LV_STATE_DISABLED);
    } else if (!btModeAvailable && !btModeDisabled) {
        lv_obj_add_state(btModeButton_, LV_STATE_DISABLED);
    }
    lv_obj_set_style_bg_color(btModeButton_, btModeAvailable ? lv_color_hex(0x4E8F45) : lv_color_hex(0x55606A), 0);
    lv_obj_set_style_bg_opa(btModeButton_, LV_OPA_COVER, 0);
    refreshBtModeButton();
    refreshEqLabels(state);
    if (activeView_ == View::Settings) {
        refreshSettingsDiagnosticsPage(state);
    }
}

void LvglUi::postCommand(const Command& command) {
    if (commandBus_ == nullptr) {
        return;
    }

    if (!commandBus_->post(command, 1)) {
        ESP_LOGW(TAG, "Dropping UI command type %u because the command queue is full",
                 static_cast<unsigned>(command.type));
    }
}

void LvglUi::recordUiAction(const char* actionName) {
    if (footerLabel_ == nullptr) {
        return;
    }

    uiActionCount_ += 1;

    char text[64] = {};
    std::snprintf(text,
                  sizeof(text),
                  "UI\nactions\n%u\n%s",
                  static_cast<unsigned>(uiActionCount_),
                  actionName == nullptr ? "tap" : actionName);
    lv_label_set_text(footerLabel_, text);
}

AudioSource LvglUi::nextSelectableSource(const AudioSource source) const {
    switch (normalizeSelectableAudioSource(source)) {
        case AudioSource::Bluetooth:
            return AudioSource::LineIn1;
        case AudioSource::LineIn1:
        case AudioSource::None:
        case AudioSource::LineIn2:
        case AudioSource::LineIn3:
        default:
            return AudioSource::Bluetooth;
    }
}

bt_protocol::BtMode LvglUi::nextBtMode(const bt_protocol::BtMode mode) const {
    switch (mode) {
        case bt_protocol::BtMode::Idle:
            return bt_protocol::BtMode::Ready;
        case bt_protocol::BtMode::Ready:
            return bt_protocol::BtMode::Pairing;
        case bt_protocol::BtMode::Pairing:
        default:
            return bt_protocol::BtMode::Idle;
    }
}

void LvglUi::updateTouchStatusLabel() {
    if (touchLabel_ == nullptr) {
        return;
    }

    char text[64] = {};
    if (touch_ == nullptr) {
        std::snprintf(text, sizeof(text), "Touch: unavailable");
    } else if (touchPressed_) {
        std::snprintf(text,
                      sizeof(text),
                      "Touch: x=%u y=%u",
                      static_cast<unsigned>(lastTouchX_),
                      static_cast<unsigned>(lastTouchY_));
    } else {
        std::snprintf(text, sizeof(text), "Touch: ready");
    }

    setLabelTextIfChanged(touchLabel_, text);
}

void LvglUi::applyVolumeDelta(const float deltaDb, const char* const actionName) {
    const float currentVolumeDb = volumePreviewActive_ ? volumePreviewDb_ : lastState_.volumeDb;
    const float nextVolumeDb =
        std::clamp(currentVolumeDb + deltaDb, config::kVolumeMinDb, config::kVolumeMaxDb);
    if (floatEquals(nextVolumeDb, currentVolumeDb)) {
        return;
    }

    volumePreviewActive_ = true;
    volumePreviewDb_ = nextVolumeDb;
    if (mainVolumeSlider_ != nullptr) {
        lv_slider_set_value(mainVolumeSlider_, volumeDbToSliderValue(nextVolumeDb), LV_ANIM_OFF);
    }
    refreshMainVolumeLabel();
    refreshMainVolumeVisual();

    Command command {};
    command.type = CommandType::SetVolume;
    command.volumeDb = nextVolumeDb;
    postCommand(command);
    lastVolumeCommandDb_ = nextVolumeDb;
    lastVolumeCommandMs_ = esp_log_timestamp();
    recordUiAction(actionName == nullptr ? "Volume" : actionName);
}
