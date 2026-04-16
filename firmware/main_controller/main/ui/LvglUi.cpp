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
#include "touch/Ft6206Touch.h"

namespace {

constexpr const char* TAG = "LvglUi";

constexpr std::size_t kDrawBufferLines = 20;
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
constexpr int kMainSliderHeight = 12;
constexpr int kMainSliderInset = 4;
constexpr uint32_t kLiveVolumeUpdateIntervalMs = 40;

bool floatEquals(const float left, const float right) {
    return left == right || (std::isnan(left) && std::isnan(right));
}

bool temperatureReadingEquals(const TemperatureReading& left, const TemperatureReading& right) {
    return left.valid == right.valid && floatEquals(left.celsius, right.celsius);
}

const char* bluetoothLinkText(const AppState& state) {
    if (!state.relay.btPowerEnabled) {
        return "off";
    }
    return state.bluetooth.linkOnline ? "up" : "down";
}

bool bluetoothPlaybackControlsAvailable(const AppState& state) {
    return state.powerState == PowerState::Run && state.selectedSource == AudioSource::Bluetooth &&
           state.relay.btPowerEnabled && state.bluetooth.linkOnline &&
           bt_protocol::isConnectedState(state.bluetooth.reportedState);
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

const char* playPauseLabelFor(const AppState& state) {
    return playPauseCommandFor(state) == bt_protocol::BtMediaCommand::Pause ? "Pause" : "Play";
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
    activeView_ = View::Main;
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

    if (displayedStateEquals(lastState_, state)) {
        lastState_ = state;
        return;
    }

    lastState_ = state;
    updateStateLabels(lastState_);
}

void LvglUi::process() {
    if (!initialized_) {
        return;
    }

    lv_timer_handler();
    updateTouchStatusLabel();
}

void LvglUi::flushDisplay(lv_display_t* display, const lv_area_t* area, uint8_t* pixelMap) {
    auto* self = static_cast<LvglUi*>(lv_display_get_user_data(display));
    if (self == nullptr || self->display_ == nullptr) {
        lv_display_flush_ready(display);
        return;
    }

    const uint32_t pixelCount = static_cast<uint32_t>(area->x2 - area->x1 + 1) *
                                static_cast<uint32_t>(area->y2 - area->y1 + 1);

    // The ILI9341 SPI transfer expects big-endian RGB565 data.
    lv_draw_sw_rgb565_swap(pixelMap, pixelCount);

    if (!self->display_->drawBitmap(area->x1, area->y1, area->x2 + 1, area->y2 + 1, pixelMap)) {
        lv_display_flush_ready(display);
        return;
    }

    lv_display_flush_ready(display);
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
    lv_display_set_color_format(lvDisplay_, LV_COLOR_FORMAT_RGB565);
    lv_display_set_user_data(lvDisplay_, this);
    lv_display_set_flush_cb(lvDisplay_, &LvglUi::flushDisplay);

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
    const int cardWidth = screenWidth - (kScreenMargin * 2);
    const int cardHeight = screenHeight - kCardTop - kScreenMargin;
    const int statusLabelWidth = cardWidth - (kCardPadding * 2);
    const int mainButtonWidth = (statusLabelWidth - (kMainButtonGap * 2)) / 3;
    const int mainButtonRowTop = 80;
    const int mainTransportRowTop = 118;
    const int mainVolumeLabelTop = 156;
    const int mainVolumeSliderTop = 176;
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

    lv_obj_t* title = lv_label_create(mainPanel_);
    lv_label_set_text_static(title, "HIFI Controller");
    lv_obj_set_style_text_font(title, LV_FONT_DEFAULT, 0);
    lv_obj_align(title, LV_ALIGN_TOP_LEFT, kScreenMargin, kHeaderTop);

    lv_obj_t* subtitle = lv_label_create(mainPanel_);
    lv_label_set_text_static(subtitle, "Main controls");
    lv_obj_set_style_text_color(subtitle, lv_color_hex(0x9BA7B4), 0);
    lv_obj_align_to(subtitle, title, LV_ALIGN_OUT_RIGHT_MID, kHeaderGap, 0);

    lv_obj_t* mainCard = lv_obj_create(mainPanel_);
    lv_obj_set_size(mainCard, cardWidth, cardHeight);
    lv_obj_align(mainCard, LV_ALIGN_TOP_LEFT, kScreenMargin, kCardTop);
    lv_obj_set_style_radius(mainCard, 18, 0);
    lv_obj_set_style_border_width(mainCard, 1, 0);
    lv_obj_set_style_border_color(mainCard, lv_color_hex(0x27313B), 0);
    lv_obj_set_style_bg_color(mainCard, lv_color_hex(0x141D26), 0);
    lv_obj_set_style_bg_opa(mainCard, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(mainCard, kCardPadding, 0);
    lv_obj_set_scrollbar_mode(mainCard, LV_SCROLLBAR_MODE_OFF);
    lv_obj_clear_flag(mainCard, LV_OBJ_FLAG_SCROLLABLE);

    mainStatusLabel_ = lv_label_create(mainCard);
    lv_obj_set_width(mainStatusLabel_, statusLabelWidth);
    lv_obj_align(mainStatusLabel_, LV_ALIGN_TOP_LEFT, 0, 0);

    mainAudioLabel_ = lv_label_create(mainCard);
    lv_obj_set_width(mainAudioLabel_, statusLabelWidth);
    lv_obj_align(mainAudioLabel_, LV_ALIGN_TOP_LEFT, 0, kMainStatusLineSpacing);
    lv_label_set_long_mode(mainAudioLabel_, LV_LABEL_LONG_DOT);

    mainBtLabel_ = lv_label_create(mainCard);
    lv_obj_set_width(mainBtLabel_, statusLabelWidth);
    lv_obj_align(mainBtLabel_, LV_ALIGN_TOP_LEFT, 0, kMainStatusLineSpacing * 2);
    lv_label_set_long_mode(mainBtLabel_, LV_LABEL_LONG_DOT);

    mainArtistLabel_ = lv_label_create(mainCard);
    lv_obj_set_width(mainArtistLabel_, statusLabelWidth);
    lv_obj_align(mainArtistLabel_, LV_ALIGN_TOP_LEFT, 0, kMainStatusLineSpacing * 3);
    lv_label_set_long_mode(mainArtistLabel_, LV_LABEL_LONG_DOT);

    lv_obj_t* sourceButton = lv_button_create(mainCard);
    lv_obj_set_size(sourceButton, mainButtonWidth, kMainButtonHeight);
    lv_obj_align(sourceButton, LV_ALIGN_TOP_LEFT, 0, mainButtonRowTop);
    lv_obj_set_style_radius(sourceButton, 20, 0);
    lv_obj_set_style_shadow_width(sourceButton, 0, 0);
    lv_obj_add_event_cb(sourceButton, &LvglUi::onSourceButtonClicked, LV_EVENT_CLICKED, this);

    lv_obj_t* sourceButtonLabel = lv_label_create(sourceButton);
    lv_label_set_text_static(sourceButtonLabel, "Source");
    lv_obj_center(sourceButtonLabel);

    mainMuteButton_ = lv_button_create(mainCard);
    lv_obj_set_size(mainMuteButton_, mainButtonWidth, kMainButtonHeight);
    lv_obj_align(mainMuteButton_, LV_ALIGN_TOP_LEFT, mainButtonWidth + kMainButtonGap, mainButtonRowTop);
    lv_obj_set_style_radius(mainMuteButton_, 20, 0);
    lv_obj_set_style_shadow_width(mainMuteButton_, 0, 0);
    lv_obj_add_event_cb(mainMuteButton_, &LvglUi::onMuteButtonClicked, LV_EVENT_CLICKED, this);

    mainMuteButtonLabel_ = lv_label_create(mainMuteButton_);
    lv_label_set_text_static(mainMuteButtonLabel_, "Mute");
    lv_obj_center(mainMuteButtonLabel_);

    lv_obj_t* debugButton = lv_button_create(mainCard);
    lv_obj_set_size(debugButton, mainButtonWidth, kMainButtonHeight);
    lv_obj_align(debugButton, LV_ALIGN_TOP_LEFT, (mainButtonWidth + kMainButtonGap) * 2, mainButtonRowTop);
    lv_obj_set_style_radius(debugButton, 20, 0);
    lv_obj_set_style_shadow_width(debugButton, 0, 0);
    lv_obj_add_event_cb(debugButton, &LvglUi::onDebugButtonClicked, LV_EVENT_CLICKED, this);

    lv_obj_t* debugButtonLabel = lv_label_create(debugButton);
    lv_label_set_text_static(debugButtonLabel, "Debug");
    lv_obj_center(debugButtonLabel);

    mainBtPrevButton_ = lv_button_create(mainCard);
    lv_obj_set_size(mainBtPrevButton_, mainButtonWidth, kMainButtonHeight);
    lv_obj_align(mainBtPrevButton_, LV_ALIGN_TOP_LEFT, 0, mainTransportRowTop);
    lv_obj_set_style_radius(mainBtPrevButton_, 20, 0);
    lv_obj_set_style_shadow_width(mainBtPrevButton_, 0, 0);
    lv_obj_add_event_cb(mainBtPrevButton_, &LvglUi::onBtPrevButtonClicked, LV_EVENT_CLICKED, this);

    lv_obj_t* prevButtonLabel = lv_label_create(mainBtPrevButton_);
    lv_label_set_text_static(prevButtonLabel, "Prev");
    lv_obj_center(prevButtonLabel);

    mainBtPlayPauseButton_ = lv_button_create(mainCard);
    lv_obj_set_size(mainBtPlayPauseButton_, mainButtonWidth, kMainButtonHeight);
    lv_obj_align(mainBtPlayPauseButton_, LV_ALIGN_TOP_LEFT, mainButtonWidth + kMainButtonGap, mainTransportRowTop);
    lv_obj_set_style_radius(mainBtPlayPauseButton_, 20, 0);
    lv_obj_set_style_shadow_width(mainBtPlayPauseButton_, 0, 0);
    lv_obj_add_event_cb(mainBtPlayPauseButton_, &LvglUi::onBtPlayPauseButtonClicked, LV_EVENT_CLICKED, this);

    mainBtPlayPauseButtonLabel_ = lv_label_create(mainBtPlayPauseButton_);
    lv_label_set_text_static(mainBtPlayPauseButtonLabel_, "Play");
    lv_obj_center(mainBtPlayPauseButtonLabel_);

    mainBtNextButton_ = lv_button_create(mainCard);
    lv_obj_set_size(mainBtNextButton_, mainButtonWidth, kMainButtonHeight);
    lv_obj_align(mainBtNextButton_, LV_ALIGN_TOP_LEFT, (mainButtonWidth + kMainButtonGap) * 2, mainTransportRowTop);
    lv_obj_set_style_radius(mainBtNextButton_, 20, 0);
    lv_obj_set_style_shadow_width(mainBtNextButton_, 0, 0);
    lv_obj_add_event_cb(mainBtNextButton_, &LvglUi::onBtNextButtonClicked, LV_EVENT_CLICKED, this);

    lv_obj_t* nextButtonLabel = lv_label_create(mainBtNextButton_);
    lv_label_set_text_static(nextButtonLabel, "Next");
    lv_obj_center(nextButtonLabel);

    mainVolumeLabel_ = lv_label_create(mainCard);
    lv_obj_set_width(mainVolumeLabel_, statusLabelWidth);
    lv_obj_align(mainVolumeLabel_, LV_ALIGN_TOP_LEFT, 0, mainVolumeLabelTop);

    mainVolumeSlider_ = lv_slider_create(mainCard);
    lv_obj_set_width(mainVolumeSlider_, statusLabelWidth - (kMainSliderInset * 2));
    lv_obj_set_height(mainVolumeSlider_, kMainSliderHeight);
    lv_obj_align(mainVolumeSlider_, LV_ALIGN_TOP_LEFT, kMainSliderInset, mainVolumeSliderTop);
    lv_slider_set_range(mainVolumeSlider_, 0, 100);
    lv_obj_add_event_cb(mainVolumeSlider_, &LvglUi::onVolumeSliderEvent, LV_EVENT_VALUE_CHANGED, this);
    lv_obj_add_event_cb(mainVolumeSlider_, &LvglUi::onVolumeSliderEvent, LV_EVENT_RELEASED, this);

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

    sourceButton = lv_button_create(debugPanel_);
    lv_obj_set_size(sourceButton, kButtonWidth, kButtonHeight);
    lv_obj_align(sourceButton, LV_ALIGN_TOP_RIGHT, -kScreenMargin, buttonTop);
    lv_obj_set_style_radius(sourceButton, 20, 0);
    lv_obj_set_style_shadow_width(sourceButton, 0, 0);
    lv_obj_add_event_cb(sourceButton, &LvglUi::onSourceButtonClicked, LV_EVENT_CLICKED, this);

    sourceButtonLabel = lv_label_create(sourceButton);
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
    activeView_ = view;

    if (mainPanel_ != nullptr) {
        if (view == View::Main) {
            lv_obj_clear_flag(mainPanel_, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(mainPanel_, LV_OBJ_FLAG_HIDDEN);
        }
    }

    if (debugPanel_ != nullptr) {
        if (view == View::Debug) {
            lv_obj_clear_flag(debugPanel_, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(debugPanel_, LV_OBJ_FLAG_HIDDEN);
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

void LvglUi::refreshMainVolumeLabel() {
    if (mainVolumeLabel_ == nullptr) {
        return;
    }

    char text[64] = {};
    std::snprintf(text,
                  sizeof(text),
                  "Volume: %.1f dB%s%s",
                  static_cast<double>(volumePreviewDb_),
                  volumePreviewActive_ ? "  (UI)" : "",
                  lastState_.audioClipWarning ? "   CLIP!" : "");
    setLabelTextIfChanged(mainVolumeLabel_, text);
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
    const float normalized =
        (clampedVolume - config::kVolumeMinDb) / (config::kVolumeMaxDb - config::kVolumeMinDb);
    return static_cast<int>(std::lround(normalized * 100.0f));
}

float LvglUi::sliderValueToVolumeDb(const int sliderValue) const {
    const int clampedValue = std::clamp(sliderValue, 0, 100);
    const float normalized = static_cast<float>(clampedValue) / 100.0f;
    return config::kVolumeMinDb + (normalized * (config::kVolumeMaxDb - config::kVolumeMinDb));
}

void LvglUi::updateStateLabels(const AppState& state) {
    if (powerLabel_ == nullptr || sourceLabel_ == nullptr || audioLabel_ == nullptr || volumeLabel_ == nullptr ||
        temperatureLabel_ == nullptr || btLabel_ == nullptr || faultLabel_ == nullptr || relayLabel_ == nullptr ||
        frontPanelLabel_ == nullptr || touchLabel_ == nullptr || toneButton_ == nullptr || toneButtonLabel_ == nullptr ||
        mainStatusLabel_ == nullptr || mainAudioLabel_ == nullptr || mainBtLabel_ == nullptr ||
        mainArtistLabel_ == nullptr || mainVolumeLabel_ == nullptr || mainMuteButton_ == nullptr ||
        mainMuteButtonLabel_ == nullptr || mainBtPrevButton_ == nullptr || mainBtPlayPauseButton_ == nullptr ||
        mainBtPlayPauseButtonLabel_ == nullptr || mainBtNextButton_ == nullptr || btModeButton_ == nullptr ||
        btModeButtonLabel_ == nullptr) {
        return;
    }

    char text[96] = {};

    std::snprintf(text, sizeof(text), "Pwr: %s   Src: %s", toString(state.powerState), toString(state.selectedSource));
    setLabelTextIfChanged(mainStatusLabel_, text);

    std::snprintf(text,
                  sizeof(text),
                  "BT: %s  %s  Pb:%s",
                  bluetoothLinkText(state),
                  bt_protocol::toString(state.bluetooth.reportedState),
                  bt_protocol::toString(state.bluetooth.playbackState));
    setLabelTextIfChanged(mainAudioLabel_, text);

    std::snprintf(text, sizeof(text), "Track: %s", metadataTextOrDefault(state.bluetooth.title.data()));
    setLabelTextIfChanged(mainBtLabel_, text);

    std::snprintf(text, sizeof(text), "Artist: %s", metadataTextOrDefault(state.bluetooth.artist.data()));
    setLabelTextIfChanged(mainArtistLabel_, text);

    if (!volumePreviewActive_) {
        volumePreviewDb_ = state.volumeDb;
    }
    refreshMainVolumeLabel();
    lv_obj_set_style_text_color(mainVolumeLabel_, state.audioClipWarning ? lv_color_hex(0xF66E5B) : lv_color_hex(0xD3DEE8), 0);

    const bool manualMuted = state.mute.state == MuteState::Muted;
    setLabelTextIfChanged(mainMuteButtonLabel_, manualMuted ? "Unmute" : "Mute");
    lv_obj_set_style_bg_color(mainMuteButton_, manualMuted ? lv_color_hex(0xA63B2E) : lv_color_hex(0x3AA7D8), 0);
    lv_obj_set_style_bg_opa(mainMuteButton_, LV_OPA_COVER, 0);

    const bool playbackControlsAvailable = bluetoothPlaybackControlsAvailable(state);
    const lv_color_t playbackButtonColor =
        playbackControlsAvailable ? lv_color_hex(0x4E8F45) : lv_color_hex(0x55606A);
    const bool playbackButtonsDisabled = lv_obj_has_state(mainBtPlayPauseButton_, LV_STATE_DISABLED);
    if (playbackControlsAvailable && playbackButtonsDisabled) {
        lv_obj_clear_state(mainBtPrevButton_, LV_STATE_DISABLED);
        lv_obj_clear_state(mainBtPlayPauseButton_, LV_STATE_DISABLED);
        lv_obj_clear_state(mainBtNextButton_, LV_STATE_DISABLED);
    } else if (!playbackControlsAvailable && !playbackButtonsDisabled) {
        lv_obj_add_state(mainBtPrevButton_, LV_STATE_DISABLED);
        lv_obj_add_state(mainBtPlayPauseButton_, LV_STATE_DISABLED);
        lv_obj_add_state(mainBtNextButton_, LV_STATE_DISABLED);
    }
    lv_obj_set_style_bg_color(mainBtPrevButton_, playbackButtonColor, 0);
    lv_obj_set_style_bg_color(mainBtPlayPauseButton_, playbackButtonColor, 0);
    lv_obj_set_style_bg_color(mainBtNextButton_, playbackButtonColor, 0);
    lv_obj_set_style_bg_opa(mainBtPrevButton_, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_opa(mainBtPlayPauseButton_, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_opa(mainBtNextButton_, LV_OPA_COVER, 0);
    setLabelTextIfChanged(mainBtPlayPauseButtonLabel_, playPauseLabelFor(state));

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
