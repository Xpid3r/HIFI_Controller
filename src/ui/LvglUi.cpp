#include "ui/LvglUi.h"

#include <cstdio>

#include "CommandBus.h"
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
constexpr int kButtonHeight = 36;
constexpr int kButtonGap = 8;
constexpr int kButtonTopOffset = 16;
constexpr int kButtonFooterGap = 10;
constexpr int kStatusLineSpacing = 19;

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
    ESP_LOGI(TAG, "LVGL source button clicked");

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
    ESP_LOGI(TAG, "LVGL mute button clicked (state=%s)", toString(self->lastState_.mute.state));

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
    ESP_LOGI(TAG, "LVGL tone button clicked");

    Command command {};
    command.type = CommandType::PlayAudioTestTone;
    self->postCommand(command);
    self->recordUiAction("Tone");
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
    const int buttonColumnX = screenWidth - kScreenMargin - kButtonWidth;
    const int cardWidth = buttonColumnX - (kScreenMargin * 2);
    const int cardHeight = screenHeight - kCardTop - kScreenMargin;
    const int statusLabelWidth = cardWidth - (kCardPadding * 2);
    const int buttonStackHeight = (kButtonHeight * 3) + (kButtonGap * 2);
    const int buttonTop = kCardTop + kButtonTopOffset;
    const int footerTop = buttonTop + buttonStackHeight + kButtonFooterGap;

    lv_theme_default_init(
        lvDisplay_, lv_color_hex(0xDF8F22), lv_color_hex(0x3AA7D8), true, LV_FONT_DEFAULT);

    lv_obj_t* screen = lv_display_get_screen_active(lvDisplay_);
    lv_obj_set_style_bg_color(screen, lv_color_hex(0x0B1117), 0);
    lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, 0);

    lv_obj_t* title = lv_label_create(screen);
    lv_label_set_text_static(title, "HIFI Controller");
    lv_obj_set_style_text_font(title, LV_FONT_DEFAULT, 0);
    lv_obj_align(title, LV_ALIGN_TOP_LEFT, kScreenMargin, kHeaderTop);

    lv_obj_t* subtitle = lv_label_create(screen);
    lv_label_set_text_static(subtitle, "Controller skeleton");
    lv_obj_set_style_text_color(subtitle, lv_color_hex(0x9BA7B4), 0);
    lv_obj_align_to(subtitle, title, LV_ALIGN_OUT_RIGHT_MID, kHeaderGap, 0);

    lv_obj_t* statusCard = lv_obj_create(screen);
    lv_obj_set_size(statusCard, cardWidth, cardHeight);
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
    lv_obj_set_width(powerLabel_, statusLabelWidth);
    lv_obj_align(powerLabel_, LV_ALIGN_TOP_LEFT, 0, 0);

    sourceLabel_ = lv_label_create(statusCard);
    lv_obj_set_width(sourceLabel_, statusLabelWidth);
    lv_obj_align(sourceLabel_, LV_ALIGN_TOP_LEFT, 0, kStatusLineSpacing * 1);

    audioLabel_ = lv_label_create(statusCard);
    lv_obj_set_width(audioLabel_, statusLabelWidth);
    lv_obj_align(audioLabel_, LV_ALIGN_TOP_LEFT, 0, kStatusLineSpacing * 2);

    volumeLabel_ = lv_label_create(statusCard);
    lv_obj_set_width(volumeLabel_, statusLabelWidth);
    lv_obj_align(volumeLabel_, LV_ALIGN_TOP_LEFT, 0, kStatusLineSpacing * 3);

    temperatureLabel_ = lv_label_create(statusCard);
    lv_obj_set_width(temperatureLabel_, statusLabelWidth);
    lv_obj_align(temperatureLabel_, LV_ALIGN_TOP_LEFT, 0, kStatusLineSpacing * 4);

    btLabel_ = lv_label_create(statusCard);
    lv_obj_set_width(btLabel_, statusLabelWidth);
    lv_obj_align(btLabel_, LV_ALIGN_TOP_LEFT, 0, kStatusLineSpacing * 5);

    faultLabel_ = lv_label_create(statusCard);
    lv_obj_set_width(faultLabel_, statusLabelWidth);
    lv_obj_align(faultLabel_, LV_ALIGN_TOP_LEFT, 0, kStatusLineSpacing * 6);

    relayLabel_ = lv_label_create(statusCard);
    lv_obj_set_width(relayLabel_, statusLabelWidth);
    lv_obj_align(relayLabel_, LV_ALIGN_TOP_LEFT, 0, kStatusLineSpacing * 7);

    frontPanelLabel_ = lv_label_create(statusCard);
    lv_obj_set_width(frontPanelLabel_, statusLabelWidth);
    lv_obj_align(frontPanelLabel_, LV_ALIGN_TOP_LEFT, 0, kStatusLineSpacing * 8);

    touchLabel_ = lv_label_create(statusCard);
    lv_obj_set_width(touchLabel_, statusLabelWidth);
    lv_obj_align(touchLabel_, LV_ALIGN_TOP_LEFT, 0, kStatusLineSpacing * 9);

    lv_obj_t* sourceButton = lv_button_create(screen);
    lv_obj_set_size(sourceButton, kButtonWidth, kButtonHeight);
    lv_obj_align(sourceButton, LV_ALIGN_TOP_RIGHT, -kScreenMargin, buttonTop);
    lv_obj_set_style_radius(sourceButton, 20, 0);
    lv_obj_set_style_shadow_width(sourceButton, 0, 0);
    lv_obj_add_event_cb(sourceButton, &LvglUi::onSourceButtonClicked, LV_EVENT_CLICKED, this);

    lv_obj_t* sourceButtonLabel = lv_label_create(sourceButton);
    lv_label_set_text_static(sourceButtonLabel, "Source");
    lv_obj_center(sourceButtonLabel);

    lv_obj_t* muteButton = lv_button_create(screen);
    lv_obj_set_size(muteButton, kButtonWidth, kButtonHeight);
    lv_obj_align(muteButton, LV_ALIGN_TOP_RIGHT, -kScreenMargin, buttonTop + kButtonHeight + kButtonGap);
    lv_obj_set_style_radius(muteButton, 20, 0);
    lv_obj_set_style_shadow_width(muteButton, 0, 0);
    lv_obj_add_event_cb(muteButton, &LvglUi::onMuteButtonClicked, LV_EVENT_CLICKED, this);

    lv_obj_t* muteButtonLabel = lv_label_create(muteButton);
    lv_label_set_text_static(muteButtonLabel, "Mute");
    lv_obj_center(muteButtonLabel);

    toneButton_ = lv_button_create(screen);
    lv_obj_set_size(toneButton_, kButtonWidth, kButtonHeight);
    lv_obj_align(
        toneButton_, LV_ALIGN_TOP_RIGHT, -kScreenMargin, buttonTop + ((kButtonHeight + kButtonGap) * 2));
    lv_obj_set_style_radius(toneButton_, 20, 0);
    lv_obj_set_style_shadow_width(toneButton_, 0, 0);
    lv_obj_add_event_cb(toneButton_, &LvglUi::onToneButtonClicked, LV_EVENT_CLICKED, this);

    toneButtonLabel_ = lv_label_create(toneButton_);
    lv_label_set_text_static(toneButtonLabel_, "Tone 1s");
    lv_obj_center(toneButtonLabel_);

    footerLabel_ = lv_label_create(screen);
    lv_label_set_text_static(footerLabel_, "UI\nactions\n0");
    lv_obj_set_style_text_color(footerLabel_, lv_color_hex(0x9BA7B4), 0);
    lv_obj_set_style_text_align(footerLabel_, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(footerLabel_, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(footerLabel_, kButtonWidth);
    lv_obj_align(footerLabel_, LV_ALIGN_TOP_RIGHT, -kScreenMargin, footerTop);

    return true;
}

void LvglUi::updateStateLabels(const AppState& state) {
    if (powerLabel_ == nullptr || sourceLabel_ == nullptr || audioLabel_ == nullptr || volumeLabel_ == nullptr ||
        temperatureLabel_ == nullptr || btLabel_ == nullptr || faultLabel_ == nullptr || relayLabel_ == nullptr ||
        frontPanelLabel_ == nullptr || toneButton_ == nullptr || toneButtonLabel_ == nullptr) {
        return;
    }

    char text[96] = {};

    std::snprintf(text, sizeof(text), "Pwr: %s  Mute: %s", toString(state.powerState), toString(state.mute.state));
    lv_label_set_text(powerLabel_, text);

    std::snprintf(text, sizeof(text), "Src: %s", toString(state.selectedSource));
    lv_label_set_text(sourceLabel_, text);

    std::snprintf(text,
                  sizeof(text),
                  "Aud: %s Sig:%s Pk:%u%%",
                  state.audioReady ? "ready" : "idle",
                  state.audioSignalPresent ? "yes" : "no",
                  static_cast<unsigned>((state.audioInputPeakPermille + 5U) / 10U));
    lv_label_set_text(audioLabel_, text);

    std::snprintf(
        text, sizeof(text), "Vol: %.1f dB  EQ:%s", static_cast<double>(state.volumeDb), state.eqEnabled ? "on" : "off");
    lv_label_set_text(volumeLabel_, text);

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
    lv_label_set_text(temperatureLabel_, text);

    std::snprintf(text,
                  sizeof(text),
                  "BT: %s  Fan: %s",
                  toString(state.bluetooth.status),
                  toString(state.fanState));
    lv_label_set_text(btLabel_, text);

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
    lv_label_set_text(faultLabel_, text);

    std::snprintf(text,
                  sizeof(text),
                  "Relays: A%d M%d I%d B%d F%d",
                  state.relay.ampEnabled ? 1 : 0,
                  state.relay.speakerMuted ? 1 : 0,
                  state.relay.inrushEnabled ? 1 : 0,
                  state.relay.btPowerEnabled ? 1 : 0,
                  state.relay.fanEnabled ? 1 : 0);
    lv_label_set_text(relayLabel_, text);

    std::snprintf(text,
                  sizeof(text),
                  "Sw:%s Led:%s",
                  !state.frontPanel.powerButtonAvailable
                      ? "na"
                      : (state.frontPanel.powerButtonPressed ? "prs" : "idle"),
                  toString(state.frontPanel.powerLedMode));
    lv_label_set_text(frontPanelLabel_, text);

    const bool toneAvailable =
        state.powerState == PowerState::Run && state.selectedSource == AudioSource::LineIn1 && !state.faults.any() &&
        state.mute.state == MuteState::Unmuted;
    if (toneAvailable && !state.audioTestToneActive) {
        lv_obj_clear_state(toneButton_, LV_STATE_DISABLED);
    } else {
        lv_obj_add_state(toneButton_, LV_STATE_DISABLED);
    }

    lv_obj_set_style_bg_color(
        toneButton_, state.audioTestToneActive ? lv_color_hex(0xD96C06) : lv_color_hex(0x3AA7D8), 0);
    lv_obj_set_style_bg_opa(toneButton_, LV_OPA_COVER, 0);
    lv_label_set_text(toneButtonLabel_, state.audioTestToneActive ? "Tone..." : "Tone 1s");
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

    lv_label_set_text(touchLabel_, text);
}
