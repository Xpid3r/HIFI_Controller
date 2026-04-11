#include "ui/LvglUi.h"

#include <cstdio>

#include "display/Display.h"
#include "esp_err.h"
#include "esp_log.h"
#include "touch/Ft6206Touch.h"

namespace {

constexpr const char* TAG = "LvglUi";

constexpr std::size_t kDrawBufferLines = 20;
constexpr int kTickPeriodMs = 5;

}  // namespace

bool LvglUi::init(Display* display, Ft6206Touch* touch) {
    if (initialized_) {
        return true;
    }
    if (display == nullptr) {
        ESP_LOGE(TAG, "LVGL init requires a display");
        return false;
    }

    display_ = display;
    touch_ = touch;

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

    updateStateLabels(AppState {});
    updateTouchStatusLabel();

    initialized_ = true;
    ESP_LOGI(TAG, "LVGL bring-up screen ready");
    return true;
}

void LvglUi::updateState(const AppState& state) {
    if (!initialized_) {
        return;
    }

    updateStateLabels(state);
}

void LvglUi::process() {
    if (!initialized_) {
        return;
    }

    lv_timer_handler();
    updateTouchStatusLabel();
}

bool LvglUi::handleFlushDone(esp_lcd_panel_io_handle_t panelIo,
                             esp_lcd_panel_io_event_data_t* eventData,
                             void* userContext) {
    (void)panelIo;
    (void)eventData;

    auto* display = static_cast<lv_display_t*>(userContext);
    if (display != nullptr) {
        lv_display_flush_ready(display);
    }
    return false;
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
    }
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

void LvglUi::onTouchTestClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr || self->footerLabel_ == nullptr) {
        return;
    }

    self->touchTestCount_ += 1;

    char text[48] = {};
    std::snprintf(text, sizeof(text), "Touch test taps: %u", static_cast<unsigned>(self->touchTestCount_));
    lv_label_set_text(self->footerLabel_, text);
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

    if (!display_->registerColorTransferDoneCallback(&LvglUi::handleFlushDone, lvDisplay_)) {
        return false;
    }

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

    lv_theme_default_init(
        lvDisplay_, lv_color_hex(0xDF8F22), lv_color_hex(0x3AA7D8), true, LV_FONT_DEFAULT);

    lv_obj_t* screen = lv_display_get_screen_active(lvDisplay_);
    lv_obj_set_style_bg_color(screen, lv_color_hex(0x0B1117), 0);
    lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, 0);

    lv_obj_t* title = lv_label_create(screen);
    lv_label_set_text_static(title, "HIFI Controller");
    lv_obj_set_style_text_font(title, LV_FONT_DEFAULT, 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 18);

    lv_obj_t* subtitle = lv_label_create(screen);
    lv_label_set_text_static(subtitle, "LVGL bring-up 0.1c");
    lv_obj_set_style_text_color(subtitle, lv_color_hex(0x9BA7B4), 0);
    lv_obj_align(subtitle, LV_ALIGN_TOP_MID, 0, 44);

    lv_obj_t* statusCard = lv_obj_create(screen);
    lv_obj_set_size(statusCard, 220, 154);
    lv_obj_align(statusCard, LV_ALIGN_TOP_MID, 0, 74);
    lv_obj_set_style_radius(statusCard, 18, 0);
    lv_obj_set_style_border_width(statusCard, 1, 0);
    lv_obj_set_style_border_color(statusCard, lv_color_hex(0x27313B), 0);
    lv_obj_set_style_bg_color(statusCard, lv_color_hex(0x141D26), 0);
    lv_obj_set_style_bg_opa(statusCard, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(statusCard, 14, 0);

    systemLabel_ = lv_label_create(statusCard);
    lv_obj_align(systemLabel_, LV_ALIGN_TOP_LEFT, 0, 0);

    sourceLabel_ = lv_label_create(statusCard);
    lv_obj_align(sourceLabel_, LV_ALIGN_TOP_LEFT, 0, 28);

    volumeLabel_ = lv_label_create(statusCard);
    lv_obj_align(volumeLabel_, LV_ALIGN_TOP_LEFT, 0, 56);

    btLabel_ = lv_label_create(statusCard);
    lv_obj_align(btLabel_, LV_ALIGN_TOP_LEFT, 0, 84);

    touchLabel_ = lv_label_create(statusCard);
    lv_obj_align(touchLabel_, LV_ALIGN_TOP_LEFT, 0, 112);

    footerLabel_ = lv_label_create(screen);
    lv_label_set_text_static(footerLabel_, "Touch test taps: 0");
    lv_obj_set_style_text_color(footerLabel_, lv_color_hex(0x9BA7B4), 0);
    lv_obj_align(footerLabel_, LV_ALIGN_BOTTOM_MID, 0, -84);

    lv_obj_t* button = lv_button_create(screen);
    lv_obj_set_size(button, 156, 46);
    lv_obj_align(button, LV_ALIGN_BOTTOM_MID, 0, -28);
    lv_obj_set_style_radius(button, 23, 0);
    lv_obj_set_style_shadow_width(button, 0, 0);
    lv_obj_add_event_cb(button, &LvglUi::onTouchTestClicked, LV_EVENT_PRESSED, this);

    lv_obj_t* buttonLabel = lv_label_create(button);
    lv_label_set_text_static(buttonLabel, "Touch Test");
    lv_obj_center(buttonLabel);

    // TODO(step 4): Split this single bring-up screen into real screens and navigation.
    // TODO(step 4): Bind buttons and gestures to the command bus once control actions are finalized.
    return true;
}

void LvglUi::updateStateLabels(const AppState& state) {
    if (systemLabel_ == nullptr || sourceLabel_ == nullptr || volumeLabel_ == nullptr || btLabel_ == nullptr) {
        return;
    }

    char text[64] = {};

    std::snprintf(text, sizeof(text), "System: %s", toString(state.systemState));
    lv_label_set_text(systemLabel_, text);

    std::snprintf(text, sizeof(text), "Source: %s", toString(state.currentSource));
    lv_label_set_text(sourceLabel_, text);

    std::snprintf(
        text, sizeof(text), "Volume: %.1f dB  EQ: %s", static_cast<double>(state.volumeDb), state.eqEnabled ? "on" : "off");
    lv_label_set_text(volumeLabel_, text);

    std::snprintf(text,
                  sizeof(text),
                  "Bluetooth: %s  Link: %s",
                  state.btPowerEnabled ? "on" : "off",
                  state.btConnected ? "up" : "down");
    lv_label_set_text(btLabel_, text);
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
