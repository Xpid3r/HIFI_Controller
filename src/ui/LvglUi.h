#pragma once

#include <cstdint>

#include "AppState.h"
#include "esp_lcd_types.h"
#include "esp_timer.h"
#include "lvgl.h"

class Display;
class Ft6206Touch;

class LvglUi {
public:
    bool init(Display* display, Ft6206Touch* touch);
    void updateState(const AppState& state);
    void process();

private:
    static bool handleFlushDone(esp_lcd_panel_io_handle_t panelIo,
                                esp_lcd_panel_io_event_data_t* eventData,
                                void* userContext);
    static void flushDisplay(lv_display_t* display, const lv_area_t* area, uint8_t* pixelMap);
    static void readTouch(lv_indev_t* indev, lv_indev_data_t* data);
    static void onTouchTestClicked(lv_event_t* event);
    static void incrementTick(void* userContext);

    bool createDisplayDriver();
    bool createTouchInput();
    bool createWidgets();
    void updateStateLabels(const AppState& state);
    void updateTouchStatusLabel();

    Display* display_ {nullptr};
    Ft6206Touch* touch_ {nullptr};
    lv_display_t* lvDisplay_ {nullptr};
    lv_indev_t* touchIndev_ {nullptr};
    esp_timer_handle_t tickTimer_ {nullptr};
    void* drawBuffer1_ {nullptr};
    void* drawBuffer2_ {nullptr};
    lv_obj_t* systemLabel_ {nullptr};
    lv_obj_t* sourceLabel_ {nullptr};
    lv_obj_t* volumeLabel_ {nullptr};
    lv_obj_t* btLabel_ {nullptr};
    lv_obj_t* touchLabel_ {nullptr};
    lv_obj_t* footerLabel_ {nullptr};
    uint16_t lastTouchX_ {0};
    uint16_t lastTouchY_ {0};
    uint32_t touchTestCount_ {0};
    bool touchPressed_ {false};
    bool initialized_ {false};
};
