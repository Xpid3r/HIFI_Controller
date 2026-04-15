#pragma once

#include <cstdint>

#include "AppState.h"
#include "esp_timer.h"
#include "lvgl.h"

class CommandBus;
struct Command;
class Display;
class Ft6206Touch;

class LvglUi {
public:
    bool init(Display* display, Ft6206Touch* touch, CommandBus* commandBus);
    void updateState(const AppState& state);
    void process();

private:
    enum class View : uint8_t {
        Main = 0,
        Debug
    };

    static void flushDisplay(lv_display_t* display, const lv_area_t* area, uint8_t* pixelMap);
    static void readTouch(lv_indev_t* indev, lv_indev_data_t* data);
    static void onSourceButtonClicked(lv_event_t* event);
    static void onMuteButtonClicked(lv_event_t* event);
    static void onToneButtonClicked(lv_event_t* event);
    static void onBtModeButtonClicked(lv_event_t* event);
    static void onBtPrevButtonClicked(lv_event_t* event);
    static void onBtPlayPauseButtonClicked(lv_event_t* event);
    static void onBtNextButtonClicked(lv_event_t* event);
    static void onDebugButtonClicked(lv_event_t* event);
    static void onBackButtonClicked(lv_event_t* event);
    static void onVolumeSliderEvent(lv_event_t* event);
    static void incrementTick(void* userContext);

    bool createDisplayDriver();
    bool createTouchInput();
    bool createWidgets();
    void updateStateLabels(const AppState& state);
    void setActiveView(View view);
    void syncVolumeSliderFromState(const AppState& state);
    void refreshMainVolumeLabel();
    void refreshBtModeButton();
    [[nodiscard]] int volumeDbToSliderValue(float volumeDb) const;
    [[nodiscard]] float sliderValueToVolumeDb(int sliderValue) const;
    void updateTouchStatusLabel();
    void postCommand(const Command& command);
    void recordUiAction(const char* actionName);
    AudioSource nextSelectableSource(AudioSource source) const;
    bt_protocol::BtMode nextBtMode(bt_protocol::BtMode mode) const;

    CommandBus* commandBus_ {nullptr};
    Display* display_ {nullptr};
    Ft6206Touch* touch_ {nullptr};
    lv_display_t* lvDisplay_ {nullptr};
    lv_indev_t* touchIndev_ {nullptr};
    esp_timer_handle_t tickTimer_ {nullptr};
    void* drawBuffer1_ {nullptr};
    void* drawBuffer2_ {nullptr};
    AppState lastState_ {};
    lv_obj_t* mainPanel_ {nullptr};
    lv_obj_t* mainStatusLabel_ {nullptr};
    lv_obj_t* mainAudioLabel_ {nullptr};
    lv_obj_t* mainBtLabel_ {nullptr};
    lv_obj_t* mainArtistLabel_ {nullptr};
    lv_obj_t* mainVolumeLabel_ {nullptr};
    lv_obj_t* mainVolumeSlider_ {nullptr};
    lv_obj_t* mainMuteButton_ {nullptr};
    lv_obj_t* mainMuteButtonLabel_ {nullptr};
    lv_obj_t* mainBtPrevButton_ {nullptr};
    lv_obj_t* mainBtPlayPauseButton_ {nullptr};
    lv_obj_t* mainBtPlayPauseButtonLabel_ {nullptr};
    lv_obj_t* mainBtNextButton_ {nullptr};
    lv_obj_t* debugPanel_ {nullptr};
    lv_obj_t* powerLabel_ {nullptr};
    lv_obj_t* sourceLabel_ {nullptr};
    lv_obj_t* audioLabel_ {nullptr};
    lv_obj_t* volumeLabel_ {nullptr};
    lv_obj_t* temperatureLabel_ {nullptr};
    lv_obj_t* btLabel_ {nullptr};
    lv_obj_t* faultLabel_ {nullptr};
    lv_obj_t* relayLabel_ {nullptr};
    lv_obj_t* frontPanelLabel_ {nullptr};
    lv_obj_t* touchLabel_ {nullptr};
    lv_obj_t* toneButton_ {nullptr};
    lv_obj_t* toneButtonLabel_ {nullptr};
    lv_obj_t* btModeButton_ {nullptr};
    lv_obj_t* btModeButtonLabel_ {nullptr};
    lv_obj_t* footerLabel_ {nullptr};
    float volumePreviewDb_ {-24.0f};
    float lastVolumeCommandDb_ {-24.0f};
    View activeView_ {View::Main};
    uint16_t lastTouchX_ {0};
    uint16_t lastTouchY_ {0};
    uint32_t lastVolumeCommandMs_ {0};
    uint32_t uiActionCount_ {0};
    bool touchPressed_ {false};
    bool volumePreviewActive_ {false};
    bool initialized_ {false};
};
