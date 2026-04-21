#pragma once

#include <array>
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
    [[nodiscard]] uint32_t process();

private:
    enum class View : uint8_t {
        Main = 0,
        Eq,
        Settings,
        Debug
    };

    static void flushDisplay(lv_display_t* display, const lv_area_t* area, uint8_t* pixelMap);
    static bool onDisplayTransferDone(void* userContext);
    static void readTouch(lv_indev_t* indev, lv_indev_data_t* data);
    static void onSourceButtonClicked(lv_event_t* event);
    static void onSourceSwitchChanged(lv_event_t* event);
    static void onMuteButtonClicked(lv_event_t* event);
    static void onToneButtonClicked(lv_event_t* event);
    static void onBtModeButtonClicked(lv_event_t* event);
    static void onBtPrevButtonClicked(lv_event_t* event);
    static void onBtPlayPauseButtonClicked(lv_event_t* event);
    static void onBtNextButtonClicked(lv_event_t* event);
    static void onMainVolumeNudgeButtonClicked(lv_event_t* event);
    static void onEqButtonClicked(lv_event_t* event);
    static void onSettingsButtonClicked(lv_event_t* event);
    static void onSettingsBackButtonClicked(lv_event_t* event);
    static void onEqToggleSwitchChanged(lv_event_t* event);
    static void onEqPresetDropdownChanged(lv_event_t* event);
    static void onEqSaveButtonClicked(lv_event_t* event);
    static void onEqSaveConfirmClicked(lv_event_t* event);
    static void onEqSaveCancelClicked(lv_event_t* event);
    static void onEqBandTitleClicked(lv_event_t* event);
    static void onEqBandNudgeButtonClicked(lv_event_t* event);
    static void onEqBandSliderEvent(lv_event_t* event);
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
    void refreshMainVolumeVisual();
    void refreshMainSourceSwitch(const AppState& state);
    void refreshSettingsDiagnosticsPage(const AppState& state);
    void syncEqSlidersFromState(const AppState& state);
    void syncEqPresetDropdown(const AppState& state);
    void refreshEqLabels(const AppState& state);
    void applyEqSliderVisual(std::size_t bandIndex, float gainDb);
    void setEqSaveConfirmVisible(bool visible);
    void updateEqSaveButtonVisibility(const AppState& state);
    [[nodiscard]] bool eqCustomPresetDirty(const AppState& state) const;
    void noteEqInteraction();
    void updateEqNavigationCueAnimation();
    void navigateBackFromActiveView(const char* actionName);
    void applyEqPresetGains(const std::array<float, config::kEqBandCount>& gainsDb, const char* actionName);
    [[nodiscard]] std::array<float, config::kEqBandCount> currentEqGainsForUi() const;
    void refreshBtModeButton();
    [[nodiscard]] int volumeDbToSliderValue(float volumeDb) const;
    [[nodiscard]] float sliderValueToVolumeDb(int sliderValue) const;
    [[nodiscard]] int eqGainDbToSliderValue(float gainDb) const;
    [[nodiscard]] float sliderValueToEqGainDb(int sliderValue) const;
    void updateTouchStatusLabel();
    void applyVolumeDelta(float deltaDb, const char* actionName);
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
    lv_obj_t* mainSettingsButton_ {nullptr};
    lv_obj_t* mainEqButton_ {nullptr};
    lv_obj_t* mainStatusLabel_ {nullptr};
    lv_obj_t* mainAudioLabel_ {nullptr};
    lv_obj_t* mainBtLabel_ {nullptr};
    lv_obj_t* mainArtistLabel_ {nullptr};
    lv_obj_t* mainMetadataClip_ {nullptr};
    lv_obj_t* mainMetadataLabel_ {nullptr};
    lv_obj_t* mainVolumeLabel_ {nullptr};
    lv_obj_t* mainVolumeSlider_ {nullptr};
    lv_obj_t* mainVolumeMinusButton_ {nullptr};
    lv_obj_t* mainVolumePlusButton_ {nullptr};
    lv_obj_t* mainMuteButton_ {nullptr};
    lv_obj_t* mainMuteButtonLabel_ {nullptr};
    lv_obj_t* mainSourceSwitch_ {nullptr};
    lv_obj_t* mainSourceBtLabel_ {nullptr};
    lv_obj_t* mainSourceLineLabel_ {nullptr};
    lv_obj_t* mainBtPrevButton_ {nullptr};
    lv_obj_t* mainBtPlayPauseButton_ {nullptr};
    lv_obj_t* mainBtPlayPauseButtonLabel_ {nullptr};
    lv_obj_t* mainBtNextButton_ {nullptr};
    lv_obj_t* eqPanel_ {nullptr};
    lv_obj_t* eqToggleSwitch_ {nullptr};
    lv_obj_t* eqPresetDropdown_ {nullptr};
    lv_obj_t* eqSaveButton_ {nullptr};
    lv_obj_t* eqBackArrowLabel_ {nullptr};
    lv_obj_t* eqSaveConfirmOverlay_ {nullptr};
    lv_obj_t* eqAdjustMinusButton_ {nullptr};
    lv_obj_t* eqAdjustPlusButton_ {nullptr};
    std::array<lv_obj_t*, config::kEqBandCount> eqBandSliders_ {};
    std::array<lv_obj_t*, config::kEqBandCount> eqBandTitleButtons_ {};
    std::array<lv_obj_t*, config::kEqBandCount> eqBandTitleLabels_ {};
    lv_obj_t* settingsPanel_ {nullptr};
    lv_obj_t* settingsMenu_ {nullptr};
    lv_obj_t* settingsRootPage_ {nullptr};
    lv_obj_t* settingsBackButton_ {nullptr};
    lv_obj_t* settingsDiagnosticsPage_ {nullptr};
    lv_obj_t* settingsDiagnosticsPrimaryLabel_ {nullptr};
    lv_obj_t* settingsDiagnosticsSecondaryLabel_ {nullptr};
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
    std::array<float, config::kEqBandCount> eqPreviewGainDb_ {makeDefaultEqBandGains()};
    std::array<float, config::kEqBandCount> eqVisualGainDb_ {makeDefaultEqBandGains()};
    std::array<float, config::kEqBandCount> lastEqBandCommandDb_ {makeDefaultEqBandGains()};
    std::array<uint32_t, config::kEqBandCount> lastEqBandCommandMs_ {};
    std::array<bool, config::kEqBandCount> eqBandPreviewActive_ {};
    std::size_t selectedEqBandIndex_ {3};
    bool eqPresetDropdownSyncing_ {false};
    View activeView_ {View::Main};
    uint16_t lastTouchX_ {0};
    uint16_t lastTouchY_ {0};
    uint32_t lastVolumeCommandMs_ {0};
    uint32_t lastEqInteractionMs_ {0};
    uint32_t lastEqNavigationCueUpdateMs_ {0};
    uint32_t lastUiBackRequestCount_ {0};
    uint32_t uiActionCount_ {0};
    uint8_t lastEqNavigationCueMix_ {0};
    bool touchPressed_ {false};
    bool volumePreviewActive_ {false};
    bool initialized_ {false};
};
