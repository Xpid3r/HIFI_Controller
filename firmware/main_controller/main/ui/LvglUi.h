#pragma once

#include <array>
#include <cstdint>

#include "AppState.h"
#include "esp_timer.h"
#include "lvgl.h"
#include "touch/Ft6206Touch.h"

class CommandBus;
struct Command;
class Display;

class LvglUi {
public:
    bool init(Display* display, Ft6206Touch* touch, CommandBus* commandBus);
    void updateState(const AppState& state);
    [[nodiscard]] uint32_t process();

private:
    enum class View : uint8_t {
        Main = 0,
        Eq,
        Settings
    };

    static void flushDisplay(lv_display_t* display, const lv_area_t* area, uint8_t* pixelMap);
    static bool onDisplayTransferDone(void* userContext);
    static void readTouch(lv_indev_t* indev, lv_indev_data_t* data);
    static void onSourceSwitchChanged(lv_event_t* event);
    static void onMuteButtonClicked(lv_event_t* event);
    static void onBtPrevButtonClicked(lv_event_t* event);
    static void onBtPlayPauseButtonClicked(lv_event_t* event);
    static void onBtNextButtonClicked(lv_event_t* event);
    static void onMainVolumeNudgeButtonClicked(lv_event_t* event);
    static void onEqButtonClicked(lv_event_t* event);
    static void onSettingsButtonClicked(lv_event_t* event);
    static void onSettingsBackButtonClicked(lv_event_t* event);
    static void onSettingsPairButtonClicked(lv_event_t* event);
    static void onSettingsPairCancelButtonClicked(lv_event_t* event);
    static void onSettingsCalibrationButtonClicked(lv_event_t* event);
    static void onEqBackButtonClicked(lv_event_t* event);
    static void onEqToggleSwitchChanged(lv_event_t* event);
    static void onEqPresetDropdownChanged(lv_event_t* event);
    static void onEqSaveButtonClicked(lv_event_t* event);
    static void onEqSaveConfirmClicked(lv_event_t* event);
    static void onEqSaveCancelClicked(lv_event_t* event);
    static void onEqBandTitleClicked(lv_event_t* event);
    static void onEqBandNudgeButtonClicked(lv_event_t* event);
    static void onEqBandSliderEvent(lv_event_t* event);
    static void onVolumeSliderEvent(lv_event_t* event);
    static void incrementTick(void* userContext);

    bool createDisplayDriver();
    bool createTouchInput();
    bool createWidgets();
    void updateStateLabels(const AppState& state);
    void setActiveView(View view);
    void syncVolumeSliderFromState(const AppState& state);
    void refreshBtProgressBar(const AppState& state, uint32_t nowMs);
    void refreshBtProgressLabels(const AppState& state, uint32_t nowMs);
    void refreshBtTransportOverlay(const AppState& state, uint32_t nowMs);
    void refreshMainThermalStatus(const AppState& state);
    void refreshMainFanStatus(const AppState& state);
    void updateMainFanAnimation(uint32_t nowMs);
    void setMainFanIconColor(lv_color_t color);
    void setMainFanBladePhase(uint32_t phaseDegrees);
    void refreshMainVolumeLabel();
    void refreshMainVolumeVisual();
    void refreshMainSourceSwitch(const AppState& state);
    void refreshSettingsPairPage(const AppState& state);
    void refreshSettingsCalibrationPage();
    void refreshSettingsAboutPage();
    void refreshSettingsDiagnosticsPage(const AppState& state);
    void syncEqSlidersFromState(const AppState& state);
    void syncEqPresetDropdown(const AppState& state);
    void refreshEqLabels(const AppState& state);
    void applyEqSliderVisual(std::size_t bandIndex, float gainDb);
    void setEqSaveConfirmVisible(bool visible);
    void updateEqSaveButtonVisibility(const AppState& state);
    [[nodiscard]] bool eqCustomPresetDirty(const AppState& state) const;
    void noteEqInteraction();
    void noteSettingsInteraction();
    void updateEqNavigationCueAnimation();
    void navigateBackFromActiveView(const char* actionName);
    void startPairingFlow();
    void updatePairingFlow(uint32_t nowMs);
    void cancelPairingFlow(const char* statusText, bool restoreSource, bool requestReadyMode);
    void setPairingOverlayVisible(bool visible);
    void startCalibrationFlow();
    void updateCalibrationFlow();
    void cancelCalibrationFlow(const char* statusText);
    void setCalibrationOverlayVisible(bool visible);
    void applyEqPresetGains(const std::array<float, config::kEqBandCount>& gainsDb, const char* actionName);
    [[nodiscard]] std::array<float, config::kEqBandCount> currentEqGainsForUi() const;
    [[nodiscard]] int volumeDbToSliderValue(float volumeDb) const;
    [[nodiscard]] float sliderValueToVolumeDb(int sliderValue) const;
    [[nodiscard]] uint32_t estimatedBtTrackPositionMs(const AppState& state, uint32_t nowMs) const;
    [[nodiscard]] int eqGainDbToSliderValue(float gainDb) const;
    [[nodiscard]] float sliderValueToEqGainDb(int sliderValue) const;
    void updateTouchStatusLabel();
    void applyVolumeDelta(float deltaDb, const char* actionName);
    void postCommand(const Command& command);
    void recordUiAction(const char* actionName);
    AudioSource nextSelectableSource(AudioSource source) const;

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
    lv_obj_t* mainTemperatureStem_ {nullptr};
    lv_obj_t* mainTemperatureBulb_ {nullptr};
    lv_obj_t* mainTemperatureHighlight_ {nullptr};
    lv_obj_t* mainTemperatureLabel_ {nullptr};
    std::array<lv_obj_t*, 3> mainFanBlades_ {};
    lv_obj_t* mainFanHub_ {nullptr};
    uint32_t mainFanBladePhaseDegrees_ {UINT32_MAX};
    lv_obj_t* mainFanRpmLabel_ {nullptr};
    lv_obj_t* mainSettingsButton_ {nullptr};
    lv_obj_t* mainEqButton_ {nullptr};
    lv_obj_t* mainStatusLabel_ {nullptr};
    lv_obj_t* mainAudioLabel_ {nullptr};
    lv_obj_t* mainBtLabel_ {nullptr};
    lv_obj_t* mainArtistLabel_ {nullptr};
    lv_obj_t* mainDeviceNameClip_ {nullptr};
    lv_obj_t* mainDeviceNameLabel_ {nullptr};
    lv_obj_t* mainProgressBar_ {nullptr};
    lv_obj_t* mainProgressElapsedLabel_ {nullptr};
    lv_obj_t* mainProgressTotalLabel_ {nullptr};
    lv_obj_t* mainProgressOverlay_ {nullptr};
    lv_obj_t* mainProgressOverlayLabel_ {nullptr};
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
    lv_obj_t* eqBackButton_ {nullptr};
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
    lv_obj_t* settingsBackArrowLabel_ {nullptr};
    lv_obj_t* settingsHeaderTitleLabel_ {nullptr};
    lv_obj_t* settingsPairButton_ {nullptr};
    lv_obj_t* settingsPairStatusLabel_ {nullptr};
    lv_obj_t* settingsCalibrationButton_ {nullptr};
    lv_obj_t* settingsCalibrationStatusLabel_ {nullptr};
    lv_obj_t* settingsAboutPrimaryLabel_ {nullptr};
    lv_obj_t* settingsAboutSecondaryLabel_ {nullptr};
    lv_obj_t* settingsDiagnosticsPage_ {nullptr};
    lv_obj_t* settingsDiagnosticsPrimaryLabel_ {nullptr};
    lv_obj_t* settingsDiagnosticsSecondaryLabel_ {nullptr};
    lv_obj_t* pairingOverlay_ {nullptr};
    lv_obj_t* pairingStatusLabel_ {nullptr};
    lv_obj_t* pairingSpinner_ {nullptr};
    lv_obj_t* pairingCancelButton_ {nullptr};
    lv_obj_t* calibrationOverlay_ {nullptr};
    lv_obj_t* calibrationInstructionLabel_ {nullptr};
    lv_obj_t* calibrationProgressLabel_ {nullptr};
    lv_obj_t* calibrationTargetOuter_ {nullptr};
    lv_obj_t* calibrationTargetInner_ {nullptr};
    float volumePreviewDb_ {-24.0f};
    float lastVolumeCommandDb_ {-24.0f};
    std::array<float, config::kEqBandCount> eqPreviewGainDb_ {makeDefaultEqBandGains()};
    std::array<float, config::kEqBandCount> eqVisualGainDb_ {makeDefaultEqBandGains()};
    std::array<float, config::kEqBandCount> lastEqBandCommandDb_ {makeDefaultEqBandGains()};
    std::array<uint32_t, config::kEqBandCount> lastEqBandCommandMs_ {};
    std::array<TouchPoint, 4> calibrationSamples_ {};
    std::array<bool, config::kEqBandCount> eqBandPreviewActive_ {};
    std::size_t selectedEqBandIndex_ {3};
    bool eqPresetDropdownSyncing_ {false};
    View activeView_ {View::Main};
    AudioSource pairingRestoreSource_ {AudioSource::None};
    uint16_t lastTouchX_ {0};
    uint16_t lastTouchY_ {0};
    uint32_t lastVolumeCommandMs_ {0};
    uint32_t lastEqInteractionMs_ {0};
    uint32_t lastSettingsInteractionMs_ {0};
    uint32_t lastEqNavigationCueUpdateMs_ {0};
    uint32_t lastUiBackRequestCount_ {0};
    uint32_t btElapsedLabelNextTickMs_ {0};
    uint32_t btElapsedLabelSeconds_ {0};
    uint32_t pairingStartedMs_ {0};
    uint32_t calibrationSampleSumX_ {0};
    uint32_t calibrationSampleSumY_ {0};
    uint32_t uiActionCount_ {0};
    uint16_t calibrationSampleCount_ {0};
    uint8_t lastEqNavigationCueMix_ {0};
    uint8_t calibrationStepIndex_ {0};
    bool pairingActive_ {false};
    bool pairingConnectedAtStart_ {false};
    bool pairingObservedPairingState_ {false};
    bool pairingSourceSwitchPending_ {false};
    bool pairingModeRequested_ {false};
    bool calibrationActive_ {false};
    bool calibrationTouchDown_ {false};
    bool touchPressed_ {false};
    bool btElapsedLabelTicking_ {false};
    bool volumePreviewActive_ {false};
    bool initialized_ {false};
};
