#include "ui/LvglUi.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "board/RgbColor.h"
#include "CommandBus.h"
#include "config.h"
#include "display/Display.h"
#include "esp_app_desc.h"
#include "esp_chip_info.h"
#include "esp_err.h"
#include "esp_flash.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "touch/Ft6206Touch.h"
#include "ui/fonts/lv_font_montserrat_12_latin_ext.h"

namespace {

constexpr const char* TAG = "LvglUi";

constexpr std::size_t kDrawBufferLines = 40;
constexpr int kTickPeriodMs = 5;
constexpr int kScreenMargin = 10;
constexpr int kMainStatusLineSpacing = 18;
constexpr int kMainButtonHeight = 32;
constexpr int kMainButtonGap = 8;
constexpr int kMainSliderHeight = 18;
constexpr int kMainTopButtonSize = 34;
constexpr int kMainTopButtonY = 10;
constexpr int kMainTopLeftStatusWidth = 84;
constexpr int kMainTempStemX = 15;
constexpr int kMainTempStemY = 10;
constexpr int kMainTempStemWidth = 4;
constexpr int kMainTempStemHeight = 17;
constexpr int kMainTempBulbX = 11;
constexpr int kMainTempBulbY = 24;
constexpr int kMainTempBulbSize = 12;
constexpr int kMainTempHighlightX = 14;
constexpr int kMainTempHighlightY = 26;
constexpr int kMainTempHighlightWidth = 3;
constexpr int kMainTempHighlightHeight = 5;
constexpr int kMainTempLabelX = 25;
constexpr int kMainTempLabelY = 4;
constexpr int kMainTempLabelWidth = 52;
constexpr int kMainFanStatusY = 39;
constexpr int kMainFanIconX = 10;
constexpr int kMainFanIconY = 37;
constexpr int kMainFanIconSize = 20;
constexpr int kMainFanIconCenter = kMainFanIconSize / 2;
constexpr int kMainFanBladeWidth = 8;
constexpr int kMainFanBladeHeight = 4;
constexpr int kMainFanHubSize = 6;
constexpr int kMainFanRpmX = 30;
constexpr int kMainFanRpmWidth = 54;
constexpr int kMainNudgeButtonWidth = 36;
constexpr int kMainNudgeButtonHeight = 36;
constexpr int kMainSideButtonWidth = 56;
constexpr int kMainSideButtonHeight = 48;
constexpr int kMainCenterSliderTop = 96;
constexpr int kMainVolumeLabelWidth = 160;
constexpr int kMainVolumeLabelGap = 4;
constexpr int kMainVolumeButtonGap = 8;
constexpr int kMainSourceSideButtonGap = 32;
constexpr int kMainSourceRowTop = 146;
constexpr int kMainSourceSwitchWidth = 58;
constexpr int kMainSourceSwitchHeight = 30;
constexpr int kMainSourceLabelGap = 8;
constexpr int kMainDeviceNameTop = 2;
constexpr int kMainDeviceNameHeight = 18;
constexpr int kMainDeviceNameGap = 8;
constexpr int kMainMetadataHeight = 20;
constexpr int kMainProgressHeight = 10;
constexpr int kMainProgressTimeWidth = 44;
constexpr int kMainProgressTimeGap = 4;
constexpr int kMainProgressBottomGap = 6;
constexpr int kMainMetadataBottomInset = 2;
constexpr int kSettingsPagePadding = 8;
constexpr int kSettingsBackButtonWidth = 92;
constexpr int kSettingsBackButtonHeight = 34;
constexpr int kSettingsActionButtonHeight = 40;
constexpr int kSettingsColorSliderWidth = 214;
constexpr int kSettingsColorSliderHeight = 18;
constexpr int kSettingsRainbowSliderWidth = 214;
constexpr int kSettingsLightDetailsHeight = 72;
constexpr uint32_t kSettingsLightModeCommandMinIntervalMs = 750;
constexpr uint32_t kSettingsLightValueCommandMinIntervalMs = 450;
constexpr int kCalibrationTargetInset = 28;
constexpr int kCalibrationTargetOuterSize = 28;
constexpr int kCalibrationTargetInnerSize = 8;
constexpr int kPairingCardWidth = 220;
constexpr int kPairingCardHeight = 188;
constexpr uint32_t kPairingTimeoutMs = 60000;
constexpr uint32_t kBtTransportOverlayPlayPauseFeedbackMs = 1600;
constexpr uint32_t kBtTransportOverlaySkipFeedbackMs = 3200;
constexpr uint32_t kLiveVolumeUpdateIntervalMs = 40;
constexpr uint32_t kMainFanAnimationIntervalMs = 140;
constexpr uint32_t kEqInactivityTimeoutMs = 60000;
constexpr uint32_t kSettingsInactivityTimeoutMs = 60000;
constexpr int kEqHeaderButtonY = 6;
constexpr int kEqBackButtonWidth = 80;
constexpr int kEqPresetX = 92;
constexpr int kEqPresetWidth = 118;
constexpr int kEqSaveButtonX = 212;
constexpr int kEqSaveButtonWidth = 40;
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
constexpr uint32_t kMainFanAnimationSteps = 6;
constexpr uint32_t kMainFanAnimationDegreesPerStep = 20;
constexpr uint32_t kMainFanBladeSeparationDegrees = 120;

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
constexpr std::array<const char*, 3> kSettingsColorLabels = {"R", "G", "B"};
constexpr uint32_t kEqNavigationPulsePeriodMs = config::kFrontPanelLedBreathPeriodMs;
constexpr uint32_t kEqNavigationPulseUpdateIntervalMs = 33;
constexpr std::array<const char*, 4> kCalibrationStepNames = {
    "top-left",
    "top-right",
    "bottom-right",
    "bottom-left",
};

bool floatEquals(const float left, const float right) {
    return left == right || (std::isnan(left) && std::isnan(right));
}

bool temperatureReadingEquals(const TemperatureReading& left, const TemperatureReading& right) {
    return left.valid == right.valid && left.stale == right.stale && left.sensorFault == right.sensorFault &&
           floatEquals(left.celsius, right.celsius);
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

RgbColor colorWheelColor(const uint8_t hue) {
    const uint8_t region = hue / 43U;
    const uint8_t remainder = static_cast<uint8_t>((hue - (region * 43U)) * 6U);
    const uint8_t rising = remainder;
    const uint8_t falling = static_cast<uint8_t>(255U - remainder);

    switch (region) {
        case 0:
            return RgbColor {255, rising, 0};
        case 1:
            return RgbColor {falling, 255, 0};
        case 2:
            return RgbColor {0, 255, rising};
        case 3:
            return RgbColor {0, falling, 255};
        case 4:
            return RgbColor {rising, 0, 255};
        case 5:
        default:
            return RgbColor {255, 0, falling};
    }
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

template <std::size_t N>
lv_color_t interpolateColorStops(const float value,
                                 const std::array<float, N>& positions,
                                 const std::array<lv_color_t, N>& colors) {
    static_assert(N >= 2);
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

uint8_t fanTachDutyPercent(const AppState& state) {
    if (!state.fanTachValid || config::kFanFullSpeedRpm == 0U) {
        return 0;
    }

    const uint32_t dutyPercent =
        ((static_cast<uint32_t>(state.fanTachRpm) * 100U) + (config::kFanFullSpeedRpm / 2U)) /
        config::kFanFullSpeedRpm;
    return static_cast<uint8_t>(std::min<uint32_t>(dutyPercent, 100U));
}

lv_color_t thermalColorForDemand(const uint8_t demandPercent) {
    constexpr std::array<float, 3> kThermalStops = {0.0f, 50.0f, 100.0f};
    const std::array<lv_color_t, 3> kThermalColors = {
        lv_color_hex(0x2C7CFF),
        lv_color_hex(0x2FCB71),
        lv_color_hex(0xE24739),
    };
    return interpolateColorStops(static_cast<float>(std::min<uint8_t>(demandPercent, 100U)),
                                 kThermalStops,
                                 kThermalColors);
}

lv_color_t fanPwmColorForDuty(const uint8_t dutyPercent) {
    constexpr std::array<float, 5> kFanPwmStops = {0.0f, 25.0f, 50.0f, 75.0f, 100.0f};
    const std::array<lv_color_t, 5> kFanPwmColors = {
        lv_color_hex(0x2C7CFF),
        lv_color_hex(0x2FCB71),
        lv_color_hex(0xFFD200),
        lv_color_hex(0xFF7A00),
        lv_color_hex(0xE24739),
    };
    return interpolateColorStops(static_cast<float>(std::min<uint8_t>(dutyPercent, 100U)),
                                 kFanPwmStops,
                                 kFanPwmColors);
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

bool isPlaybackAdvancing(const bt_protocol::BtPlaybackState state) {
    switch (state) {
        case bt_protocol::BtPlaybackState::Playing:
        case bt_protocol::BtPlaybackState::SeekingForward:
        case bt_protocol::BtPlaybackState::SeekingReverse:
            return true;
        case bt_protocol::BtPlaybackState::Unknown:
        case bt_protocol::BtPlaybackState::Stopped:
        case bt_protocol::BtPlaybackState::Paused:
        case bt_protocol::BtPlaybackState::Error:
        default:
            return false;
    }
}

const char* transportOverlaySymbolFor(const AppState& state, const uint32_t nowMs) {
    const uint32_t feedbackDurationMs = [](
                                            const bt_protocol::BtMediaCommand command) -> uint32_t {
        switch (command) {
            case bt_protocol::BtMediaCommand::Next:
            case bt_protocol::BtMediaCommand::Previous:
                return kBtTransportOverlaySkipFeedbackMs;
            case bt_protocol::BtMediaCommand::Play:
            case bt_protocol::BtMediaCommand::Pause:
            default:
                return kBtTransportOverlayPlayPauseFeedbackMs;
        }
    }(state.bluetooth.lastMediaCommand);

    if (state.bluetooth.lastMediaCommandAtMs > 0U &&
        (nowMs - state.bluetooth.lastMediaCommandAtMs) < feedbackDurationMs) {
        switch (state.bluetooth.lastMediaCommand) {
            case bt_protocol::BtMediaCommand::Play:
                return LV_SYMBOL_PLAY;
            case bt_protocol::BtMediaCommand::Pause:
                return LV_SYMBOL_PAUSE;
            case bt_protocol::BtMediaCommand::Next:
                return LV_SYMBOL_NEXT;
            case bt_protocol::BtMediaCommand::Previous:
                return LV_SYMBOL_PREV;
            default:
                break;
        }
    }

    switch (state.bluetooth.playbackState) {
        case bt_protocol::BtPlaybackState::Playing:
        case bt_protocol::BtPlaybackState::SeekingForward:
        case bt_protocol::BtPlaybackState::SeekingReverse:
            return LV_SYMBOL_PLAY;
        case bt_protocol::BtPlaybackState::Stopped:
        case bt_protocol::BtPlaybackState::Paused:
            return LV_SYMBOL_PAUSE;
        case bt_protocol::BtPlaybackState::Unknown:
        case bt_protocol::BtPlaybackState::Error:
        default:
            return nullptr;
    }
}

const char* metadataTextOrDefault(const char* const text) {
    return (text != nullptr && text[0] != '\0') ? text : "--";
}

void formatTrackTime(char* const buffer,
                     const std::size_t bufferSize,
                     const std::uint32_t timeMs,
                     const bool known) {
    if (buffer == nullptr || bufferSize == 0) {
        return;
    }

    if (!known) {
        std::snprintf(buffer, bufferSize, "%s", "--:--");
        return;
    }

    const std::uint32_t totalSeconds = timeMs / 1000U;
    const std::uint32_t hours = totalSeconds / 3600U;
    const std::uint32_t minutes = (totalSeconds / 60U) % 60U;
    const std::uint32_t seconds = totalSeconds % 60U;
    if (hours > 0U) {
        std::snprintf(buffer,
                      bufferSize,
                      "%lu:%02lu:%02lu",
                      static_cast<unsigned long>(hours),
                      static_cast<unsigned long>(minutes),
                      static_cast<unsigned long>(seconds));
    } else {
        const std::uint32_t totalMinutes = totalSeconds / 60U;
        std::snprintf(buffer,
                      bufferSize,
                      "%lu:%02lu",
                      static_cast<unsigned long>(totalMinutes),
                      static_cast<unsigned long>(seconds));
    }
}

const char* chipModelText(const esp_chip_model_t model) {
    switch (model) {
        case CHIP_ESP32:
            return "ESP32";
        case CHIP_ESP32S2:
            return "ESP32-S2";
        case CHIP_ESP32S3:
            return "ESP32-S3";
        case CHIP_ESP32C3:
            return "ESP32-C3";
        case CHIP_ESP32C2:
            return "ESP32-C2";
        case CHIP_ESP32C6:
            return "ESP32-C6";
        case CHIP_ESP32H2:
            return "ESP32-H2";
        case CHIP_ESP32P4:
            return "ESP32-P4";
        case CHIP_ESP32C61:
            return "ESP32-C61";
        case CHIP_ESP32C5:
            return "ESP32-C5";
        case CHIP_ESP32H21:
            return "ESP32-H21";
        case CHIP_ESP32H4:
            return "ESP32-H4";
        case CHIP_POSIX_LINUX:
            return "Linux";
        default:
            return "Unknown";
    }
}

bool displayedStateEquals(const AppState& left, const AppState& right) {
    return left.powerState == right.powerState && left.selectedSource == right.selectedSource &&
           left.mute.state == right.mute.state &&
           left.bluetooth.requestedMode == right.bluetooth.requestedMode &&
           left.bluetooth.reportedState == right.bluetooth.reportedState &&
           left.bluetooth.playbackState == right.bluetooth.playbackState &&
           left.bluetooth.sampleRateHz == right.bluetooth.sampleRateHz &&
           left.bluetooth.trackPositionMs == right.bluetooth.trackPositionMs &&
           left.bluetooth.trackLengthMs == right.bluetooth.trackLengthMs &&
           left.bluetooth.title == right.bluetooth.title && left.bluetooth.artist == right.bluetooth.artist &&
           left.bluetooth.deviceName == right.bluetooth.deviceName &&
           left.bluetooth.trackPositionKnown == right.bluetooth.trackPositionKnown &&
           left.bluetooth.trackLengthKnown == right.bluetooth.trackLengthKnown &&
           left.bluetooth.linkOnline == right.bluetooth.linkOnline &&
           left.fanState == right.fanState && left.fanTachValid == right.fanTachValid &&
           left.fanTachRpm == right.fanTachRpm && left.fanTachPulses == right.fanTachPulses &&
           left.fanTachTotalPulses == right.fanTachTotalPulses &&
           left.fanTachLevelHigh == right.fanTachLevelHigh &&
           left.fanPwmAvailable == right.fanPwmAvailable &&
           left.fanDemandDutyPercent == right.fanDemandDutyPercent &&
           left.fanPwmDutyPercent == right.fanPwmDutyPercent && left.fanPwmReleased == right.fanPwmReleased &&
           left.fanPwmOutputEnabled == right.fanPwmOutputEnabled &&
           left.faults.activeFlags == right.faults.activeFlags &&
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
           floatEquals(left.volumeDb, right.volumeDb) &&
           left.settings.lightsEnabled == right.settings.lightsEnabled &&
           left.settings.lightMode == right.settings.lightMode &&
           left.settings.fixedLightHue == right.settings.fixedLightHue &&
           left.settings.fixedLightRed == right.settings.fixedLightRed &&
           left.settings.fixedLightGreen == right.settings.fixedLightGreen &&
           left.settings.fixedLightBlue == right.settings.fixedLightBlue &&
           left.settings.rainbowSpeed == right.settings.rainbowSpeed;
}

bool lightsSettingsEqual(const AppState& left, const AppState& right) {
    return left.settings.lightsEnabled == right.settings.lightsEnabled &&
           left.settings.lightMode == right.settings.lightMode &&
           left.settings.fixedLightHue == right.settings.fixedLightHue &&
           left.settings.fixedLightRed == right.settings.fixedLightRed &&
           left.settings.fixedLightGreen == right.settings.fixedLightGreen &&
           left.settings.fixedLightBlue == right.settings.fixedLightBlue &&
           left.settings.rainbowSpeed == right.settings.rainbowSpeed;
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

void styleMainFanPart(lv_obj_t* const part, const lv_color_t color, const lv_coord_t radius) {
    if (part == nullptr) {
        return;
    }

    lv_obj_set_style_bg_opa(part, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(part, color, 0);
    lv_obj_set_style_border_width(part, 0, 0);
    lv_obj_set_style_radius(part, radius, 0);
    lv_obj_set_style_shadow_width(part, 0, 0);
    lv_obj_set_style_pad_all(part, 0, 0);
    lv_obj_clear_flag(part, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_clear_flag(part, LV_OBJ_FLAG_CLICKABLE);
}

void closeDropdown(lv_obj_t* const dropdown) {
    if (dropdown == nullptr) {
        return;
    }

    lv_dropdown_close(dropdown);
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

lv_obj_t* createSettingsPlainButton(lv_obj_t* const parent,
                                    const char* const text,
                                    lv_event_cb_t eventCallback,
                                    void* const userData,
                                    lv_obj_t** const rowOut,
                                    lv_obj_t** const valueLabelOut = nullptr) {
    lv_obj_t* item = lv_button_create(parent);
    if (item == nullptr) {
        return nullptr;
    }

    styleFlatControlButton(item, lv_color_hex(0x111A22), lv_color_hex(0x263543), 4);
    lv_obj_set_width(item, LV_PCT(100));
    lv_obj_set_height(item, 34);
    lv_obj_set_style_pad_hor(item, 8, 0);
    lv_obj_set_style_pad_ver(item, 4, 0);
    lv_obj_set_style_margin_bottom(item, 4, 0);
    lv_obj_set_flex_flow(item, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(item, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    lv_obj_t* label = lv_label_create(item);
    lv_label_set_text(label, text == nullptr ? "" : text);
    lv_label_set_long_mode(label, LV_LABEL_LONG_MODE_CLIP);
    lv_obj_set_flex_grow(label, 1);
    lv_obj_set_style_text_color(label, lv_color_hex(0xEAF1F8), 0);

    lv_obj_t* valueLabel = lv_label_create(item);
    lv_label_set_text_static(valueLabel, "");
    lv_label_set_long_mode(valueLabel, LV_LABEL_LONG_MODE_CLIP);
    lv_obj_set_width(valueLabel, 94);
    lv_obj_set_style_text_align(valueLabel, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_style_text_color(valueLabel, lv_color_hex(0x9FB2C5), 0);

    if (eventCallback != nullptr) {
        lv_obj_add_event_cb(item, eventCallback, LV_EVENT_CLICKED, userData);
    }
    if (rowOut != nullptr) {
        *rowOut = item;
    }
    if (valueLabelOut != nullptr) {
        *valueLabelOut = valueLabel;
    }
    return item;
}

void setButtonDisabled(lv_obj_t* const button, const bool disabled) {
    if (button == nullptr) {
        return;
    }

    const bool currentlyDisabled = lv_obj_has_state(button, LV_STATE_DISABLED);
    if (disabled && !currentlyDisabled) {
        lv_obj_add_state(button, LV_STATE_DISABLED);
    } else if (!disabled && currentlyDisabled) {
        lv_obj_clear_state(button, LV_STATE_DISABLED);
    }
}

lv_point_t calibrationTargetPosition(const std::size_t stepIndex, const int screenWidth, const int screenHeight) {
    const lv_coord_t left = kCalibrationTargetInset;
    const lv_coord_t right = screenWidth - kCalibrationTargetInset - kCalibrationTargetOuterSize;
    const lv_coord_t top = kCalibrationTargetInset + 20;
    const lv_coord_t bottom = screenHeight - kCalibrationTargetInset - kCalibrationTargetOuterSize;

    switch (stepIndex) {
        case 0:
            return {left, top};
        case 1:
            return {right, top};
        case 2:
            return {right, bottom};
        case 3:
        default:
            return {left, bottom};
    }
}

bool extrapolateCalibrationBounds(const float rawLow,
                                  const float rawHigh,
                                  const float screenLow,
                                  const float screenHigh,
                                  const float fullHigh,
                                  uint16_t* const outMin,
                                  uint16_t* const outMax) {
    if (outMin == nullptr || outMax == nullptr || rawHigh <= rawLow || screenHigh <= screenLow || fullHigh <= 0.0f) {
        return false;
    }

    const float screenSpan = screenHigh - screenLow;
    const float rawSpan = rawHigh - rawLow;
    const float rawMin = rawLow - ((screenLow * rawSpan) / screenSpan);
    const float rawMax = rawLow + (((fullHigh - screenLow) * rawSpan) / screenSpan);
    if (rawMax <= rawMin) {
        return false;
    }

    const int boundedMin = static_cast<int>(std::lround(std::clamp(rawMin, 0.0f, fullHigh)));
    const int boundedMax = static_cast<int>(std::lround(std::clamp(rawMax, 0.0f, fullHigh)));
    if (boundedMax <= boundedMin) {
        return false;
    }

    *outMin = static_cast<uint16_t>(boundedMin);
    *outMax = static_cast<uint16_t>(boundedMax);
    return true;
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
            if (activeView_ == View::Settings) {
                noteSettingsInteraction();
            }
            navigateBackFromActiveView("Panel");
        }
    }

    if (activeView_ == View::Settings) {
        const AppState previousState = lastState_;
        lastState_ = state;

        if (settingsMenu_ != nullptr) {
            lv_obj_t* const currentPage = lv_menu_get_cur_main_page(settingsMenu_);
            if (currentPage == settingsLightsPage_) {
                if (!lightsSettingsEqual(previousState, state)) {
                    refreshSettingsLightsPage(lastState_);
                }
            } else if (!displayedStateEquals(previousState, state)) {
                refreshActiveSettingsPage(lastState_);
            }
        }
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
    if (activeView_ == View::Eq) {
        syncEqSlidersFromState(state);
        syncEqPresetDropdown(state);
    }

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
    const uint32_t nowMs = static_cast<uint32_t>(xTaskGetTickCount() * portTICK_PERIOD_MS);
    if (activeView_ == View::Main) {
        refreshBtProgressBar(lastState_, nowMs);
        refreshBtProgressLabels(lastState_, nowMs);
        refreshBtTransportOverlay(lastState_, nowMs);
        updateMainFanAnimation(nowMs);
    } else if (activeView_ == View::Eq) {
        updateEqNavigationCueAnimation();
    }
    updatePairingFlow(nowMs);
    updateCalibrationFlow();

    if (activeView_ == View::Eq && (nowMs - lastEqInteractionMs_) >= kEqInactivityTimeoutMs) {
        navigateBackFromActiveView("EQ idle");
        lastEqInteractionMs_ = nowMs;
    }
    if (activeView_ == View::Settings && (nowMs - lastSettingsInteractionMs_) >= kSettingsInactivityTimeoutMs) {
        if (settingsMenu_ != nullptr) {
            lv_menu_clear_history(settingsMenu_);
            if (settingsRootPage_ != nullptr) {
                lv_menu_set_page(settingsMenu_, settingsRootPage_);
            }
        }
        setActiveView(View::Main);
        recordUiAction("Settings idle");
        lastSettingsInteractionMs_ = nowMs;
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

    if (!self->display_->drawBitmap(area->x1, area->y1, area->x2 + 1, area->y2 + 1, pixelMap)) {
        lv_display_flush_ready(display);
        return;
    }

    lv_display_flush_ready(display);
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

    if (self->calibrationActive_) {
        self->touchPressed_ = false;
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
        if (self->activeView_ == View::Settings) {
            self->noteSettingsInteraction();
        }
        self->lastTouchX_ = point.x;
        self->lastTouchY_ = point.y;
        data->point.x = point.x;
        data->point.y = point.y;
        data->state = LV_INDEV_STATE_PRESSED;
    } else {
        data->state = LV_INDEV_STATE_RELEASED;
    }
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

void LvglUi::onSettingsPairButtonClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr) {
        return;
    }

    self->startPairingFlow();
}

void LvglUi::onSettingsPairCancelButtonClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr) {
        return;
    }

    self->cancelPairingFlow("Pairing cancelled.", true, true);
    self->recordUiAction("Pair stop");
}

void LvglUi::onSettingsCalibrationButtonClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr) {
        return;
    }

    self->startCalibrationFlow();
}

void LvglUi::onSettingsLightsSwitchChanged(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr || self->settingsLightsSwitch_ == nullptr || self->settingsLightsSyncing_) {
        return;
    }

    if (lv_event_get_code(event) != LV_EVENT_CLICKED) {
        return;
    }
    if (!self->acceptSettingsLightCommand(kSettingsLightModeCommandMinIntervalMs)) {
        return;
    }

    Command command {};
    command.type = CommandType::SetLightsEnabled;
    command.enabled = !self->lastState_.settings.lightsEnabled;
    self->postCommand(command);
    self->noteSettingsInteraction();
    self->recordUiAction(command.enabled ? "Lights on" : "Lights off");
}

void LvglUi::onSettingsLightModeSwitchChanged(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr || self->settingsLightsSyncing_) {
        return;
    }

    if (lv_event_get_code(event) != LV_EVENT_CLICKED) {
        return;
    }

    auto* target = lv_event_get_current_target_obj(event);
    if (target == nullptr) {
        return;
    }

    Command command {};
    command.type = CommandType::SetLightMode;
    if (target == self->settingsColorModeSwitch_) {
        command.lightMode = LightMode::Color;
    } else if (target == self->settingsRainbowModeSwitch_) {
        command.lightMode = LightMode::Rainbow;
    } else {
        command.lightMode = LightMode::Temperature;
    }
    if (command.lightMode == self->lastState_.settings.lightMode) {
        return;
    }
    if (!self->acceptSettingsLightCommand(kSettingsLightModeCommandMinIntervalMs)) {
        return;
    }

    self->postCommand(command);
    self->noteSettingsInteraction();
    self->recordUiAction(toString(command.lightMode));
}

void LvglUi::onSettingsColorStepClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr || lv_event_get_code(event) != LV_EVENT_CLICKED) {
        return;
    }
    if (!self->acceptSettingsLightCommand(kSettingsLightValueCommandMinIntervalMs)) {
        return;
    }

    Command command {};
    command.type = CommandType::SetFixedLightHue;
    command.fixedLightHue = static_cast<uint8_t>(self->lastState_.settings.fixedLightHue + 16U);
    self->postCommand(command);
    self->noteSettingsInteraction();
    self->recordUiAction("Color hue");
}

void LvglUi::onSettingsRainbowSpeedStepClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr || lv_event_get_code(event) != LV_EVENT_CLICKED) {
        return;
    }
    if (!self->acceptSettingsLightCommand(kSettingsLightValueCommandMinIntervalMs)) {
        return;
    }

    const uint8_t current = self->lastState_.settings.rainbowSpeed;
    uint8_t next = 25U;
    if (current < 25U) {
        next = 25U;
    } else if (current < 50U) {
        next = 50U;
    } else if (current < 75U) {
        next = 75U;
    } else if (current < 100U) {
        next = 100U;
    }

    Command command {};
    command.type = CommandType::SetRainbowSpeed;
    command.rainbowSpeed = next;
    self->postCommand(command);
    self->noteSettingsInteraction();
    self->recordUiAction("Rainbow speed");
}

void LvglUi::onSettingsColorSliderEvent(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr || self->settingsColorSlider_ == nullptr || self->settingsLightsSyncing_) {
        return;
    }

    const lv_event_code_t code = lv_event_get_code(event);
    if (code != LV_EVENT_VALUE_CHANGED && code != LV_EVENT_RELEASED) {
        return;
    }

    const uint8_t hue =
        static_cast<uint8_t>(std::clamp<int32_t>(lv_slider_get_value(self->settingsColorSlider_), 0, 255));
    self->refreshSettingsColorPreview(hue);
    self->noteSettingsInteraction();

    if (code == LV_EVENT_RELEASED) {
        Command command {};
        command.type = CommandType::SetFixedLightHue;
        command.fixedLightHue = hue;
        self->postCommand(command);
        self->recordUiAction("Color hue");
    }
}

void LvglUi::onSettingsRainbowSpeedSliderEvent(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr || self->settingsRainbowSpeedSlider_ == nullptr || self->settingsLightsSyncing_) {
        return;
    }

    const lv_event_code_t code = lv_event_get_code(event);
    if (code != LV_EVENT_VALUE_CHANGED && code != LV_EVENT_RELEASED) {
        return;
    }

    const uint8_t speed =
        static_cast<uint8_t>(std::clamp<int32_t>(lv_slider_get_value(self->settingsRainbowSpeedSlider_), 1, 100));
    char text[24] = {};
    std::snprintf(text, sizeof(text), "Speed %u%%", static_cast<unsigned>(speed));
    setLabelTextIfChanged(self->settingsRainbowSpeedLabel_, text);
    self->noteSettingsInteraction();

    if (code == LV_EVENT_RELEASED) {
        Command command {};
        command.type = CommandType::SetRainbowSpeed;
        command.rainbowSpeed = speed;
        self->postCommand(command);
        self->recordUiAction("Rainbow speed");
    }
}

void LvglUi::onEqBackButtonClicked(lv_event_t* event) {
    auto* self = static_cast<LvglUi*>(lv_event_get_user_data(event));
    if (self == nullptr) {
        return;
    }

    self->noteEqInteraction();
    self->navigateBackFromActiveView("Back");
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
    const int mainVolumeSliderWidth =
        screenWidth - ((kScreenMargin + kMainNudgeButtonWidth + kMainVolumeButtonGap) * 2);
    const int mainTopReservedWidth = std::max(kMainTopButtonSize, kMainTopLeftStatusWidth) + kMainDeviceNameGap;
    const int mainDeviceNameWidth = screenWidth - ((kScreenMargin * 2) + (mainTopReservedWidth * 2));
    const int mainMetadataWidth = screenWidth - (kScreenMargin * 2);
    const int mainProgressWidth =
        screenWidth - ((kScreenMargin + kMainProgressTimeWidth + kMainProgressTimeGap) * 2);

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

    mainTemperatureStem_ = lv_obj_create(mainPanel_);
    lv_obj_set_size(mainTemperatureStem_, kMainTempStemWidth, kMainTempStemHeight);
    lv_obj_align(mainTemperatureStem_, LV_ALIGN_TOP_LEFT, kMainTempStemX, kMainTempStemY);
    lv_obj_set_style_bg_opa(mainTemperatureStem_, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(mainTemperatureStem_, lv_color_hex(0x2C7CFF), 0);
    lv_obj_set_style_border_width(mainTemperatureStem_, 0, 0);
    lv_obj_set_style_radius(mainTemperatureStem_, kMainTempStemWidth, 0);
    lv_obj_set_style_pad_all(mainTemperatureStem_, 0, 0);
    lv_obj_clear_flag(mainTemperatureStem_, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_clear_flag(mainTemperatureStem_, LV_OBJ_FLAG_CLICKABLE);

    mainTemperatureBulb_ = lv_obj_create(mainPanel_);
    lv_obj_set_size(mainTemperatureBulb_, kMainTempBulbSize, kMainTempBulbSize);
    lv_obj_align(mainTemperatureBulb_, LV_ALIGN_TOP_LEFT, kMainTempBulbX, kMainTempBulbY);
    lv_obj_set_style_bg_opa(mainTemperatureBulb_, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(mainTemperatureBulb_, lv_color_hex(0x2C7CFF), 0);
    lv_obj_set_style_border_width(mainTemperatureBulb_, 0, 0);
    lv_obj_set_style_radius(mainTemperatureBulb_, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_pad_all(mainTemperatureBulb_, 0, 0);
    lv_obj_clear_flag(mainTemperatureBulb_, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_clear_flag(mainTemperatureBulb_, LV_OBJ_FLAG_CLICKABLE);

    mainTemperatureHighlight_ = lv_obj_create(mainPanel_);
    lv_obj_set_size(mainTemperatureHighlight_, kMainTempHighlightWidth, kMainTempHighlightHeight);
    lv_obj_align(mainTemperatureHighlight_,
                 LV_ALIGN_TOP_LEFT,
                 kMainTempHighlightX,
                 kMainTempHighlightY);
    lv_obj_set_style_bg_opa(mainTemperatureHighlight_, LV_OPA_50, 0);
    lv_obj_set_style_bg_color(mainTemperatureHighlight_, lv_color_hex(0xEAF1F8), 0);
    lv_obj_set_style_border_width(mainTemperatureHighlight_, 0, 0);
    lv_obj_set_style_radius(mainTemperatureHighlight_, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_pad_all(mainTemperatureHighlight_, 0, 0);
    lv_obj_clear_flag(mainTemperatureHighlight_, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_clear_flag(mainTemperatureHighlight_, LV_OBJ_FLAG_CLICKABLE);

    mainTemperatureLabel_ = lv_label_create(mainPanel_);
    lv_obj_set_width(mainTemperatureLabel_, kMainTempLabelWidth);
    lv_obj_align(mainTemperatureLabel_, LV_ALIGN_TOP_LEFT, kMainTempLabelX, kMainTempLabelY);
#if defined(LV_FONT_MONTSERRAT_10) && LV_FONT_MONTSERRAT_10
    lv_obj_set_style_text_font(mainTemperatureLabel_, &lv_font_montserrat_10, 0);
#else
    lv_obj_set_style_text_font(mainTemperatureLabel_, &lv_font_montserrat_12_latin_ext, 0);
#endif
    lv_obj_set_style_text_color(mainTemperatureLabel_, lv_color_hex(0xCBD9E6), 0);
    lv_obj_set_style_text_line_space(mainTemperatureLabel_, 0, 0);
    lv_label_set_text_static(mainTemperatureLabel_, "TL--C\nTR--C\nTB--C");

    lv_obj_t* mainFanIcon = lv_obj_create(mainPanel_);
    lv_obj_set_size(mainFanIcon, kMainFanIconSize, kMainFanIconSize);
    lv_obj_align(mainFanIcon, LV_ALIGN_TOP_LEFT, kMainFanIconX, kMainFanIconY);
    lv_obj_set_style_bg_opa(mainFanIcon, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(mainFanIcon, 0, 0);
    lv_obj_set_style_radius(mainFanIcon, 0, 0);
    lv_obj_set_style_pad_all(mainFanIcon, 0, 0);
    lv_obj_clear_flag(mainFanIcon, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_clear_flag(mainFanIcon, LV_OBJ_FLAG_CLICKABLE);

    const lv_color_t idleFanColor = lv_color_hex(0x52606C);
    for (std::size_t index = 0; index < mainFanBlades_.size(); ++index) {
        mainFanBlades_[index] = lv_obj_create(mainFanIcon);
        lv_obj_set_size(mainFanBlades_[index], kMainFanBladeWidth, kMainFanBladeHeight);
        lv_obj_set_pos(mainFanBlades_[index],
                       kMainFanIconCenter,
                       kMainFanIconCenter - (kMainFanBladeHeight / 2));
        styleMainFanPart(mainFanBlades_[index], idleFanColor, LV_RADIUS_CIRCLE);
        lv_obj_set_style_transform_pivot_x(mainFanBlades_[index], 0, 0);
        lv_obj_set_style_transform_pivot_y(mainFanBlades_[index], kMainFanBladeHeight / 2, 0);
    }

    mainFanHub_ = lv_obj_create(mainFanIcon);
    lv_obj_set_size(mainFanHub_, kMainFanHubSize, kMainFanHubSize);
    lv_obj_set_pos(mainFanHub_,
                   kMainFanIconCenter - (kMainFanHubSize / 2),
                   kMainFanIconCenter - (kMainFanHubSize / 2));
    styleMainFanPart(mainFanHub_, idleFanColor, LV_RADIUS_CIRCLE);
    lv_obj_move_foreground(mainFanHub_);
    setMainFanBladePhase(0);

    mainFanRpmLabel_ = lv_label_create(mainPanel_);
    lv_obj_set_width(mainFanRpmLabel_, kMainFanRpmWidth);
    lv_obj_align(mainFanRpmLabel_, LV_ALIGN_TOP_LEFT, kMainFanRpmX, kMainFanStatusY);
#if defined(LV_FONT_MONTSERRAT_10) && LV_FONT_MONTSERRAT_10
    lv_obj_set_style_text_font(mainFanRpmLabel_, &lv_font_montserrat_10, 0);
#else
    lv_obj_set_style_text_font(mainFanRpmLabel_, &lv_font_montserrat_12_latin_ext, 0);
#endif
    lv_obj_set_style_text_color(mainFanRpmLabel_, lv_color_hex(0x6B7784), 0);
    lv_label_set_text_static(mainFanRpmLabel_, "-- rpm");

    mainSettingsButton_ = lv_button_create(mainPanel_);
    lv_obj_set_size(mainSettingsButton_, kMainTopButtonSize, kMainTopButtonSize);
    lv_obj_align(mainSettingsButton_, LV_ALIGN_TOP_RIGHT, -kScreenMargin, kMainTopButtonY);
    styleFlatControlButton(mainSettingsButton_, lv_color_hex(0x18212A), lv_color_hex(0x4A6175), 18);
    lv_obj_add_event_cb(mainSettingsButton_, &LvglUi::onSettingsButtonClicked, LV_EVENT_CLICKED, this);
    lv_obj_t* settingsButtonLabel = lv_label_create(mainSettingsButton_);
    lv_label_set_text_static(settingsButtonLabel, LV_SYMBOL_SETTINGS);
    lv_obj_center(settingsButtonLabel);

    mainDeviceNameClip_ = lv_obj_create(mainPanel_);
    lv_obj_set_size(mainDeviceNameClip_, mainDeviceNameWidth, kMainDeviceNameHeight);
    lv_obj_align(mainDeviceNameClip_, LV_ALIGN_TOP_MID, 0, kMainDeviceNameTop);
    lv_obj_set_style_bg_opa(mainDeviceNameClip_, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(mainDeviceNameClip_, 0, 0);
    lv_obj_set_style_radius(mainDeviceNameClip_, 0, 0);
    lv_obj_set_style_pad_all(mainDeviceNameClip_, 0, 0);
    lv_obj_set_scrollbar_mode(mainDeviceNameClip_, LV_SCROLLBAR_MODE_OFF);
    lv_obj_clear_flag(mainDeviceNameClip_, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(mainDeviceNameClip_, LV_OBJ_FLAG_HIDDEN);

    mainDeviceNameLabel_ = lv_label_create(mainDeviceNameClip_);
    lv_obj_set_width(mainDeviceNameLabel_, mainDeviceNameWidth);
    lv_obj_align(mainDeviceNameLabel_, LV_ALIGN_CENTER, 0, 0);
    lv_label_set_long_mode(mainDeviceNameLabel_, LV_LABEL_LONG_MODE_SCROLL_CIRCULAR);
    lv_obj_set_style_text_align(mainDeviceNameLabel_, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(mainDeviceNameLabel_, lv_color_hex(0xB7C8D9), 0);
    lv_obj_set_style_text_font(mainDeviceNameLabel_, &lv_font_montserrat_12_latin_ext, 0);

    mainVolumeSlider_ = lv_slider_create(mainPanel_);
    lv_obj_set_size(mainVolumeSlider_, mainVolumeSliderWidth, kMainSliderHeight);
    lv_obj_align(mainVolumeSlider_, LV_ALIGN_TOP_MID, 0, kMainCenterSliderTop);
    lv_slider_set_range(mainVolumeSlider_, 0, kMainVolumeSliderMax);
    lv_obj_set_style_radius(mainVolumeSlider_, kMainSliderHeight / 2, 0);
    lv_obj_set_style_bg_color(mainVolumeSlider_, lv_color_hex(0x202B36), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(mainVolumeSlider_, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_bg_color(mainVolumeSlider_, lv_color_hex(0x275E9A), LV_PART_INDICATOR);
    lv_obj_set_style_bg_grad_dir(mainVolumeSlider_, LV_GRAD_DIR_NONE, LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(mainVolumeSlider_, LV_OPA_COVER, LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(mainVolumeSlider_, lv_color_hex(0xEAF1F8), LV_PART_KNOB);
    lv_obj_set_style_bg_opa(mainVolumeSlider_, LV_OPA_COVER, LV_PART_KNOB);
    lv_obj_set_style_border_width(mainVolumeSlider_, 0, LV_PART_KNOB);
    lv_obj_set_style_shadow_width(mainVolumeSlider_, 0, LV_PART_KNOB);
    lv_obj_add_event_cb(mainVolumeSlider_, &LvglUi::onVolumeSliderEvent, LV_EVENT_VALUE_CHANGED, this);
    lv_obj_add_event_cb(mainVolumeSlider_, &LvglUi::onVolumeSliderEvent, LV_EVENT_RELEASED, this);

    mainVolumeLabel_ = lv_label_create(mainPanel_);
    lv_obj_set_width(mainVolumeLabel_, kMainVolumeLabelWidth);
    lv_obj_align_to(mainVolumeLabel_, mainVolumeSlider_, LV_ALIGN_OUT_TOP_MID, 0, -kMainVolumeLabelGap);
    lv_obj_set_style_text_align(mainVolumeLabel_, LV_TEXT_ALIGN_CENTER, 0);
#if defined(LV_FONT_MONTSERRAT_20) && LV_FONT_MONTSERRAT_20
    lv_obj_set_style_text_font(mainVolumeLabel_, &lv_font_montserrat_20, 0);
#endif

    mainVolumeMinusButton_ = lv_button_create(mainPanel_);
    lv_obj_set_size(mainVolumeMinusButton_, kMainNudgeButtonWidth, kMainNudgeButtonHeight);
    lv_obj_align_to(mainVolumeMinusButton_, mainVolumeSlider_, LV_ALIGN_OUT_LEFT_MID, -kMainVolumeButtonGap, 0);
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
    lv_obj_align_to(mainVolumePlusButton_, mainVolumeSlider_, LV_ALIGN_OUT_RIGHT_MID, kMainVolumeButtonGap, 0);
    styleFlatControlButton(mainVolumePlusButton_, lv_color_hex(0x1A2530), lv_color_hex(0x314252), 16);
    lv_obj_add_event_cb(mainVolumePlusButton_, &LvglUi::onMainVolumeNudgeButtonClicked, LV_EVENT_CLICKED, this);
    lv_obj_add_event_cb(mainVolumePlusButton_,
                        &LvglUi::onMainVolumeNudgeButtonClicked,
                        LV_EVENT_LONG_PRESSED_REPEAT,
                        this);
    lv_obj_t* mainVolumePlusLabel = lv_label_create(mainVolumePlusButton_);
    lv_label_set_text_static(mainVolumePlusLabel, "+");
    lv_obj_center(mainVolumePlusLabel);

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

    mainMuteButton_ = lv_button_create(mainPanel_);
    lv_obj_set_size(mainMuteButton_, kMainSideButtonWidth, kMainSideButtonHeight);
    lv_obj_align_to(mainMuteButton_, mainSourceSwitch_, LV_ALIGN_OUT_LEFT_MID, -kMainSourceSideButtonGap, 0);
    styleFlatControlButton(mainMuteButton_, lv_color_hex(0x1A2530), lv_color_hex(0x314252), 18);
    lv_obj_add_event_cb(mainMuteButton_, &LvglUi::onMuteButtonClicked, LV_EVENT_CLICKED, this);
    mainMuteButtonLabel_ = lv_label_create(mainMuteButton_);
    lv_label_set_text_static(mainMuteButtonLabel_, "Mute");
    lv_obj_center(mainMuteButtonLabel_);

    mainEqButton_ = lv_button_create(mainPanel_);
    lv_obj_set_size(mainEqButton_, kMainSideButtonWidth, kMainSideButtonHeight);
    lv_obj_align_to(mainEqButton_, mainSourceSwitch_, LV_ALIGN_OUT_RIGHT_MID, kMainSourceSideButtonGap, 0);
    styleFlatControlButton(mainEqButton_, lv_color_hex(0x1A2530), lv_color_hex(0x314252), 18);
    lv_obj_add_event_cb(mainEqButton_, &LvglUi::onEqButtonClicked, LV_EVENT_CLICKED, this);
    lv_obj_t* mainEqButtonLabel = lv_label_create(mainEqButton_);
    lv_label_set_text_static(mainEqButtonLabel, "EQ");
    lv_obj_center(mainEqButtonLabel);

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

    mainProgressBar_ = lv_bar_create(mainPanel_);
    lv_obj_set_size(mainProgressBar_, mainProgressWidth, kMainProgressHeight);
    lv_obj_align(mainProgressBar_, LV_ALIGN_BOTTOM_MID, 0, -kMainMetadataBottomInset);
    lv_bar_set_range(mainProgressBar_, 0, 100);
    lv_obj_set_style_radius(mainProgressBar_, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(mainProgressBar_, 0, LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(mainProgressBar_, lv_color_hex(0x12253A), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(mainProgressBar_, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(mainProgressBar_, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(mainProgressBar_, 0, LV_PART_MAIN);
    lv_obj_set_style_bg_color(mainProgressBar_, lv_color_hex(0x204B73), LV_PART_INDICATOR);
    lv_obj_set_style_bg_grad_dir(mainProgressBar_, LV_GRAD_DIR_NONE, LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(mainProgressBar_, LV_OPA_COVER, LV_PART_INDICATOR);
    lv_obj_add_flag(mainProgressBar_, LV_OBJ_FLAG_HIDDEN);

    mainProgressElapsedLabel_ = lv_label_create(mainPanel_);
    lv_obj_set_width(mainProgressElapsedLabel_, kMainProgressTimeWidth);
    lv_obj_align_to(mainProgressElapsedLabel_, mainProgressBar_, LV_ALIGN_OUT_LEFT_MID, -kMainProgressTimeGap, 0);
    lv_obj_set_style_text_align(mainProgressElapsedLabel_, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_style_text_color(mainProgressElapsedLabel_, lv_color_hex(0xA9BCD0), 0);
#if defined(LV_FONT_MONTSERRAT_12) && LV_FONT_MONTSERRAT_12
    lv_obj_set_style_text_font(mainProgressElapsedLabel_, &lv_font_montserrat_12, 0);
#endif
    lv_label_set_text_static(mainProgressElapsedLabel_, "--:--");
    lv_obj_add_flag(mainProgressElapsedLabel_, LV_OBJ_FLAG_HIDDEN);

    mainProgressTotalLabel_ = lv_label_create(mainPanel_);
    lv_obj_set_width(mainProgressTotalLabel_, kMainProgressTimeWidth);
    lv_obj_align_to(mainProgressTotalLabel_, mainProgressBar_, LV_ALIGN_OUT_RIGHT_MID, kMainProgressTimeGap, 0);
    lv_obj_set_style_text_align(mainProgressTotalLabel_, LV_TEXT_ALIGN_LEFT, 0);
    lv_obj_set_style_text_color(mainProgressTotalLabel_, lv_color_hex(0xA9BCD0), 0);
#if defined(LV_FONT_MONTSERRAT_12) && LV_FONT_MONTSERRAT_12
    lv_obj_set_style_text_font(mainProgressTotalLabel_, &lv_font_montserrat_12, 0);
#endif
    lv_label_set_text_static(mainProgressTotalLabel_, "--:--");
    lv_obj_add_flag(mainProgressTotalLabel_, LV_OBJ_FLAG_HIDDEN);

    mainProgressOverlay_ = lv_label_create(mainPanel_);
    lv_label_set_text_static(mainProgressOverlay_, LV_SYMBOL_PLAY);
    lv_obj_set_style_text_color(mainProgressOverlay_, lv_color_hex(0xF7FBFF), 0);
#if defined(LV_FONT_MONTSERRAT_12) && LV_FONT_MONTSERRAT_12
    lv_obj_set_style_text_font(mainProgressOverlay_, &lv_font_montserrat_12, 0);
#endif
    lv_obj_align_to(mainProgressOverlay_, mainProgressBar_, LV_ALIGN_CENTER, 0, 0);
    lv_obj_add_flag(mainProgressOverlay_, LV_OBJ_FLAG_HIDDEN);
    mainProgressOverlayLabel_ = mainProgressOverlay_;

    mainMetadataClip_ = lv_obj_create(mainPanel_);
    lv_obj_set_size(mainMetadataClip_, mainMetadataWidth, kMainMetadataHeight);
    lv_obj_align(mainMetadataClip_,
                 LV_ALIGN_BOTTOM_MID,
                 0,
                 -(kMainMetadataBottomInset + kMainProgressHeight + kMainProgressBottomGap));
    lv_obj_set_style_bg_opa(mainMetadataClip_, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(mainMetadataClip_, 0, 0);
    lv_obj_set_style_radius(mainMetadataClip_, 0, 0);
    lv_obj_set_style_pad_all(mainMetadataClip_, 0, 0);
    lv_obj_set_scrollbar_mode(mainMetadataClip_, LV_SCROLLBAR_MODE_OFF);
    lv_obj_clear_flag(mainMetadataClip_, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(mainMetadataClip_, LV_OBJ_FLAG_HIDDEN);

    mainMetadataLabel_ = lv_label_create(mainMetadataClip_);
    lv_obj_set_width(mainMetadataLabel_, mainMetadataWidth);
    lv_obj_align(mainMetadataLabel_, LV_ALIGN_CENTER, 0, 0);
    lv_label_set_long_mode(mainMetadataLabel_, LV_LABEL_LONG_MODE_SCROLL_CIRCULAR);
    lv_obj_set_style_text_align(mainMetadataLabel_, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(mainMetadataLabel_, lv_color_hex(0xD2DDE8), 0);
    lv_obj_set_style_text_font(mainMetadataLabel_, &lv_font_montserrat_12_latin_ext, 0);

    eqPanel_ = lv_obj_create(screen);
    lv_obj_set_size(eqPanel_, screenWidth, screenHeight);
    lv_obj_align(eqPanel_, LV_ALIGN_TOP_LEFT, 0, 0);
    lv_obj_set_style_bg_opa(eqPanel_, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(eqPanel_, 0, 0);
    lv_obj_set_style_radius(eqPanel_, 0, 0);
    lv_obj_set_style_pad_all(eqPanel_, 0, 0);
    lv_obj_set_scrollbar_mode(eqPanel_, LV_SCROLLBAR_MODE_OFF);
    lv_obj_clear_flag(eqPanel_, LV_OBJ_FLAG_SCROLLABLE);

    eqBackButton_ = lv_button_create(eqPanel_);
    lv_obj_set_size(eqBackButton_, kEqBackButtonWidth, kSettingsBackButtonHeight);
    lv_obj_align(eqBackButton_, LV_ALIGN_TOP_LEFT, kScreenMargin, kEqHeaderButtonY);
    styleFlatControlButton(eqBackButton_, lv_color_hex(0x18212A), lv_color_hex(0x4A6175), 16);
    lv_obj_set_style_pad_hor(eqBackButton_, 8, 0);
    lv_obj_set_style_pad_ver(eqBackButton_, 4, 0);
    lv_obj_set_flex_flow(eqBackButton_, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(eqBackButton_, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    eqBackArrowLabel_ = lv_label_create(eqBackButton_);
    lv_label_set_text_static(eqBackArrowLabel_, LV_SYMBOL_LEFT);
    lv_obj_set_style_pad_right(eqBackArrowLabel_, 6, 0);
    lv_obj_set_style_text_color(eqBackArrowLabel_, lv_color_hex(0x2F7CFF), 0);
    lv_obj_set_style_text_opa(eqBackArrowLabel_, LV_OPA_COVER, 0);
#if defined(LV_FONT_MONTSERRAT_20) && LV_FONT_MONTSERRAT_20
    lv_obj_set_style_text_font(eqBackArrowLabel_, &lv_font_montserrat_20, 0);
#endif
    lv_obj_t* eqBackLabel = lv_label_create(eqBackButton_);
    lv_label_set_text_static(eqBackLabel, "Back");
    lv_obj_add_event_cb(eqBackButton_, &LvglUi::onEqBackButtonClicked, LV_EVENT_CLICKED, this);

    eqToggleSwitch_ = lv_switch_create(eqPanel_);
    lv_obj_set_size(eqToggleSwitch_, 56, 30);
    lv_obj_align(eqToggleSwitch_, LV_ALIGN_TOP_RIGHT, -kScreenMargin, kEqHeaderButtonY);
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
        int axisYOffset = -8;
        if (markDb > 0.0f) {
            axisYOffset += 4;
        } else if (markDb < 0.0f) {
            axisYOffset -= 4;
        }
        lv_obj_align(axisLabel, LV_ALIGN_TOP_LEFT, kEqAxisLabelX, eqAxisYForDb(markDb) + axisYOffset);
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
        lv_obj_set_style_pad_right(settingsHeader, kSettingsBackButtonWidth, 0);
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
        settingsBackArrowLabel_ = lv_label_create(settingsBackButton_);
        lv_label_set_text_static(settingsBackArrowLabel_, LV_SYMBOL_LEFT);
        lv_obj_set_style_pad_right(settingsBackArrowLabel_, 6, 0);
        lv_obj_set_style_text_color(settingsBackArrowLabel_, lv_color_hex(0x2F7CFF), 0);
        lv_obj_set_style_text_opa(settingsBackArrowLabel_, LV_OPA_COVER, 0);
#if defined(LV_FONT_MONTSERRAT_20) && LV_FONT_MONTSERRAT_20
        lv_obj_set_style_text_font(settingsBackArrowLabel_, &lv_font_montserrat_20, 0);
#endif
        lv_obj_t* settingsBackLabel = lv_label_create(settingsBackButton_);
        lv_label_set_text_static(settingsBackLabel, "Back");
        lv_obj_add_event_cb(settingsBackButton_, &LvglUi::onSettingsBackButtonClicked, LV_EVENT_CLICKED, this);
    }
    if (settingsHeader != nullptr) {
        settingsHeaderTitleLabel_ = lv_obj_get_child(settingsHeader, 1);
        if (settingsHeaderTitleLabel_ != nullptr) {
            lv_obj_set_flex_grow(settingsHeaderTitleLabel_, 1);
            lv_obj_set_style_text_align(settingsHeaderTitleLabel_, LV_TEXT_ALIGN_CENTER, 0);
        }
    }

    settingsRootPage_ = lv_menu_page_create(settingsMenu_, "Settings");
    lv_obj_set_style_bg_color(settingsRootPage_, lv_color_hex(0x0B1117), 0);
    lv_obj_set_style_bg_opa(settingsRootPage_, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(settingsRootPage_, 0, 0);
    lv_obj_set_style_pad_hor(settingsRootPage_, kSettingsPagePadding, 0);

    lv_obj_t* pairPage = lv_menu_page_create(settingsMenu_, "Pair device");
    lv_obj_t* calibrationPage = lv_menu_page_create(settingsMenu_, "Touch calibration");
    lv_obj_t* lightsPage = lv_menu_page_create(settingsMenu_, "Lights");
    lv_obj_t* diagnosticsPage = lv_menu_page_create(settingsMenu_, "Diagnostics");
    lv_obj_t* aboutPage = lv_menu_page_create(settingsMenu_, "About / system");
    settingsPairPage_ = pairPage;
    settingsCalibrationPage_ = calibrationPage;
    settingsLightsPage_ = lightsPage;
    settingsDiagnosticsPage_ = diagnosticsPage;
    settingsAboutPage_ = aboutPage;

    const std::array<lv_obj_t*, 5> settingsPages = {pairPage, calibrationPage, lightsPage, diagnosticsPage, aboutPage};
    for (lv_obj_t* page : settingsPages) {
        lv_obj_set_style_bg_color(page, lv_color_hex(0x0B1117), 0);
        lv_obj_set_style_bg_opa(page, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(page, 0, 0);
        lv_obj_set_style_pad_hor(page, kSettingsPagePadding, 0);
    }

    lv_obj_t* pairSection = lv_menu_section_create(pairPage);
    settingsPairButton_ = lv_button_create(pairSection);
    lv_obj_set_width(settingsPairButton_, LV_PCT(100));
    lv_obj_set_height(settingsPairButton_, kSettingsActionButtonHeight);
    styleFlatControlButton(settingsPairButton_, lv_color_hex(0x1A2A3A), lv_color_hex(0x3A5F84), 16);
    lv_obj_add_event_cb(settingsPairButton_, &LvglUi::onSettingsPairButtonClicked, LV_EVENT_CLICKED, this);
    lv_obj_t* pairButtonLabel = lv_label_create(settingsPairButton_);
    lv_label_set_text_static(pairButtonLabel, "Start pairing");
    lv_obj_center(pairButtonLabel);

    settingsPairStatusLabel_ = lv_label_create(pairSection);
    lv_obj_set_width(settingsPairStatusLabel_, LV_PCT(100));
    lv_label_set_long_mode(settingsPairStatusLabel_, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_style_text_color(settingsPairStatusLabel_, lv_color_hex(0xA9B7C4), 0);
    lv_obj_set_style_pad_top(settingsPairStatusLabel_, 8, 0);

    lv_obj_t* calibrationSection = lv_menu_section_create(calibrationPage);
    settingsCalibrationButton_ = lv_button_create(calibrationSection);
    lv_obj_set_width(settingsCalibrationButton_, LV_PCT(100));
    lv_obj_set_height(settingsCalibrationButton_, kSettingsActionButtonHeight);
    styleFlatControlButton(settingsCalibrationButton_, lv_color_hex(0x1A2A3A), lv_color_hex(0x3A5F84), 16);
    lv_obj_add_event_cb(
        settingsCalibrationButton_, &LvglUi::onSettingsCalibrationButtonClicked, LV_EVENT_CLICKED, this);
    lv_obj_t* calibrationButtonLabel = lv_label_create(settingsCalibrationButton_);
    lv_label_set_text_static(calibrationButtonLabel, "Start calibration");
    lv_obj_center(calibrationButtonLabel);

    settingsCalibrationStatusLabel_ = lv_label_create(calibrationSection);
    lv_obj_set_width(settingsCalibrationStatusLabel_, LV_PCT(100));
    lv_label_set_long_mode(settingsCalibrationStatusLabel_, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_style_text_color(settingsCalibrationStatusLabel_, lv_color_hex(0xA9B7C4), 0);
    lv_obj_set_style_pad_top(settingsCalibrationStatusLabel_, 8, 0);

    createSettingsPlainButton(lightsPage,
                              "Lights",
                              &LvglUi::onSettingsLightsSwitchChanged,
                              this,
                              &settingsLightsSwitch_,
                              &settingsLightsValueLabel_);
    createSettingsPlainButton(lightsPage,
                              "Temperature",
                              &LvglUi::onSettingsLightModeSwitchChanged,
                              this,
                              &settingsTemperatureModeSwitch_,
                              &settingsTemperatureModeValueLabel_);
    createSettingsPlainButton(lightsPage,
                              "Color",
                              &LvglUi::onSettingsLightModeSwitchChanged,
                              this,
                              &settingsColorModeSwitch_,
                              &settingsColorModeValueLabel_);
    createSettingsPlainButton(lightsPage,
                              "Rainbow",
                              &LvglUi::onSettingsLightModeSwitchChanged,
                              this,
                              &settingsRainbowModeSwitch_,
                              &settingsRainbowModeValueLabel_);
    createSettingsPlainButton(lightsPage,
                              "Color value",
                              &LvglUi::onSettingsColorStepClicked,
                              this,
                              nullptr,
                              &settingsColorValueLabel_);
    createSettingsPlainButton(lightsPage,
                              "Rainbow speed",
                              &LvglUi::onSettingsRainbowSpeedStepClicked,
                              this,
                              nullptr,
                              &settingsRainbowSpeedValueLabel_);

    lv_obj_t* aboutPrimarySection = lv_menu_section_create(aboutPage);
    settingsAboutPrimaryLabel_ = lv_label_create(aboutPrimarySection);
    lv_obj_set_width(settingsAboutPrimaryLabel_, LV_PCT(100));
    lv_label_set_long_mode(settingsAboutPrimaryLabel_, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_style_text_color(settingsAboutPrimaryLabel_, lv_color_hex(0xD7E2EC), 0);
    lv_obj_set_style_pad_bottom(settingsAboutPrimaryLabel_, 8, 0);

    lv_obj_t* aboutSecondarySection = lv_menu_section_create(aboutPage);
    settingsAboutSecondaryLabel_ = lv_label_create(aboutSecondarySection);
    lv_obj_set_width(settingsAboutSecondaryLabel_, LV_PCT(100));
    lv_label_set_long_mode(settingsAboutSecondaryLabel_, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_style_text_color(settingsAboutSecondaryLabel_, lv_color_hex(0xD7E2EC), 0);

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
    settingsItem = createSettingsMenuItem(settingsPrimarySection, LV_SYMBOL_EYE_OPEN, "Lights");
    lv_menu_set_load_page_event(settingsMenu_, settingsItem, lightsPage);

    lv_obj_t* settingsSecondarySection = lv_menu_section_create(settingsRootPage_);
    settingsItem = createSettingsMenuItem(settingsSecondarySection, LV_SYMBOL_LIST, "Diagnostics");
    lv_menu_set_load_page_event(settingsMenu_, settingsItem, diagnosticsPage);
    settingsItem = createSettingsMenuItem(settingsSecondarySection, LV_SYMBOL_SETTINGS, "About / system");
    lv_menu_set_load_page_event(settingsMenu_, settingsItem, aboutPage);

    lv_menu_set_page(settingsMenu_, settingsRootPage_);

    pairingOverlay_ = lv_obj_create(settingsPanel_);
    lv_obj_set_size(pairingOverlay_, screenWidth, screenHeight);
    lv_obj_align(pairingOverlay_, LV_ALIGN_TOP_LEFT, 0, 0);
    lv_obj_set_style_bg_color(pairingOverlay_, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(pairingOverlay_, LV_OPA_60, 0);
    lv_obj_set_style_border_width(pairingOverlay_, 0, 0);
    lv_obj_set_style_radius(pairingOverlay_, 0, 0);
    lv_obj_set_style_pad_all(pairingOverlay_, 0, 0);
    lv_obj_clear_flag(pairingOverlay_, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(pairingOverlay_, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t* pairingCard = lv_obj_create(pairingOverlay_);
    lv_obj_set_size(pairingCard, kPairingCardWidth, kPairingCardHeight);
    lv_obj_center(pairingCard);
    lv_obj_set_style_bg_color(pairingCard, lv_color_hex(0x141D26), 0);
    lv_obj_set_style_bg_opa(pairingCard, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(pairingCard, 1, 0);
    lv_obj_set_style_border_color(pairingCard, lv_color_hex(0x2B3947), 0);
    lv_obj_set_style_radius(pairingCard, 18, 0);
    lv_obj_set_style_pad_all(pairingCard, 12, 0);
    lv_obj_clear_flag(pairingCard, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t* pairingTitle = lv_label_create(pairingCard);
    lv_label_set_text_static(pairingTitle, "Pairing...");
    lv_obj_set_style_text_color(pairingTitle, lv_color_hex(0xF2F6FA), 0);
    lv_obj_align(pairingTitle, LV_ALIGN_TOP_MID, 0, 2);

    pairingSpinner_ = lv_spinner_create(pairingCard);
    lv_spinner_set_anim_params(pairingSpinner_, 900, 300);
    lv_obj_set_size(pairingSpinner_, 36, 36);
    lv_obj_align(pairingSpinner_, LV_ALIGN_TOP_MID, 0, 28);
    lv_obj_set_style_arc_width(pairingSpinner_, 4, LV_PART_INDICATOR);
    lv_obj_set_style_arc_color(pairingSpinner_, lv_color_hex(0x3AA7D8), LV_PART_INDICATOR);
    lv_obj_set_style_arc_opa(pairingSpinner_, LV_OPA_COVER, LV_PART_INDICATOR);
    lv_obj_set_style_arc_width(pairingSpinner_, 4, LV_PART_MAIN);
    lv_obj_set_style_arc_color(pairingSpinner_, lv_color_hex(0x27313B), LV_PART_MAIN);
    lv_obj_set_style_arc_opa(pairingSpinner_, LV_OPA_COVER, LV_PART_MAIN);

    pairingStatusLabel_ = lv_label_create(pairingCard);
    lv_obj_set_width(pairingStatusLabel_, kPairingCardWidth - 24);
    lv_label_set_long_mode(pairingStatusLabel_, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_style_text_align(pairingStatusLabel_, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(pairingStatusLabel_, lv_color_hex(0xD7E2EC), 0);
    lv_obj_align(pairingStatusLabel_, LV_ALIGN_TOP_MID, 0, 76);

    pairingCancelButton_ = lv_button_create(pairingCard);
    lv_obj_set_size(pairingCancelButton_, 96, 32);
    lv_obj_align(pairingCancelButton_, LV_ALIGN_BOTTOM_MID, 0, -2);
    styleFlatControlButton(pairingCancelButton_, lv_color_hex(0x1A2530), lv_color_hex(0x314252), 16);
    lv_obj_add_event_cb(pairingCancelButton_, &LvglUi::onSettingsPairCancelButtonClicked, LV_EVENT_CLICKED, this);
    lv_obj_t* pairingCancelLabel = lv_label_create(pairingCancelButton_);
    lv_label_set_text_static(pairingCancelLabel, "Cancel");
    lv_obj_center(pairingCancelLabel);

    calibrationOverlay_ = lv_obj_create(settingsPanel_);
    lv_obj_set_size(calibrationOverlay_, screenWidth, screenHeight);
    lv_obj_align(calibrationOverlay_, LV_ALIGN_TOP_LEFT, 0, 0);
    lv_obj_set_style_bg_color(calibrationOverlay_, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(calibrationOverlay_, LV_OPA_80, 0);
    lv_obj_set_style_border_width(calibrationOverlay_, 0, 0);
    lv_obj_set_style_radius(calibrationOverlay_, 0, 0);
    lv_obj_set_style_pad_all(calibrationOverlay_, 0, 0);
    lv_obj_clear_flag(calibrationOverlay_, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(calibrationOverlay_, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t* calibrationTitle = lv_label_create(calibrationOverlay_);
    lv_label_set_text_static(calibrationTitle, "Touch calibration");
    lv_obj_set_style_text_color(calibrationTitle, lv_color_hex(0xF2F6FA), 0);
#if defined(LV_FONT_MONTSERRAT_20) && LV_FONT_MONTSERRAT_20
    lv_obj_set_style_text_font(calibrationTitle, &lv_font_montserrat_20, 0);
#endif
    lv_obj_align(calibrationTitle, LV_ALIGN_TOP_MID, 0, 16);

    calibrationInstructionLabel_ = lv_label_create(calibrationOverlay_);
    lv_obj_set_width(calibrationInstructionLabel_, screenWidth - 40);
    lv_label_set_long_mode(calibrationInstructionLabel_, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_style_text_align(calibrationInstructionLabel_, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(calibrationInstructionLabel_, lv_color_hex(0xD7E2EC), 0);
    lv_obj_align(calibrationInstructionLabel_, LV_ALIGN_TOP_MID, 0, 52);

    calibrationProgressLabel_ = lv_label_create(calibrationOverlay_);
    lv_obj_set_width(calibrationProgressLabel_, screenWidth - 40);
    lv_obj_set_style_text_align(calibrationProgressLabel_, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(calibrationProgressLabel_, lv_color_hex(0x8FD4FF), 0);
    lv_obj_align(calibrationProgressLabel_, LV_ALIGN_BOTTOM_MID, 0, -16);

    calibrationTargetOuter_ = lv_obj_create(calibrationOverlay_);
    lv_obj_set_size(calibrationTargetOuter_, kCalibrationTargetOuterSize, kCalibrationTargetOuterSize);
    lv_obj_set_style_radius(calibrationTargetOuter_, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_opa(calibrationTargetOuter_, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(calibrationTargetOuter_, 3, 0);
    lv_obj_set_style_border_color(calibrationTargetOuter_, lv_color_hex(0x8FD4FF), 0);
    lv_obj_set_style_shadow_width(calibrationTargetOuter_, 0, 0);
    lv_obj_set_style_pad_all(calibrationTargetOuter_, 0, 0);
    lv_obj_clear_flag(calibrationTargetOuter_, LV_OBJ_FLAG_SCROLLABLE);

    calibrationTargetInner_ = lv_obj_create(calibrationTargetOuter_);
    lv_obj_set_size(calibrationTargetInner_, kCalibrationTargetInnerSize, kCalibrationTargetInnerSize);
    lv_obj_center(calibrationTargetInner_);
    lv_obj_set_style_radius(calibrationTargetInner_, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(calibrationTargetInner_, lv_color_hex(0x3AA7D8), 0);
    lv_obj_set_style_bg_opa(calibrationTargetInner_, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(calibrationTargetInner_, 0, 0);
    lv_obj_set_style_shadow_width(calibrationTargetInner_, 0, 0);
    lv_obj_clear_flag(calibrationTargetInner_, LV_OBJ_FLAG_SCROLLABLE);

    setActiveView(View::Main);
    syncVolumeSliderFromState(lastState_);

    return true;
}

void LvglUi::setActiveView(const View view) {
    const View previousView = activeView_;

    if (previousView == View::Settings && view != View::Settings && pairingActive_) {
        cancelPairingFlow("Pairing cancelled.", true, true);
    }
    if (previousView == View::Settings && view != View::Settings && calibrationActive_) {
        cancelCalibrationFlow("Calibration cancelled.");
    }
    if (previousView == View::Eq && view != View::Eq) {
        closeDropdown(eqPresetDropdown_);
    }
    if (previousView != view && touchIndev_ != nullptr) {
        lv_indev_reset(touchIndev_, nullptr);
        touchPressed_ = false;
    }

    activeView_ = view;

    if (view == View::Eq) {
        noteEqInteraction();
    } else if (view == View::Settings) {
        noteSettingsInteraction();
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
            syncEqSlidersFromState(lastState_);
            syncEqPresetDropdown(lastState_);
            refreshEqLabels(lastState_);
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
            refreshSettingsPairPage(lastState_);
            refreshSettingsCalibrationPage();
            refreshSettingsLightsPage(lastState_);
            refreshSettingsAboutPage();
            refreshSettingsDiagnosticsPage(lastState_);
        } else {
            lv_obj_add_flag(settingsPanel_, LV_OBJ_FLAG_HIDDEN);
        }
    }

    if (view == View::Main) {
        updateStateLabels(lastState_);
    }

    if (initialized_ && commandBus_ != nullptr) {
        const bool navigationWasActive = previousView == View::Eq || previousView == View::Settings;
        const bool navigationIsActive = view == View::Eq || view == View::Settings;
        if (navigationWasActive != navigationIsActive) {
            Command command {};
            command.type = CommandType::SetUiEqScreenActive;
            command.enabled = navigationIsActive;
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

bool LvglUi::acceptSettingsLightCommand(const uint32_t minIntervalMs) {
    const uint32_t nowMs = static_cast<uint32_t>(xTaskGetTickCount() * portTICK_PERIOD_MS);
    if ((nowMs - lastSettingsLightCommandMs_) < minIntervalMs) {
        return false;
    }

    lastSettingsLightCommandMs_ = nowMs;
    return true;
}

void LvglUi::noteEqInteraction() {
    lastEqInteractionMs_ = static_cast<uint32_t>(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

void LvglUi::noteSettingsInteraction() {
    lastSettingsInteractionMs_ = static_cast<uint32_t>(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

void LvglUi::updateEqNavigationCueAnimation() {
    lv_obj_t* navigationArrowLabel = nullptr;
    if (activeView_ == View::Eq) {
        navigationArrowLabel = eqBackArrowLabel_;
    } else if (activeView_ == View::Settings) {
        navigationArrowLabel = settingsBackArrowLabel_;
    }

    if (navigationArrowLabel == nullptr) {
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
    lv_obj_set_style_text_color(navigationArrowLabel, arrowColor, 0);
    lv_obj_set_style_text_opa(navigationArrowLabel, mix, 0);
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
        if (pairingActive_) {
            cancelPairingFlow("Pairing cancelled.", true, true);
            recordUiAction(actionName == nullptr ? "Back" : actionName);
            return;
        }
        if (calibrationActive_) {
            cancelCalibrationFlow("Calibration cancelled.");
            recordUiAction(actionName == nullptr ? "Back" : actionName);
            return;
        }
        if (settingsMenu_ != nullptr && settingsBackButton_ != nullptr &&
            !lv_menu_back_button_is_root(settingsMenu_, settingsBackButton_)) {
            lv_obj_send_event(settingsBackButton_, LV_EVENT_CLICKED, nullptr);
            recordUiAction(actionName == nullptr ? "Back" : actionName);
            return;
        }

        if (settingsMenu_ != nullptr) {
            lv_menu_clear_history(settingsMenu_);
            if (settingsRootPage_ != nullptr) {
                lv_menu_set_page(settingsMenu_, settingsRootPage_);
            }
        }
        setActiveView(View::Main);
        recordUiAction(actionName == nullptr ? "Back" : actionName);
    }
}

void LvglUi::startPairingFlow() {
    if (pairingActive_) {
        setPairingOverlayVisible(true);
        refreshSettingsPairPage(lastState_);
        return;
    }

    if (lastState_.powerState != PowerState::Run || lastState_.faults.any()) {
        refreshSettingsPairPage(lastState_);
        return;
    }

    pairingActive_ = true;
    pairingConnectedAtStart_ = bt_protocol::isConnectedState(lastState_.bluetooth.reportedState);
    pairingObservedPairingState_ = false;
    pairingSourceSwitchPending_ = false;
    pairingModeRequested_ = false;
    pairingStartedMs_ = 0;
    pairingRestoreSource_ = lastState_.selectedSource;
    setPairingOverlayVisible(true);

    if (lastState_.selectedSource != AudioSource::Bluetooth || !lastState_.relay.btPowerEnabled) {
        Command command {};
        command.type = CommandType::SetSource;
        command.source = AudioSource::Bluetooth;
        postCommand(command);
        pairingSourceSwitchPending_ = true;
    } else {
        Command command {};
        command.type = CommandType::SetBtMode;
        command.btMode = bt_protocol::BtMode::Pairing;
        postCommand(command);
        pairingModeRequested_ = true;
        pairingStartedMs_ = static_cast<uint32_t>(xTaskGetTickCount() * portTICK_PERIOD_MS);
    }

    refreshSettingsPairPage(lastState_);
    recordUiAction("Pair start");
}

void LvglUi::updatePairingFlow(const uint32_t nowMs) {
    if (!pairingActive_) {
        return;
    }

    if (lastState_.powerState != PowerState::Run || lastState_.faults.any()) {
        cancelPairingFlow("Pairing stopped.", true, true);
        return;
    }

    if (lastState_.bluetooth.reportedState == bt_protocol::BtState::Pairing) {
        pairingObservedPairingState_ = true;
    }

    if (pairingSourceSwitchPending_ && lastState_.selectedSource == AudioSource::Bluetooth && lastState_.relay.btPowerEnabled) {
        Command command {};
        command.type = CommandType::SetBtMode;
        command.btMode = bt_protocol::BtMode::Pairing;
        postCommand(command);
        pairingSourceSwitchPending_ = false;
        pairingModeRequested_ = true;
        pairingStartedMs_ = nowMs;
    }

    if (pairingModeRequested_ && bt_protocol::isConnectedState(lastState_.bluetooth.reportedState) &&
        (!pairingConnectedAtStart_ || pairingObservedPairingState_)) {
        if (lastState_.selectedSource == AudioSource::Bluetooth && lastState_.relay.btPowerEnabled && !lastState_.faults.any()) {
            Command command {};
            command.type = CommandType::SetBtMode;
            command.btMode = bt_protocol::BtMode::Ready;
            postCommand(command);
        }

        pairingActive_ = false;
        pairingConnectedAtStart_ = false;
        pairingObservedPairingState_ = false;
        pairingSourceSwitchPending_ = false;
        pairingModeRequested_ = false;
        pairingStartedMs_ = 0;
        pairingRestoreSource_ = AudioSource::None;
        setPairingOverlayVisible(false);
        refreshSettingsPairPage(lastState_);
        return;
    }

    if (pairingModeRequested_ && pairingStartedMs_ != 0U && (nowMs - pairingStartedMs_) >= kPairingTimeoutMs) {
        cancelPairingFlow("Pairing timed out.", true, true);
        return;
    }

    refreshSettingsPairPage(lastState_);
}

void LvglUi::cancelPairingFlow(const char* const statusText, const bool restoreSource, const bool requestReadyMode) {
    const AudioSource restoreTarget = pairingRestoreSource_;
    const bool canPostBtCommand = requestReadyMode && lastState_.powerState == PowerState::Run &&
                                  lastState_.selectedSource == AudioSource::Bluetooth && lastState_.relay.btPowerEnabled &&
                                  !lastState_.faults.any();
    const bool canRestoreSource = restoreSource && lastState_.powerState == PowerState::Run && !lastState_.faults.any() &&
                                  restoreTarget != AudioSource::None && restoreTarget != AudioSource::Bluetooth &&
                                  lastState_.selectedSource == AudioSource::Bluetooth;

    pairingActive_ = false;
    pairingConnectedAtStart_ = false;
    pairingObservedPairingState_ = false;
    pairingSourceSwitchPending_ = false;
    pairingModeRequested_ = false;
    pairingStartedMs_ = 0;
    pairingRestoreSource_ = AudioSource::None;
    setPairingOverlayVisible(false);

    if (canPostBtCommand) {
        Command command {};
        command.type = CommandType::SetBtMode;
        command.btMode = bt_protocol::BtMode::Ready;
        postCommand(command);
    }

    if (canRestoreSource) {
        Command command {};
        command.type = CommandType::SetSource;
        command.source = restoreTarget;
        postCommand(command);
    }

    if (statusText != nullptr) {
        if (settingsPairStatusLabel_ != nullptr) {
            setLabelTextIfChanged(settingsPairStatusLabel_, statusText);
        }
        if (pairingStatusLabel_ != nullptr) {
            setLabelTextIfChanged(pairingStatusLabel_, statusText);
        }
    }

    refreshSettingsPairPage(lastState_);
}

void LvglUi::setPairingOverlayVisible(const bool visible) {
    if (pairingOverlay_ == nullptr) {
        return;
    }

    if (visible) {
        lv_obj_clear_flag(pairingOverlay_, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(pairingOverlay_);
    } else {
        lv_obj_add_flag(pairingOverlay_, LV_OBJ_FLAG_HIDDEN);
    }
}

void LvglUi::startCalibrationFlow() {
    if (touch_ == nullptr || !touch_->initialized()) {
        refreshSettingsCalibrationPage();
        return;
    }

    calibrationActive_ = true;
    calibrationTouchDown_ = false;
    calibrationStepIndex_ = 0;
    calibrationSampleSumX_ = 0;
    calibrationSampleSumY_ = 0;
    calibrationSampleCount_ = 0;
    for (TouchPoint& sample : calibrationSamples_) {
        sample = {};
    }

    setCalibrationOverlayVisible(true);
    refreshSettingsCalibrationPage();
    recordUiAction("Touch cal");
}

void LvglUi::updateCalibrationFlow() {
    if (!calibrationActive_ || touch_ == nullptr || calibrationTargetOuter_ == nullptr ||
        calibrationInstructionLabel_ == nullptr || calibrationProgressLabel_ == nullptr || display_ == nullptr) {
        return;
    }

    if (lastState_.powerState != PowerState::Run) {
        cancelCalibrationFlow("Calibration stopped.");
        return;
    }

    const int screenWidth = display_->width();
    const int screenHeight = display_->height();
    const lv_point_t targetPosition = calibrationTargetPosition(calibrationStepIndex_, screenWidth, screenHeight);
    lv_obj_set_pos(calibrationTargetOuter_, targetPosition.x, targetPosition.y);

    char instructionText[96] = {};
    char progressText[64] = {};
    std::snprintf(instructionText,
                  sizeof(instructionText),
                  "Tap the %s target as accurately as you can.",
                  kCalibrationStepNames[calibrationStepIndex_]);
    std::snprintf(progressText,
                  sizeof(progressText),
                  "%u / 4  Back button cancels",
                  static_cast<unsigned>(calibrationStepIndex_ + 1U));
    setLabelTextIfChanged(calibrationInstructionLabel_, instructionText);
    setLabelTextIfChanged(calibrationProgressLabel_, progressText);

    TouchPoint rawPoint {};
    if (!touch_->readRawPoint(&rawPoint)) {
        return;
    }

    if (rawPoint.touched) {
        noteSettingsInteraction();
        calibrationTouchDown_ = true;
        calibrationSampleSumX_ += rawPoint.x;
        calibrationSampleSumY_ += rawPoint.y;
        calibrationSampleCount_ = static_cast<uint16_t>(std::min<uint32_t>(calibrationSampleCount_ + 1U, 0xFFFFU));
        return;
    }

    if (!calibrationTouchDown_) {
        return;
    }

    calibrationTouchDown_ = false;
    if (calibrationSampleCount_ == 0U) {
        return;
    }

    TouchPoint& sample = calibrationSamples_[calibrationStepIndex_];
    sample.x = static_cast<uint16_t>(calibrationSampleSumX_ / calibrationSampleCount_);
    sample.y = static_cast<uint16_t>(calibrationSampleSumY_ / calibrationSampleCount_);
    sample.touched = true;
    calibrationSampleSumX_ = 0;
    calibrationSampleSumY_ = 0;
    calibrationSampleCount_ = 0;

    if (calibrationStepIndex_ < 3U) {
        calibrationStepIndex_ += 1U;
        return;
    }

    const float rawLeft = (static_cast<float>(calibrationSamples_[0].x) + static_cast<float>(calibrationSamples_[3].x)) * 0.5f;
    const float rawRight = (static_cast<float>(calibrationSamples_[1].x) + static_cast<float>(calibrationSamples_[2].x)) * 0.5f;
    const float rawTop = (static_cast<float>(calibrationSamples_[0].y) + static_cast<float>(calibrationSamples_[1].y)) * 0.5f;
    const float rawBottom = (static_cast<float>(calibrationSamples_[2].y) + static_cast<float>(calibrationSamples_[3].y)) * 0.5f;

    TouchCalibrationData calibration {};
    const bool haveXBounds = extrapolateCalibrationBounds(rawLeft,
                                                          rawRight,
                                                          static_cast<float>(kCalibrationTargetInset + (kCalibrationTargetOuterSize / 2)),
                                                          static_cast<float>((screenWidth - 1) -
                                                                             (kCalibrationTargetInset + (kCalibrationTargetOuterSize / 2))),
                                                          static_cast<float>(screenWidth - 1),
                                                          &calibration.minX,
                                                          &calibration.maxX);
    const bool haveYBounds = extrapolateCalibrationBounds(rawTop,
                                                          rawBottom,
                                                          static_cast<float>(kCalibrationTargetInset + 20 + (kCalibrationTargetOuterSize / 2)),
                                                          static_cast<float>((screenHeight - 1) -
                                                                             (kCalibrationTargetInset + (kCalibrationTargetOuterSize / 2))),
                                                          static_cast<float>(screenHeight - 1),
                                                          &calibration.minY,
                                                          &calibration.maxY);
    calibration.valid = haveXBounds && haveYBounds;

    if (!calibration.valid || !touch_->saveCalibration(calibration)) {
        cancelCalibrationFlow("Calibration failed. Try again.");
        return;
    }

    calibrationActive_ = false;
    calibrationStepIndex_ = 0;
    setCalibrationOverlayVisible(false);
    if (settingsCalibrationButton_ != nullptr) {
        setButtonDisabled(settingsCalibrationButton_, false);
    }
    if (settingsCalibrationStatusLabel_ != nullptr) {
        setLabelTextIfChanged(settingsCalibrationStatusLabel_, "Touch calibration saved.");
    }
}

void LvglUi::cancelCalibrationFlow(const char* const statusText) {
    calibrationActive_ = false;
    calibrationTouchDown_ = false;
    calibrationStepIndex_ = 0;
    calibrationSampleSumX_ = 0;
    calibrationSampleSumY_ = 0;
    calibrationSampleCount_ = 0;
    setCalibrationOverlayVisible(false);

    if (settingsCalibrationButton_ != nullptr) {
        setButtonDisabled(settingsCalibrationButton_, touch_ == nullptr || !touch_->initialized());
    }
    if (statusText != nullptr && settingsCalibrationStatusLabel_ != nullptr) {
        setLabelTextIfChanged(settingsCalibrationStatusLabel_, statusText);
    }
}

void LvglUi::setCalibrationOverlayVisible(const bool visible) {
    if (calibrationOverlay_ == nullptr) {
        return;
    }

    if (visible) {
        lv_obj_clear_flag(calibrationOverlay_, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(calibrationOverlay_);
    } else {
        lv_obj_add_flag(calibrationOverlay_, LV_OBJ_FLAG_HIDDEN);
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

void LvglUi::refreshMainThermalStatus(const AppState& state) {
    if (mainTemperatureStem_ == nullptr || mainTemperatureBulb_ == nullptr || mainTemperatureLabel_ == nullptr) {
        return;
    }

    const auto formatTemperature = [](char* const buffer,
                                      const std::size_t bufferSize,
                                      const char* const label,
                                      const TemperatureReading& reading) {
        if (reading.sensorFault) {
            std::snprintf(buffer, bufferSize, "%sERROR", label);
        } else if (reading.valid) {
            std::snprintf(buffer,
                          bufferSize,
                          "%s%d°C",
                          label,
                          static_cast<int>(std::lround(reading.celsius)));
        } else {
            std::snprintf(buffer, bufferSize, "%s--°C", label);
        }
    };

    char leftText[16] = {};
    char rightText[16] = {};
    char boxText[16] = {};
    char text[56] = {};
    formatTemperature(leftText, sizeof(leftText), "TL", state.temperatures.sensors[0]);
    formatTemperature(rightText, sizeof(rightText), "TR", state.temperatures.sensors[1]);
    formatTemperature(boxText, sizeof(boxText), "TB", state.temperatures.sensors[2]);
    std::snprintf(text, sizeof(text), "%s\n%s\n%s", leftText, rightText, boxText);
    setLabelTextIfChanged(mainTemperatureLabel_, text);
    const bool sensorFault = state.temperatures.sensors[0].sensorFault || state.temperatures.sensors[1].sensorFault ||
                             state.temperatures.sensors[2].sensorFault;
    lv_obj_set_style_text_color(mainTemperatureLabel_,
                                sensorFault ? lv_color_hex(0xFF3B30) : lv_color_hex(0xCBD9E6),
                                0);

    const lv_color_t color = thermalColorForDemand(state.fanDemandDutyPercent);
    if (mainTemperatureColorValid_ && lv_color_eq(mainTemperatureColor_, color)) {
        return;
    }

    lv_obj_set_style_bg_color(mainTemperatureStem_, color, 0);
    lv_obj_set_style_bg_color(mainTemperatureBulb_, color, 0);
    mainTemperatureColor_ = color;
    mainTemperatureColorValid_ = true;
}

void LvglUi::setMainFanIconColor(const lv_color_t color) {
    if (mainFanIconColorValid_ && lv_color_eq(mainFanIconColor_, color)) {
        return;
    }

    for (lv_obj_t* const blade : mainFanBlades_) {
        if (blade != nullptr) {
            lv_obj_set_style_bg_color(blade, color, 0);
        }
    }

    if (mainFanHub_ != nullptr) {
        lv_obj_set_style_bg_color(mainFanHub_, color, 0);
    }
    mainFanIconColor_ = color;
    mainFanIconColorValid_ = true;
}

void LvglUi::setMainFanBladePhase(const uint32_t phaseDegrees) {
    const uint32_t normalizedPhase = phaseDegrees % kMainFanBladeSeparationDegrees;
    if (mainFanBladePhaseDegrees_ == normalizedPhase) {
        return;
    }

    for (std::size_t index = 0; index < mainFanBlades_.size(); ++index) {
        lv_obj_t* const blade = mainFanBlades_[index];
        if (blade == nullptr) {
            continue;
        }

        const uint32_t bladeDegrees =
            normalizedPhase + (static_cast<uint32_t>(index) * kMainFanBladeSeparationDegrees);
        lv_obj_set_style_transform_rotation(blade, static_cast<int32_t>(bladeDegrees * 10U), 0);
    }

    mainFanBladePhaseDegrees_ = normalizedPhase;
}

void LvglUi::refreshMainFanStatus(const AppState& state) {
    if (mainFanHub_ == nullptr || mainFanRpmLabel_ == nullptr) {
        return;
    }

    char text[16] = {};
    if (state.fanTachValid) {
        std::snprintf(text, sizeof(text), "%u rpm", static_cast<unsigned>(state.fanTachRpm));
    } else {
        std::snprintf(text, sizeof(text), "-- rpm");
    }

    const uint8_t pwmDutyForColor = state.fanPwmOutputEnabled ? state.fanPwmDutyPercent : 0;
    const lv_color_t fanColor = fanPwmColorForDuty(pwmDutyForColor);
    setLabelTextIfChanged(mainFanRpmLabel_, text);
    if (!mainFanRpmColorValid_ || !lv_color_eq(mainFanRpmColor_, fanColor)) {
        lv_obj_set_style_text_color(mainFanRpmLabel_, fanColor, 0);
        mainFanRpmColor_ = fanColor;
        mainFanRpmColorValid_ = true;
    }
    setMainFanIconColor(state.relay.fanEnabled ? fanColor : lv_color_hex(0x52606C));
}

void LvglUi::updateMainFanAnimation(const uint32_t nowMs) {
    if (mainFanHub_ == nullptr) {
        return;
    }

    if (activeView_ != View::Main || !lastState_.relay.fanEnabled) {
        setMainFanBladePhase(0);
        return;
    }

    const uint32_t frameIndex = (nowMs / kMainFanAnimationIntervalMs) % kMainFanAnimationSteps;
    setMainFanBladePhase(frameIndex * kMainFanAnimationDegreesPerStep);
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
    const lv_color_t fillColor = aboveZeroDb ? lv_color_hex(0xE24739) : mainVolumeColorForDb(volumePreviewDb_);
    if (mainVolumeVisualValid_ && lv_color_eq(mainVolumeFillColor_, fillColor)) {
        return;
    }

    lv_obj_set_style_bg_color(mainVolumeSlider_, fillColor, LV_PART_INDICATOR);
    lv_obj_set_style_bg_grad_dir(mainVolumeSlider_, LV_GRAD_DIR_NONE, LV_PART_INDICATOR);
    mainVolumeFillColor_ = fillColor;
    mainVolumeVisualValid_ = true;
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

void LvglUi::refreshSettingsPairPage(const AppState& state) {
    if (settingsPairButton_ == nullptr || settingsPairStatusLabel_ == nullptr) {
        return;
    }

    const bool pairingAllowed = state.powerState == PowerState::Run && !state.faults.any();
    setButtonDisabled(settingsPairButton_, !pairingAllowed || pairingActive_);

    const char* statusText = "Open pairing mode for 60 seconds.";
    if (state.powerState != PowerState::Run) {
        statusText = "Wake the unit before starting Bluetooth pairing.";
    } else if (state.faults.any()) {
        statusText = "Pairing is unavailable while protection is active.";
    } else if (pairingActive_) {
        if (pairingSourceSwitchPending_) {
            statusText = "Switching to Bluetooth before pairing starts...";
        } else if (pairingModeRequested_) {
            if (state.bluetooth.reportedState == bt_protocol::BtState::Pairing) {
                statusText = "Pairing mode is active. It will time out automatically in 60 seconds.";
            } else {
                statusText = "Requesting Bluetooth pairing mode...";
            }
        } else {
            statusText = "Preparing Bluetooth pairing...";
        }
    } else if (bt_protocol::isConnectedState(state.bluetooth.reportedState)) {
        statusText = "Bluetooth connected. Start pairing to make the unit discoverable again.";
    } else if (state.selectedSource != AudioSource::Bluetooth) {
        statusText = "Start pairing to switch to Bluetooth and open pairing mode.";
    } else if (state.bluetooth.linkOnline) {
        statusText = "Bluetooth ready. Start pairing to make the unit discoverable.";
    } else {
        statusText = "Bluetooth sidecar is offline. Start pairing will retry through the source switch.";
    }

    setLabelTextIfChanged(settingsPairStatusLabel_, statusText);
    if (pairingStatusLabel_ != nullptr) {
        setLabelTextIfChanged(pairingStatusLabel_, statusText);
    }
}

void LvglUi::refreshSettingsCalibrationPage() {
    if (settingsCalibrationButton_ == nullptr || settingsCalibrationStatusLabel_ == nullptr) {
        return;
    }

    const bool touchReady = touch_ != nullptr && touch_->initialized();
    setButtonDisabled(settingsCalibrationButton_, !touchReady || calibrationActive_);

    const char* statusText = "Use this to align touch input with the screen.";
    if (!touchReady) {
        statusText = "Touch controller unavailable.";
    } else if (calibrationActive_) {
        statusText = "Calibration is running. Tap each corner target in order.";
    } else if (touch_->hasCalibration()) {
        statusText = "Saved calibration is active. Start again to recalibrate.";
    } else {
        statusText = "No saved touch calibration yet. Start calibration to create one.";
    }

    setLabelTextIfChanged(settingsCalibrationStatusLabel_, statusText);
}

void LvglUi::refreshSettingsColorPreview(const uint8_t hue) {
    const RgbColor color = colorWheelColor(hue);
    const lv_color_t lvColor = lv_color_make(color.red, color.green, color.blue);

    if (settingsColorPreview_ != nullptr) {
        lv_obj_set_style_bg_color(settingsColorPreview_, lvColor, 0);
    }
    if (settingsColorSlider_ != nullptr) {
        lv_obj_set_style_bg_color(settingsColorSlider_, lvColor, LV_PART_INDICATOR);
        lv_obj_set_style_bg_color(settingsColorSlider_, lvColor, LV_PART_KNOB);
    }

    if (settingsColorValueLabel_ != nullptr) {
        char text[24] = {};
        std::snprintf(text,
                      sizeof(text),
                      "R%03u G%03u B%03u",
                      static_cast<unsigned>(color.red),
                      static_cast<unsigned>(color.green),
                      static_cast<unsigned>(color.blue));
        setLabelTextIfChanged(settingsColorValueLabel_, text);
    }

    const std::array<uint8_t, 3> values = {color.red, color.green, color.blue};
    for (std::size_t index = 0; index < settingsColorRgbLabels_.size(); ++index) {
        char text[12] = {};
        std::snprintf(text,
                      sizeof(text),
                      "%s%03u",
                      kSettingsColorLabels[index],
                      static_cast<unsigned>(values[index]));
        setLabelTextIfChanged(settingsColorRgbLabels_[index], text);
    }
}

void LvglUi::refreshSettingsLightsPage(const AppState& state) {
    if (settingsLightsSwitch_ == nullptr || settingsTemperatureModeSwitch_ == nullptr ||
        settingsColorModeSwitch_ == nullptr || settingsRainbowModeSwitch_ == nullptr) {
        return;
    }

    settingsLightsSyncing_ = true;

    setLabelTextIfChanged(settingsLightsValueLabel_, state.settings.lightsEnabled ? "On" : "Off");
    setLabelTextIfChanged(settingsTemperatureModeValueLabel_,
                          state.settings.lightMode == LightMode::Temperature ? "Active" : "");
    setLabelTextIfChanged(settingsColorModeValueLabel_, state.settings.lightMode == LightMode::Color ? "Active" : "");
    setLabelTextIfChanged(settingsRainbowModeValueLabel_,
                          state.settings.lightMode == LightMode::Rainbow ? "Active" : "");

    bool colorHueChanged = false;
    if (settingsColorSlider_ != nullptr) {
        colorHueChanged = lv_slider_get_value(settingsColorSlider_) != static_cast<int>(state.settings.fixedLightHue);
        if (colorHueChanged) {
            lv_slider_set_value(settingsColorSlider_, state.settings.fixedLightHue, LV_ANIM_OFF);
        }
    }
    if (colorHueChanged || state.settings.lightMode == LightMode::Color) {
        refreshSettingsColorPreview(state.settings.fixedLightHue);
    }
    if (settingsColorSlider_ == nullptr) {
        refreshSettingsColorPreview(state.settings.fixedLightHue);
    }

    if (settingsRainbowSpeedSlider_ != nullptr &&
        lv_slider_get_value(settingsRainbowSpeedSlider_) != static_cast<int>(state.settings.rainbowSpeed)) {
        lv_slider_set_value(settingsRainbowSpeedSlider_, state.settings.rainbowSpeed, LV_ANIM_OFF);
    }
    if (settingsRainbowSpeedLabel_ != nullptr) {
        char text[24] = {};
        std::snprintf(text, sizeof(text), "Speed %u%%", static_cast<unsigned>(state.settings.rainbowSpeed));
        setLabelTextIfChanged(settingsRainbowSpeedLabel_, text);
    }
    if (settingsRainbowSpeedValueLabel_ != nullptr) {
        char text[8] = {};
        std::snprintf(text, sizeof(text), "%u%%", static_cast<unsigned>(state.settings.rainbowSpeed));
        setLabelTextIfChanged(settingsRainbowSpeedValueLabel_, text);
    }

    settingsLightsSyncing_ = false;
}

void LvglUi::refreshActiveSettingsPage(const AppState& state) {
    if (settingsMenu_ == nullptr) {
        return;
    }

    lv_obj_t* const currentPage = lv_menu_get_cur_main_page(settingsMenu_);
    if (currentPage == settingsPairPage_) {
        refreshSettingsPairPage(state);
    } else if (currentPage == settingsCalibrationPage_) {
        refreshSettingsCalibrationPage();
    } else if (currentPage == settingsLightsPage_) {
        refreshSettingsLightsPage(state);
    } else if (currentPage == settingsAboutPage_) {
        refreshSettingsAboutPage();
    } else if (currentPage == settingsDiagnosticsPage_) {
        refreshSettingsDiagnosticsPage(state);
    }
}

void LvglUi::refreshSettingsAboutPage() {
    if (settingsAboutPrimaryLabel_ == nullptr || settingsAboutSecondaryLabel_ == nullptr) {
        return;
    }

    const esp_app_desc_t* const appDesc = esp_app_get_description();
    esp_chip_info_t chipInfo {};
    esp_chip_info(&chipInfo);

    uint32_t flashBytes = 0;
    if (esp_flash_get_size(nullptr, &flashBytes) != ESP_OK) {
        flashBytes = 0;
    }
    const uint32_t psramBytes = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);

    char shaText[80] = {};
    esp_app_get_elf_sha256(shaText, sizeof(shaText));

    char featuresText[48] = {};
    std::snprintf(featuresText,
                  sizeof(featuresText),
                  "%s%s%s",
                  (chipInfo.features & CHIP_FEATURE_WIFI_BGN) != 0U ? "WiFi " : "",
                  (chipInfo.features & CHIP_FEATURE_BLE) != 0U ? "BLE " : "",
                  (chipInfo.features & CHIP_FEATURE_BT) != 0U ? "BT" : "");
    if (featuresText[0] == '\0') {
        std::snprintf(featuresText, sizeof(featuresText), "%s", "--");
    }

    char primaryText[512] = {};
    char secondaryText[384] = {};
    std::snprintf(primaryText,
                  sizeof(primaryText),
                  "Project: %s\n"
                  "Version: %s\n"
                  "Built: %s %s\n"
                  "ESP-IDF: %s\n"
                  "ELF SHA: %.16s",
                  appDesc != nullptr ? appDesc->project_name : "--",
                  appDesc != nullptr ? appDesc->version : "--",
                  appDesc != nullptr ? appDesc->date : "--",
                  appDesc != nullptr ? appDesc->time : "--",
                  appDesc != nullptr ? appDesc->idf_ver : "--",
                  shaText[0] != '\0' ? shaText : "--");
    setLabelTextIfChanged(settingsAboutPrimaryLabel_, primaryText);

    std::snprintf(secondaryText,
                  sizeof(secondaryText),
                  "Chip: %s rev %u  cores=%u\n"
                  "Features: %s\n"
                  "Flash: %u MB  PSRAM: %u MB\n"
                  "Display: ILI9341 %dx%d\n"
                  "Touch: FT6206 %s  cal=%s",
                  chipModelText(chipInfo.model),
                  static_cast<unsigned>(chipInfo.revision),
                  static_cast<unsigned>(chipInfo.cores),
                  featuresText,
                  static_cast<unsigned>(flashBytes / (1024U * 1024U)),
                  static_cast<unsigned>(psramBytes / (1024U * 1024U)),
                  display_ != nullptr ? display_->width() : 0,
                  display_ != nullptr ? display_->height() : 0,
                  (touch_ != nullptr && touch_->initialized()) ? "ready" : "na",
                  (touch_ != nullptr && touch_->hasCalibration()) ? "yes" : "no");
    setLabelTextIfChanged(settingsAboutSecondaryLabel_, secondaryText);
}

void LvglUi::refreshSettingsDiagnosticsPage(const AppState& state) {
    if (settingsDiagnosticsPrimaryLabel_ == nullptr || settingsDiagnosticsSecondaryLabel_ == nullptr) {
        return;
    }

    char metadataText[96] = {};
    char peerText[48] = {};
    char progressText[48] = {};
    char primaryText[640] = {};
    char secondaryText[320] = {};
    char faultText[32] = {};

    const auto& sensors = state.temperatures.sensors;
    char sensor0[12] = "--";
    char sensor1[12] = "--";
    char sensor2[12] = "--";
    char fanTachText[16] = "--";
    char fanPwmText[16] = "--";
    char fanEstimatedDutyText[16] = "--";
    if (sensors[0].sensorFault) {
        std::snprintf(sensor0, sizeof(sensor0), "ERROR");
    } else if (sensors[0].valid) {
        std::snprintf(sensor0, sizeof(sensor0), "%.1f", static_cast<double>(sensors[0].celsius));
    }
    if (sensors[1].sensorFault) {
        std::snprintf(sensor1, sizeof(sensor1), "ERROR");
    } else if (sensors[1].valid) {
        std::snprintf(sensor1, sizeof(sensor1), "%.1f", static_cast<double>(sensors[1].celsius));
    }
    if (sensors[2].sensorFault) {
        std::snprintf(sensor2, sizeof(sensor2), "ERROR");
    } else if (sensors[2].valid) {
        std::snprintf(sensor2, sizeof(sensor2), "%.1f", static_cast<double>(sensors[2].celsius));
    }
    if (state.fanTachValid) {
        std::snprintf(fanTachText, sizeof(fanTachText), "%u", static_cast<unsigned>(state.fanTachRpm));
        std::snprintf(fanEstimatedDutyText,
                      sizeof(fanEstimatedDutyText),
                      "%u%%",
                      static_cast<unsigned>(fanTachDutyPercent(state)));
    }
    if (state.fanPwmAvailable) {
        if (!state.fanPwmOutputEnabled) {
            std::snprintf(fanPwmText,
                          sizeof(fanPwmText),
                          "off/%u%%",
                          static_cast<unsigned>(state.fanPwmDutyPercent));
        } else if (state.fanPwmReleased) {
            std::snprintf(fanPwmText,
                          sizeof(fanPwmText),
                          "rel/%u%%",
                          static_cast<unsigned>(state.fanPwmDutyPercent));
        } else {
            std::snprintf(fanPwmText,
                          sizeof(fanPwmText),
                          "%u%%",
                          static_cast<unsigned>(state.fanPwmDutyPercent));
        }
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

    if (state.bluetooth.deviceName[0] != '\0') {
        std::snprintf(peerText, sizeof(peerText), "%.44s", state.bluetooth.deviceName.data());
    } else {
        std::snprintf(peerText, sizeof(peerText), "--");
    }

    if (state.bluetooth.trackPositionKnown && state.bluetooth.trackLengthKnown && state.bluetooth.trackLengthMs > 0U) {
        std::snprintf(progressText,
                      sizeof(progressText),
                      "%lu/%lu ms",
                      static_cast<unsigned long>(state.bluetooth.trackPositionMs),
                      static_cast<unsigned long>(state.bluetooth.trackLengthMs));
    } else {
        std::snprintf(progressText, sizeof(progressText), "--");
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
                  "Temps: %s / %s / %s C\n"
                  "Fan: %s  dem=%u%%  pwm=%s  tach=%s rpm  est=%s  p=%lu  tot=%lu  gpio=%u\n"
                  "Bluetooth: %s  st=%s  req=%s\n"
                  "Playback: %s  sr=%u Hz  peer=%s\n"
                  "Progress: %s\n"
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
                  static_cast<unsigned>(state.fanDemandDutyPercent),
                  fanPwmText,
                  fanTachText,
                  fanEstimatedDutyText,
                  static_cast<unsigned long>(state.fanTachPulses),
                  static_cast<unsigned long>(state.fanTachTotalPulses),
                  state.fanTachLevelHigh ? 1U : 0U,
                  bluetoothLinkText(state),
                  bt_protocol::toString(state.bluetooth.reportedState),
                  bt_protocol::toString(state.bluetooth.requestedMode),
                  bt_protocol::toString(state.bluetooth.playbackState),
                  static_cast<unsigned>(state.bluetooth.sampleRateHz),
                  peerText,
                  progressText,
                  metadataText);
    setLabelTextIfChanged(settingsDiagnosticsPrimaryLabel_, primaryText);

    std::snprintf(secondaryText,
                  sizeof(secondaryText),
                  "Fault: %s\n"
                  "Relays: A%d  M%d  I%d  B%d  F%d\n"
                  "EQ gains: %.1f / %.1f / %.1f / %.1f / %.1f / %.1f / %.1f\n"
                  "Panel: sw=%s  led=%s  lights=%s/%s  touch=%s",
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
                  toString(state.settings.lightMode),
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

int LvglUi::volumeDbToSliderValue(const float volumeDb) const {
    const float clampedVolume = std::clamp(volumeDb, config::kVolumeMinDb, config::kVolumeMaxDb);
    return static_cast<int>(std::lround((clampedVolume - config::kVolumeMinDb) / kMainNudgeStepDb));
}

float LvglUi::sliderValueToVolumeDb(const int sliderValue) const {
    const int clampedValue = std::clamp(sliderValue, 0, kMainVolumeSliderMax);
    return config::kVolumeMinDb + (static_cast<float>(clampedValue) * kMainNudgeStepDb);
}

uint32_t LvglUi::estimatedBtTrackPositionMs(const AppState& state, const uint32_t nowMs) const {
    if (!state.bluetooth.trackPositionKnown) {
        return 0U;
    }

    uint32_t positionMs = state.bluetooth.trackPositionMs;
    if (state.bluetooth.trackLengthKnown) {
        positionMs = std::min(positionMs, state.bluetooth.trackLengthMs);
    }

    if (state.bluetooth.playbackState == bt_protocol::BtPlaybackState::Playing &&
        state.bluetooth.progressUpdatedAtMs > 0U && nowMs > state.bluetooth.progressUpdatedAtMs) {
        positionMs += (nowMs - state.bluetooth.progressUpdatedAtMs);
    }

    if (state.bluetooth.trackLengthKnown) {
        positionMs = std::min(positionMs, state.bluetooth.trackLengthMs);
    }
    return positionMs;
}

void LvglUi::refreshBtProgressBar(const AppState& state, const uint32_t nowMs) {
    if (mainProgressBar_ == nullptr) {
        return;
    }

    const bool showProgressBar =
        state.selectedSource == AudioSource::Bluetooth && state.relay.btPowerEnabled &&
        state.bluetooth.linkOnline && bt_protocol::isConnectedState(state.bluetooth.reportedState) &&
        state.bluetooth.trackLengthKnown && state.bluetooth.trackLengthMs > 0U;
    if (!showProgressBar) {
        lv_obj_add_flag(mainProgressBar_, LV_OBJ_FLAG_HIDDEN);
        if (mainProgressElapsedLabel_ != nullptr) {
            lv_obj_add_flag(mainProgressElapsedLabel_, LV_OBJ_FLAG_HIDDEN);
        }
        if (mainProgressTotalLabel_ != nullptr) {
            lv_obj_add_flag(mainProgressTotalLabel_, LV_OBJ_FLAG_HIDDEN);
        }
        if (mainProgressOverlay_ != nullptr) {
            lv_obj_add_flag(mainProgressOverlay_, LV_OBJ_FLAG_HIDDEN);
        }
        return;
    }

    lv_obj_clear_flag(mainProgressBar_, LV_OBJ_FLAG_HIDDEN);

    const std::uint32_t trackLengthMs = std::max<std::uint32_t>(state.bluetooth.trackLengthMs, 1U);
    const int maxProgressValue = static_cast<int>(std::min<std::uint32_t>(trackLengthMs, 0x7FFFFFFFU));
    lv_bar_set_range(mainProgressBar_, 0, maxProgressValue);

    const std::uint32_t positionMs =
        state.bluetooth.trackPositionKnown ? estimatedBtTrackPositionMs(state, nowMs) : 0U;
    const int progressValue = static_cast<int>(std::min<std::uint32_t>(positionMs, trackLengthMs));
    lv_bar_set_value(mainProgressBar_, progressValue, LV_ANIM_OFF);
}

void LvglUi::refreshBtProgressLabels(const AppState& state, const uint32_t nowMs) {
    if (mainProgressElapsedLabel_ == nullptr || mainProgressTotalLabel_ == nullptr) {
        return;
    }

    const bool showProgressBar =
        state.selectedSource == AudioSource::Bluetooth && state.relay.btPowerEnabled &&
        state.bluetooth.linkOnline && bt_protocol::isConnectedState(state.bluetooth.reportedState) &&
        state.bluetooth.trackLengthKnown && state.bluetooth.trackLengthMs > 0U;
    if (!showProgressBar) {
        lv_obj_add_flag(mainProgressElapsedLabel_, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(mainProgressTotalLabel_, LV_OBJ_FLAG_HIDDEN);
        btElapsedLabelTicking_ = false;
        btElapsedLabelNextTickMs_ = 0U;
        return;
    }

    char elapsedText[16] = {};
    char totalText[16] = {};
    const std::uint32_t estimatedPositionMs =
        state.bluetooth.trackPositionKnown ? estimatedBtTrackPositionMs(state, nowMs) : 0U;
    const std::uint32_t estimatedSeconds = estimatedPositionMs / 1000U;
    const bool canTickLocally =
        state.bluetooth.trackPositionKnown && isPlaybackAdvancing(state.bluetooth.playbackState);
    std::uint32_t displayedPositionMs = estimatedSeconds * 1000U;

    if (!canTickLocally) {
        btElapsedLabelTicking_ = false;
        btElapsedLabelNextTickMs_ = 0U;
        btElapsedLabelSeconds_ = estimatedSeconds;
    } else {
        const bool needsResync = !btElapsedLabelTicking_ || estimatedSeconds > (btElapsedLabelSeconds_ + 1U) ||
                                 ((estimatedSeconds + 1U) < btElapsedLabelSeconds_);
        if (needsResync) {
            btElapsedLabelTicking_ = true;
            btElapsedLabelSeconds_ = estimatedSeconds;
            const std::uint32_t remainderMs = estimatedPositionMs % 1000U;
            btElapsedLabelNextTickMs_ = nowMs + (remainderMs == 0U ? 1000U : (1000U - remainderMs));
        } else {
            while (btElapsedLabelNextTickMs_ != 0U && nowMs >= btElapsedLabelNextTickMs_) {
                btElapsedLabelSeconds_ += 1U;
                btElapsedLabelNextTickMs_ += 1000U;
            }

            if (estimatedSeconds > (btElapsedLabelSeconds_ + 1U) ||
                ((estimatedSeconds + 2U) < btElapsedLabelSeconds_)) {
                btElapsedLabelSeconds_ = estimatedSeconds;
                const std::uint32_t remainderMs = estimatedPositionMs % 1000U;
                btElapsedLabelNextTickMs_ = nowMs + (remainderMs == 0U ? 1000U : (1000U - remainderMs));
            }
        }

        displayedPositionMs = btElapsedLabelSeconds_ * 1000U;
    }

    if (state.bluetooth.trackLengthKnown) {
        displayedPositionMs = std::min(displayedPositionMs, state.bluetooth.trackLengthMs);
    }

    formatTrackTime(elapsedText, sizeof(elapsedText), displayedPositionMs, state.bluetooth.trackPositionKnown);
    formatTrackTime(totalText, sizeof(totalText), state.bluetooth.trackLengthMs, state.bluetooth.trackLengthKnown);
    setLabelTextIfChanged(mainProgressElapsedLabel_, elapsedText);
    setLabelTextIfChanged(mainProgressTotalLabel_, totalText);
    lv_obj_clear_flag(mainProgressElapsedLabel_, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(mainProgressTotalLabel_, LV_OBJ_FLAG_HIDDEN);
}

void LvglUi::refreshBtTransportOverlay(const AppState& state, const uint32_t nowMs) {
    if (mainProgressOverlay_ == nullptr || mainProgressOverlayLabel_ == nullptr) {
        return;
    }

    const bool showProgressBar =
        state.selectedSource == AudioSource::Bluetooth && state.relay.btPowerEnabled &&
        state.bluetooth.linkOnline && bt_protocol::isConnectedState(state.bluetooth.reportedState) &&
        state.bluetooth.trackLengthKnown && state.bluetooth.trackLengthMs > 0U;
    const char* const symbol = transportOverlaySymbolFor(state, nowMs);
    if (!showProgressBar || symbol == nullptr || symbol[0] == '\0') {
        lv_obj_add_flag(mainProgressOverlay_, LV_OBJ_FLAG_HIDDEN);
        return;
    }

    setLabelTextIfChanged(mainProgressOverlayLabel_, symbol);
    lv_obj_clear_flag(mainProgressOverlay_, LV_OBJ_FLAG_HIDDEN);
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
    if (mainVolumeLabel_ == nullptr || mainVolumeSlider_ == nullptr || mainMuteButton_ == nullptr ||
        mainMuteButtonLabel_ == nullptr || mainEqButton_ == nullptr || mainSourceSwitch_ == nullptr ||
        mainSourceBtLabel_ == nullptr || mainSourceLineLabel_ == nullptr || mainDeviceNameLabel_ == nullptr ||
        mainMetadataLabel_ == nullptr || eqPanel_ == nullptr || eqToggleSwitch_ == nullptr ||
        eqSaveButton_ == nullptr || eqBackArrowLabel_ == nullptr) {
        return;
    }

    if (activeView_ == View::Settings) {
        refreshActiveSettingsPage(state);
        return;
    }
    if (activeView_ == View::Eq) {
        refreshEqLabels(state);
        return;
    }

    char text[160] = {};

    refreshMainThermalStatus(state);
    refreshMainFanStatus(state);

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
        std::snprintf(text, sizeof(text), "%s", metadataTextOrDefault(state.bluetooth.deviceName.data()));
        setLabelTextIfChanged(mainDeviceNameLabel_, text);
        if (mainDeviceNameClip_ != nullptr) {
            lv_obj_clear_flag(mainDeviceNameClip_, LV_OBJ_FLAG_HIDDEN);
        }
    } else {
        setLabelTextIfChanged(mainDeviceNameLabel_, "");
        if (mainDeviceNameClip_ != nullptr) {
            lv_obj_add_flag(mainDeviceNameClip_, LV_OBJ_FLAG_HIDDEN);
        }
    }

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

    const uint32_t nowMs = static_cast<uint32_t>(xTaskGetTickCount() * portTICK_PERIOD_MS);
    refreshBtProgressBar(state, nowMs);
    refreshBtProgressLabels(state, nowMs);
    refreshBtTransportOverlay(state, nowMs);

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
    (void)actionName;
    uiActionCount_ += 1;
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
    // Touch state is reflected through interaction and the diagnostics page.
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
