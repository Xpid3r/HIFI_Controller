#pragma once

#include <cstddef>
#include <cstdint>

#include "freertos/FreeRTOS.h"

namespace config {

constexpr std::size_t kCommandQueueLength = 16;

constexpr float kDefaultVolumeDb = -24.0f;
constexpr uint8_t kDefaultScreenBrightness = 80;
constexpr bool kDefaultEqEnabled = false;
constexpr bool kDefaultLightsEnabled = true;

constexpr uint32_t kSupervisorTickMs = 250;
constexpr uint32_t kControllerTickMs = 20;
constexpr uint32_t kAudioLoopMs = 10;
// The UI task now services LVGL, so run it at a small fixed cadence.
constexpr uint32_t kUiRefreshMs = 10;
constexpr uint32_t kBtPollMs = 250;
constexpr uint32_t kThermalPollMs = 1000;

constexpr uint32_t kSettingsSaveDelayMs = 2000;
constexpr uint32_t kSoftStartDelayMs = 200;
constexpr uint32_t kRelayMuteSettleMs = 75;
constexpr uint32_t kBtBootDelayMs = 1200;
constexpr uint32_t kFrontPanelButtonDebounceMs = 30;
constexpr uint32_t kFrontPanelPowerOffHoldMs = 1000;
constexpr uint32_t kFrontPanelLedToggleWindowMs = 1500;
constexpr uint32_t kFrontPanelLedBreathPeriodMs = 1800;
constexpr uint32_t kFrontPanelLedFaultBlinkMs = 500;
constexpr uint32_t kFrontPanelLedPwmFrequencyHz = 5000;

constexpr float kOvertempTripC = 85.0f;
constexpr float kFanEnableC = 55.0f;
constexpr float kFanDisableC = 45.0f;

constexpr std::size_t kAudioBufferBytesInternal = 4096;
constexpr std::size_t kAudioBufferBytesPsram = 32768;

constexpr uint32_t kSupervisorTaskStack = 6144;
constexpr uint32_t kAudioTaskStack = 6144;
constexpr uint32_t kUiTaskStack = 6144;
constexpr uint32_t kBtTaskStack = 4096;
constexpr uint32_t kThermalTaskStack = 4096;

constexpr UBaseType_t kAudioTaskPriority = 6;
constexpr UBaseType_t kSupervisorTaskPriority = 5;
constexpr UBaseType_t kUiTaskPriority = 4;
constexpr UBaseType_t kBtTaskPriority = 4;
constexpr UBaseType_t kThermalTaskPriority = 3;

}  // namespace config
