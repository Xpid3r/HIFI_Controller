#pragma once

#include <cstddef>
#include <cstdint>

#include "freertos/FreeRTOS.h"

namespace config {

constexpr std::size_t kCommandQueueLength = 16;

constexpr float kDefaultVolumeDb = -24.0f;
constexpr float kVolumeMinDb = -50.0f;
constexpr float kVolumeMaxDb = 12.0f;
constexpr float kVolumeAutoReduceStepDb = 1.0f;
constexpr std::size_t kEqBandCount = 7;
constexpr float kEqBandMinDb = -12.0f;
constexpr float kEqBandMaxDb = 12.0f;
constexpr uint8_t kDefaultScreenBrightness = 80;
constexpr bool kDefaultEqEnabled = false;
constexpr bool kDefaultLightsEnabled = true;

constexpr uint32_t kSupervisorTickMs = 250;
constexpr uint32_t kControllerTickMs = 20;
// This project runs FreeRTOS at 100 Hz, so anything below 10 ms rounds down to
// zero ticks and can accidentally busy-spin a task.
constexpr uint32_t kAudioIdleLoopMs = 10;
// Let LVGL drive the next wakeup when possible, but clamp the UI task to a
// safe range so touch stays responsive and the task never busy-spins.
constexpr uint32_t kUiRefreshMinMs = 5;
constexpr uint32_t kUiRefreshMaxMs = 16;
constexpr uint32_t kBtPollMs = 250;
constexpr uint32_t kThermalPollMs = 1000;
constexpr uint32_t kTemperatureSensorGraceMs = 10000;

constexpr uint32_t kSettingsSaveDelayMs = 2000;
constexpr uint32_t kSoftStartDelayMs = 200;
constexpr uint32_t kRelayMuteSettleMs = 75;
// AudioManager already keeps the Pmod path muted through TX warmup and startup
// prime, so the relay only needs a short final settle once the stream is
// actually marked ready.
constexpr uint32_t kRelayAudioReadySettleMs = 150;
constexpr uint32_t kBtBootDelayMs = 1200;
constexpr uint32_t kFrontPanelButtonDebounceMs = 30;
constexpr uint32_t kFrontPanelPowerOffHoldMs = 1000;
constexpr uint32_t kFrontPanelMultiTapSettleMs = 425;
constexpr uint32_t kBtPlaybackCommandSettleMs = 4000;
constexpr uint32_t kFrontPanelLedBreathPeriodMs = 1800;
constexpr uint32_t kFrontPanelLedFaultBlinkMs = 500;
constexpr uint32_t kFrontPanelLedPwmFrequencyHz = 5000;
constexpr uint32_t kLinkedLightRefreshMs = 50;
constexpr uint32_t kRainbowSlowCycleMs = 20000;
constexpr uint32_t kRainbowFastCycleMs = 1500;
constexpr bool kExternalArgbOutputEnabled = true;

constexpr float kOvertempTripC = 85.0f;
constexpr float kFanChannelDemandStartC = 45.0f;
constexpr float kFanChannelDemandFullC = 75.0f;
constexpr float kFanBoxDemandStartC = 35.0f;
constexpr float kFanBoxDemandFullC = 55.0f;
constexpr uint8_t kFanRelayOnDemandPercent = 25;
constexpr uint8_t kFanRelayOffDemandPercent = 20;
constexpr uint8_t kFanMinimumRunningDutyPercent = 25;
constexpr uint8_t kFanOffPwmDutyPercent = 100;
constexpr uint8_t kFanFaultDutyPercent = 100;
constexpr uint32_t kFanPwmFrequencyHz = 25000;
constexpr uint8_t kFanTachPulsesPerRevolution = 2;
constexpr uint16_t kFanFullSpeedRpm = 1500;
constexpr float kArgbTemperatureCoolC = 25.0f;
constexpr float kArgbTemperatureNormalC = 45.0f;
constexpr float kArgbTemperatureHotC = 75.0f;
constexpr uint8_t kArgbTemperatureBrightness = 64;

constexpr uint32_t kAudioSampleRateHz = 48000;
constexpr uint32_t kAudioChannelCount = 2;
constexpr uint32_t kAudioSampleBits = 24;
constexpr uint32_t kAudioSlotBits = 32;
constexpr uint32_t kAudioTransportBits = 32;
constexpr uint32_t kAudioDmaDescriptorCount = 6;
constexpr uint32_t kAudioDmaFrameCount = 240;
constexpr uint32_t kAudioTransferTimeoutMs = 20;
// Give the Pmod path a longer clocks-off window plus a short TX-only warmup
// before RX starts. This makes restart recovery behave closer to a true cold
// start and reduced observed bring-up glitches during validation.
constexpr uint32_t kAudioTxWarmupMs = 80;
constexpr uint32_t kAudioRestartOffMs = 200;
constexpr uint32_t kAudioWarningLogPeriodMs = 2000;
constexpr uint16_t kAudioSignalPresentThresholdPermille = 3;
constexpr uint16_t kAudioClipInputThresholdPermille = 980;
constexpr uint16_t kAudioMeterDecayPermillePerBlock = 12;
// The Pmod I2S2 DAC (CS4344) analog outputs need a substantial ramp time
// after MCLK is first applied. Hold software mute long enough after the final
// startup/restart so the DAC can settle before we declare audio live.
constexpr uint32_t kAudioStartupPrimeMs = 450;
constexpr uint32_t kAudioBlockDurationMs = (1000U * kAudioDmaFrameCount) / kAudioSampleRateHz;
constexpr uint32_t kAudioStartupPrimeBlocks =
    (kAudioStartupPrimeMs + kAudioBlockDurationMs - 1U) / kAudioBlockDurationMs;
// Do not force an extra muted restart pass after startup. Validation showed
// that the mandatory extra pass increased the chance of a bad line-in bring-up.
constexpr uint8_t kAudioStartupMandatoryRestartPasses = 0;
constexpr uint32_t kAudioStartupRecoveryBlocks = 400;
constexpr uint8_t kAudioStartupResyncMaxRetries = 2;
constexpr uint32_t kAudioClipHoldBlocks = 200;
constexpr uint32_t kAudioClipBackoffRepeatBlocks = 100;
constexpr uint32_t kAudioTestToneFrequencyHz = 1000;
constexpr uint32_t kAudioTestToneDurationMs = 1000;
constexpr uint16_t kAudioTestToneAmplitudePermille = 125;

// Keep the wire format at 24-bit audio in 32-bit slots, but ask the ESP-IDF
// driver for 32-bit words. That gives us explicit slot-aligned RX/TX buffers
// instead of packed 24-bit software frames, which is less fragile during
// startup resync experiments.
constexpr std::size_t kAudioSampleBytes = (kAudioTransportBits + 7U) / 8U;
constexpr std::size_t kAudioFrameBytes = kAudioChannelCount * kAudioSampleBytes;
constexpr std::size_t kAudioTransferBlockBytes = kAudioDmaFrameCount * kAudioFrameBytes;
constexpr std::size_t kAudioDmaRingBytes = kAudioDmaDescriptorCount * kAudioTransferBlockBytes;

constexpr uint32_t kSupervisorTaskStack = 6144;
constexpr uint32_t kAudioTaskStack = 6144;
// The EQ screen now uses a denser LVGL layout plus an in-screen confirmation
// overlay. Give the UI task extra stack headroom so transient render/input
// paths do not overflow during interactive popups.
constexpr uint32_t kUiTaskStack = 8192;
constexpr uint32_t kBtTaskStack = 4096;
constexpr uint32_t kThermalTaskStack = 4096;

constexpr BaseType_t kAudioTaskCore = 0;
constexpr BaseType_t kSupervisorTaskCore = 1;
constexpr BaseType_t kUiTaskCore = 1;
constexpr BaseType_t kBtTaskCore = 1;
constexpr BaseType_t kThermalTaskCore = 1;

constexpr UBaseType_t kAudioTaskPriority = 6;
constexpr UBaseType_t kSupervisorTaskPriority = 6;
constexpr UBaseType_t kUiTaskPriority = 4;
constexpr UBaseType_t kBtTaskPriority = 4;
constexpr UBaseType_t kThermalTaskPriority = 3;

}  // namespace config
