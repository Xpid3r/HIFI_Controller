#include "managers/AudioManager.h"

#include <algorithm>
#include <cmath>
#include <cinttypes>

#include "config.h"
#include "esp_heap_caps.h"
#include "esp_log.h"

namespace {
constexpr const char* TAG = "AudioManager";
constexpr float kPi = 3.14159265358979323846f;
constexpr float kTwoPi = 2.0f * kPi;
constexpr std::int32_t kAudioFullScale24 = 0x7FFFFF;
constexpr uint32_t kAudioTestToneFrames =
    (config::kAudioSampleRateHz * config::kAudioTestToneDurationMs) / 1000U;
constexpr float kAudioTestTonePhaseStep =
    kTwoPi * static_cast<float>(config::kAudioTestToneFrequencyHz) / static_cast<float>(config::kAudioSampleRateHz);
constexpr std::int32_t kAudioTestToneAmplitude24 =
    static_cast<std::int32_t>((static_cast<std::int64_t>(kAudioFullScale24) * config::kAudioTestToneAmplitudePermille) /
                              1000LL);

bool sourceUsesPmodPassthrough(const AudioSource source) {
    return source == AudioSource::LineIn1;
}

}  // namespace

bool AudioManager::lock() const {
    return mutex_ != nullptr && xSemaphoreTake(mutex_, portMAX_DELAY) == pdTRUE;
}

void AudioManager::unlock() const {
    if (mutex_ != nullptr) {
        xSemaphoreGive(mutex_);
    }
}

bool AudioManager::init() {
    if (mutex_ == nullptr) {
        mutex_ = xSemaphoreCreateMutex();
        if (mutex_ == nullptr) {
            ESP_LOGE(TAG, "Failed to create audio manager mutex");
            return false;
        }
    }
    if (!lock()) {
        return false;
    }

    psramAvailable_ = heap_caps_get_total_size(MALLOC_CAP_SPIRAM) > 0;
    workingBufferBytes_ = config::kAudioTransferBlockBytes;
    rxTimeoutCount_ = 0;
    lastDebugLogMs_ = 0;
    clearInputMeter();
    clearTestTone();
    silentBuffer_.fill(0);

    ESP_LOGI(TAG,
             "Audio step-1 ready: Pmod I2S2 passthrough at %u Hz, %u-bit in %u-bit slots, block=%u bytes, DMA=%u bytes, PSRAM=%d",
             config::kAudioSampleRateHz,
             config::kAudioSampleBits,
             config::kAudioSlotBits,
             static_cast<unsigned>(workingBufferBytes_),
             static_cast<unsigned>(config::kAudioDmaRingBytes),
             psramAvailable_);
    ESP_LOGI(TAG, "Bluetooth, EQ, volume, and routing remain disabled in this bring-up step");
    unlock();
    return true;
}

void AudioManager::start() {
    if (!lock()) {
        return;
    }

    processingActive_ = true;
    rxTimeoutCount_ = 0;
    lastDebugLogMs_ = 0;

    if (!lineI2s_.start()) {
        processingActive_ = false;
        clearInputMeter();
        ESP_LOGE(TAG, "Failed to start Pmod I2S2 passthrough");
    }
    unlock();
}

void AudioManager::stop() {
    if (!lock()) {
        return;
    }

    processingActive_ = false;
    lastAudioValid_ = false;
    rxTimeoutCount_ = 0;
    lastDebugLogMs_ = 0;
    clearInputMeter();
    clearTestTone();
    lineI2s_.stop();
    unlock();
}

void AudioManager::setSource(const AudioSource source) {
    if (!lock()) {
        return;
    }

    activeSource_ = source;
    ESP_LOGI(TAG, "Active source -> %s", toString(source));
    unlock();
}

void AudioManager::setVolumeDb(const float volumeDb) {
    if (!lock()) {
        return;
    }
    volumeDb_ = volumeDb;
    unlock();
}

void AudioManager::setEqEnabled(const bool enabled) {
    if (!lock()) {
        return;
    }
    eqEnabled_ = enabled;
    unlock();
}

bool AudioManager::triggerTestTone() {
    if (!lock()) {
        return false;
    }

    if (!processingActive_ || !sourceUsesPmodPassthrough(activeSource_)) {
        ESP_LOGW(TAG, "Ignoring 1-second tone request while the Pmod path is inactive");
        unlock();
        return false;
    }

    testToneFramesRemaining_ = kAudioTestToneFrames;
    testTonePhaseRad_ = 0.0f;
    ESP_LOGI(TAG,
             "Starting %u Hz DAC test tone for %u ms at %u%% FS",
             config::kAudioTestToneFrequencyHz,
             config::kAudioTestToneDurationMs,
             static_cast<unsigned>((config::kAudioTestToneAmplitudePermille + 5U) / 10U));
    unlock();
    return true;
}

AudioLoopEvent AudioManager::process(const AppState& state) {
    if (!lock()) {
        return AudioLoopEvent::None;
    }

    if (activeSource_ != state.selectedSource) {
        activeSource_ = state.selectedSource;
    }

    const bool shouldRunHardware = processingActive_;
    const bool shouldRunPassthrough =
        shouldRunHardware && state.powerState == PowerState::Run && sourceUsesPmodPassthrough(activeSource_);
    const bool softwareMuted = state.mute.state != MuteState::Unmuted;
    if (!shouldRunHardware) {
        if (lineI2s_.isRunning()) {
            lineI2s_.stop();
        }
        rxTimeoutCount_ = 0;
        lastDebugLogMs_ = 0;
        clearInputMeter();
        clearTestTone();
        if (lastAudioValid_) {
            lastAudioValid_ = false;
            unlock();
            return AudioLoopEvent::AudioLost;
        }
        unlock();
        return AudioLoopEvent::None;
    }

    if (!lineI2s_.isRunning() && !lineI2s_.start()) {
        clearInputMeter();
        if (lastAudioValid_) {
            lastAudioValid_ = false;
            unlock();
            return AudioLoopEvent::AudioLost;
        }
        unlock();
        return AudioLoopEvent::None;
    }

    const std::int32_t* txOverrideSamples = nullptr;
    if (testToneFramesRemaining_ > 0 && !softwareMuted) {
        fillTestToneBuffer(config::kAudioTransferBlockBytes);
        txOverrideSamples = toneBuffer_.data();
    } else if (softwareMuted || !shouldRunPassthrough) {
        fillSilentBuffer(config::kAudioTransferBlockBytes);
        txOverrideSamples = silentBuffer_.data();
    }

    std::size_t bytesTransferred = 0;
    uint16_t blockPeakPermille = 0;
    const esp_err_t transferErr = lineI2s_.passthroughBlock(&bytesTransferred, &blockPeakPermille, txOverrideSamples);
    if (transferErr != ESP_OK) {
        if (transferErr == ESP_ERR_TIMEOUT) {
            rxTimeoutCount_ += 1;
        }
        maybeLogTransferWarning(transferErr);
        if (transferErr != ESP_ERR_TIMEOUT) {
            ESP_LOGW(TAG, "Pmod passthrough block failed: %s", esp_err_to_name(transferErr));
            lineI2s_.stop();
        }
        clearInputMeter();
        if (lastAudioValid_) {
            lastAudioValid_ = false;
            unlock();
            return AudioLoopEvent::AudioLost;
        }
        unlock();
        return AudioLoopEvent::None;
    }

    if (bytesTransferred == 0) {
        clearInputMeter();
        if (lastAudioValid_) {
            lastAudioValid_ = false;
            unlock();
            return AudioLoopEvent::AudioLost;
        }
        unlock();
        return AudioLoopEvent::None;
    }

    if (shouldRunPassthrough) {
        updateInputMeter(blockPeakPermille);
    } else {
        clearInputMeter();
    }
    rxTimeoutCount_ = 0;
    if (testToneFramesRemaining_ > 0) {
        consumeTestToneFrames(bytesTransferred);
    }

    if (!shouldRunPassthrough) {
        if (lastAudioValid_) {
            lastAudioValid_ = false;
            unlock();
            return AudioLoopEvent::AudioLost;
        }
        unlock();
        return AudioLoopEvent::None;
    }

    if (!lastAudioValid_) {
        lastAudioValid_ = true;
        ESP_LOGI(TAG,
                 "Pmod I2S2 passthrough stream is live (input peak %u%%)",
                 static_cast<unsigned>((inputPeakPermille_ + 5U) / 10U));
        unlock();
        return AudioLoopEvent::AudioReady;
    }

    unlock();
    return AudioLoopEvent::None;
}

bool AudioManager::wantsRealtimeService() const {
    if (!lock()) {
        return false;
    }
    // Keep servicing the I2S engine whenever it is running, even if we are
    // intentionally outputting silence. If we only stay "realtime" during live
    // passthrough or a tone burst, the TX DMA can underrun in standby/Bluetooth
    // silence modes and produce audible ticks or rattling.
    const bool wants = processingActive_ && lineI2s_.isRunning();
    unlock();
    return wants;
}

bool AudioManager::signalPresent() const {
    if (!lock()) {
        return false;
    }
    const bool signalPresent = signalPresent_;
    unlock();
    return signalPresent;
}

uint16_t AudioManager::inputPeakPermille() const {
    if (!lock()) {
        return 0;
    }
    const uint16_t inputPeakPermille = inputPeakPermille_;
    unlock();
    return inputPeakPermille;
}

bool AudioManager::testToneActive() const {
    if (!lock()) {
        return false;
    }
    const bool active = testToneFramesRemaining_ > 0;
    unlock();
    return active;
}

bool AudioManager::psramAvailable() const {
    if (!lock()) {
        return false;
    }
    const bool psramAvailable = psramAvailable_;
    unlock();
    return psramAvailable;
}

std::size_t AudioManager::workingBufferBytes() const {
    if (!lock()) {
        return 0;
    }
    const std::size_t workingBufferBytes = workingBufferBytes_;
    unlock();
    return workingBufferBytes;
}

void AudioManager::clearInputMeter() {
    inputPeakPermille_ = 0;
    signalPresent_ = false;
}

void AudioManager::clearTestTone() {
    testToneFramesRemaining_ = 0;
    testTonePhaseRad_ = 0.0f;
    toneBuffer_.fill(0);
}

void AudioManager::fillTestToneBuffer(const std::size_t bytesToWrite) {
    const std::size_t frameCount = bytesToWrite / config::kAudioFrameBytes;
    const std::size_t activeFrames = std::min<std::size_t>(frameCount, testToneFramesRemaining_);

    for (std::size_t frameIndex = 0; frameIndex < activeFrames; ++frameIndex) {
        const float sampleValue = std::sin(testTonePhaseRad_) * static_cast<float>(kAudioTestToneAmplitude24);
        const auto sample24 = static_cast<std::int32_t>(std::lround(sampleValue));
        const auto slotValue = static_cast<std::int32_t>(sample24 << 8);
        const std::size_t sampleIndex = frameIndex * config::kAudioChannelCount;

        toneBuffer_[sampleIndex] = slotValue;
        toneBuffer_[sampleIndex + 1] = slotValue;

        testTonePhaseRad_ += kAudioTestTonePhaseStep;
        if (testTonePhaseRad_ >= kTwoPi) {
            testTonePhaseRad_ -= kTwoPi;
        }
    }

    for (std::size_t frameIndex = activeFrames; frameIndex < frameCount; ++frameIndex) {
        const std::size_t sampleIndex = frameIndex * config::kAudioChannelCount;
        toneBuffer_[sampleIndex] = 0;
        toneBuffer_[sampleIndex + 1] = 0;
    }
}

void AudioManager::fillSilentBuffer(const std::size_t bytesToWrite) {
    const std::size_t sampleCount = bytesToWrite / sizeof(silentBuffer_[0]);
    std::fill_n(silentBuffer_.begin(), sampleCount, 0);
}

void AudioManager::consumeTestToneFrames(const std::size_t bytesWritten) {
    const uint32_t framesWritten = static_cast<uint32_t>(bytesWritten / config::kAudioFrameBytes);
    if (framesWritten >= testToneFramesRemaining_) {
        clearTestTone();
        ESP_LOGI(TAG, "Audio test tone complete");
        return;
    }

    testToneFramesRemaining_ -= framesWritten;
}

void AudioManager::updateInputMeter(const uint16_t blockPeakPermille) {
    if (blockPeakPermille >= inputPeakPermille_) {
        inputPeakPermille_ = blockPeakPermille;
    } else if (inputPeakPermille_ > config::kAudioMeterDecayPermillePerBlock) {
        inputPeakPermille_ -= config::kAudioMeterDecayPermillePerBlock;
    } else {
        inputPeakPermille_ = blockPeakPermille;
    }

    signalPresent_ = inputPeakPermille_ >= config::kAudioSignalPresentThresholdPermille;
}

void AudioManager::maybeLogTransferWarning(const esp_err_t transferErr) {
    const uint32_t nowMs = esp_log_timestamp();
    if ((nowMs - lastDebugLogMs_) < config::kAudioDebugLogPeriodMs) {
        return;
    }

    if (transferErr == ESP_ERR_TIMEOUT) {
        ESP_LOGW(TAG, "Audio RX waiting for data: timeouts=%" PRIu32, rxTimeoutCount_);
        lastDebugLogMs_ = nowMs;
    }
}
